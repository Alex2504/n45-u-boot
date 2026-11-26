// SPDX-License-Identifier: GPL-2.0+

#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/arch-s5l87xx/clk.h>
#include <asm/arch-s5l87xx/s5l87xx.h>
#include <console.h>
#include <env.h>
#include <vsprintf.h>
#include <linux/delay.h>
#include "n72.h"

DECLARE_GLOBAL_DATA_PTR;

#define N72_CLKCON0		(S5L87XX_CLK_BASE + 0x00)

/* USB OTG / PHY quiesce registers */
#define N72_OTG_GINTSTS		(S5L87XX_OTG_BASE + 0x014)
#define N72_OTG_GINTMSK		(S5L87XX_OTG_BASE + 0x018)
#define N72_OTG_DIEPMSK		(S5L87XX_OTG_BASE + 0x810)
#define N72_OTG_DOEPMSK		(S5L87XX_OTG_BASE + 0x814)
#define N72_OTG_DAINTMSK	(S5L87XX_OTG_BASE + 0x81c)
#define N72_OTG_DIEPINT(i)	(S5L87XX_OTG_BASE + 0x908 + (i) * 0x20)
#define N72_OTG_DOEPINT(i)	(S5L87XX_OTG_BASE + 0xb08 + (i) * 0x20)
#define N72_OTG_PCGCCTL		(S5L87XX_OTG_BASE + 0xe00)

#define N72_OPHYPWR		(S5L87XX_PHY_BASE + 0x00)
#define N72_ORSTCON		(S5L87XX_PHY_BASE + 0x08)
#define N72_OPHYUNK1		(S5L87XX_PHY_BASE + 0x1c)

/* PL080 DMA controllers */
#define N72_DMAC0_BASE		0x38200000
#define N72_DMAC1_BASE		0x38700000
#define DMAC_INTTC_CLR		0x08
#define DMAC_INTERR_CLR		0x10
#define DMAC_CONFIG		0x30
#define DMAC_CH_CFG(ch)		(0x110 + (ch) * 0x20)

/* 64-bit free-running timer */
#define N72_TIMER64_HIGH	(S5L87XX_TIMER_BASE + 0x80)
#define N72_TIMER64_LOW		(S5L87XX_TIMER_BASE + 0x84)
#define N72_TIMER64_CTRL	(S5L87XX_TIMER_BASE + 0x88)

static void n72_uart_gpio_init(void)
{
	u32 gpio = readl(S5L87XX_PCON(0));

	gpio &= S5L87XX_PCON_PINS_CLEAR_FN(4, 5);
	gpio |= S5L87XX_PCON_PINS_SET_FN(4, 5, 0x2);
	writel(gpio, S5L87XX_PCON(0));
}

int board_early_init_f(void)
{
	/* Disarm any watchdog left running by a prior OS before early init. */
	writel(0, S5L87XX_WDTCON);
	n72_uart_gpio_init();
	s5l87xx_enable_clkgate("uart0");
	s5l87xx_enable_clkgate("bootrom");
	writel(0xffffffff, S5L87XX_VICINTENCLEAR(0));
	writel(0xffffffff, S5L87XX_VICINTENCLEAR(1));
	return 0;
}

void board_debug_uart_init(void)
{
	n72_uart_gpio_init();
	s5l87xx_enable_clkgate_bit(1, 9);
	s5l87xx_enable_clkgate_bit(4, 7);
}

static u64 n72_timer64_read(void)
{
	u32 hi, lo;

	do {
		hi = readl(N72_TIMER64_HIGH);
		lo = readl(N72_TIMER64_LOW);
	} while (hi != readl(N72_TIMER64_HIGH));
	return ((u64)hi << 32) | lo;
}

static void n72_timers_ungate(void)
{
	static const struct { u8 reg; u32 bits; } timer_gates[] = {
		{ 1, 0x1f800020 }, { 2, 0x00000060 }, { 4, 0x00c0007f },
	};
	int i, b;

	for (i = 0; i < ARRAY_SIZE(timer_gates); i++)
		for (b = 0; b < 32; b++)
			if (timer_gates[i].bits & BIT(b))
				s5l87xx_enable_clkgate_bit(timer_gates[i].reg, b);
}

/*
 * Start the 64-bit free-running counter used by Linux as its clocksource
 * if the bootloader left it stopped.
 */
static void n72_timer64_start(void)
{
	u64 t0;

	n72_timers_ungate();

	t0 = n72_timer64_read();
	udelay(1000);
	if (n72_timer64_read() == t0) {
		writel(0xa, N72_TIMER64_CTRL);
		writel(0xffffffff, S5L87XX_TIMER_BASE + 0x90);
		writel(0xffffffff, S5L87XX_TIMER_BASE + 0x8c);
		writel(0xffffffff, S5L87XX_TIMER_BASE + 0x98);
		writel(0xffffffff, S5L87XX_TIMER_BASE + 0x94);
		writel(0x18010, N72_TIMER64_CTRL);
		printf("n72: started 64-bit timer\n");
	}
}

/*
 * Quiesce DMA engines, USB OTG/PHY, timers, and VICs before peripheral
 * bring-up so the hardware state matches cold bootloader handoff even when
 * entered from a live OS shutdown path.
 */
static void n72_device_quiesce(void)
{
	static const u16 tcmd[] = { 0x04, 0x24, 0x44, 0x64, 0xc4, 0xe4, 0x104 };
	u32 pcgctl;
	int i;

	writel(0, S5L87XX_WDTCON);
	writel(0xffffffff, S5L87XX_VICINTENCLEAR(0));
	writel(0xffffffff, S5L87XX_VICINTENCLEAR(1));

	/* Raise DOWN0 to 1.20 V before switching CLKCON0 to /1 so the SoC cannot brown out. */
	if (n72_ensure_vs1_voltage() == 0) {
		writel(readl(N72_CLKCON0) & ~0xf, N72_CLKCON0);
		n72_pmu_baseline();
	}

	/* Ungate USB clocks before DWC2 access (gated peripherals hang the AHB bus). */
	writel(readl(S5L87XX_PWRCON(0)) & ~BIT(2), S5L87XX_PWRCON(0)); /* USBOTG */
	writel(readl(S5L87XX_PWRCON(1)) & ~BIT(3), S5L87XX_PWRCON(1)); /* USBPHY */
	udelay(1);

	pcgctl = readl(N72_OTG_PCGCCTL);
	if (!(pcgctl & (BIT(0) | BIT(1) | BIT(2) | BIT(3)))) {
		writel(0, N72_OTG_GINTMSK);
		writel(0, N72_OTG_DOEPMSK);
		writel(0, N72_OTG_DIEPMSK);
		writel(0, N72_OTG_DAINTMSK);
		writel(0xffffffff, N72_OTG_GINTSTS);
		for (i = 0; i < 6; i++) {
			writel(0x1f, N72_OTG_DIEPINT(i));
			writel(0x0f, N72_OTG_DOEPINT(i));
		}
		writel(pcgctl | BIT(0), N72_OTG_PCGCCTL); /* PCGCCTL.StopPclk */
	}

	/* Power down USB PHY and pulse reset; keep USBPHY ungated for Linux probe, gate USBOTG. */
	writel(readl(N72_OPHYUNK1) & ~BIT(1), N72_OPHYUNK1);
	writel(0x11, N72_OPHYPWR);
	writel(1, N72_ORSTCON);
	udelay(20);
	writel(0, N72_ORSTCON);
	udelay(1000);
	writel(readl(S5L87XX_PWRCON(0)) | BIT(2), S5L87XX_PWRCON(0));

	/* Ungate DMAC0 (bit 11) and DMAC1 (bit 12) before stopping channels, then re-gate. */
	writel(readl(S5L87XX_PWRCON(0)) & ~(BIT(11) | BIT(12)), S5L87XX_PWRCON(0));
	udelay(1);
	for (i = 0; i < 8; i++) {
		writel(readl(N72_DMAC0_BASE + DMAC_CH_CFG(i)) & ~1,
		       N72_DMAC0_BASE + DMAC_CH_CFG(i));
		writel(readl(N72_DMAC1_BASE + DMAC_CH_CFG(i)) & ~1,
		       N72_DMAC1_BASE + DMAC_CH_CFG(i));
		writel(BIT(i), N72_DMAC0_BASE + DMAC_INTTC_CLR);
		writel(BIT(i), N72_DMAC0_BASE + DMAC_INTERR_CLR);
		writel(BIT(i), N72_DMAC1_BASE + DMAC_INTTC_CLR);
		writel(BIT(i), N72_DMAC1_BASE + DMAC_INTERR_CLR);
	}
	writel(readl(N72_DMAC0_BASE + DMAC_CONFIG) & ~1, N72_DMAC0_BASE + DMAC_CONFIG);
	writel(readl(N72_DMAC1_BASE + DMAC_CONFIG) & ~1, N72_DMAC1_BASE + DMAC_CONFIG);
	writel(readl(S5L87XX_PWRCON(0)) | (BIT(11) | BIT(12)), S5L87XX_PWRCON(0));

	/* Ungate general timers before halting them (skip 0xa4: U-Boot tick timer). */
	n72_timers_ungate();
	udelay(1);
	for (i = 0; i < ARRAY_SIZE(tcmd); i++)
		writel(0, S5L87XX_TIMER_BASE + tcmd[i]);
	writel(readl(N72_TIMER64_CTRL) | 0xa, N72_TIMER64_CTRL);

	writel(0xffffffff, S5L87XX_VICINTENCLEAR(0));
	writel(0xffffffff, S5L87XX_VICINTENCLEAR(1));
}

int board_init(void)
{
	n72_device_quiesce();
	n72_timer64_start();
	return 0;
}

void set_dfu_alt_info(char *interface, char *devstr)
{
	/* Keep DFU transfers clear of the framebuffer, initial stack and U-Boot. */
	static const char payload[] = "payload ram 0x09000000 0x01000000";
#ifdef CONFIG_CONSOLE_RECORD
	char buf[160];

	/* Keep what was recorded during boot, including driver messages. */
	gd->flags |= GD_FLG_RECORD;
	snprintf(buf, sizeof(buf), "%s;log ram 0x%lx 0x%lx;dram ram 0x08000000 0x08000000", payload,
		 (ulong)gd->console_out.start,
		 (ulong)(gd->console_out.end - gd->console_out.start));
	env_set("dfu_alt_info", buf);
#else
	env_set("dfu_alt_info", payload);
#endif
}
