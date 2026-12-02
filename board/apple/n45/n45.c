// SPDX-License-Identifier: GPL-2.0+
/*
 * Apple iPod touch (1st generation), N45AP, S5L8900.
 *
 * U-Boot is started from iBoot's recovery mode (irecovery -f, then "go"), so
 * the display is running and iBoot's USB device is still live. Addresses
 * and values come from openiBoot (plat-s5l8900) unless noted.
 */

#include <asm/global_data.h>
#include <dm.h>
#include <fdt_simplefb.h>
#include <video.h>
#include <linux/libfdt.h>
#include <asm/io.h>
#include <asm/arch-s5l87xx/clk.h>
#include <asm/arch-s5l87xx/s5l87xx.h>
#include <env.h>
#include <init.h>
#include <vsprintf.h>
#include <linux/delay.h>

DECLARE_GLOBAL_DATA_PTR;

/* Watchdog: openiBoot wdt_disable() writes WDT_CLR | WDT_DIS. */
#define N45_WDT_DISABLE		(0xa00 | 0xa5)

/* USB OTG (DWC2) registers used to drop iBoot's USB connection. */
#define N45_OTG_GINTSTS		(S5L87XX_OTG_BASE + 0x014)
#define N45_OTG_GINTMSK		(S5L87XX_OTG_BASE + 0x018)
#define N45_OTG_DCTL		(S5L87XX_OTG_BASE + 0x804)
#define N45_OTG_DCTL_SFTDISCON	BIT(1)

/* Timer "E" (+0xa0), the clock event timer Linux's timer-s5l8720 uses. */
#define N45_TIMERE		(S5L87XX_TIMER_BASE + 0xa0)
#define N45_TIMERE_CON		(N45_TIMERE + 0x00)
#define N45_TIMERE_CMD		(N45_TIMERE + 0x04)
#define N45_TIMERE_DATA0	(N45_TIMERE + 0x08)
#define N45_TIMERE_PRE		(N45_TIMERE + 0x10)
#define N45_TIMERE_CNT		(N45_TIMERE + 0x14)

/* Interrupt controllers: PL192 VICs and the S5L8900 "EdgeIC" next to them. */
#define N45_VIC_INTSELECT(v)	(S5L87XX_VICBASE(v) + 0x0c)
#define N45_VIC_SWPRIOMASK(v)	(S5L87XX_VICBASE(v) + 0x24)
#define N45_EDGEIC		0x38e02000
#define N45_EDGEIC_CONFIG0	(N45_EDGEIC + 0x0)
#define N45_EDGEIC_CONFIG1	(N45_EDGEIC + 0x4)

u64 s5l8900_timer64_read(void);

int board_early_init_f(void)
{
	writel(N45_WDT_DISABLE, S5L87XX_WDTCON);
	writel(0xffffffff, S5L87XX_VICINTENCLEAR(0));
	writel(0xffffffff, S5L87XX_VICINTENCLEAR(1));
	return 0;
}

/*
 * iBoot was talking to the host over USB until it jumped to us: tell the
 * host the device went away and silence the controller's interrupts. The
 * PHY and link stay out of reset: the gadget driver re-initialises them
 * (otg_phy_init) and reconnects when DFU starts.
 */
static void n45_usb_quiesce(void)
{
	s5l87xx_enable_clkgate("usb-otg");
	s5l87xx_enable_clkgate("usb2-phy");
	udelay(1);

	writel(readl(N45_OTG_DCTL) | N45_OTG_DCTL_SFTDISCON, N45_OTG_DCTL);
	writel(0, N45_OTG_GINTMSK);
	writel(0xffffffff, N45_OTG_GINTSTS);
	udelay(10000);			/* let the host notice the disconnect */
}

int board_init(void)
{
	n45_usb_quiesce();
	writel(0xffffffff, S5L87XX_VICINTENCLEAR(0));
	writel(0xffffffff, S5L87XX_VICINTENCLEAR(1));
	return 0;
}

/*
 * Measure timer E against the 12 MHz 64-bit counter, programmed the way
 * Linux's timer-s5l8720 does (CON 0x440, prescaler 23), which assumes it
 * then ticks at 1 MHz. Printed on screen so we can check it before Linux.
 */
static void n45_check_timer_e(void)
{
	u64 t0, t1;
	u32 c0, c1;

	writel(0, N45_TIMERE_CMD);
	writel(0x440, N45_TIMERE_CON);
	writel(23, N45_TIMERE_PRE);
	writel(0xffffffff, N45_TIMERE_DATA0);
	writel(3, N45_TIMERE_CMD);		/* start | clear */

	t0 = s5l8900_timer64_read();
	c0 = readl(N45_TIMERE_CNT);
	while (s5l8900_timer64_read() - t0 < 1200000)	/* 100 ms */
		;
	t1 = s5l8900_timer64_read();
	c1 = readl(N45_TIMERE_CNT);
	writel(0, N45_TIMERE_CMD);

	printf("n45: timer E: %d counts in %llu us (Linux expects 1 MHz, so ~100000)\n",
	       (int)(c1 - c0), (t1 - t0) / 12);
}

/*
 * Put the interrupt controllers in the state Linux assumes, as openiBoot's
 * interrupt_setup() does: Linux's VIC driver never writes the PL192 software
 * priority mask, and does not know the EdgeIC. Print what iBoot left first.
 */
static void n45_irq_reset(void)
{
	printf("n45: iBoot left VIC swprio %04x/%04x intsel %08x/%08x edgeic %08x/%08x\n",
	       readl(N45_VIC_SWPRIOMASK(0)), readl(N45_VIC_SWPRIOMASK(1)),
	       readl(N45_VIC_INTSELECT(0)), readl(N45_VIC_INTSELECT(1)),
	       readl(N45_EDGEIC_CONFIG0), readl(N45_EDGEIC_CONFIG1));

	writel(0, N45_EDGEIC_CONFIG0);
	writel(0, N45_EDGEIC_CONFIG1);
	writel(0, N45_VIC_INTSELECT(0));
	writel(0, N45_VIC_INTSELECT(1));
	writel(0xffff, N45_VIC_SWPRIOMASK(0));
	writel(0xffff, N45_VIC_SWPRIOMASK(1));
}

int board_late_init(void)
{
	n45_irq_reset();
	n45_check_timer_e();
	printf("n45: U-Boot relocated to %08lx; waiting for DFU (dfu-util -a payload)\n",
	       gd->relocaddr);
	return 0;
}

/*
 * Tell Linux about the framebuffer U-Boot adopted from iBoot: fill in the
 * kernel tree's simple-framebuffer node (address, size, format) and reserve
 * its memory. The generic helper assumes stride = width * bytes per pixel;
 * use the bytes per line the CLCD actually scans out instead.
 */
int ft_board_setup(void *blob, struct bd_info *bd)
{
	struct udevice *dev;
	int ret, off;

	ret = fdt_simplefb_enable_and_mem_rsv(blob);
	if (ret) {
		printf("n45: no simple-framebuffer for Linux (%d)\n", ret);
		return 0;
	}

	if (uclass_first_device_err(UCLASS_VIDEO, &dev))
		return 0;
	off = fdt_node_offset_by_compatible(blob, -1, "simple-framebuffer");
	if (off >= 0) {
		struct video_priv *uc_priv = dev_get_uclass_priv(dev);

		fdt_setprop_u32(blob, off, "stride", uc_priv->line_length);
	}
	printf("n45: framebuffer handed to Linux\n");
	return 0;
}

/*
 * payload: 16 MiB below U-Boot's DWC2 buffer (0x0a000000) for a FIT image.
 * dram: the first 16 MiB of SDRAM, where Linux runs, to read it back
 * (dfu-util -a dram -U) after a hang and a reset: the kernel's log buffer
 * survives there. U-Boot's early stack (0x0a800000) stays out of it.
 */
void set_dfu_alt_info(char *interface, char *devstr)
{
	static const char alts[] =
		"payload ram 0x09000000 0x01000000;dram ram 0x08000000 0x01000000";
#ifdef CONFIG_CONSOLE_RECORD
	char buf[160];

	/*
	 * log: everything U-Boot printed, recorded since start-up, readable
	 * with dfu-util -a log -U (the screen only shows the last 60 lines).
	 */
	gd->flags |= GD_FLG_RECORD;
	snprintf(buf, sizeof(buf), "%s;log ram 0x%lx 0x%lx", alts,
		 (ulong)gd->console_out.start,
		 (ulong)(gd->console_out.end - gd->console_out.start));
	env_set("dfu_alt_info", buf);
#else
	env_set("dfu_alt_info", alts);
#endif
}
