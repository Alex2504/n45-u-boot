// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026 The freemyipod team (freemyipod.org)
 */

#include <init.h>
#include <asm/io.h>
#include <asm/arch-s5l87xx/s5l87xx.h>
#include <asm/arch-s5l87xx/clk.h>
#include <linux/delay.h>

struct s5l87xx_otgphy {
	u32 pwr;		// 0x00 OPHYPWR
	u32 con;		// 0x04 OPHYCLK
	u32 rstcon;		// 0x08 ORSTCON
	u32 unk[4];		// 0x0c, 0x10, 0x14, 0x18
	u32 unkcon;		// 0x1c OPHYUNK1
	u32 pad[9];		// 0x20 - 0x40
	u32 unk44;		// 0x44 OPHYUNK2
};

void otg_phy_init(void *unused)
{
	struct s5l87xx_otgphy *otgphy = (struct s5l87xx_otgphy *)S5L87XX_PHY_BASE;

	log_debug("s5l87xx_otgphy: turning on\n");
	s5l87xx_enable_clkgate("usb-otg");
	s5l87xx_enable_clkgate("usb2-phy");
	mdelay(10);

#if defined(CONFIG_S5L8900)
	/*
	 * openiBoot usb-synopsys usb_setup() (USB_PHY_1G) and
	 * plat-s5l8900/usbphy.c usb_phy_init(), in that order:
	 * USB power domain on, EDRAM clock gate on, core on (PCGCCTL), PHY on
	 * with the 48 MHz reference (OPHYCLK CLKSEL 0 on this SoC), PHY reset
	 * pulse. ORSTCON is written whole: its link reset bits (1, 2) must be
	 * released too, or the DWC2 core never reports AHB idle.
	 */
	writel(S5L8900_POWER_USB, S5L8900_POWER_ONCTRL);
	while ((readl(S5L8900_POWER_SETSTATE) & S5L8900_POWER_USB) !=
	       (readl(S5L8900_POWER_STATE) & S5L8900_POWER_USB))
		;
	udelay(10000);
	s5l87xx_enable_clkgate_bit(0, 27);	/* EDRAM, gate 0x1b */
	writel(readl(S5L87XX_OTG_BASE + 0xe00) & ~0xf, S5L87XX_OTG_BASE + 0xe00);
	udelay(10);
	writel(0, &otgphy->pwr);		/* OPHYPWR: power on */
	udelay(10);
	writel(readl(&otgphy->con) & ~3, &otgphy->con);	/* OPHYCLK: 48 MHz */
	writel(1, &otgphy->rstcon);		/* PHY reset only */
	udelay(20);
	writel(0, &otgphy->rstcon);		/* release PHY and link */
	udelay(1000);
#elif defined(CONFIG_S5L8720)
	/* Clear PCGCCTL BEFORE powering the PHY on: if STOPPCLK/GATEHCLK stay
	 * set, the PHY PLL cannot lock. Release partial power-down bits in
	 * upstream order (STOPPCLK -> PWRCLMP -> RSTPDWNMODULE -> GATEHCLK) in
	 * case a prior OS left the core suspended (PCGCCTL = 0xd, GSNPSID = 0). */
	{
		u32 pcgctl;

		pcgctl = readl(S5L87XX_OTG_BASE + 0xe00);
		pcgctl &= ~BIT(0);		/* PCGCTL_STOPPCLK */
		writel(pcgctl, S5L87XX_OTG_BASE + 0xe00);
		udelay(5);

		pcgctl = readl(S5L87XX_OTG_BASE + 0xe00);
		pcgctl &= ~BIT(2);		/* PCGCTL_PWRCLMP */
		writel(pcgctl, S5L87XX_OTG_BASE + 0xe00);
		udelay(5);

		pcgctl = readl(S5L87XX_OTG_BASE + 0xe00);
		pcgctl &= ~BIT(3);		/* PCGCTL_RSTPDWNMODULE */
		writel(pcgctl, S5L87XX_OTG_BASE + 0xe00);

		pcgctl = readl(S5L87XX_OTG_BASE + 0xe00);
		pcgctl &= ~BIT(1);		/* PCGCTL_GATEHCLK */
		writel(pcgctl, S5L87XX_OTG_BASE + 0xe00);
		udelay(100);
	}

	/* Bring the PHY up: power on, configure tuning registers (OPHYUNK1 /
	 * OPHYUNK2), select the 24 MHz reference, then pulse reset for 20 us
	 * and wait 1 ms. */
	writel(0, &otgphy->pwr);        /* OPHYPWR: power on */
	writel(6, &otgphy->unkcon);     /* OPHYUNK1 */
	writel(0xe3f, &otgphy->unk44);  /* OPHYUNK2 (DT phy-tuning-val) */
	udelay(10);
	writel((readl(&otgphy->con) & ~3) | 1, &otgphy->con); /* OPHYCLK: 24 MHz */
	writel(1, &otgphy->rstcon);     /* ORSTCON: reset */
	udelay(20);
	writel(0, &otgphy->rstcon);     /* ORSTCON: release */
	udelay(1000);
#else
	/* Original sequence (S5L8723/S5L8730). */
	writel(0, S5L87XX_OTG_BASE + 0xe00);
	writel(0, &otgphy->pwr);
	mdelay(10);
	writel(1, &otgphy->rstcon);
	mdelay(10);
	writel(0, &otgphy->rstcon);
	mdelay(10);
	writel(6, &otgphy->unkcon);
	writel(1, &otgphy->con);
	mdelay(400);
#endif
}

void otg_phy_off(void *unused)
{
	struct s5l87xx_otgphy *otgphy = (struct s5l87xx_otgphy *)S5L87XX_PHY_BASE;

	log_debug("s5l87xx_otgphy: turning off\n");
#if defined(CONFIG_S5L8900)
	/* openiBoot usb_phy_shutdown(): power down, reset PHY and link. */
	writel(0x1f, &otgphy->pwr);
	writel(0x7, &otgphy->rstcon);
	udelay(1000);
#elif defined(CONFIG_S5L8720)
	/* Clear OPHYUNK1 bit 1, power down PHY, and pulse reset */
	writel(readl(&otgphy->unkcon) & ~BIT(1), &otgphy->unkcon);
	writel(0x11, &otgphy->pwr);
	writel(1, &otgphy->rstcon);
	udelay(20);
	writel(0, &otgphy->rstcon);
	udelay(1000);
#else
	writel(0xFF, &otgphy->pwr);
	mdelay(10);
	writel(0xFF, &otgphy->rstcon);
	mdelay(10);
	writel(4, &otgphy->unkcon);
#endif
}
