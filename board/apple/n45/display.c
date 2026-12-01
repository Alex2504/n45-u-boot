// SPDX-License-Identifier: GPL-2.0+
/*
 * Apple iPod touch (1st generation) display: adopt the CLCD window iBoot
 * left scanning out.
 *
 * iBoot sets up the panel and the display controller in recovery mode. We do
 * not touch the panel: we find a window whose registers describe a sane
 * framebuffer in SDRAM and hand that buffer to the video uclass. Window
 * register blocks (openiBoot plat-s5l8900/lcd.c, setWindow()):
 *
 *   window N = 0x38900058 + (N - 1) * 0x18
 *     +0x0 bytes per line, +0x4 format, +0x8 address, +0xc width << 16 | height
 *
 * On a real N45 in recovery mode, iBoot uses window 2 (tools/hello).
 */

#include <dm.h>
#include <video.h>
#include <asm/io.h>

#define N45_CLCD_WINDOWS	5
#define N45_SDRAM_BASE		0x08000000UL
#define N45_SDRAM_END		0x10000000UL

static ulong n45_window(struct udevice *dev, int n)
{
	return dev_read_addr(dev) + 0x58 + (n - 1) * 0x18;
}

static int n45_display_probe(struct udevice *dev)
{
	struct video_uc_plat *plat = dev_get_uclass_plat(dev);
	struct video_priv *uc_priv = dev_get_uclass_priv(dev);
	u32 hspan, format, addr, size, width, height, bpp;
	int n;

	for (n = 1; n <= N45_CLCD_WINDOWS; n++) {
		ulong win = n45_window(dev, n);

		hspan = readl(win + 0x0);
		format = readl(win + 0x4);
		addr = readl(win + 0x8);
		size = readl(win + 0xc);
		width = size >> 16;
		height = size & 0xffff;

		if (addr < N45_SDRAM_BASE || addr >= N45_SDRAM_END || (addr & 3))
			continue;
		if (width < 8 || width > 1024 || height < 8 || height > 1024)
			continue;
		if (hspan >= width * 4)
			bpp = 4;
		else if (hspan >= width * 2)
			bpp = 2;
		else
			continue;
		if (addr + (ulong)hspan * height > N45_SDRAM_END)
			continue;
		break;
	}
	if (n > N45_CLCD_WINDOWS)
		return log_msg_ret("no CLCD window set up by iBoot", -ENODEV);

	plat->base = addr;
	plat->size = hspan * height;
	memset((void *)plat->base, 0, plat->size);

	uc_priv->xsize = width;
	uc_priv->ysize = height;
	uc_priv->line_length = hspan;
	uc_priv->bpix = bpp == 4 ? VIDEO_BPP32 : VIDEO_BPP16;
	uc_priv->format = VIDEO_X8R8G8B8;
	video_set_flush_dcache(dev, true);

	printf("n45-display: window %d, %ux%u, %u B/pixel, %u B/line, fb %08x, format %08x\n",
	       n, width, height, bpp, hspan, addr, format);
	return 0;
}

static const struct udevice_id n45_display_ids[] = {
	{ .compatible = "apple,n45-display" },
	{ }
};

U_BOOT_DRIVER(n45_display) = {
	.name		= "n45_display",
	.id		= UCLASS_VIDEO,
	.of_match	= n45_display_ids,
	.probe		= n45_display_probe,
};
