// SPDX-License-Identifier: GPL-2.0+
/*
 * Display bring-up for the Apple iPod touch (2nd generation), N72AP.
 *
 * The S5L8720 scans a framebuffer out through the CLCD controller into a
 * MIPI DSI master, which drives the Pinot panel. Bootloader entry leaves the
 * display off, so this driver performs the full bring-up.
 */

#include <dm.h>
#include <env.h>
#include <video.h>
#include <asm/io.h>
#include <asm/arch-s5l87xx/clk.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <time.h>
#include "n72.h"

#define N72_FB_BASE		0x0fc00000
#define N72_WIDTH		320
#define N72_HEIGHT		480
#define N72_HBP			12
#define N72_HFP			12
#define N72_HSW			16
#define N72_VBP			6
#define N72_VFP			6
#define N72_VSW			8
#define N72_PIXCLK		10800000	/* 0xa4cb80 */
#define N72_DSI_LANES		2
#define N72_DSI_LANE_MASK	(BIT(N72_DSI_LANES) - 1)

/* CLCD */
#define CLCD			0x38900000
#define CLCD_LUT_EN		0x400
#define CLCD_LUT_CTRL		0x408
#define CLCD_LUT_WDATA		0x40c
#define CLCD_LUT_RDATA		0x410
#define CLCD_LUT_CTRL_KEEP	0xfffe0f00U
#define CLCD_LUT_CTRL_WRITE	BIT(16)
#define CLCD_LUT_ENTRY_MASK	0xfffffU

/* MIPI DSIM */
#define DSIM			0x3d800000
#define DSIM_STATUS		0x00
#define DSIM_SWRST		0x04
#define DSIM_CLKCTRL		0x08
#define DSIM_CONFIG		0x10
#define DSIM_ESCMODE		0x14
#define DSIM_MDRESOL		0x18
#define DSIM_MVPORCH		0x1c
#define DSIM_MHPORCH		0x20
#define DSIM_MSYNC		0x24
#define DSIM_SDRESOL		0x28
#define DSIM_INTSRC		0x2c
#define DSIM_PKTHDR		0x34
#define DSIM_RXFIFO		0x3c
#define DSIM_FIFOTHLD		0x40
#define DSIM_FIFOCTRL		0x44
#define DSIM_PLLCTRL		0x4c

#define STATUS_STOP		BIT(8)
#define STATUS_ULPS		BIT(9)
#define STATUS_HS_READY		BIT(10)
#define STATUS_SWRST		BIT(20)
#define STATUS_DATA_STOP(x)	((x) & 0xf)
#define STATUS_DATA_ULPS(x)	(((x) & 0xf) << 4)

#define CLKCTRL_ESC_EN_CLK	BIT(19)
#define CLKCTRL_ESC_EN_DATA(x)	(((x) & 0xf) << 20)
#define CLKCTRL_BYTE_CLKEN	BIT(24)
#define CLKCTRL_BYTE_CLK_SRC	BIT(25)
#define CLKCTRL_PLL_BYPASS	BIT(27)
#define CLKCTRL_ESC_CLKEN	BIT(28)
#define CLKCTRL_TX_REQ_HSCLK	BIT(31)

#define ESCMODE_TX_UIPS_CLK_EXIT BIT(0)
#define ESCMODE_TX_UIPS_CLK	BIT(1)
#define ESCMODE_TX_UIPS_EXIT	BIT(2)
#define ESCMODE_TX_UIPS_DAT	BIT(3)
#define ESCMODE_CMD_LP		BIT(7)
#define ESCMODE_FORCE_STOP	BIT(20)

#define N72_PANEL_RESET_GPIO	0x107
#define POLL_US			200000

#define N72_SDRAM_BASE		0x08000000UL
#define N72_SDRAM_END		0x10000000UL
#define N72_GAMMA_CHANNELS	3
#define N72_GAMMA_ENTRIES	256
#define N72_GAMMA_WORDS		(N72_GAMMA_CHANNELS * N72_GAMMA_ENTRIES)
#define N72_GAMMA_MAGIC		0x47414d31U	/* "GAM1" */

/* Optional memory-passed gamma table header; panel_id == 0 matches any panel. */
struct n72_gamma_blob {
	u32 magic;
	u32 panel_id;
	u32 lut[N72_GAMMA_CHANNELS][N72_GAMMA_ENTRIES];
};

static u32 n72_gamma_lut[N72_GAMMA_CHANNELS][N72_GAMMA_ENTRIES];

/* Poll until (readl(reg) & mask) == want, or time out. */
static int n72_poll(ulong reg, u32 mask, u32 want, const char *what)
{
	ulong start = timer_get_us();

	while ((readl(reg) & mask) != want) {
		if (timer_get_us() - start > POLL_US) {
			printf("n72-display: timeout waiting for %s (reg %08lx = %08x)\n",
			       what, reg, readl(reg));
			return -ETIMEDOUT;
		}
	}
	return 0;
}

static void n72_frame_delay(int frames)
{
	/* (6+6+8+480) * (12+12+16+320) / 10.8 MHz = 16.7 ms per frame */
	mdelay(frames * 17);
}

/* MIPI DSIM */

static int n72_dsim_write(u8 id, u8 d0, u8 d1)
{
	writel((id & 0x3f) | (d0 << 8) | (d1 << 16), DSIM + DSIM_PKTHDR);
	/* Wait 1 us then poll lane 0 stop state for short writes; keep the
	 * header-FIFO poll for BTA read requests (0x14). */
	if (id == 0x14)
		return n72_poll(DSIM + DSIM_FIFOCTRL, BIT(22), BIT(22),
				"DSIM header FIFO");
	udelay(1);
	return n72_poll(DSIM + DSIM_STATUS, STATUS_DATA_STOP(1),
			STATUS_DATA_STOP(1), "DSIM lane 0 stop");
}

static int n72_dsim_read(u8 id, u8 *buf, u32 *len)
{
	u32 intsrc, rx, size, want = *len;
	int i;

	writel(0xffffffff, DSIM + DSIM_INTSRC);
	if (n72_dsim_write(id, buf[0], buf[1]))
		return -ETIMEDOUT;

	for (i = 0; ; i++) {
		intsrc = readl(DSIM + DSIM_INTSRC);
		if (intsrc & (BIT(16) | BIT(21))) {
			printf("n72-display: DSIM read error, INTSRC %08x\n", intsrc);
			return -EIO;
		}
		if (intsrc & BIT(18))
			break;
		if (i == 4) {
			printf("n72-display: DSIM read timeout, INTSRC %08x\n", intsrc);
			return -ETIMEDOUT;
		}
		mdelay(50);
	}

	if (n72_poll(DSIM + DSIM_FIFOCTRL, BIT(24), 0, "DSIM RX FIFO"))
		return -ETIMEDOUT;
	rx = readl(DSIM + DSIM_RXFIFO);
	if ((rx & 0x3f) != 26 && (rx & 0x3f) != 28) {
		printf("n72-display: DSIM unexpected response %08x\n", rx);
		return -EIO;
	}

	size = (rx >> 8) & 0xffff;
	if (want > size)
		*len = size;
	for (i = 0; i < size; i++) {
		if (!(i % 4)) {
			if (n72_poll(DSIM + DSIM_FIFOCTRL, BIT(24), 0, "DSIM RX FIFO"))
				return -ETIMEDOUT;
			rx = readl(DSIM + DSIM_RXFIFO);
		}
		if (i < want)
			buf[i] = rx & 0xff;
		rx >>= 8;
	}
	return 0;
}

static int n72_dsim_init(void)
{
	const u32 stop = STATUS_STOP | STATUS_DATA_STOP(N72_DSI_LANE_MASK);
	const u32 ulps = STATUS_ULPS | STATUS_DATA_ULPS(N72_DSI_LANE_MASK);
	ulong d = DSIM;

	s5l87xx_enable_clkgate_bit(1, 19);	/* gate 0xa: MIPI DSIM */

	/* N72 configuration: 2 lanes, escape prescaler 2, PLL bypassed.
	 * PLLCTRL must be written again after asserting SWRST before waiting for
	 * STATUS_SWRST. */
	writel((2 << 0) | CLKCTRL_ESC_CLKEN | CLKCTRL_PLL_BYPASS |
	       CLKCTRL_BYTE_CLK_SRC, d + DSIM_CLKCTRL);
	writel(0x02000000, d + DSIM_PLLCTRL);
	writel(1, d + DSIM_SWRST);
	writel(0x02000000, d + DSIM_PLLCTRL);
	if (n72_poll(d + DSIM_STATUS, STATUS_SWRST, STATUS_SWRST, "DSIM reset"))
		return -ETIMEDOUT;

	writel(BIT(31) | (N72_HEIGHT << 16) | N72_WIDTH, d + DSIM_MDRESOL);
	writel((0xd << 28) | (N72_VFP << 16) | N72_VBP, d + DSIM_MVPORCH);
	writel(N72_VSW << 22, d + DSIM_MSYNC);
	writel((N72_HFP << 16) | N72_HBP, d + DSIM_MHPORCH);
	writel((N72_VSW << 22) | N72_HSW, d + DSIM_MSYNC);
	writel(10, d + DSIM_SDRESOL);
	writel(0x7807027, d + DSIM_CONFIG);
	setbits_le32(d + DSIM_CLKCTRL, CLKCTRL_BYTE_CLKEN | CLKCTRL_ESC_EN_CLK |
		     CLKCTRL_ESC_EN_DATA(0x3));
	writel(0x1f, d + DSIM_FIFOCTRL);
	writel(0x1ff, d + DSIM_FIFOTHLD);

	writel(ESCMODE_FORCE_STOP | ESCMODE_CMD_LP, d + DSIM_ESCMODE);
	udelay(1000);
	clrbits_le32(d + DSIM_ESCMODE, ESCMODE_FORCE_STOP);
	if (n72_poll(d + DSIM_STATUS, stop, stop, "DSIM stop state"))
		return -ETIMEDOUT;

	writel(ESCMODE_CMD_LP | ESCMODE_TX_UIPS_DAT | ESCMODE_TX_UIPS_CLK,
	       d + DSIM_ESCMODE);
	if (n72_poll(d + DSIM_STATUS, ulps, ulps, "DSIM ULPS entry"))
		return -ETIMEDOUT;

	clrsetbits_le32(d + DSIM_CONFIG, (0xf << 1) | (0x3 << 5),
			(N72_DSI_LANE_MASK << 1) | ((N72_DSI_LANES - 1) << 5));
	clrsetbits_le32(d + DSIM_CLKCTRL, CLKCTRL_ESC_EN_DATA(0xf),
			CLKCTRL_ESC_EN_DATA(N72_DSI_LANE_MASK));

	setbits_le32(d + DSIM_ESCMODE, ESCMODE_TX_UIPS_EXIT |
		     ESCMODE_TX_UIPS_CLK_EXIT);
	if (n72_poll(d + DSIM_STATUS, ulps, 0, "DSIM ULPS exit"))
		return -ETIMEDOUT;
	clrbits_le32(d + DSIM_ESCMODE, 0x5);
	udelay(1000);
	clrbits_le32(d + DSIM_ESCMODE, 0xa);
	return n72_poll(d + DSIM_STATUS, stop, stop, "DSIM stop after ULPS");
}

/* CLCD */

static void n72_clcd_enable(void)
{
	writel(0xf, CLCD + 0x1b2c);
	setbits_le32(CLCD, 1);
	/* Both CLCD_CTRL bit 0 and VIDCON0 bit 0 are required on S5L8720. */
	setbits_le32(CLCD + 0x1b10, 1);
}

static bool n72_gamma_lut_valid(const u32 lut[N72_GAMMA_CHANNELS][N72_GAMMA_ENTRIES])
{
	int ch, i;

	for (ch = 0; ch < N72_GAMMA_CHANNELS; ch++) {
		u32 prev_lo = 0, prev_hi = 0;

		for (i = 0; i < N72_GAMMA_ENTRIES; i++) {
			u32 v = lut[ch][i];
			u32 lo = (v >> 10) & 0x3ff;
			u32 hi = v & 0x3ff;

			if (v & ~CLCD_LUT_ENTRY_MASK)
				return false;
			if (lo > hi)
				return false;
			if (i > 0 && (lo < prev_lo || hi < prev_hi))
				return false;
			prev_lo = lo;
			prev_hi = hi;
		}
		if (((lut[ch][0] >> 10) & 0x3ff) > 255)
			return false;
		if ((lut[ch][N72_GAMMA_ENTRIES - 1] & 0x3ff) < 512)
			return false;
	}
	return true;
}

/*
 * Snapshot the live 20-bit packed LUT from CLCD windows 4..6 (R, G, B) if a
 * prior boot stage left the gamma LUT enabled, before resetting the CLCD.
 */
static bool n72_clcd_save_lut(u32 lut[N72_GAMMA_CHANNELS][N72_GAMMA_ENTRIES])
{
	u32 base;
	int ch, i;

	if (!(readl(CLCD + CLCD_LUT_EN) & 1))
		return false;

	writel(0, CLCD + CLCD_LUT_EN);
	base = readl(CLCD + CLCD_LUT_CTRL) & CLCD_LUT_CTRL_KEEP;
	for (ch = 0; ch < N72_GAMMA_CHANNELS; ch++) {
		for (i = 0; i < N72_GAMMA_ENTRIES; i++) {
			writel(base | ((4 + ch) << 12) | i, CLCD + CLCD_LUT_CTRL);
			lut[ch][i] = readl(CLCD + CLCD_LUT_RDATA) & CLCD_LUT_ENTRY_MASK;
		}
	}
	writel(base, CLCD + CLCD_LUT_CTRL);
	return n72_gamma_lut_valid(lut);
}

static void n72_write_window_lut(int window, const u32 *entries)
{
	u32 base = readl(CLCD + CLCD_LUT_CTRL) & CLCD_LUT_CTRL_KEEP;
	int i;

	for (i = 0; i < N72_GAMMA_ENTRIES; i++) {
		writel(base | CLCD_LUT_CTRL_WRITE | (window << 12) | i,
		       CLCD + CLCD_LUT_CTRL);
		writel(entries[i] & CLCD_LUT_ENTRY_MASK, CLCD + CLCD_LUT_WDATA);
	}
	writel(base, CLCD + CLCD_LUT_CTRL);
}

static bool n72_gamma_load_dtb(struct udevice *dev,
			       u32 lut[N72_GAMMA_CHANNELS][N72_GAMMA_ENTRIES])
{
	static u32 tmp[N72_GAMMA_CHANNELS][N72_GAMMA_ENTRIES];
	const fdt32_t *prop;
	int ch, i, len = 0;

	prop = dev_read_prop(dev, "apple,gamma-lut", &len);
	if (!prop)
		return false;
	if (len != N72_GAMMA_WORDS * sizeof(fdt32_t)) {
		printf("n72-display: ignoring apple,gamma-lut (size %d, want %zu)\n",
		       len, N72_GAMMA_WORDS * sizeof(fdt32_t));
		return false;
	}
	for (ch = 0; ch < N72_GAMMA_CHANNELS; ch++)
		for (i = 0; i < N72_GAMMA_ENTRIES; i++)
			tmp[ch][i] = fdt32_to_cpu(prop[ch * N72_GAMMA_ENTRIES + i]);

	if (!n72_gamma_lut_valid(tmp)) {
		printf("n72-display: ignoring invalid apple,gamma-lut in DTB\n");
		return false;
	}
	memcpy(lut, tmp, sizeof(tmp));
	return true;
}

static bool n72_gamma_load_mem(struct udevice *dev, u32 panel_id,
			       u32 lut[N72_GAMMA_CHANNELS][N72_GAMMA_ENTRIES],
			       ulong *out_addr)
{
	const struct n72_gamma_blob *blob;
	ulong addr;
	u32 dt_addr = 0;

	addr = env_get_hex("n72_gamma_addr", 0);
	if (!addr && dev_read_u32(dev, "apple,gamma-lut-addr", &dt_addr) == 0)
		addr = dt_addr;
	if (!addr)
		return false;

	if ((addr & 3) || addr < N72_SDRAM_BASE ||
	    addr > N72_SDRAM_END - sizeof(*blob)) {
		printf("n72-display: ignoring gamma blob at bad addr %08lx\n", addr);
		return false;
	}

	blob = (const struct n72_gamma_blob *)addr;
	if (blob->magic != N72_GAMMA_MAGIC) {
		printf("n72-display: ignoring gamma blob at %08lx (bad magic %08x)\n",
		       addr, blob->magic);
		return false;
	}
	if (blob->panel_id &&
	    (blob->panel_id & 0xffffff) != (panel_id & 0xffffff)) {
		printf("n72-display: gamma blob panel %08x != %08x, skipping\n",
		       blob->panel_id, panel_id);
		return false;
	}
	if (!n72_gamma_lut_valid(blob->lut)) {
		printf("n72-display: ignoring invalid gamma blob at %08lx\n", addr);
		return false;
	}

	memcpy(lut, blob->lut, sizeof(blob->lut));
	*out_addr = addr;
	return true;
}

static void n72_gamma_fill_linear(u32 lut[N72_GAMMA_CHANNELS][N72_GAMMA_ENTRIES])
{
	int ch, i;

	for (ch = 0; ch < N72_GAMMA_CHANNELS; ch++) {
		for (i = 0; i < N72_GAMMA_ENTRIES; i++) {
			u32 lo = i * 4;
			u32 hi = (i == N72_GAMMA_ENTRIES - 1) ? 0x3ff : (i + 1) * 4;

			lut[ch][i] = (lo << 10) | hi;
		}
	}
}

static void n72_install_gamma(struct udevice *dev, u32 panel_id,
			      bool saved_lut_valid)
{
	ulong mem_addr = 0;
	int ch;

	if (n72_gamma_load_dtb(dev, n72_gamma_lut)) {
		printf("n72-display: gamma LUT from DTB\n");
	} else if (n72_gamma_load_mem(dev, panel_id, n72_gamma_lut, &mem_addr)) {
		printf("n72-display: gamma LUT from memory @ %08lx\n", mem_addr);
	} else if (saved_lut_valid) {
		printf("n72-display: preserved CLCD gamma LUT\n");
	} else {
		n72_gamma_fill_linear(n72_gamma_lut);
		printf("n72-display: using linear gamma LUT (panel %08x)\n",
		       panel_id);
	}

	writel(0, CLCD + CLCD_LUT_EN);
	for (ch = 0; ch < N72_GAMMA_CHANNELS; ch++)
		n72_write_window_lut(4 + ch, n72_gamma_lut[ch]);
	writel(1, CLCD + CLCD_LUT_EN);
	writel(128, CLCD + 0x1b38);
}

static int n72_clcd_init(bool *saved_lut_valid)
{
	s5l87xx_enable_clkgate_bit(0, 14);	/* CLCD clock gate: 0x48[14], 0x68[9..11] */
	s5l87xx_enable_clkgate_bit(3, 9);
	s5l87xx_enable_clkgate_bit(3, 10);
	s5l87xx_enable_clkgate_bit(3, 11);
	s5l87xx_enable_clkgate_bit(3, 14);	/* PL-VID clock gate: 0x68[14] */

	/* Quiesce CLCD first if a prior OS left it scanning out. */
	writel(0, CLCD + 0x1b28);
	writel(0, CLCD + 0x08);
	writel(0xf, CLCD + 0x1b2c);
	writel(0xffffffff, CLCD + 0x0c);
	if ((readl(CLCD) & 1) || (readl(CLCD + 0x1b10) & 1)) {
		clrbits_le32(CLCD + 0x1b10, 1);
		mdelay(20);
		clrbits_le32(CLCD, 1);
		n72_poll(CLCD, 2, 2, "CLCD stop");
	}

	*saved_lut_valid = n72_clcd_save_lut(n72_gamma_lut);

	/* Reset pulse: set bit 8, sleep 1 ms, then clear bit 8 explicitly. */
	setbits_le32(CLCD, 0x100);
	mdelay(1);
	clrbits_le32(CLCD, 0x100);
	udelay(1);

	writel(0x20084, CLCD);
	writel(0, CLCD + 0x08);
	writel(0, CLCD + 0x0c);
	writel(0, CLCD + 0x3c);
	writel(0, CLCD + 0x5c);
	writel(0, CLCD + 0x114);
	writel(0x80000001, CLCD + 0x300);
	writel(0, CLCD + 0x304);
	writel(0, CLCD + 0x1b10);
	writel(0, CLCD + 0x1b14);
	writel(0, CLCD + 0x1b18);
	writel(((N72_VBP - 1) << 16) | ((N72_VFP - 1) << 8) | (N72_VSW - 1),
	       CLCD + 0x1b1c);
	writel(((N72_HBP - 1) << 16) | ((N72_HFP - 1) << 8) | (N72_HSW - 1),
	       CLCD + 0x1b20);
	writel(((N72_WIDTH - 1) << 16) | (N72_HEIGHT - 1), CLCD + 0x1b24);

	/* Window 0: 32 bpp XRGB at the framebuffer. Write 0x04 and 0x10
	 * explicitly with layer-0 words (0x10 / 0x10) so no stale layer-1 or
	 * video enables survive and gamma-swap/extra layer bits are clear. */
	writel((7 << 8) | 0x200000, CLCD + 0x20);
	writel(N72_FB_BASE, CLCD + 0x24);
	writel(N72_WIDTH, CLCD + 0x28);
	writel(0, CLCD + 0x2c);
	writel((N72_WIDTH << 16) | N72_HEIGHT, CLCD + 0x30);
	writel(0, CLCD + 0x38);
	writel(0, CLCD + 0x3c);
	writel(0, CLCD + 0x34);
	writel(0x10, CLCD + 0x04);
	writel(0x10, CLCD + 0x10);
	return 0;
}

static int n72_pinot_init(u32 *panel_id)
{
	u8 id[16] = { 0xb1 };
	u32 len = 15, kind;
	int ret;

	n72_gpio_output(N72_PANEL_RESET_GPIO, 0);
	mdelay(10);
	ret = n72_panel_ldo_on();		/* LDO4: LCD 3.0 V, before DSI */
	if (ret)
		printf("n72-display: panel LDO4 setup failed (%d), continuing\n", ret);
	mdelay(10);				/* let the panel supply ramp up */
	ret = n72_dsim_init();
	if (ret)
		return ret;
	mdelay(10);				/* let the panel supply settle */
	n72_gpio_output(N72_PANEL_RESET_GPIO, 1);
	mdelay(6);
	ret = n72_dsim_write(5, 0, 0);
	if (ret)
		return ret;
	udelay(10);

	/* Start the high-speed clock. */
	setbits_le32(DSIM + DSIM_CLKCTRL, CLKCTRL_TX_REQ_HSCLK);
	ret = n72_poll(DSIM + DSIM_STATUS, STATUS_HS_READY, STATUS_HS_READY,
		       "DSIM HS clock");
	if (ret)
		return ret;
	mdelay(25);

	ret = n72_dsim_read(0x14, id, &len);
	if (ret || len <= 2) {
		printf("n72-display: panel ID read failed (%d, %u bytes)\n", ret, len);
		return ret ? ret : -EIO;
	}
	*panel_id = (id[0] << 24) | (id[1] << 16) | ((id[3] & 0xf0) << 8) |
		    ((id[2] & 0xf8) << 4) | ((id[3] & 0xf) << 3) | (id[2] & 0x7);
	printf("n72-display: panel ID %08x, backlight cal %02x\n", *panel_id, id[5]);

	kind = (*panel_id >> 8) & 0xff;
	if (kind - 3 <= 1 || kind == 7 || kind == 8)
		setbits_le32(DSIM + DSIM_MDRESOL, BIT(31));

	n72_clcd_enable();
	udelay(100);

	ret = n72_dsim_write(5, 0x11, 0);	/* exit sleep */
	if (ret)
		return ret;
	n72_frame_delay(7);
	ret = n72_dsim_write(5, 0x29, 0);	/* display on */
	if (ret)
		return ret;
	n72_frame_delay(4);
	setbits_le32(DSIM + DSIM_MDRESOL, BIT(31));
	return 0;
}

static int n72_display_probe(struct udevice *dev)
{
	struct video_uc_plat *plat = dev_get_uclass_plat(dev);
	struct video_priv *uc_priv = dev_get_uclass_priv(dev);
	u32 panel_id = 0;
	bool saved_lut_valid = false;
	int ret;

	plat->base = N72_FB_BASE;
	plat->size = N72_WIDTH * N72_HEIGHT * 4;
	memset((void *)plat->base, 0, plat->size);

	ret = n72_gpio_setup();
	if (ret)
		return ret;
	n72_i2c_init();				/* before LDO4/panel bring-up */
	ret = n72_clcd_init(&saved_lut_valid);
	if (ret)
		return ret;
	ret = n72_pinot_init(&panel_id);
	if (ret)
		return ret;
	n72_install_gamma(dev, panel_id, saved_lut_valid);

	ret = n72_pmu_write(0x30, 0x60);	/* backlight level */
	if (!ret)
		ret = n72_pmu_write(0x31, 0x05);	/* backlight on */
	if (ret)
		printf("n72-display: backlight PMU write failed (%d)\n", ret);

	uc_priv->xsize = N72_WIDTH;
	uc_priv->ysize = N72_HEIGHT;
	uc_priv->bpix = VIDEO_BPP32;
	uc_priv->format = VIDEO_X8R8G8B8;
	video_set_flush_dcache(dev, true);

	printf("n72-display: %dx%d at %08lx\n", N72_WIDTH, N72_HEIGHT, plat->base);
	return 0;
}

static const struct udevice_id n72_display_ids[] = {
	{ .compatible = "apple,n72-display" },
	{ }
};

U_BOOT_DRIVER(n72_display) = {
	.name		= "n72_display",
	.id		= UCLASS_VIDEO,
	.of_match	= n72_display_ids,
	.probe		= n72_display_probe,
};
