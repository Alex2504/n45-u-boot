// SPDX-License-Identifier: GPL-2.0+
/*
 * PMU (D1759), polled I2C0, and GPIO bring-up helpers for N72AP.
 */

#include <asm/io.h>
#include <asm/arch-s5l87xx/clk.h>
#include <asm/arch-s5l87xx/s5l87xx.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <time.h>
#include <vsprintf.h>
#include "n72.h"

/* GPIO */
#define GPIO_BASE		S5L87XX_GPIO_BASE
#define GPIO_FSEL		0x1e0
#define GPIOIC			0x39700000

/* Polled I2C0 controller (hosts the PMU) */
#define I2C0			0x3c600000
#define IICCON			0x00
#define IICSTAT			0x04
#define IICADD			0x08
#define IICDS			0x0c
#define IICBUSY			0x10
#define IICUNK14		0x14
#define IICUNK18		0x18
#define IICREG20		0x20
#define IICUNK28		0x28
#define IICCON_INIT		0x3f00
#define IICCON_ACKGEN		BIT(7)
#define IICCON_FPCLK512		BIT(6)
#define IICCON_INTPENDING	BIT(4)
#define IICCON_PRESCALER	1
#define IICSTAT_LASTRCVBIT	BIT(0)
#define I2C_OP_SEND		BIT(8)
#define I2C_OP_STOP		BIT(13)	/* raised on repeated START, never on final STOP */
#define I2C_BUSY_LOOPS		5000
#define I2C0_SCL_GPIO		0x207
#define I2C0_SDA_GPIO		0x300
#define PMU_I2C_ADDR		0xe6	/* 8-bit write address */

#define POLL_US			200000

static void n72_gpio_custom_io(u32 port, u32 bits)
{
	writel((((port >> 8) & 0x1f) << 16) | ((port & 0x7) << 8) | (bits & 0xf),
	       GPIO_BASE + GPIO_FSEL);
}

void n72_gpio_output(u32 port, int value)
{
	n72_gpio_custom_io(port, 0xe | !!value);
}

int n72_gpio_setup(void)
{
	ulong start = timer_get_us();

	/* Enable and wait for the GPIO interrupt controller block before GPIO I/O. */
	writel(0x32, GPIOIC + 0x70);
	writel(3, GPIOIC + 0x6c);
	while ((readl(GPIOIC + 0x7c) & 1) != 1) {
		if (timer_get_us() - start > POLL_US) {
			printf("n72-pmu: timeout waiting for GPIOIC ready\n");
			return -ETIMEDOUT;
		}
	}
	writel(2, GPIOIC + 0x6c);
	return 0;
}

static void n72_i2c_writel(u32 val, ulong reg)
{
	unsigned int n = I2C_BUSY_LOOPS;

	while (readl(I2C0 + IICBUSY) && --n)
		;
	writel(val, I2C0 + reg);
}

static int n72_i2c_wait(u32 op)
{
	ulong start = timer_get_us();
	u32 status;

	for (;;) {
		status = readl(I2C0 + IICREG20);
		if (status)
			n72_i2c_writel(status, IICREG20);
		if (status & op)
			return 0;
		if (timer_get_us() - start > POLL_US) {
			printf("n72-pmu: I2C timeout (op %x, stat %08x)\n",
			       op, readl(I2C0 + IICSTAT));
			return -ETIMEDOUT;
		}
	}
}

void n72_i2c_init(void)
{
	int i;

	s5l87xx_enable_clkgate_bit(1, 4);	/* I2C0 clock gates: 0x4c[4], 0x6c[11] */
	s5l87xx_enable_clkgate_bit(4, 11);

	/* Clock out any stuck transfer, then hand the pins to the controller. */
	n72_gpio_custom_io(I2C0_SDA_GPIO, 0xe);
	for (i = 0; i < 19; i++) {
		n72_gpio_custom_io(I2C0_SCL_GPIO, (i % 2) ? 0xe : 0x0);
		udelay(5);
	}
	n72_gpio_custom_io(I2C0_SCL_GPIO, 0x2);
	n72_gpio_custom_io(I2C0_SDA_GPIO, 0x2);

	n72_i2c_writel(0x40, IICADD);
	n72_i2c_writel(1, IICUNK14);
	n72_i2c_writel(0, IICUNK18);
	n72_i2c_writel(2 << 6, IICSTAT);		/* MASTER */
	n72_i2c_writel(0, IICCON);
	n72_i2c_writel(0, IICSTAT);
	n72_i2c_writel(0x40, IICDS);
	n72_i2c_writel(IICCON_INIT | IICCON_ACKGEN | IICCON_FPCLK512 |
		       IICCON_PRESCALER, IICCON);
	n72_i2c_writel(1 << 4, IICSTAT);		/* SOE */
	n72_i2c_writel(0, IICUNK28);
	n72_i2c_writel(IICCON_INIT, IICREG20);
}

static int n72_i2c_tx(u8 addr, const u8 *buf, int len)
{
	u32 con = IICCON_INIT | IICCON_FPCLK512 | IICCON_PRESCALER;
	u32 stat = (3 << 6) | (1 << 5) | (1 << 4);	/* master TX, START, out */
	int i, ret = 0;

	n72_i2c_writel(1, IICUNK14);
	n72_i2c_writel(IICCON_INIT, IICREG20);

	con |= IICCON_ACKGEN;
	n72_i2c_writel(con, IICCON);
	n72_i2c_writel(addr & ~1, IICDS);
	n72_i2c_writel(stat, IICSTAT);
	ret = n72_i2c_wait(I2C_OP_SEND);

	for (i = 0; !ret && i <= len; i++) {
		if (readl(I2C0 + IICSTAT) & IICSTAT_LASTRCVBIT) {
			printf("n72-pmu: I2C NACK at byte %d\n", i);
			ret = -EIO;
			break;
		}
		if (i == len)
			break;
		n72_i2c_writel(buf[i], IICDS);
		n72_i2c_writel(con | IICCON_INTPENDING, IICCON);
		ret = n72_i2c_wait(I2C_OP_SEND);
	}

	/* Final STOP: S5L8720 never raises BIT(13) here, so issue MASTER|SOE and settle 500 us. */
	con &= ~IICCON_ACKGEN;
	n72_i2c_writel((2 << 6) | (1 << 4), IICSTAT);
	n72_i2c_writel(con | IICCON_INTPENDING, IICCON);
	udelay(500);
	n72_i2c_writel(IICCON_INIT, IICREG20);

	return ret;
}

/* Single-byte register read via repeated START (waits on BIT(13)) then NACK + STOP. */
static int n72_i2c_rx(u8 addr, u8 reg, u8 *val)
{
	u32 con = IICCON_INIT | IICCON_FPCLK512 | IICCON_PRESCALER;
	u32 stat;
	int ret;

	n72_i2c_writel(1, IICUNK14);
	n72_i2c_writel(IICCON_INIT, IICREG20);

	con |= IICCON_ACKGEN;
	stat = (3 << 6) | (1 << 5) | (1 << 4);
	n72_i2c_writel(con, IICCON);
	n72_i2c_writel(addr & ~1, IICDS);
	n72_i2c_writel(stat, IICSTAT);
	ret = n72_i2c_wait(I2C_OP_SEND);
	if (ret)
		goto stop;

	if (readl(I2C0 + IICSTAT) & IICSTAT_LASTRCVBIT) {
		ret = -EIO;
		goto stop;
	}
	n72_i2c_writel(reg, IICDS);
	n72_i2c_writel(con | IICCON_INTPENDING, IICCON);
	ret = n72_i2c_wait(I2C_OP_SEND);
	if (ret)
		goto stop;

	if (readl(I2C0 + IICSTAT) & IICSTAT_LASTRCVBIT) {
		ret = -EIO;
		goto stop;
	}
	n72_i2c_writel((2 << 6) | (1 << 5), IICSTAT);	/* MASTER | BB */
	n72_i2c_writel(con | IICCON_INTPENDING, IICCON);
	ret = n72_i2c_wait(I2C_OP_STOP);
	if (ret)
		goto stop;

	n72_i2c_writel(con, IICCON);
	n72_i2c_writel(addr | 1, IICDS);
	n72_i2c_writel((2 << 6) | (1 << 5) | (1 << 4), IICSTAT);
	ret = n72_i2c_wait(I2C_OP_SEND);
	if (ret)
		goto stop;

	if (readl(I2C0 + IICSTAT) & IICSTAT_LASTRCVBIT) {
		ret = -EIO;
		goto stop;
	}
	con &= ~IICCON_ACKGEN;
	n72_i2c_writel(con | IICCON_INTPENDING, IICCON);
	ret = n72_i2c_wait(I2C_OP_SEND);
	if (ret)
		goto stop;

	*val = readl(I2C0 + IICDS) & 0xff;
	ret = 0;

stop:
	con &= ~IICCON_ACKGEN;
	n72_i2c_writel((2 << 6) | (1 << 4), IICSTAT);
	n72_i2c_writel(con | IICCON_INTPENDING, IICCON);
	udelay(500);
	n72_i2c_writel(IICCON_INIT, IICREG20);

	return ret;
}

int n72_pmu_read(u8 reg, u8 *val)
{
	return n72_i2c_rx(PMU_I2C_ADDR, reg, val);
}

int n72_pmu_write(u8 reg, u8 val)
{
	u8 cmd[2] = { reg, val };

	return n72_i2c_tx(PMU_I2C_ADDR, cmd, sizeof(cmd));
}

/*
 * Raise the D1759 core rail (DOWN0, reg 0x14) to 1.20 V (0x13) before switching
 * CLKCON0 to /1 or powering CLCD/MIPI/USBPHY, in case power management lowered
 * DOWN0 to 1.05 V (0x0d) at shutdown.
 */
int n72_ensure_vs1_voltage(void)
{
	u8 v = 0;
	int ret;

	n72_i2c_init();
	ret = n72_pmu_read(0x14, &v);
	if (ret) {
		printf("n72: PMU DOWN0 read failed (%d)\n", ret);
		return ret;
	}
	/* Real D1759 DOWN0 is 0x0d (1.05 V) or 0x13 (1.20 V); reject bogus reads. */
	if ((v & 0x1f) < 0x08 || v == 0xff) {
		printf("n72: PMU DOWN0 bogus read %02x, leaving CLKCON0 untouched\n", v);
		return -EIO;
	}
	if ((v & 0x1f) < 0x13) {
		ret = n72_pmu_write(0x14, (v & ~0x1f) | 0x13);
		if (ret) {
			printf("n72: PMU DOWN0 write failed (%d)\n", ret);
			return ret;
		}
		udelay(200);	/* regulator settle time (spec >= 150 us) */
	}
	return 0;
}

/*
 * Restore the PMU registers to clean boot defaults when entered from a live OS
 * shutdown path instead of cold boot:
 *   0x0a bits 3:2 : clear USB current-limit bits so USB charging works
 *   0x07..0x09    : mask all PMU event interrupts
 *   0x0c low      : PMU GPIO2 default (0x04)
 *   0x0e high     : PMU GPIO7 default (0xc0)
 * Registers are written only when they differ; latched status regs 1..3 are cleared.
 */
void n72_pmu_baseline(void)
{
	static const struct {
		u8 reg, mask, val;
	} fix[] = {
		{ 0x0a, 0x0c, 0x00 },
		{ 0x07, 0xff, 0xff }, { 0x08, 0xff, 0xff }, { 0x09, 0xff, 0xff },
		{ 0x0c, 0x0f, 0x04 },
		{ 0x0e, 0xf0, 0xc0 },
	};
	u8 v, n;
	int i;

	for (i = 0; i < ARRAY_SIZE(fix); i++) {
		if (n72_pmu_read(fix[i].reg, &v))
			return;
		n = (v & ~fix[i].mask) | fix[i].val;
		if (n != v && n72_pmu_write(fix[i].reg, n))
			printf("n72: PMU reg %02x <- %02x failed\n", fix[i].reg, n);
	}
	for (i = 1; i <= 3; i++)
		n72_pmu_read(i, &v);
}

/*
 * Enable panel LDO4 (3.0 V, reg 0x1d[4:0] = 0x12, enable 0x10[6]) and touch
 * controller LDO3 (1.8 V, reg 0x1c[4:0] = 0x06, enable 0x10[5]).
 */
int n72_panel_ldo_on(void)
{
	u8 v;
	int ret;

	ret = n72_pmu_read(0x1c, &v);
	if (ret)
		return ret;
	ret = n72_pmu_write(0x1c, (v & ~0x1f) | 0x06);
	if (ret)
		return ret;

	ret = n72_pmu_read(0x1d, &v);
	if (ret)
		return ret;
	ret = n72_pmu_write(0x1d, (v & ~0x1f) | 0x12);
	if (ret)
		return ret;

	/* Refuse bogus 0x00/0xff reads so system rail enables in 0x10[4:0] are never cleared. */
	ret = n72_pmu_read(0x10, &v);
	if (ret)
		return ret;
	if ((v & 0x1f) == 0 || v == 0xff) {
		printf("n72-pmu: PMU reg 0x10 bogus read %02x, refusing RMW\n", v);
		return -EIO;
	}
	ret = n72_pmu_write(0x10, v | 0x60);
	if (ret)
		return ret;
	ret = n72_pmu_read(0x10, &v);
	if (ret)
		return ret;
	return (v & 0x60) == 0x60 ? 0 : -EIO;
}
