// SPDX-License-Identifier: GPL-2.0+
/*
 * Samsung S5L8900 support.
 *
 * The system tick is the timer block's free-running 64-bit counter, which
 * runs at 12 MHz (openiBoot plat-s5l8900: TicksPerSec = 12 MHz) and which
 * Linux uses as its clocksource. The timer block has the same layout as on
 * the S5L8720 (counter at +0x80/+0x84, control at +0x88).
 */

#include <init.h>
#include <time.h>
#include <asm/io.h>
#include <asm/arch-s5l87xx/clk.h>
#include <asm/arch-s5l87xx/s5l87xx.h>

#define TIMER64_HIGH	(S5L87XX_TIMER_BASE + 0x80)
#define TIMER64_LOW	(S5L87XX_TIMER_BASE + 0x84)
#define TIMER64_CTRL	(S5L87XX_TIMER_BASE + 0x88)
#define TIMER64_RATE	12000000

/* Clock gate 0x25 (openiBoot TIMER_CLOCKGATE): register 1, bit 5. */
#define TIMER_GATE_REG	1
#define TIMER_GATE_BIT	5

int print_cpuinfo(void)
{
	printf("CPU:   Samsung S5L8900 (ARM1176JZF-S)\n");
	return 0;
}

u64 s5l8900_timer64_read(void)
{
	u32 hi, lo;

	do {
		hi = readl(TIMER64_HIGH);
		lo = readl(TIMER64_LOW);
	} while (hi != readl(TIMER64_HIGH));
	return ((u64)hi << 32) | lo;
}

int timer_init(void)
{
	u32 lo = readl(TIMER64_LOW);
	int i;

	s5l87xx_enable_clkgate_bit(TIMER_GATE_REG, TIMER_GATE_BIT);

	/* Start the counter if nobody did (same sequence as openiBoot/Linux). */
	for (i = 0; i < 1000; i++)
		if (readl(TIMER64_LOW) != lo)
			return 0;
	writel(0xa, TIMER64_CTRL);
	writel(0xffffffff, S5L87XX_TIMER_BASE + 0x90);
	writel(0xffffffff, S5L87XX_TIMER_BASE + 0x8c);
	writel(0xffffffff, S5L87XX_TIMER_BASE + 0x98);
	writel(0xffffffff, S5L87XX_TIMER_BASE + 0x94);
	writel(0x18010, TIMER64_CTRL);
	return 0;
}

unsigned long timer_read_counter(void)
{
	return readl(TIMER64_LOW);
}

ulong get_tbclk(void)
{
	return TIMER64_RATE;
}
