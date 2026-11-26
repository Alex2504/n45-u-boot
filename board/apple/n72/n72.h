/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef __N72_BOARD_H
#define __N72_BOARD_H

#include <linux/types.h>

void n72_gpio_output(u32 port, int value);
int n72_gpio_setup(void);
void n72_i2c_init(void);
int n72_pmu_read(u8 reg, u8 *val);
int n72_pmu_write(u8 reg, u8 val);
int n72_ensure_vs1_voltage(void);
void n72_pmu_baseline(void);
int n72_panel_ldo_on(void);

#endif /* __N72_BOARD_H */
