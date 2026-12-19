// SPDX-License-Identifier: GPL-2.0-only
#include <linux/types.h>

int tp_gesture;
int touch_black_test;
int himax_mcu_vsn_recovery_flag;

int set_lcm_bias_voltage_parameter(u8 *val, int size) { return 0; }
int set_lcm_bias_voltage_for_sprd(void) { return 0; }
int set_lcm_bias_voltage_parameter_ocp2131(u8 *val, int size) { return 0; }
int set_lcm_bias_voltage_for_sprd_ocp2131(void) { return 0; }
int lcd_bias_get_register_val(u8 register_addr) { return 0; }
int himax_chip_common_resume_esd(void) { return 0; }
int himax_chip_common_suspend_esd(void) { return 0; }
