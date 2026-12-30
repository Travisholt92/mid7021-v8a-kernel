/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ETA6937 charger-class driver, retained as hl7005.c for existing
 * MediaTek build integration.
 *
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/alarmtimer.h>
#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/slab.h>
#include <linux/time.h>
#include <linux/workqueue.h>
#include <linux/power_supply.h>

#include "charger_class.h"
#include "mtk_charger.h"
#include "hl7005.h"

/* Stock has four distinct REG03 cases. 0x53 is NOT the 0x54 path. */
#define MID7021_HCN_ID			0x37
#define MID7021_ETA_ID			0x54
#define ETA6937_SAFETY_VALUE		0x8a

#define ETA6937_MIN_ICHG_UA		550000U
#define ETA6937_MAX_ICHG_UA		3050000U
#define ETA6937_ICHG_STEP_UA		100000U

#define ETA6937_MIN_CV_UV		3500000U
#define ETA6937_MAX_CV_UV		4440000U
#define ETA6937_CV_STEP_UV		20000U

#define ETA6937_DUMP_LAST_REG		HL7005_CON7

static const u32 eta6937_iinlim1_ua[] = {
	100000,
	500000,
	800000,
};

static const u32 eta6937_iinlim2_ua[] = {
	300000,
	500000,
	800000,
	1200000,
	1500000,
	2000000,
	3000000,
	5000000,
};

struct hl7005_droop {
	u32 ceiling_ua;
	u8 low, high;
};

struct hl7005_info {
	struct hl7005_droop droop;
	struct charger_device *chg_dev;
	struct charger_properties chg_props;
	struct device *dev;

	struct wakeup_source *otg_ws;
	struct alarm otg_timer;
	struct work_struct otg_kick_work;
	unsigned int polling_interval;
	bool polling_enabled;
	bool charge_enabled;
	u8 profile;
	bool boost;
	bool stopping;
	struct mutex mode_lock;
	u8 identity;

	const char *chg_dev_name;
	int cd_gpio;
};

static struct hl7005_info *g_info;
static struct i2c_client *new_client;

static DEFINE_MUTEX(hl7005_i2c_access);
static DEFINE_MUTEX(hl7005_probe_lock);



/* Guarded CD-pin write: no-op when the CD gpio is absent/unrequestable. */
static void eta6937_set_cd(struct hl7005_info *info, int value)
{
	if (info && gpio_is_valid(info->cd_gpio))
		gpio_set_value_cansleep(info->cd_gpio, value);
}

static int hl7005_read_byte(u8 reg, u8 *val)
{
	int ret;

	if (!new_client)
		return -ENODEV;

	ret = i2c_smbus_read_byte_data(new_client, reg);
	if (ret < 0)
		return ret;

	*val = (u8)ret;
	return 0;
}

/*
 * This function writes exactly one register byte.
 *
 * The old port allocated wr_len bytes and then copied wr_len bytes after
 * the register-address byte, overflowing the allocation by one byte.
 */
static int hl7005_write_byte(u8 reg, u8 val)
{
	if (!new_client)
		return -ENODEV;

	return i2c_smbus_write_byte_data(new_client, reg, val);
}

static int hl7005_update_bits(u8 reg, u8 mask, u8 value)
{
	u8 old_value;
	u8 new_value;
	int ret;

	mutex_lock(&hl7005_i2c_access);

	ret = hl7005_read_byte(reg, &old_value);
	if (ret < 0)
		goto out;

	new_value = (old_value & ~mask) | (value & mask);

	/*
	 * REG01[7:6] = 3 disables input-current regulation, so never write
	 * that encoding even while modifying an unrelated REG01 field.
	 */
	if (reg == HL7005_CON1 &&
	    (new_value & (CON1_LIN_LIMIT_MASK << CON1_LIN_LIMIT_SHIFT)) ==
	    (CON1_LIN_LIMIT_MASK << CON1_LIN_LIMIT_SHIFT)) {
		new_value &= ~(CON1_LIN_LIMIT_MASK <<
			       CON1_LIN_LIMIT_SHIFT);
		new_value |= 2U << CON1_LIN_LIMIT_SHIFT;
	}

	/* Never accidentally assert the write-only charger-reset bit. */
	if (reg == HL7005_CON4)
		new_value &= ~BIT(CON4_RESET_SHIFT);

	if (new_value != old_value)
		ret = hl7005_write_byte(reg, new_value);
	else
		ret = 0;

out:
	mutex_unlock(&hl7005_i2c_access);
	return ret;
}

static int eta6937_read_identity(u8 *identity)
{
	int ret;

	mutex_lock(&hl7005_i2c_access);
	ret = hl7005_read_byte(HL7005_CON3, identity);
	mutex_unlock(&hl7005_i2c_access);

	return ret;
}

/* Leave the bootloader's write-once safety ceiling untouched. */
static int eta6937_check_safety_register(struct device *dev)
{
	u8 value;
	int ret;

	mutex_lock(&hl7005_i2c_access);
	ret = hl7005_read_byte(HL7005_CON6, &value);
	mutex_unlock(&hl7005_i2c_access);
	if (ret < 0)
		return ret;
	if (value != ETA6937_SAFETY_VALUE) {
		dev_err(dev, "unverified safety register REG06=0x%02x\n", value);
		return -EPERM;
	}
	return 0;
}

static int eta6937_set_cv_uv(u32 cv_uv)
{
	u8 code;

	if (cv_uv < ETA6937_MIN_CV_UV)
		return -ERANGE;
	else if (cv_uv > ETA6937_MAX_CV_UV)
		cv_uv = ETA6937_MAX_CV_UV;

	/* Round downward so the programmed CV never exceeds the request. */
	code = (cv_uv - ETA6937_MIN_CV_UV) / ETA6937_CV_STEP_UV;

	return hl7005_update_bits(
		HL7005_CON2,
		CON2_OREG_MASK << CON2_OREG_SHIFT,
		code << CON2_OREG_SHIFT);
}

static u32 eta6937_decode_ichg_ua(u8 reg4, u8 reg5)
{
	u8 code;
	u32 current_ua;

	if (reg5 & BIT(CON5_LOW_CHG_SHIFT))
		return ETA6937_MIN_ICHG_UA;

	code = (((reg5 >> CON5_I_CHR_HI_SHIFT) &
		 CON5_I_CHR_HI_MASK) << 3) |
	       ((reg4 >> CON4_I_CHR_SHIFT) & CON4_I_CHR_MASK);

	/*
	 * Codes 0..24 increase by 100mA from 550mA, while codes 25..31
	 * saturate at 3050mA before applying ICHRG_OFFSET.
	 */
	if (code >= 25)
		current_ua = ETA6937_MAX_ICHG_UA;
	else
		current_ua = ETA6937_MIN_ICHG_UA +
			     code * ETA6937_ICHG_STEP_UA;

	if (reg4 & BIT(CON4_I_CHR_OFFSET_SHIFT))
		current_ua += ETA6937_ICHG_STEP_UA;

	return current_ua;
}

static int eta6937_get_charge_current_ua(u32 *current_ua)
{
	u8 reg4;
	u8 reg5;
	int ret;

	mutex_lock(&hl7005_i2c_access);

	ret = hl7005_read_byte(HL7005_CON5, &reg5);
	if (ret < 0)
		goto out;

	ret = hl7005_read_byte(HL7005_CON4, &reg4);
	if (ret < 0)
		goto out;

	*current_ua = eta6937_decode_ichg_ua(reg4, reg5);

out:
	mutex_unlock(&hl7005_i2c_access);
	return ret;
}

static int eta6937_set_charge_current_ua(u32 requested_ua)
{
	u8 reg4;
	u8 reg5;
	u8 safe_reg5;
	u8 new_reg4;
	u8 new_reg5;
	u8 code;
	int ret;

	/* Like stock, use the lowest step for a smaller request, such as the
	 * 500 mA of a USB host. The input limit still bounds the draw.
	 */
	if (requested_ua < ETA6937_MIN_ICHG_UA) {
		code = 0;
	} else if (requested_ua >= ETA6937_MAX_ICHG_UA) {
		code = 25;
	} else {
		/*
		 * Round downward because ETA6937 has no exact 2.000A code:
		 * 2.000A therefore becomes code 14, which is 1.950A.
		 */
		code = (requested_ua - ETA6937_MIN_ICHG_UA) /
		       ETA6937_ICHG_STEP_UA;
	}

	mutex_lock(&hl7005_i2c_access);

	ret = hl7005_read_byte(HL7005_CON5, &reg5);
	if (ret < 0)
		goto out;

	ret = hl7005_read_byte(HL7005_CON4, &reg4);
	if (ret < 0)
		goto out;

	/*
	 * Temporarily force 550mA while changing the split current code so
	 * no intermediate REG04/REG05 combination can create an overcurrent.
	 */
	safe_reg5 = reg5 | BIT(CON5_LOW_CHG_SHIFT);

	if (safe_reg5 != reg5) {
		ret = hl7005_write_byte(HL7005_CON5, safe_reg5);
		if (ret < 0)
			goto out;
	}

	/*
	 * Preserve ITERM[2:0], clear RESET, select offset zero, and replace
	 * only ICHG[2:0].
	 */
	new_reg4 = reg4 & ((CON4_I_TERM_MASK << CON4_I_TERM_SHIFT));
	new_reg4 |= (code & CON4_I_CHR_MASK) << CON4_I_CHR_SHIFT;

	ret = hl7005_write_byte(HL7005_CON4, new_reg4);
	if (ret < 0)
		goto out;

	/*
	 * Preserve DPM, CD status, and VINDPM fields while replacing only
	 * ICHG[4:3] and clearing LOW_CHG.
	 */
	new_reg5 = reg5;
	new_reg5 &= ~((CON5_I_CHR_HI_MASK << CON5_I_CHR_HI_SHIFT) |
		      BIT(CON5_LOW_CHG_SHIFT));
	new_reg5 |= ((code >> 3) & CON5_I_CHR_HI_MASK) <<
		    CON5_I_CHR_HI_SHIFT;

	ret = hl7005_write_byte(HL7005_CON5, new_reg5);

out:
	mutex_unlock(&hl7005_i2c_access);
	return ret;
}

static int eta6937_get_input_current_ua(u32 *current_ua)
{
	u8 reg1;
	u8 reg7;
	u8 code;
	int ret;

	mutex_lock(&hl7005_i2c_access);

	ret = hl7005_read_byte(HL7005_CON7, &reg7);
	if (ret < 0)
		goto out;

	if (reg7 & BIT(CON7_EN_ILIM2_SHIFT)) {
		code = (reg7 >> CON7_IIN_LIMIT2_SHIFT) &
		       CON7_IIN_LIMIT2_MASK;
		*current_ua = eta6937_iinlim2_ua[code];
		goto out;
	}

	ret = hl7005_read_byte(HL7005_CON1, &reg1);
	if (ret < 0)
		goto out;

	code = (reg1 >> CON1_LIN_LIMIT_SHIFT) & CON1_LIN_LIMIT_MASK;

	if (code == 3) {
		*current_ua = 0;
		ret = -ERANGE;
		goto out;
	}

	*current_ua = eta6937_iinlim1_ua[code];

out:
	mutex_unlock(&hl7005_i2c_access);
	return ret;
}

static int eta6937_set_input_current_ua(u32 requested_ua)
{
	u8 reg1;
	u8 reg7;
	u8 new_reg1;
	u8 new_reg7;
	u8 code;
	int i;
	int ret;

	mutex_lock(&hl7005_i2c_access);

	if (requested_ua < eta6937_iinlim1_ua[0]) {
		ret = -ERANGE;
		goto out;
	}
	if (requested_ua >= 1200000) {
		code = 3;

		for (i = ARRAY_SIZE(eta6937_iinlim2_ua) - 1;
		     i >= 3; i--) {
			if (eta6937_iinlim2_ua[i] <= requested_ua) {
				code = i;
				break;
			}
		}

		ret = hl7005_read_byte(HL7005_CON7, &reg7);
		if (ret < 0)
			goto out;

		/*
		 * Preserve VINDPM (REG07 bits 7:4) and replace EN_ILIM2 plus
		 * IIN_LIMIT_2[2:0].
		 */
		new_reg7 = reg7 &
			(CON7_VINDPM_HI_MASK << CON7_VINDPM_HI_SHIFT);
		new_reg7 |= BIT(CON7_EN_ILIM2_SHIFT);
		new_reg7 |= code << CON7_IIN_LIMIT2_SHIFT;

		if (new_reg7 != reg7)
			ret = hl7005_write_byte(HL7005_CON7, new_reg7);
		else
			ret = 0;

		goto out;
	}

	if (requested_ua >= 800000)
		code = 2;
	else if (requested_ua >= 500000)
		code = 1;
	else
		code = 0;

	ret = hl7005_read_byte(HL7005_CON1, &reg1);
	if (ret < 0)
		goto out;

	ret = hl7005_read_byte(HL7005_CON7, &reg7);
	if (ret < 0)
		goto out;

	/*
	 * Program a regulated REG01 value before selecting it; code 3 is
	 * never emitted.
	 */
	new_reg1 = reg1 &
		~(CON1_LIN_LIMIT_MASK << CON1_LIN_LIMIT_SHIFT);
	new_reg1 |= code << CON1_LIN_LIMIT_SHIFT;

	if (new_reg1 != reg1) {
		ret = hl7005_write_byte(HL7005_CON1, new_reg1);
		if (ret < 0)
			goto out;
	}

	/* Preserve every VINDPM field while selecting REG01. */
	new_reg7 = reg7 & ~BIT(CON7_EN_ILIM2_SHIFT);

	if (new_reg7 != reg7)
		ret = hl7005_write_byte(HL7005_CON7, new_reg7);
	else
		ret = 0;

out:
	mutex_unlock(&hl7005_i2c_access);
	return ret;
}

static int eta6937_kick_watchdog(void)
{
	u8 value;
	int ret;

	mutex_lock(&hl7005_i2c_access);

	ret = hl7005_read_byte(HL7005_CON0, &value);
	if (ret < 0)
		goto out;

	/*
	 * REG00 bit 7 reads OTG_STAT but writes TMR_RST, so always perform
	 * the write even if the read value already contains bit 7.
	 */
	ret = hl7005_write_byte(HL7005_CON0,
			       value | BIT(CON0_TMR_RST_SHIFT));

out:
	mutex_unlock(&hl7005_i2c_access);
	return ret;
}

/* hkh20260609 hl7005_i2c_probe, c0b1560c..c0b157d4.
 * Keep repeated writes: the OEM issues them even for unchanged fields.
 * CD stays high throughout, including the temporary 0x0d input code.
 */
static int hcn37_modify(u8 reg, u8 keep, u8 bits)
{
	u8 val;
	int ret = hl7005_read_byte(reg, &val);

	return ret ? ret : hl7005_write_byte(reg, (val & keep) | bits);
}

static int hcn37_expect(u8 reg, u8 mask, u8 expected)
{
	u8 val;
	int ret = hl7005_read_byte(reg, &val);

	if (ret)
		return ret;
	return (val & mask) == expected ? 0 : -EIO;
}

/* Called before publishing the device. Never program the REG06 ceiling. */
static int hcn37_hw_init(void)
{
	u8 status, safety;
	int ret = hl7005_read_byte(HL7005_CON6, &safety);

	if (!ret)
		ret = hl7005_write_byte(HL7005_CON1, 0xb8);
	if (!ret)
		ret = hl7005_write_byte(HL7005_CON5, 0x44);
	if (!ret)
		ret = hl7005_write_byte(HL7005_CON7, 0x0d);
	if (!ret)
		ret = hl7005_write_byte(HL7005_CON4, 0x32);
	if (!ret)
		ret = hl7005_read_byte(HL7005_CON0, &status);
	if (!ret && !(status & 0x30)) {
		ret = hcn37_modify(HL7005_CON7, 0xff, 8);
		if (!ret)
			ret = hcn37_modify(HL7005_CON7, 0xf8, 1);
	}
	if (!ret)
		ret = hl7005_write_byte(HL7005_CON7, 0x0d);
	if (!ret)
		ret = hcn37_modify(HL7005_CON4, 0x77, 0);
	if (!ret)
		ret = hcn37_modify(HL7005_CON5, 0xf8, 4);
	if (!ret)
		ret = hcn37_modify(HL7005_CON4, 0x78, 3);
	if (!ret)
		ret = hcn37_modify(HL7005_CON1, 0xff, 8);
	if (!ret)
		ret = hcn37_modify(HL7005_CON1, 0xfd, 0);
	if (!ret)
		ret = hcn37_modify(HL7005_CON1, 0xfe, 0);
	if (!ret)
		ret = hcn37_modify(HL7005_CON1, 0xfb, 0);
	if (!ret)
		ret = hcn37_expect(HL7005_CON1, 0xff, 0xb8);
	if (!ret)
		ret = hcn37_expect(HL7005_CON4, 0x7f, 0x33);
	if (!ret)
		ret = hcn37_expect(HL7005_CON5, 0xe7, 0x44);
	if (!ret)
		ret = hcn37_expect(HL7005_CON7, 0xff, 0x0d);
	if (!ret)
		ret = hcn37_expect(HL7005_CON6, 0xff, safety);
	if (ret)
		return ret;

	/* End the OEM sequence in standby until BC1.2 and JEITA are ready. */
	ret = hl7005_update_bits(HL7005_CON1, BIT(CON1_CE_SHIFT), BIT(CON1_CE_SHIFT));
	if (!ret)
		ret = hl7005_update_bits(HL7005_CON2, BIT(CON2_OTG_EN_SHIFT), 0);
	if (!ret)
		ret = eta6937_set_input_current_ua(500000);
	if (!ret)
		ret = hcn37_expect(HL7005_CON1, 0xff, 0x7c);
	if (!ret)
		ret = hcn37_expect(HL7005_CON7, 8, 0);
	if (!ret)
		ret = hcn37_expect(HL7005_CON2, 1, 0);
	return ret;
}

static int eta6937_hw_init(struct hl7005_info *info)
{
	u8 control_mask;
	u8 control_value;
	int ret;

	/* Keep CD asserted and CE disabled until policy has programmed
	 * the actual adapter limit, battery current and CV.
	 */

	control_mask = BIT(CON1_TE_SHIFT) |
		       BIT(CON1_CE_SHIFT) |
		       BIT(CON1_HZ_MODE_SHIFT) |
		       BIT(CON1_OPA_MODE_SHIFT);
	control_value = BIT(CON1_TE_SHIFT) | BIT(CON1_CE_SHIFT);

	ret = hl7005_update_bits(HL7005_CON1,
				 control_mask, control_value);
	if (ret < 0)
		return ret;

	return eta6937_kick_watchdog();
}

static int hl7005_dump_register(struct charger_device *chg_dev)
{
	struct hl7005_info *info = g_info;
	int first_error = 0;
	int ret;
	int reg;
	u8 value;

	if (!info)
		return -ENODEV;

	mutex_lock(&hl7005_i2c_access);

	for (reg = 0; reg <= ETA6937_DUMP_LAST_REG; reg++) {
		ret = hl7005_read_byte((u8)reg, &value);
		if (ret < 0) {
			dev_info(info->dev,
				 "REG[0x%02x] read error: %d\n",
				 reg, ret);
			if (!first_error)
				first_error = ret;
			continue;
		}

		dev_info(info->dev, "REG[0x%02x] = 0x%02x\n",
			 reg, value);
	}

	mutex_unlock(&hl7005_i2c_access);
	return first_error;
}

/* GPIO numbers are global. Compare the pin number within its controller. */
static bool hl7005_cd_is_pin(struct hl7005_info *info, int pin)
{
	struct gpio_desc *desc = gpio_to_desc(info->cd_gpio);
	struct gpio_chip *chip = desc ? gpiod_to_chip(desc) : NULL;

	return chip && info->cd_gpio - chip->base == pin;
}

static int hl7005_parse_dt(struct hl7005_info *info)
{
	struct device_node *np = info->dev->of_node;
	int gpio;

	if (!np)
		return -ENODEV;

	/*
	 * mtk_charger resolves this exact global name, so it is intentionally
	 * not configurable.
	 */
	info->chg_dev_name = "primary_chg";

	if (of_property_read_string(np, "alias_name",
				    &info->chg_props.alias_name))
		info->chg_props.alias_name = "eta6937";

	gpio = of_get_named_gpio(np, "hl7005,cd_pin", 0);
	if (gpio == -EPROBE_DEFER)
		return gpio;

	if (!gpio_is_valid(gpio))
		return gpio < 0 ? gpio : -EINVAL;
	info->cd_gpio = gpio;
	return 0;
}

static int hl7005_do_event(struct charger_device *chg_dev,
			   unsigned int event, unsigned int args)
{
	if (!chg_dev)
		return -EINVAL;

	switch (event) {
	case EVENT_FULL:
		charger_dev_notify(chg_dev, CHARGER_DEV_NOTIFY_EOC);
		break;
	case EVENT_RECHARGE:
		charger_dev_notify(chg_dev, CHARGER_DEV_NOTIFY_RECHG);
		break;
	default:
		break;
	}

	return 0;
}

static void hl7005_reset_window(struct hl7005_info *info)
{
	info->droop = (struct hl7005_droop){};
}

static int hl7005_enable_charging(struct charger_device *chg_dev, bool enable)
{
	struct hl7005_info *info = g_info;
	int ret;

	if (!info)
		return -ENODEV;

	mutex_lock(&info->mode_lock);
	if (info->stopping || info->boost) {
		ret = enable ? -EBUSY : 0;
		goto out;
	}
	if (enable && info->profile != 7) {
		ret = -EAGAIN;
		goto out;
	}
	if (!enable) {
		info->profile = 0;
		eta6937_set_cd(info, 1);
		info->charge_enabled = false;
		hl7005_reset_window(info);
		ret = hl7005_update_bits(HL7005_CON1, BIT(CON1_CE_SHIFT),
					  BIT(CON1_CE_SHIFT));
		goto out;
	}
	ret = hl7005_update_bits(HL7005_CON1, 7, 0);
	if (!ret && info->identity == MID7021_HCN_ID)
		ret = hcn37_expect(HL7005_CON1, 7, 0);
	if (!ret) {
		eta6937_set_cd(info, 0);
		if (!info->charge_enabled)
			hl7005_reset_window(info);
		info->charge_enabled = true;
	}
out:
	mutex_unlock(&info->mode_lock);
	return ret;
}

static int program_cv_voltage(u32 cv_uv)
{
	int ret;

	if (g_info && g_info->identity == MID7021_HCN_ID) {
		if (cv_uv > 4400000)
			return -ERANGE;
		ret = eta6937_set_cv_uv(cv_uv);
		if (ret)
			return ret;
		return hcn37_expect(HL7005_CON2, 0xfc,
			((cv_uv - ETA6937_MIN_CV_UV) / ETA6937_CV_STEP_UV) << 2);
	}
	return eta6937_set_cv_uv(cv_uv);
}

static int hl7005_get_current(struct charger_device *chg_dev, u32 *ichg_ua)
{
	if (!ichg_ua)
		return -EINVAL;

	return eta6937_get_charge_current_ua(ichg_ua);
}

/* The MT6357 provider returns divider-corrected mV on this 4.19 tree.
 * Read it directly, not through the battery or master-charger supplies.
 */
static int hl7005_vbus_mv(void)
{
	struct power_supply *psy;
	union power_supply_propval val;
	int ret;

	psy = power_supply_get_by_name("mtk_charger_type");
	if (!psy)
		return -ENODEV;
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	power_supply_put(psy);
	if (ret)
		return ret;
	return val.intval > 0 ? val.intval : -ENODATA;
}

/* Retain the VINDPM nibble. With the board's initial setting this
 * produces the OEM REG07=0x0a. Never raise an already lower input limit.
 */
static int hl7005_limit_input(void)
{
	u32 actual;
	int ret = eta6937_get_input_current_ua(&actual);

	if (ret || actual < 800000)
		return ret;
	ret = hl7005_update_bits(HL7005_CON7, 0x0f, 0x0a);
	if (!ret)
		ret = eta6937_get_input_current_ua(&actual);
	if (ret)
		return ret;
	return actual == 800000 ? 0 : -EIO;
}

/* hkh20260609, hl7005_set_current at c0b16188. Each side accumulates
 * independently. The first to reach three wins until charging restarts.
 * Called under mode_lock after programming this cycle's battery current.
 */
static int hl7005_sample_vbus(struct hl7005_info *info, u32 ua)
{
	struct hl7005_droop *d = &info->droop;
	int threshold = info->identity == MID7021_HCN_ID ? 4700 : 4590;
	int mv, ret;

	if (!info->charge_enabled || ua <= 650000 || d->ceiling_ua)
		return 0;
	mv = hl7005_vbus_mv();
	if (mv < 0)
		return mv;
	if (mv < threshold) {
		if (++d->low < 3)
			return 0;
		if (info->identity == MID7021_HCN_ID) {
			ret = hl7005_limit_input();
			if (ret)
				return ret;
		}
		d->ceiling_ua = 950000;
	} else {
		if (++d->high < 3)
			return 0;
		d->ceiling_ua = 1500000;
	}
	pr_info_ratelimited("primary_chg REG03=%02x VBUS=%d mV low=%u high=%u ceiling=%u uA\\n",
			    info->identity, mv, d->low, d->high, d->ceiling_ua);
	return 0;
}

static int program_current(u32 ichg_ua)
{
	struct hl7005_info *info = g_info;
	u32 actual;
	int ret;

	if (info->identity == MID7021_HCN_ID && ichg_ua > 2000000)
		return -ERANGE;
	if (info->droop.ceiling_ua && ichg_ua > info->droop.ceiling_ua)
		ichg_ua = info->droop.ceiling_ua;
	ret = eta6937_set_charge_current_ua(ichg_ua);
	if (ret)
		return ret;
	if (info->identity == MID7021_HCN_ID) {
		ret = eta6937_get_charge_current_ua(&actual);
		if (ret)
			return ret;
		if (actual > max(ichg_ua, ETA6937_MIN_ICHG_UA))
			return -ERANGE;
	}
	return hl7005_sample_vbus(info, ichg_ua);
}

static int hl7005_get_input_current(struct charger_device *chg_dev,
				    u32 *aicr_ua)
{
	if (!aicr_ua)
		return -EINVAL;

	return eta6937_get_input_current_ua(aicr_ua);
}

static int program_input_current(u32 aicr_ua)
{
	u32 actual;
	int ret;

	if (g_info->identity == MID7021_HCN_ID) {
		if (aicr_ua > 1500000)
			return -ERANGE;
		/* Basic reissues AICR on each poll. Preserve the droop clamp
		 * across polls, including a later return from a tighter limit.
		 */
		if (g_info->droop.ceiling_ua == 950000 && aicr_ua >= 800000) {
			ret = hl7005_update_bits(HL7005_CON7, 0x0f, 0x0a);
			if (ret)
				return ret;
			return hcn37_expect(HL7005_CON7, 0x0f, 0x0a);
		}
	}
	ret = eta6937_set_input_current_ua(aicr_ua);

	if (ret)
		return ret;
	ret = eta6937_get_input_current_ua(&actual);
	if (ret)
		return ret;
	if (!actual || actual > aicr_ua)
		return -ERANGE;
	pr_info_ratelimited("primary_chg input request=%u readback=%u uA\n",
			    aicr_ua, actual);
	return 0;
}

/* Even a direct charger-class enable must wait for all three successful
 * setters since the last disable, mode change or failed programming step.
 */
static int program_profile(u8 field, int (*set)(u32), u32 value)
{
	struct hl7005_info *info = g_info;
	int ret;

	if (!info)
		return -ENODEV;
	mutex_lock(&info->mode_lock);
	if (info->boost || info->stopping) {
		ret = -EBUSY;
		goto out;
	}
	ret = set(value);
	if (ret) {
		eta6937_set_cd(info, 1);
		info->profile = 0;
		info->charge_enabled = false;
		hl7005_reset_window(info);
	} else {
		info->profile |= field;
	}
out:
	mutex_unlock(&info->mode_lock);
	return ret;
}

static int hl7005_set_input_current(struct charger_device *dev, u32 ua)
{
	return program_profile(BIT(0), program_input_current, ua);
}

static int hl7005_set_current(struct charger_device *dev, u32 ua)
{
	return program_profile(BIT(1), program_current, ua);
}

static int hl7005_set_cv_voltage(struct charger_device *dev, u32 uv)
{
	return program_profile(BIT(2), program_cv_voltage, uv);
}

static int hl7005_get_charging_status(struct charger_device *chg_dev,
				      bool *is_done)
{
	u8 value;
	int ret;

	if (!is_done)
		return -EINVAL;

	mutex_lock(&hl7005_i2c_access);
	ret = hl7005_read_byte(HL7005_CON0, &value);
	mutex_unlock(&hl7005_i2c_access);

	if (ret < 0)
		return ret;

	*is_done = (((value >> CON0_STAT_SHIFT) & CON0_STAT_MASK) == 2);
	return 0;
}

int hl7005_charge_status(void)
{
	int status = POWER_SUPPLY_STATUS_UNKNOWN;
	u8 value;

	mutex_lock(&hl7005_probe_lock);
	if (g_info) {
		mutex_lock(&hl7005_i2c_access);
		if (!hl7005_read_byte(HL7005_CON0, &value)) {
			switch ((value >> CON0_STAT_SHIFT) & CON0_STAT_MASK) {
			case 1:
				status = POWER_SUPPLY_STATUS_CHARGING;
				break;
			case 2:
				status = POWER_SUPPLY_STATUS_FULL;
				break;
			default:
				status = POWER_SUPPLY_STATUS_NOT_CHARGING;
			}
		}
		mutex_unlock(&hl7005_i2c_access);
	}
	mutex_unlock(&hl7005_probe_lock);
	return status;
}

static int hl7005_reset_watch_dog_timer(struct charger_device *chg_dev)
{
	return eta6937_kick_watchdog();
}

static void eta6937_start_otg_timer(struct hl7005_info *info)
{
	struct timespec now;
	struct timespec interval;
	struct timespec expires;

	get_monotonic_boottime(&now);
	interval.tv_sec = info->polling_interval;
	interval.tv_nsec = 0;
	expires = timespec_add(now, interval);

	alarm_start(&info->otg_timer,
		    ktime_set(expires.tv_sec, expires.tv_nsec));
}

static void enable_boost_polling(struct hl7005_info *info, bool enable)
{
	if (enable) {
		WRITE_ONCE(info->polling_enabled, true);
		eta6937_start_otg_timer(info);
	} else {
		WRITE_ONCE(info->polling_enabled, false);
		alarm_cancel(&info->otg_timer);
		cancel_work_sync(&info->otg_kick_work);
		/* A kick already running could have rearmed the timer. */
		alarm_cancel(&info->otg_timer);
	}
}

static void usbotg_boost_kick_work(struct work_struct *work)
{
	struct hl7005_info *info =
		container_of(work, struct hl7005_info, otg_kick_work);

	eta6937_kick_watchdog();

	if (READ_ONCE(info->polling_enabled))
		eta6937_start_otg_timer(info);
}

static enum alarmtimer_restart usbotg_timer_func(struct alarm *alarm,
						  ktime_t now)
{
	struct hl7005_info *info =
		container_of(alarm, struct hl7005_info, otg_timer);

	schedule_work(&info->otg_kick_work);
	return ALARMTIMER_NORESTART;
}

/* Stock sets OPA and OTG_EN together. Keep the physical gate closed
 * during mode transitions, and never resume a previous charge profile.
 */
static int mid7021_boost(struct hl7005_info *info, bool enable)
{
	int ret, err;

	mutex_lock(&info->mode_lock);
	if (enable && (info->stopping || info->charge_enabled)) {
		ret = -EBUSY;
		goto out;
	}
	eta6937_set_cd(info, 1);
	enable_boost_polling(info, false);
	info->boost = false;
	info->profile = 0;
	hl7005_reset_window(info);
	ret = hl7005_update_bits(HL7005_CON1, 7, enable ? 5 : 4);
	if (!ret)
		ret = hl7005_update_bits(HL7005_CON2, 1, enable);
	if (!ret)
		ret = hcn37_expect(HL7005_CON1, 7, enable ? 5 : 4);
	if (!ret)
		ret = hcn37_expect(HL7005_CON2, 1, enable);
	if (ret) {
		err = hl7005_update_bits(HL7005_CON1, 7, 4);
		if (!err)
			hl7005_update_bits(HL7005_CON2, 1, 0);
		goto out;
	}
	info->boost = enable;
	if (enable) {
		__pm_stay_awake(info->otg_ws);
		eta6937_set_cd(info, 0);
		enable_boost_polling(info, true);
	}
out:
	if (!info->boost)
		__pm_relax(info->otg_ws);
	mutex_unlock(&info->mode_lock);
	return ret;
}

static int mid7021_vbus_enable(struct regulator_dev *rdev)
{
	return mid7021_boost(rdev_get_drvdata(rdev), true);
}

static int mid7021_vbus_disable(struct regulator_dev *rdev)
{
	return mid7021_boost(rdev_get_drvdata(rdev), false);
}

static int mid7021_vbus_enabled(struct regulator_dev *rdev)
{
	struct hl7005_info *info = rdev_get_drvdata(rdev);

	return READ_ONCE(info->boost);
}

static const struct regulator_ops mid7021_vbus_ops = {
	.enable = mid7021_vbus_enable,
	.disable = mid7021_vbus_disable,
	.is_enabled = mid7021_vbus_enabled,
};

static const struct regulator_desc mid7021_vbus_desc = {
	.name = "usb-otg-vbus",
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.n_voltages = 1,
	.fixed_uV = 5000000,
	.ops = &mid7021_vbus_ops,
};

static int mid7021_register_vbus(struct hl7005_info *info)
{
	struct regulator_config cfg = { .dev = info->dev, .driver_data = info };
	struct regulator_dev *rdev;

	cfg.of_node = of_find_node_by_path("/chg/usb-otg-vbus");
	if (!cfg.of_node)
		return -ENODEV;
	cfg.init_data = of_get_regulator_init_data(info->dev, cfg.of_node,
						  &mid7021_vbus_desc);
	if (!cfg.init_data) {
		of_node_put(cfg.of_node);
		return -EINVAL;
	}
	rdev = devm_regulator_register(info->dev, &mid7021_vbus_desc, &cfg);
	of_node_put(cfg.of_node);
	return PTR_ERR_OR_ZERO(rdev);
}

static struct charger_ops hl7005_chg_ops = {
	.dump_registers = hl7005_dump_register,
	.enable = hl7005_enable_charging,
	.get_charging_current = hl7005_get_current,
	.set_charging_current = hl7005_set_current,
	.get_input_current = hl7005_get_input_current,
	.set_input_current = hl7005_set_input_current,
	.set_constant_voltage = hl7005_set_cv_voltage,
	.kick_wdt = hl7005_reset_watch_dog_timer,
	.is_charging_done = hl7005_get_charging_status,
	/* VBUS is owned exclusively by the board regulator. */
	.event = hl7005_do_event,
};

static void hl7005_release_client(struct i2c_client *client)
{
	mutex_lock(&hl7005_probe_lock);

	if (new_client == client)
		new_client = NULL;

	mutex_unlock(&hl7005_probe_lock);
}

static void hl7005_release_wakeup(void *ws)
{
	wakeup_source_unregister(ws);
}

static int hl7005_driver_probe(struct i2c_client *client,
			       const struct i2c_device_id *id)
{
	struct hl7005_info *info;
	u8 identity;
	int ret;

	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_SMBUS_BYTE_DATA))
		return -EOPNOTSUPP;

	info = devm_kzalloc(&client->dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->dev = &client->dev;


	/*
	 * The implementation is deliberately single-instance because
	 * mtk_charger expects exactly one charger named primary_chg.
	 */
	mutex_lock(&hl7005_probe_lock);

	if (new_client) {
		mutex_unlock(&hl7005_probe_lock);
		dev_err(&client->dev,
			"another primary_chg instance is already active\n");
		return -EBUSY;
	}

	new_client = client;
	mutex_unlock(&hl7005_probe_lock);

	/*
	 * This read-only identity check occurs before any register write and
	 * before charger_device_register().
	 */
	ret = eta6937_read_identity(&identity);
	if (ret < 0) {
		dev_err(&client->dev,
			"failed to read ETA6937 identity: %d\n", ret);
		goto err_release_client;
	}

	if (!of_device_is_compatible(client->dev.of_node, "hcn,eta6937")) {
		ret = -ENODEV;
		goto err_release_client;
	}

	if (identity != MID7021_HCN_ID && identity != MID7021_ETA_ID) {
		ret = -ENODEV;
		goto err_release_client;
	}
	info->identity = identity;
	mutex_init(&info->mode_lock);
	ret = hl7005_parse_dt(info);
	if (ret < 0)
		goto err_release_client;

	if (identity == MID7021_ETA_ID)
		ret = eta6937_check_safety_register(info->dev);
	else if (client->addr != 0x6a || !hl7005_cd_is_pin(info, 157))
		ret = -ENODEV;
	if (ret)
		goto err_release_client;

	/*
	 * Request CD initially high so the physical charger remains disabled
	 * until all safety, CV, current, and input-limit fields are valid.
	 */
	ret = devm_gpio_request_one(&client->dev, info->cd_gpio,
				    GPIOF_OUT_INIT_HIGH, "eta6937-cd");
	if (ret < 0)
		goto err_release_client;

	ret = identity == MID7021_HCN_ID ? hcn37_hw_init() : eta6937_hw_init(info);
	if (ret < 0) {
		dev_err(&client->dev,
			"ETA6937 hardware initialization failed: %d\n",
			ret);
		goto err_disable;
	}

	info->otg_ws = wakeup_source_register(info->dev, "hl7005-otg");
	if (!info->otg_ws) {
		ret = -ENOMEM;
		goto err_disable;
	}
	ret = devm_add_action_or_reset(info->dev, hl7005_release_wakeup,
				       info->otg_ws);
	if (ret)
		goto err_disable;

	alarm_init(&info->otg_timer, ALARM_BOOTTIME,
		   usbotg_timer_func);
	INIT_WORK(&info->otg_kick_work, usbotg_boost_kick_work);
	info->polling_interval = 20;
	info->polling_enabled = false;
	info->charge_enabled = false;
	hl7005_reset_window(info);

	/*
	 * Registration is intentionally last so every preceding failure
	 * exits without leaking a charger-class device.
	 */
	info->chg_dev = charger_device_register(
		"primary_chg", &client->dev, info,
		&hl7005_chg_ops, &info->chg_props);

	if (IS_ERR_OR_NULL(info->chg_dev)) {
		ret = info->chg_dev ? PTR_ERR(info->chg_dev) : -EINVAL;
		dev_err(&client->dev,
			"charger_device_register failed: %d\n", ret);
		goto err_disable;
	}

	ret = mid7021_register_vbus(info);
	if (ret && (identity == MID7021_HCN_ID || ret != -ENODEV)) {
		charger_device_unregister(info->chg_dev);
		goto err_disable;
	}
	i2c_set_clientdata(client, info);
	mutex_lock(&hl7005_probe_lock);
	g_info = info;
	mutex_unlock(&hl7005_probe_lock);

	dev_info(&client->dev,
		 "ETA6937 detected: REG03=0x%02x, registered primary_chg\n",
		 identity);

	/* Dump failures are diagnostic and do not invalidate the probe. */
	hl7005_dump_register(info->chg_dev);

	return 0;

err_disable:
	eta6937_set_cd(info, 1);
	info->charge_enabled = false;
	hl7005_reset_window(info);

err_release_client:
	hl7005_release_client(client);
	return ret;
}

static int hl7005_driver_remove(struct i2c_client *client)
{
	struct hl7005_info *info = i2c_get_clientdata(client);

	if (!info)
		return 0;

	mutex_lock(&info->mode_lock);
	info->stopping = true;
	eta6937_set_cd(info, 1);
	mutex_unlock(&info->mode_lock);
	mid7021_boost(info, false);
	eta6937_set_cd(info, 1);
	info->charge_enabled = false;
	hl7005_reset_window(info);
	info->polling_enabled = false;

	alarm_cancel(&info->otg_timer);
	cancel_work_sync(&info->otg_kick_work);

	if (info->chg_dev)
		charger_device_unregister(info->chg_dev);

	mutex_lock(&hl7005_probe_lock);

	if (g_info == info)
		g_info = NULL;

	if (new_client == client)
		new_client = NULL;

	mutex_unlock(&hl7005_probe_lock);

	i2c_set_clientdata(client, NULL);
	return 0;
}

static void hl7005_shutdown(struct i2c_client *client)
{
	struct hl7005_info *info = i2c_get_clientdata(client);

	if (info && info->boost)
		mid7021_boost(info, false);
}

static const struct i2c_device_id hl7005_i2c_id[] = {
	{ "hl7005", 0 },
	{ "eta6937", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, hl7005_i2c_id);

#ifdef CONFIG_OF
static const struct of_device_id hl7005_of_match[] = {
	{ .compatible = "mediatek,hl7005_chg_driver" },
	{ .compatible = "halo,hl7005" },
	{ .compatible = "hcn,eta6937" },
	{ }
};
MODULE_DEVICE_TABLE(of, hl7005_of_match);
#endif

static struct i2c_driver hl7005_driver = {
	.driver = {
		.name = "hl7005",
		.suppress_bind_attrs = true,
		.of_match_table = of_match_ptr(hl7005_of_match),
	},
	.probe = hl7005_driver_probe,
	.remove = hl7005_driver_remove,
	.shutdown = hl7005_shutdown,
	.id_table = hl7005_i2c_id,
};

static int __init hl7005_init(void)
{
	return i2c_add_driver(&hl7005_driver);
}

static void __exit hl7005_exit(void)
{
	i2c_del_driver(&hl7005_driver);
}

module_init(hl7005_init);
module_exit(hl7005_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("ETA6937 charger-class driver");
MODULE_AUTHOR("MediaTek Inc.; ETA6937 corrections");
