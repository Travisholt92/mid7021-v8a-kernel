// SPDX-License-Identifier: GPL-2.0
/*
 * Hynitron CST226SE capacitive touch driver for MediaTek TPD framework.
 *
 * MID7021 (onn 100135924 / Lightcomm) arm64 bring-up.
 * Reconstructed from:
 *   - stock "Hynitron V2.10 20241111" hyn_ts driver (of_match "hyn,226se"),
 *   - the published CST226SE register protocol (lewisxhe/SensorLib),
 *   - the in-tree MTK FocalTech TPD sub-driver (framework glue).
 *
 * Stock DT (from dtbo_a.bin fragment@6):
 *   hynitron@5A { compatible="hyn,226se"; reg=<0x5a>;
 *     interrupt-parent=<&pio>; interrupts=<0 2>;        // EINT, falling
 *     int-gpio=<&pio 0 0>;    // INT  = GPIO0
 *     rst-gpio=<&pio 0xae 0>; // RST  = GPIO174
 *     pos-swap=<1>; posx-reverse=<0>; posy-reverse=<1>; }
 *   resolution 1024x600 (landscape), max 5 touch points.
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include "tpd.h"

#define CST_DEV_NAME		"hyn_ts"

#include "mid7021-cst226se.h"

#define CST226SE_I2C_ADDR	0x5a
#define CST_MAX_POINTS		CST226SE_MAX_POINTS

/* default logical resolution (panel is 1024x600 landscape) */
#define CST_DEF_X_MAX		600
#define CST_DEF_Y_MAX		1024

struct cst_ts_data {
	struct i2c_client	*client;
	int			irq;
	int			int_gpio;
	int			rst_gpio;
	int			x_max;
	int			y_max;
	bool			pos_swap;
	bool			posx_reverse;
	bool			posy_reverse;
};

static struct cst_ts_data *g_cst;

/* Controller native report range per raw axis (landscape: rx=long/1024px,
 * ry=short/600px). Firmware sets this; retune if a stock-fw reflash changes
 * it, instead of assuming raw==panel. Writable at runtime for calibration. */
static int nat_x = 1024;
static int nat_y = 600;
static int cst_dbg;
module_param(nat_x, int, 0644);
module_param(nat_y, int, 0644);
module_param(cst_dbg, int, 0644);

/* ---- reset / power ---- */

static void cst_reset(struct cst_ts_data *ts)
{
	if (!gpio_is_valid(ts->rst_gpio))
		return;
	gpio_direction_output(ts->rst_gpio, 0);
	msleep(10);
	gpio_direction_output(ts->rst_gpio, 1);
	msleep(50);
}

/* ---- coordinate transform (stock pos-swap / posx/posy-reverse) ---- */

static void cst_transform(struct cst_ts_data *ts, int *px, int *py)
{
	int rx = *px, ry = *py;	/* raw chip coords, native landscape res */
	int x, y;

	/* scale each raw axis from the chip's native range into the panel */
	if (ts->pos_swap) {
		x = nat_y > 0 ? (int)((long)ry * ts->x_max / nat_y) : ry;
		y = nat_x > 0 ? (int)((long)rx * ts->y_max / nat_x) : rx;
	} else {
		x = nat_x > 0 ? (int)((long)rx * ts->x_max / nat_x) : rx;
		y = nat_y > 0 ? (int)((long)ry * ts->y_max / nat_y) : ry;
	}
	if (ts->posx_reverse)
		x = ts->x_max - x;
	if (ts->posy_reverse)
		y = ts->y_max - y;

	if (x < 0)
		x = 0;
	else if (x > ts->x_max)
		x = ts->x_max;
	if (y < 0)
		y = 0;
	else if (y > ts->y_max)
		y = ts->y_max;
	*px = x;
	*py = y;
}

static int cst_pressure(int x, int y, int p)
{
	return p < 10 ? p + (x & 3) + (y & 3) : p;
}

static irqreturn_t cst_irq_thread(int irq, void *dev_id)
{
	struct cst_ts_data *ts = dev_id;
	u8 buf[CST226SE_REPORT_SIZE];
	unsigned int active = 0;
	int num, i;

	num = cst226se_frame(ts->client, buf);
	if (num < 0)
		dev_err_ratelimited(&ts->client->dev, "touch report error: %d\n", num);
	for (i = 0; i < num; i++) {
		int idx = 5 * i;
		int id = (buf[idx] & 0xf0) >> 4;
		int x  = (buf[idx + 1] << 4) | ((buf[idx + 3] >> 4) & 0x0f);
		int y  = (buf[idx + 2] << 4) | (buf[idx + 3] & 0x0f);
		int p  = buf[idx + 4];

		if ((buf[idx] & 0xf) != 6 || id >= CST_MAX_POINTS ||
		    (active & BIT(id)))
			continue;
		if (cst_dbg && i == 0)
			pr_info_ratelimited("[hyn] raw x=%d y=%d (nat=%dx%d)\n",
					    x, y, nat_x, nat_y);

		cst_transform(ts, &x, &y);
		p = cst_pressure(x, y, p);

		active |= BIT(id);
		input_mt_slot(tpd->dev, id);
		input_mt_report_slot_state(tpd->dev, MT_TOOL_FINGER, true);
		input_report_abs(tpd->dev, ABS_MT_POSITION_X, x);
		input_report_abs(tpd->dev, ABS_MT_POSITION_Y, y);
		input_report_abs(tpd->dev, ABS_MT_TOUCH_MAJOR, p >> 3);
		input_report_abs(tpd->dev, ABS_MT_WIDTH_MAJOR, p >> 3);
		input_report_abs(tpd->dev, ABS_MT_PRESSURE, p);
	}

	/* release slots not reported this frame (type-B, matches stock hyn_ts) */
	for (i = 0; i < CST_MAX_POINTS; i++) {
		if (active & (1u << i))
			continue;
		input_mt_slot(tpd->dev, i);
		input_mt_report_slot_state(tpd->dev, MT_TOOL_FINGER, false);
	}
	input_mt_report_pointer_emulation(tpd->dev, true);
	input_sync(tpd->dev);

	return IRQ_HANDLED;
}

/* ---- DT parse ---- */

static int cst_parse_dt(struct cst_ts_data *ts, struct device_node *np)
{
	u32 res[2];
	u32 v;

	ts->int_gpio = of_get_named_gpio(np, "int-gpio", 0);
	ts->rst_gpio = of_get_named_gpio(np, "rst-gpio", 0);

	ts->pos_swap     = (of_property_read_u32(np, "pos-swap", &v) == 0) && v;
	ts->posx_reverse = (of_property_read_u32(np, "posx-reverse", &v) == 0) && v;
	ts->posy_reverse = (of_property_read_u32(np, "posy-reverse", &v) == 0) && v;

	ts->x_max = CST_DEF_X_MAX;
	ts->y_max = CST_DEF_Y_MAX;
	if (of_property_read_u32_array(np, "tpd-resolution", res, 2) == 0) {
		ts->x_max = res[0];
		ts->y_max = res[1];
	}
	return 0;
}

/* ---- i2c probe ---- */

static int cst_i2c_probe(struct i2c_client *client,
			 const struct i2c_device_id *id)
{
	struct cst_ts_data *ts;
	int ret;

	ts = devm_kzalloc(&client->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	if (client->addr != CST226SE_I2C_ADDR)
		return -ENODEV;
	cst_parse_dt(ts, client->dev.of_node);
	if (!gpio_is_valid(ts->rst_gpio))
		return ts->rst_gpio < 0 ? ts->rst_gpio : -EINVAL;
	if (!gpio_is_valid(ts->int_gpio))
		return ts->int_gpio < 0 ? ts->int_gpio : -EINVAL;
	ret = devm_gpio_request(&client->dev, ts->rst_gpio, "hyn_rst");
	if (ret)
		return ret;
	ret = devm_gpio_request_one(&client->dev, ts->int_gpio, GPIOF_IN, "hyn_int");
	if (ret)
		return ret;
	cst_reset(ts);
	msleep(50);
	ret = cst226se_identify(client);
	if (ret)
		return ret;

	/* tpd->dev is allocated by mtk_tpd; declare our capabilities */
	input_set_capability(tpd->dev, EV_KEY, BTN_TOUCH);
	set_bit(EV_ABS, tpd->dev->evbit);
	set_bit(INPUT_PROP_DIRECT, tpd->dev->propbit);
	input_set_abs_params(tpd->dev, ABS_MT_POSITION_X, 0, ts->x_max, 0, 0);
	input_set_abs_params(tpd->dev, ABS_MT_POSITION_Y, 0, ts->y_max, 0, 0);
	input_set_abs_params(tpd->dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(tpd->dev, ABS_MT_WIDTH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(tpd->dev, ABS_MT_PRESSURE, 0, 255, 0, 0);
	ret = input_mt_init_slots(tpd->dev, CST_MAX_POINTS, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	ts->irq = client->irq;
	if (ts->irq <= 0 && gpio_is_valid(ts->int_gpio))
		ts->irq = gpio_to_irq(ts->int_gpio);
	if (ts->irq <= 0) {
		dev_err(&client->dev, "no valid irq\n");
		return -EINVAL;
	}

	ret = devm_request_threaded_irq(&client->dev, ts->irq, NULL,
					cst_irq_thread,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					CST_DEV_NAME, ts);
	if (ret) {
		dev_err(&client->dev, "request_irq failed %d\n", ret);
		return ret;
	}

	g_cst = ts;
	tpd_load_status = 1;
	dev_info(&client->dev, "hyn CST226SE probed: int=%d rst=%d res=%dx%d\n",
		 ts->int_gpio, ts->rst_gpio, ts->x_max, ts->y_max);
	return 0;
}

static int cst_i2c_remove(struct i2c_client *client)
{
	g_cst = NULL;
	return 0;
}

static const struct i2c_device_id cst_i2c_id[] = {
	{ CST_DEV_NAME, 0 },
	{ }
};

static const struct of_device_id cst_of_match[] = {
	{ .compatible = "hyn,226se" },
	{ }
};
MODULE_DEVICE_TABLE(of, cst_of_match);

static struct i2c_driver cst_i2c_driver = {
	.probe		= cst_i2c_probe,
	.remove		= cst_i2c_remove,
	.id_table	= cst_i2c_id,
	.driver = {
		.name		= CST_DEV_NAME,
		.of_match_table	= cst_of_match,
	},
};

/* ---- MTK TPD sub-driver glue ---- */

static int cst_local_init(void)
{
	int ret;

	/* The ODM vtouch supply is VLDO28. Keep the board voltage. */
	tpd->reg = regulator_get(tpd->tpd_dev, "vtouch");
	if (IS_ERR(tpd->reg))
		return PTR_ERR(tpd->reg);
	ret = regulator_enable(tpd->reg);
	if (ret)
		goto put_reg;
	ret = i2c_add_driver(&cst_i2c_driver);
	if (!ret && tpd_load_status) {
		tpd_type_cap = 1;
		return 0;
	}
	if (!ret) {
		i2c_del_driver(&cst_i2c_driver);
		ret = -ENODEV;
	}
	regulator_disable(tpd->reg);
put_reg:
	regulator_put(tpd->reg);
	tpd->reg = NULL;
	return ret;
}

static void cst_command(struct cst_ts_data *ts, u8 cmd)
{
	const u8 data[] = { 0xd1, cmd };
	int ret = cst226se_send(ts->client, data, sizeof(data));

	if (ret)
		dev_warn(&ts->client->dev, "D1 %02x failed: %d\n", cmd, ret);
}

static void cst_suspend(struct device *h)
{
	int i;

	if (!g_cst)
		return;
	disable_irq(g_cst->irq);
	cst_command(g_cst, 0x05);
	gpio_set_value_cansleep(g_cst->rst_gpio, 0);
	for (i = 0; i < CST_MAX_POINTS; i++) {
		input_mt_slot(tpd->dev, i);
		input_mt_report_slot_state(tpd->dev, MT_TOOL_FINGER, false);
	}
	input_mt_report_pointer_emulation(tpd->dev, true);
	input_sync(tpd->dev);
}

static void cst_resume(struct device *h)
{
	if (g_cst) {
		cst_reset(g_cst);
		cst_command(g_cst, 0x0b);
		cst_command(g_cst, 0x09);
		enable_irq(g_cst->irq);
	}
}

static struct tpd_driver_t cst_tpd_driver = {
	.tpd_device_name = "hyn_cst226se",
	.tpd_local_init  = cst_local_init,
	.suspend         = cst_suspend,
	.resume          = cst_resume,
};

static int __init cst_driver_init(void)
{
	pr_info("[hyn] CST226SE MTK TPD driver init\n");
	tpd_get_dts_info();
	if (tpd_driver_add(&cst_tpd_driver) < 0)
		pr_err("[hyn] add tpd driver failed\n");
	return 0;
}

static void __exit cst_driver_exit(void)
{
	tpd_driver_remove(&cst_tpd_driver);
}

module_init(cst_driver_init);
module_exit(cst_driver_exit);

MODULE_AUTHOR("MID7021 arm64 bring-up");
MODULE_DESCRIPTION("Hynitron CST226SE touch driver (MTK TPD)");
MODULE_LICENSE("GPL");
