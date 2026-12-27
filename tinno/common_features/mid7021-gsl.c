// SPDX-License-Identifier: GPL-2.0-only
/* MID7021 GSL1680, the alternate I2C0 assembly at 0x40. */
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>
#include <asm/unaligned.h>
#include "tpd.h"
#include "mid7021-gsl-data.h"

/* Interface to the reference tree's GPL GSL point tracker. */
struct gsl_touch_info {
	int x[10], y[10], id[10], finger_num;
};
extern void gsl_DataInit(unsigned int *config);
extern void gsl_alg_id_main(struct gsl_touch_info *info);
extern unsigned int gsl_mask_tiaoping(void);

struct gsl_ts {
	struct i2c_client *c;
	int reset;
	bool active;
};

static struct gsl_ts *panel;

static int gsl_read(struct i2c_client *c, u8 reg, u8 *buf, int len)
{
	int ret = i2c_smbus_read_i2c_block_data(c, reg, len, buf);

	return ret == len ? 0 : (ret < 0 ? ret : -EIO);
}

static int gsl_write(struct i2c_client *c, u8 reg, u32 value, int len)
{
	__le32 data = cpu_to_le32(value);

	return i2c_smbus_write_i2c_block_data(c, reg, len, (u8 *)&data);
}

static int gsl_reset_chip(struct i2c_client *c)
{
	int ret;

	ret = gsl_write(c, 0xe0, 0x88, 1);
	if (ret)
		return ret;
	msleep(20);
	ret = gsl_write(c, 0xe4, 4, 1);
	if (ret)
		return ret;
	msleep(10);
	ret = gsl_write(c, 0xbc, 0, 4);
	msleep(10);
	return ret;
}

static int gsl_start(struct i2c_client *c)
{
	u8 status[4];
	int ret = gsl_write(c, 0xe0, 0, 1);

	if (ret)
		return ret;
	gsl_DataInit(gsl_config);
	msleep(40);
	ret = gsl_read(c, 0xb0, status, 4);
	if (ret)
		return ret;
	return get_unaligned_le32(status) == 0x5a5a5a5a ? 0 : -EIO;
}

static int gsl_load(struct gsl_ts *ts)
{
	static const u8 clear[][3] = {
		{ 0xe0, 0x88, 20 }, { 0x80, 3, 5 },
		{ 0xe4, 4, 5 }, { 0xe0, 0, 20 },
	};
	struct i2c_client *c = ts->c;
	int i, j, ret;

	gpio_set_value_cansleep(ts->reset, 0);
	msleep(20);
	gpio_set_value_cansleep(ts->reset, 1);
	msleep(20);
	for (i = 0; i < ARRAY_SIZE(clear); i++) {
		ret = gsl_write(c, clear[i][0], clear[i][1], 1);
		if (ret)
			return ret;
		msleep(clear[i][2]);
	}
	ret = gsl_reset_chip(c);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(gsl_pages); i++) {
		for (j = 0; j < ARRAY_SIZE(gsl_pages[i]); j++) {
			ret = gsl_write(c, j ? 4 * (j - 1) : 0xf0,
					gsl_pages[i][j], 4);
			if (ret)
				return ret;
		}
	}
	return gsl_start(c);
}

static void gsl_release(void)
{
	input_report_key(tpd->dev, BTN_TOUCH, 0);
	input_mt_sync(tpd->dev);
	input_sync(tpd->dev);
}

static irqreturn_t gsl_irq(int irq, void *arg)
{
	struct gsl_ts *ts = arg;
	struct gsl_touch_info points = {};
	struct i2c_client *c = ts->c;
	u8 data[44];
	u32 mask;
	int i, n, reported = 0;

	if (gsl_read(c, 0x80, data, 4) || data[0] > 10)
		goto release;
	n = data[0];
	for (i = 0; i < n; i += 2)
		if (gsl_read(c, 0x84 + 4 * i, data + 4 + 4 * i, 8))
			goto release;
	for (i = 0; i < n; i++) {
		u8 *p = data + 4 + 4 * i;

		points.y[i] = get_unaligned_le16(p);
		points.x[i] = get_unaligned_le16(p + 2) & 0xfff;
		points.id[i] = p[3] >> 4;
	}
	points.finger_num = get_unaligned_le32(data);
	gsl_alg_id_main(&points);
	mask = gsl_mask_tiaoping();
	if (mask && mask != U32_MAX && !gsl_write(c, 0xf0, 10, 4))
		gsl_write(c, 8, mask, 4);
	for (i = 0; i < min(points.finger_num, 10); i++) {
		if (points.id[i] < 1 || points.id[i] > 10)
			continue;
		input_report_key(tpd->dev, BTN_TOUCH, 1);
		input_report_abs(tpd->dev, ABS_MT_POSITION_X, points.x[i]);
		input_report_abs(tpd->dev, ABS_MT_POSITION_Y, points.y[i]);
		input_report_abs(tpd->dev, ABS_MT_TRACKING_ID, points.id[i]);
		input_mt_sync(tpd->dev);
		reported++;
	}
	if (reported) {
		input_sync(tpd->dev);
		return IRQ_HANDLED;
	}
release:
	gsl_release();
	return IRQ_HANDLED;
}

static int gsl_probe(struct i2c_client *c, const struct i2c_device_id *id)
{
	struct device *dev = &c->dev;
	struct gsl_ts *ts;
	int ret, intr;
	u8 page[4];

	if (c->addr != 0x40 || panel || tpd_load_status)
		return -ENODEV;
	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->c = c;
	ts->reset = of_get_named_gpio(dev->of_node, "rst-gpio", 0);
	intr = of_get_named_gpio(dev->of_node, "int-gpio", 0);
	if (ts->reset < 0 || intr < 0)
		return ts->reset < 0 ? ts->reset : intr;
	ret = devm_gpio_request_one(dev, ts->reset, GPIOF_OUT_INIT_LOW, "gsl-reset");
	if (ret)
		return ret;
	ret = devm_gpio_request_one(dev, intr, GPIOF_IN, "gsl-int");
	if (ret)
		return ret;
	msleep(100);
	gpio_set_value_cansleep(ts->reset, 1);
	msleep(50);
	ret = gsl_read(c, 0xf0, page, 4);
	if (ret)
		return ret;
	msleep(2);
	ret = gsl_write(c, 0xf0, 0x654321, 4);
	if (ret)
		return ret;
	msleep(2);
	ret = gsl_read(c, 0xf0, page, 4);
	if (ret)
		return ret;
	ret = gsl_load(ts);
	if (ret)
		return ret;
	if (c->irq <= 0)
		c->irq = gpio_to_irq(intr);
	if (c->irq <= 0)
		return -EINVAL;
	ret = devm_request_threaded_irq(dev, c->irq, NULL, gsl_irq,
			IRQF_TRIGGER_RISING | IRQF_ONESHOT, "gsl1680", ts);
	if (ret)
		return ret;
	ts->active = true;
	panel = ts;
	tpd_load_status = 1;
	return 0;
}

static const struct of_device_id gsl_of[] = {
	{ .compatible = "mediatek,cap_touch" }, {}
};
static const struct i2c_device_id gsl_ids[] = {
	{ "gsl1680", 0 }, {}
};
static struct i2c_driver gsl_driver = {
	.driver = {
		.name = "mid7021-gsl1680",
		.of_match_table = gsl_of,
		.suppress_bind_attrs = true,
	},
	.probe = gsl_probe,
	.id_table = gsl_ids,
};

static int gsl_local_init(void)
{
	int ret;

	if (tpd_load_status)
		return -EBUSY;
	tpd->reg = regulator_get(tpd->tpd_dev, "vtouch");
	if (IS_ERR(tpd->reg))
		return PTR_ERR(tpd->reg);
	ret = regulator_enable(tpd->reg);
	if (ret)
		goto put;
	ret = i2c_add_driver(&gsl_driver);
	if (!ret && panel) {
		tpd_type_cap = 1;
		return 0;
	}
	if (!ret) {
		i2c_del_driver(&gsl_driver);
		ret = -ENODEV;
	}
	regulator_disable(tpd->reg);
put:
	regulator_put(tpd->reg);
	tpd->reg = NULL;
	return ret;
}

static void gsl_suspend(struct device *dev)
{
	if (!panel || !panel->active)
		return;
	disable_irq(panel->c->irq);
	panel->active = false;
	gsl_release();
	gpio_set_value_cansleep(panel->reset, 0);
}

static void gsl_resume(struct device *dev)
{
	if (!panel || panel->active)
		return;
	gpio_set_value_cansleep(panel->reset, 1);
	msleep(30);
	if ((gsl_reset_chip(panel->c) || gsl_start(panel->c)) && gsl_load(panel)) {
		dev_err(&panel->c->dev, "GSL1680 restart failed\n");
		return;
	}
	panel->active = true;
	enable_irq(panel->c->irq);
}

static struct tpd_driver_t gsl_tpd = {
	.tpd_device_name = "gsl1680",
	.tpd_local_init = gsl_local_init,
	.suspend = gsl_suspend,
	.resume = gsl_resume,
};

static int __init gsl_init(void)
{
	return tpd_driver_add(&gsl_tpd);
}
device_initcall(gsl_init);
