// SPDX-License-Identifier: GPL-2.0-only
/*
 * MID7021 MediaTek LCM adapter, based on the reference MJT070032M driver.
 * LK selects one LCM by name. All four share one physical DSI connector.
 */
#include <linux/gpio.h>
#include <linux/module.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/regulator/consumer.h>
#include "lcm_drv.h"
#include "mid7021-panels.h"

static struct LCM_UTIL_FUNCS util;
static struct regulator *vddio;
static int reset_gpio, power_gpio;

static void set_util(const struct LCM_UTIL_FUNCS *funcs)
{
	util = *funcs;
}

static const char *selected_panel = "none";

static int lcm_info_show(struct seq_file *m, void *unused)
{
	seq_printf(m, "%s\n", READ_ONCE(selected_panel));
	return 0;
}

/* Stock ATA is a constant success callback on each of the four panels. */
static unsigned int ata_check(unsigned char *buffer)
{
	return 1;
}

static void params(struct LCM_PARAMS *p)
{
	memset(p, 0, sizeof(*p));
	p->type = LCM_TYPE_DSI;
	p->width = 1024;
	p->height = 600;
	p->dbi.te_mode = LCM_DBI_TE_MODE_DISABLED;
	p->dsi.mode = BURST_VDO_MODE;
	p->dsi.LANE_NUM = LCM_FOUR_LANE;
	p->dsi.data_format.color_order = LCM_COLOR_ORDER_RGB;
	p->dsi.data_format.trans_seq = LCM_DSI_TRANS_SEQ_MSB_FIRST;
	p->dsi.data_format.padding = LCM_DSI_PADDING_ON_LSB;
	p->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;
	p->dsi.packet_size = 256;
	p->dsi.intermediat_buffer_num = 2;
	p->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;
	p->dsi.vertical_sync_active = 2;
	p->dsi.vertical_backporch = 21;
	p->dsi.vertical_frontporch = 12;
	p->dsi.vertical_active_line = p->height;
	p->dsi.horizontal_sync_active = 24;
	p->dsi.horizontal_backporch = 136;
	p->dsi.horizontal_frontporch = 160;
	p->dsi.horizontal_active_pixel = p->width;
	p->dsi.ssc_disable = 1;
	p->dsi.PLL_CLOCK = 146;
	p->dsi.cont_clock = 1;
	p->dsi.clk_lp_per_line_enable = 1;
	p->dsi.HS_PRPR = 5;
	p->dsi.word_count = p->width * 3;
}

static void send_table(const struct mid7021_cmd *table, size_t count)
{
	size_t i;

	for (i = 0; i < count; i++) {
		const struct mid7021_cmd *cmd = &table[i];
		u8 data[14];

		if (cmd->delay_ms) {
			util.mdelay(cmd->delay_ms);
			continue;
		}
		memcpy(data, cmd->data + 1, cmd->len - 1);
		util.dsi_set_cmdq_V2(cmd->data[0], cmd->len - 1, data, 1);
	}
}

static void suspend_panel(void)
{
	send_table(mid7021_sleep, ARRAY_SIZE(mid7021_sleep));
}

/* LK leaves the display on. Keep a single balanced regulator vote. */
static bool powered;

static void init_power(void)
{
}

static void suspend_power(void)
{
	if (!powered)
		return;
	gpio_set_value_cansleep(reset_gpio, 0);
	gpio_set_value_cansleep(power_gpio, 0);
	if (regulator_disable(vddio))
		pr_err("mid7021: failed to disable panel VDDIO\n");
	else
		powered = false;
}

static void resume_power(void)
{
	if (!vddio)
		return;
	if (!powered && regulator_enable(vddio)) {
		pr_err("mid7021: failed to enable panel VDDIO\n");
		return;
	}
	powered = true;
	util.mdelay(10);
	gpio_set_value_cansleep(reset_gpio, 1);
	util.mdelay(10);
	gpio_set_value_cansleep(reset_gpio, 0);
	util.mdelay(10);
	gpio_set_value_cansleep(reset_gpio, 1);
	util.mdelay(40);
	gpio_set_value_cansleep(power_gpio, 1);
	util.mdelay(10);
}

static unsigned int match_id(u8 reg, u8 first, u8 second)
{
	unsigned int read_one = 0x00013700;
	u8 id = 0;

	/* The first three commands select ID page 1 on all four variants. */
	send_table(init_MJT070032M, 3);
	util.dsi_set_cmdq(&read_one, 1, 1);
	util.dsi_dcs_read_lcm_reg_v2(reg, &id, 1);
	return id == first || id == second;
}

#define MID7021_LCM(model, reg, first, second)				\
static void params_##model(struct LCM_PARAMS *p)                 \
{                                                                \
	WRITE_ONCE(selected_panel, #model);                             \
	params(p);                                                      \
}                                                                \
static void start_##model(void)						\
{									\
	if (powered)							\
		send_table(init_##model, ARRAY_SIZE(init_##model));	\
}									\
static unsigned int identify_##model(void)				\
{									\
	return match_id(reg, first, second);				\
}									\
struct LCM_DRIVER model##_lcm_drv = {					\
	.name = #model, .set_util_funcs = set_util, .get_params = params_##model, \
	.init = start_##model, .resume = start_##model,			\
	.suspend = suspend_panel, .compare_id = identify_##model,	\
	.init_power = init_power, .suspend_power = suspend_power,	\
	.resume_power = resume_power, .ata_check = ata_check,					\
}

MID7021_LCM(SAT070HK30I21Y03, 0x18, 0x56, 0x56);
MID7021_LCM(MJT070032M, 0x18, 0x65, 0x77);
MID7021_LCM(F070A67_601, 0x18, 0x57, 0x57);
MID7021_LCM(RS070WS105A4, 0x02, 0xa0, 0xa0);

static int mid7021_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator *supply;
	int rst, pwr, ret;

	/* All four ODM nodes describe one set of shared GPIOs and a rail.
	 * LK selects the LCM callbacks separately by panel name.
	 */
	if (vddio)
		return -ENODEV;

	rst = of_get_named_gpio(dev->of_node, "gpio_lcd_rst", 0);
	if (rst < 0)
		return rst;
	pwr = of_get_named_gpio(dev->of_node, "gpio_lcd_pwr", 0);
	if (pwr < 0)
		return pwr;
	supply = devm_regulator_get(dev, "lcm_vddio");
	if (IS_ERR(supply))
		return PTR_ERR(supply);
	ret = devm_gpio_request_one(dev, rst, GPIOF_OUT_INIT_HIGH, "lcd-rst");
	if (ret)
		return ret;
	ret = devm_gpio_request_one(dev, pwr, GPIOF_OUT_INIT_HIGH, "lcd-pwr");
	if (ret)
		return ret;
	ret = regulator_set_voltage(supply, 1800000, 1800000);
	if (ret)
		return ret;
	ret = regulator_enable(supply);
	if (ret)
		return ret;

	reset_gpio = rst;
	power_gpio = pwr;
	vddio = supply;
	proc_create_single("lcm_module_info", 0444, NULL, lcm_info_show);
	powered = true;
	return 0;
}

static const struct of_device_id mid7021_of_match[] = {
	{ .compatible = "SAT070HK30I21Y03" },
	{ .compatible = "MJT070032M" },
	{ .compatible = "F070A67_601" },
	{ .compatible = "RS070WS105A4" },
	{}
};

/* The legacy LCM callbacks have no remove notification. */
static struct platform_driver mid7021_driver = {
	.probe = mid7021_probe,
	.driver = {
		.name = "mid7021-lcm",
		.of_match_table = mid7021_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mid7021_driver);
