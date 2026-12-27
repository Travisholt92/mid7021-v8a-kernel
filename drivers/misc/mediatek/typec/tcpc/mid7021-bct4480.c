// SPDX-License-Identifier: GPL-2.0-only
/* MID7021 USB2/analog switch. The board uses the same DT node for three ICs. */
#include <linux/i2c.h>
#include <linux/module.h>
#include "inc/tcpci.h"
#include "inc/mid7021-port.h"

struct bct {
	struct i2c_client *c;
	struct tcpc_device *port;
	struct notifier_block nb;
	struct delayed_work work;
	struct delayed_work jack;
	bool dio;
	bool audio;
	bool valid;
	bool suspended;
};

static int bct_set(struct bct *b, u8 reg, u8 value)
{
	return i2c_smbus_write_byte_data(b->c, reg, value);
}

static int bct_reset(struct bct *b)
{
	int ret = bct_set(b, 0x1e, 1);

	usleep_range(1000, 1005);
	return ret;
}

static int bct_route(struct bct *b, bool audio)
{
	int ret, i;

	if (b->dio) {
		ret = bct_reset(b);
		if (!ret && !audio)
			ret = bct_set(b, 5, 0x18);
		if (!ret && !audio)
			ret = bct_set(b, 4, 0x98);
	} else {
		ret = bct_set(b, 4, 0x80);
		if (!ret)
			ret = bct_set(b, 5, audio ? 0 : 0x18);
		usleep_range(50, 55);
		if (!ret)
			ret = bct_set(b, 4, audio ? 0x9f : 0x98);
		usleep_range(1000, 1005);
	}
	if (ret || !audio)
		return ret;
	ret = bct_set(b, 0x12, 9);
	if (ret)
		return ret;
	if (!b->dio) {
		usleep_range(4000, 4005);
		return 0;
	}
	for (i = 0; i < 100; i++) {
		usleep_range(10000, 10050);
		ret = i2c_smbus_read_byte_data(b->c, 0x18);
		if (ret < 0)
			return ret;
		if (ret & BIT(2))
			return 0;
	}
	return -ETIMEDOUT;
}

static int bct_init(struct bct *b)
{
	/* Stock table at 0xc148bf90. */
	static const u8 defaults[][2] = {
		{5, 0x18}, {8, 0}, {9, 0}, {10, 0}, {11, 0}, {12, 0},
		{13, 0}, {14, 0x1e}, {15, 0}, {16, 9}, {4, 0x98},
	};
	int i, id, ret;

	id = i2c_smbus_read_byte_data(b->c, 0);
	if (id < 0)
		return id;
	if (id == 0xff)
		return -ENODEV;
	b->dio = id == 0xf1;
	dev_info(&b->c->dev, "switch %02x (%s)\n", id,
		 b->dio ? "DIO4480" : id == 0x49 ? "HL5280" : "BCT4480 layout");
	if (b->dio)
		return bct_reset(b);
	for (i = 0; i < ARRAY_SIZE(defaults); i++) {
		ret = bct_set(b, defaults[i][0], defaults[i][1]);
		if (ret)
			return ret;
	}
	return 0;
}

static void bct_work(struct work_struct *work)
{
	struct bct *b = container_of(to_delayed_work(work), struct bct, work);
	bool audio = READ_ONCE(b->port->typec_attach_new) == TYPEC_ATTACHED_AUDIO;
	int ret;

	if (READ_ONCE(b->suspended))
		return;
	cancel_delayed_work_sync(&b->jack);
	if (b->valid && b->audio == audio) {
		if (audio)
			mod_delayed_work(system_wq, &b->jack, 1);
		return;
	}
	ret = bct_route(b, audio);
	b->valid = !ret;
	if (ret) {
		dev_warn_ratelimited(&b->c->dev, "switch failed: %d\n", ret);
		if (audio) {
			typec_headphone_irq_handler(false);
			bct_route(b, false);
		}
		schedule_delayed_work(&b->work, msecs_to_jiffies(500));
	} else {
		b->audio = audio;
		if (audio)
			mod_delayed_work(system_wq, &b->jack, 1);
	}
}

static void bct_jack(struct work_struct *work)
{
	struct bct *b = container_of(to_delayed_work(work), struct bct, jack);

	/* Serialize the final check with wusb_detach, including rapid replug. */
	tcpci_lock_typec(b->port);
	if (!READ_ONCE(b->suspended) &&
	    b->port->typec_attach_new == TYPEC_ATTACHED_AUDIO)
		typec_headphone_irq_handler(true);
	tcpci_unlock_typec(b->port);
}

static int bct_notify(struct notifier_block *nb, unsigned long event, void *arg)
{
	struct bct *b = container_of(nb, struct bct, nb);

	if (event == TCP_NOTIFY_TYPEC_STATE && !READ_ONCE(b->suspended))
		mod_delayed_work(system_wq, &b->work, 0);
	return NOTIFY_OK;
}

static int bct_probe(struct i2c_client *c, const struct i2c_device_id *id)
{
	struct bct *b;
	int ret;

	if (c->addr != 0x42 || !i2c_check_functionality(c->adapter,
						I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;
	b = devm_kzalloc(&c->dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->c = c;
	b->port = tcpc_dev_get_by_name("type_c_port0");
	if (!b->port)
		return -EPROBE_DEFER;
	i2c_set_clientdata(c, b);
	INIT_DELAYED_WORK(&b->work, bct_work);
	INIT_DELAYED_WORK(&b->jack, bct_jack);
	b->nb.notifier_call = bct_notify;
	ret = bct_init(b);
	if (!ret)
		ret = register_tcp_dev_notifier(b->port, &b->nb, TCP_NOTIFY_TYPE_USB);
	if (ret) {
		put_device(&b->port->dev);
		return ret;
	}
	mod_delayed_work(system_wq, &b->work, 0);
	return 0;
}

static int bct_suspend(struct device *dev)
{
	struct bct *b = dev_get_drvdata(dev);

	WRITE_ONCE(b->suspended, true);
	cancel_delayed_work_sync(&b->work);
	cancel_delayed_work_sync(&b->jack);
	return 0;
}

static int bct_resume(struct device *dev)
{
	struct bct *b = dev_get_drvdata(dev);

	b->valid = false;
	WRITE_ONCE(b->suspended, false);
	mod_delayed_work(system_wq, &b->work, 0);
	return 0;
}

static int bct_remove(struct i2c_client *c)
{
	struct bct *b = i2c_get_clientdata(c);

	unregister_tcp_dev_notifier(b->port, &b->nb, TCP_NOTIFY_TYPE_USB);
	bct_suspend(&c->dev);
	typec_headphone_irq_handler(false);
	bct_route(b, false);
	put_device(&b->port->dev);
	return 0;
}

static SIMPLE_DEV_PM_OPS(bct_pm, bct_suspend, bct_resume);
static const struct of_device_id bct_match[] = {
	{ .compatible = "mediatek,bct4480-i2c" }, {}
};
MODULE_DEVICE_TABLE(of, bct_match);
static struct i2c_driver bct_driver = {
	.driver = {
		.name = "mid7021-bct4480", .of_match_table = bct_match, .pm = &bct_pm,
	},
	.probe = bct_probe, .remove = bct_remove,
};
module_i2c_driver(bct_driver);
MODULE_LICENSE("GPL");
