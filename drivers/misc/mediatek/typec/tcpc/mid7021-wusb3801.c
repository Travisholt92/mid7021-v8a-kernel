// SPDX-License-Identifier: GPL-2.0-only
/* WUSB3801 has its own Type-C state machine, not a TCPCI register file. */
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
#include "inc/tcpci.h"
#include "inc/mid7021-port.h"

#define WUSB_ID		0x01
#define WUSB_CTRL	0x02
#define WUSB_INT	0x03
#define WUSB_STATUS	0x04
#define WUSB_RESET	0x05
#define WUSB_VBUS	BIT(7)
#define WUSB_DRP_TRY_SNK 0x24 /* default Rp, as in hkh20260609 */

struct wusb {
	struct i2c_client *client;
	struct tcpc_device *port;
	struct delayed_work sample;
	struct regulator *vbus;
	int irq;
	bool sourcing;
	bool suspended;
	bool stopped;
};

static int wusb_partner(u8 status)
{
	switch (status & 0x1c) {
	case 0x04:
		return TYPEC_ATTACHED_SRC; /* partner is a sink */
	case 0x08:
		return TYPEC_ATTACHED_SNK;
	case 0x0c:
		return TYPEC_ATTACHED_AUDIO;
	default:
		return TYPEC_UNATTACHED; /* includes unsupported debug cables */
	}
}

static int wusb_rp(u8 status)
{
	switch ((status >> 5) & 3) {
	case 3:
		return TYPEC_CC_VOLT_SNK_3_0;
	case 2:
		return TYPEC_CC_VOLT_SNK_1_5;
	default:
		return TYPEC_CC_VOLT_SNK_DFT;
	}
}

static void wusb_report(struct wusb *w, int state, u8 status)
{
	struct tcpc_device *p = w->port;
	int cc = (status & 3) == 2;
	int level = TYPEC_CC_VOLT_OPEN;

	if (state == TYPEC_ATTACHED_SNK)
		level = wusb_rp(status);
	else if (state == TYPEC_ATTACHED_SRC)
		level = TYPEC_CC_VOLT_RD;
	p->typec_remote_cc[0] = p->typec_remote_cc[1] =
		state == TYPEC_ATTACHED_AUDIO ? TYPEC_CC_VOLT_RA : TYPEC_CC_VOLT_OPEN;
	if (state != TYPEC_ATTACHED_AUDIO)
		p->typec_remote_cc[cc] = level;
	p->typec_remote_rp_level = state == TYPEC_ATTACHED_SNK ?
		level : TYPEC_CC_VOLT_SNK_DFT;
	p->typec_polarity = cc;
	WRITE_ONCE(p->typec_attach_new, state);
	dev_info(&w->client->dev, "status=%02x attach=%d polarity=%d\n",
		 status, state, cc);
	tcpci_notify_typec_state(p);
	p->typec_attach_old = state;
}

/* Held under typec_lock. The boost switch must be off before a role change. */
static int wusb_detach(struct wusb *w)
{
	int ret = 0;

	if (w->sourcing) {
		ret = regulator_disable(w->vbus);
		if (!ret)
			w->sourcing = false;
		tcpci_source_vbus(w->port, TCP_VBUS_CTRL_TYPEC, 0, 0);
	}
	if (w->port->typec_attach_old == TYPEC_ATTACHED_AUDIO)
		typec_headphone_irq_handler(false);
	if (w->port->typec_attach_old != TYPEC_UNATTACHED)
		wusb_report(w, TYPEC_UNATTACHED, 0);
	return ret;
}

static int wusb_update(struct wusb *w, int flags, int status)
{
	struct tcpc_device *p = w->port;
	int state, ret;

	if (flags < 0 || status < 0) {
		wusb_detach(w);
		return flags < 0 ? flags : status;
	}
	state = wusb_partner(status);
	/* Reject ambiguous CC before accepting a duplicate source report. */
	if (state == TYPEC_ATTACHED_SRC &&
	    (status & 3) != 1 && (status & 3) != 2) {
		ret = wusb_detach(w);
		return ret ?: -EAGAIN;
	}
	/* INT is read-to-clear. A rapid unplug/replug can set both bits. */
	if (flags & BIT(1) || state != p->typec_attach_old ||
	    (w->sourcing && p->typec_attach_old != TYPEC_ATTACHED_SRC) ||
	    (state == TYPEC_ATTACHED_SRC && ((status & 3) == 2) != p->typec_polarity) ||
	    (state == TYPEC_ATTACHED_SNK &&
	     (wusb_rp(status) != p->typec_remote_rp_level ||
	      ((status & 3) == 2) != p->typec_polarity))) {
		ret = wusb_detach(w);
		if (ret)
			return ret;
	}
	if (state == p->typec_attach_old)
		return 0;
	if (state == TYPEC_ATTACHED_SRC) {
		if (!w->vbus || (status & WUSB_VBUS))
			return -EAGAIN;
		ret = regulator_enable(w->vbus);
		if (ret)
			return ret;
		w->sourcing = true;
		tcpci_source_vbus(p, TCP_VBUS_CTRL_TYPEC, 5000, 500);
	}
	wusb_report(w, state, status);
	return 0;
}

static void wusb_sample(struct work_struct *work)
{
	struct wusb *w = container_of(to_delayed_work(work), struct wusb, sample);
	int flags, status, ret;

	tcpci_lock_typec(w->port);
	if (w->stopped || w->suspended)
		goto out;
	flags = i2c_smbus_read_byte_data(w->client, WUSB_INT);
	status = i2c_smbus_read_byte_data(w->client, WUSB_STATUS);
	ret = wusb_update(w, flags, status);
	if (ret) {
		dev_warn_ratelimited(&w->client->dev, "CC sample failed: %d\n", ret);
		schedule_delayed_work(&w->sample, msecs_to_jiffies(250));
	}
out:
	tcpci_unlock_typec(w->port);
}

static irqreturn_t wusb_irq(int irq, void *data)
{
	struct wusb *w = data;

	pm_wakeup_event(&w->client->dev, 1000);
	if (!READ_ONCE(w->suspended) && !READ_ONCE(w->stopped))
		mod_delayed_work(system_wq, &w->sample, 0);
	return IRQ_HANDLED;
}

static int wusb_get_cc(struct tcpc_device *p, int *cc1, int *cc2)
{
	*cc1 = p->typec_remote_cc[0];
	*cc2 = p->typec_remote_cc[1];
	return 0;
}

static int wusb_power(struct tcpc_device *p, u16 *power)
{
	struct wusb *w = tcpc_get_dev_data(p);
	int val = i2c_smbus_read_byte_data(w->client, WUSB_STATUS);

	if (val < 0)
		return val;
	*power = val & WUSB_VBUS ? TCPC_REG_POWER_STATUS_VBUS_PRES : 0;
	return 0;
}

static int wusb_set_cc(struct tcpc_device *p, int pull)
{
	return -EOPNOTSUPP;
}

static struct tcpc_ops wusb_ops = {
	.get_cc = wusb_get_cc,
	.get_power_status = wusb_power,
	.set_cc = wusb_set_cc,
};

bool mid7021_wusb(struct tcpc_device *p)
{
	return p && p->ops == &wusb_ops;
}

/* Extcon owns the regulator handle. Drive it here under the CC lock rather
 * than from an asynchronous notification that could outlive an attachment.
 */
void mid7021_wusb_vbus(struct tcpc_device *p, struct regulator *vbus)
{
	struct wusb *w = tcpc_get_dev_data(p);

	tcpci_lock_typec(p);
	if (!vbus && w->sourcing && wusb_detach(w)) {
		dev_err(&w->client->dev, "VBUS disable failed during teardown\n");
		w->sourcing = false;
	}
	w->vbus = vbus;
	if (vbus && !w->stopped)
		mod_delayed_work(system_wq, &w->sample, 0);
	tcpci_unlock_typec(p);
}

static int wusb_hw_init(struct i2c_client *c)
{
	int id = i2c_smbus_read_byte_data(c, WUSB_ID);
	int ret;

	if (id < 0)
		return id;
	if ((id & 7) != 6)
		return -ENODEV;
	ret = i2c_smbus_write_byte_data(c, WUSB_CTRL, WUSB_DRP_TRY_SNK);
	if (!ret)
		ret = i2c_smbus_write_byte_data(c, WUSB_RESET, 1);
	if (!ret)
		ret = i2c_smbus_write_byte_data(c, 0x08, 0);
	if (!ret)
		ret = i2c_smbus_write_byte_data(c, 0x0f, 0);
	return ret;
}

static int wusb_probe(struct i2c_client *c, const struct i2c_device_id *id)
{
	struct tcpc_desc desc = {
		.name = "type_c_port0", .role_def = TYPEC_ROLE_TRY_SNK,
		.rp_lvl = TYPEC_RP_DFT,
	};
	struct device *dev = &c->dev;
	struct device_node *np;
	struct pinctrl *pins;
	struct wusb *w;
	int gpio, ret;

	if (c->addr != 0x60 || !i2c_check_functionality(c->adapter,
						I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;
	np = of_find_node_by_path("/type_c_port0");
	if (!np)
		return -ENODEV;
	gpio = of_get_named_gpio(np, "mt6370pd,intr_gpio", 0);
	of_node_put(np);
	if (gpio < 0)
		return gpio;
	pins = devm_pinctrl_get_select(dev, "wusb_en");
	if (IS_ERR(pins))
		return PTR_ERR(pins);
	usleep_range(10000, 11000);
	/* The OEM wusb_intr state specifies output-high. Request input instead. */
	ret = devm_gpio_request_one(dev, gpio, GPIOF_IN, "wusb3801-irq");
	if (ret)
		return ret;
	w = devm_kzalloc(dev, sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	w->client = c;
	w->irq = gpio_to_irq(gpio);
	if (w->irq < 0)
		return w->irq;
	INIT_DELAYED_WORK(&w->sample, wusb_sample);
	i2c_set_clientdata(c, w);
	ret = wusb_hw_init(c);
	if (ret)
		return ret;
	w->port = tcpc_device_register(dev, &desc, &wusb_ops, w);
	if (IS_ERR_OR_NULL(w->port))
		return w->port ? PTR_ERR(w->port) : -ENOMEM;
	w->port->typec_role = w->port->typec_role_new = desc.role_def;
	ret = devm_request_threaded_irq(dev, w->irq, NULL, wusb_irq,
			IRQF_TRIGGER_FALLING | IRQF_ONESHOT, "wusb3801", w);
	if (ret) {
		tcpc_device_unregister(dev, w->port);
		return ret;
	}
	device_init_wakeup(dev, true);
	mod_delayed_work(system_wq, &w->sample, 0);
	return 0;
}

static void wusb_stop(struct i2c_client *c)
{
	struct wusb *w = i2c_get_clientdata(c);

	WRITE_ONCE(w->stopped, true);
	disable_irq(w->irq);
	cancel_delayed_work_sync(&w->sample);
	tcpci_lock_typec(w->port);
	wusb_detach(w);
	i2c_smbus_write_byte_data(c, WUSB_CTRL, 0x01); /* sink, mask IRQ */
	tcpci_unlock_typec(w->port);
	flush_workqueue(w->port->evt_wq);
}

static int wusb_remove(struct i2c_client *c)
{
	struct wusb *w = i2c_get_clientdata(c);

	wusb_stop(c);
	device_init_wakeup(&c->dev, false);
	tcpc_device_unregister(&c->dev, w->port);
	return 0;
}

static int wusb_suspend(struct device *dev)
{
	struct wusb *w = dev_get_drvdata(dev);
	int ret = 0;

	WRITE_ONCE(w->suspended, true);
	cancel_delayed_work_sync(&w->sample);
	tcpci_lock_typec(w->port);
	if (w->sourcing)
		ret = -EBUSY;
	tcpci_unlock_typec(w->port);
	if (!ret && device_may_wakeup(dev))
		ret = enable_irq_wake(w->irq);
	if (ret) {
		WRITE_ONCE(w->suspended, false);
		mod_delayed_work(system_wq, &w->sample, 0);
	}
	return ret;
}

static int wusb_resume(struct device *dev)
{
	struct wusb *w = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(w->irq);
	WRITE_ONCE(w->suspended, false);
	mod_delayed_work(system_wq, &w->sample, 0);
	return 0;
}

static SIMPLE_DEV_PM_OPS(wusb_pm, wusb_suspend, wusb_resume);
static const struct of_device_id wusb_match[] = {
	{ .compatible = "mediatek,usb_type_c" }, {}
};
MODULE_DEVICE_TABLE(of, wusb_match);
static struct i2c_driver wusb_driver = {
	.driver = {
		.name = "mid7021-wusb3801", .of_match_table = wusb_match,
		.pm = &wusb_pm, .suppress_bind_attrs = true,
	},
	.probe = wusb_probe, .remove = wusb_remove, .shutdown = wusb_stop,
};
module_i2c_driver(wusb_driver);
MODULE_LICENSE("GPL");
