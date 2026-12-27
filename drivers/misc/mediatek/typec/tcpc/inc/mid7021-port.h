/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MID7021_PORT_H
#define _MID7021_PORT_H
#if IS_REACHABLE(CONFIG_SND_SOC_MT6357_ACCDET)
void typec_headphone_irq_handler(bool attached);
#else
static inline void typec_headphone_irq_handler(bool attached) {}
#endif
struct tcpc_device;
struct regulator;
bool mid7021_wusb(struct tcpc_device *p);
void mid7021_wusb_vbus(struct tcpc_device *p, struct regulator *vbus);
#endif
