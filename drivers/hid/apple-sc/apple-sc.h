/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple iPad Smart Connector (draft): shared definitions of the Orion
 * ID bus controller and the HSAID link driver.
 *
 * Addresses in comments are kernel VAs of the iPadOS 24B156 kernelcache
 * for J417 (AppleOrion, IOAccessoryManager).
 */
#ifndef _APPLE_SC_H
#define _APPLE_SC_H

#include <linux/types.h>

/*
 * How far the driver goes (module parameter "stage"):
 *  0: probe only, registers readable in debugfs, no writes, no IRQ
 *  1: IRQ, connect detection and digital ID, no accessory power
 *  2: plus accessory power for a consumer (keyboard)
 *  3: plus the accessory protocol up to HID: AID on the ID bus, or (module
 *     parameter "hsaid", untested) link state command, HS mode and HSAID.
 *     This is the default.
 */
enum apple_sc_stage {
	APPLE_SC_STAGE_PROBE = 0,
	APPLE_SC_STAGE_DETECT = 1,
	APPLE_SC_STAGE_POWER = 2,
	APPLE_SC_STAGE_LINK = 3,
};

extern int apple_sc_stage;

struct apple_orion;

/* Callbacks of the HSAID link, called from the Orion work item. */
struct apple_hsaid_link_ops {
	/* HS mode is on: preamble bytes - 1 and max. command length */
	void (*link_up)(void *ctx, unsigned int preamble, unsigned int max_tx);
	void (*link_down)(void *ctx);
};

int apple_orion_attach_link(struct apple_orion *orion,
			    const struct apple_hsaid_link_ops *ops, void *ctx);
void apple_orion_detach_link(struct apple_orion *orion);
/* The link gave up: leave HS mode and go back to the ID bus. */
void apple_orion_link_failed(struct apple_orion *orion);
struct apple_orion *apple_orion_get(struct device_node *np);
void apple_orion_put(struct apple_orion *orion);
struct device *apple_orion_device(struct apple_orion *orion);

/* Raw ID bus transfer and break, for the AID transport (aid.c) */
int apple_orion_idbus_xfer(struct apple_orion *orion, const u8 *tx, unsigned int txlen,
			   u8 *rx, unsigned int rxlen, unsigned int timeout_ms);
void apple_orion_idbus_break(struct apple_orion *orion);

/* AID: accessories that stay on the ID bus (aid.c) */
struct apple_aid;
struct dentry;
struct device;
struct apple_aid *apple_aid_create(struct apple_orion *orion, struct device *dev,
				   struct dentry *debugfs);
void apple_aid_destroy(struct apple_aid *aid);
void apple_aid_start(struct apple_aid *aid);
void apple_aid_stop(struct apple_aid *aid);
void apple_aid_wake(struct apple_aid *aid);

/* CRC-8, polynomial 0x31 reflected (0x8c), init 0xff, no final xor */
static inline u8 apple_sc_crc8(const u8 *p, size_t n)
{
	u8 crc = 0xff;
	int i;

	while (n--) {
		crc ^= *p++;
		for (i = 0; i < 8; i++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x8c : crc >> 1;
	}
	return crc;
}

extern struct i2c_driver apple_orion_driver;
extern struct serdev_device_driver apple_hsaid_driver;

#endif
