// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple iPad Smart Connector (draft): module glue.
 */
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/serdev.h>

#include "apple-sc.h"

int apple_sc_stage = APPLE_SC_STAGE_LINK;
module_param_named(stage, apple_sc_stage, int, 0644);
MODULE_PARM_DESC(stage, "0 = probe only, 1 = detect, 2 = + accessory power, 3 = + accessory link and HID (default)");

static int __init apple_sc_init(void)
{
	int ret;

	ret = i2c_add_driver(&apple_orion_driver);
	if (ret)
		return ret;

	ret = serdev_device_driver_register(&apple_hsaid_driver);
	if (ret)
		i2c_del_driver(&apple_orion_driver);
	return ret;
}
module_init(apple_sc_init);

static void __exit apple_sc_exit(void)
{
	serdev_device_driver_unregister(&apple_hsaid_driver);
	i2c_del_driver(&apple_orion_driver);
}
module_exit(apple_sc_exit);

MODULE_DESCRIPTION("Apple iPad Smart Connector keyboard (draft)");
MODULE_LICENSE("Dual MIT/GPL");
