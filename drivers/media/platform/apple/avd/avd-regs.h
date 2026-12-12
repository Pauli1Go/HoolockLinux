/* SPDX-License-Identifier: MIT */

#ifndef AVD_REGS_H_
#define AVD_REGS_H_

#define AVD_REG_RUN_CTRL	0x08
#define AVD_RUN_CTRL_UNK_RUN	BIT(0)
#define AVD_RUN_CTRL_UNK_STOP	BIT(1) | BIT(2) | BIT(3)

/*
 * The mailbox block of the A12X/A12Z ("Clover") is an older one: these
 * registers sit 0x20 lower there (variant->mbox_delta). All users have a
 * struct avd_dev *avd in scope.
 */
#define AVD_MBOX_REG(x)		((x) - avd->variant->mbox_delta)

#define AVD_REG_MBOX_IRQ_ENABLE	AVD_MBOX_REG(0x48)
#define AVD_REG_MBOX_IRQ_CLR	AVD_MBOX_REG(0x4c)
#define AVD_MBOX1_EMPTY	BIT(2)
#define AVD_MBOX1_NOT_EMPTY	BIT(3)

#define AVD_REG_MBOX1_STATUS	AVD_MBOX_REG(0x5c)
#define AVD_REG_MBOX1_RETRIEVE	AVD_MBOX_REG(0x64)
#define AVD_MBOX_ENABLE	BIT(0)

#define AVD_REG_FLAG0_SET	AVD_MBOX_REG(0x90)
#define AVD_REG_FLAG0_CLR	AVD_MBOX_REG(0x98)

#endif /* AVD_REGS_H_ */
