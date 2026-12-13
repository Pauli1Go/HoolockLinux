/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple always-on processor (AOP): state shared by the loader
 * (aop-t8020.c) and the AFK/EPIC transport (aop-epic.c).
 */
#ifndef _APPLE_AOP_INTERNAL_H_
#define _APPLE_AOP_INTERNAL_H_

#include <linux/completion.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/soc/apple/aop.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define AOP_EP_FIRST	0x20
#define AOP_EP_LAST	0x3f
#define AOP_NUM_EPS	(AOP_EP_LAST - AOP_EP_FIRST + 1)
#define AOP_MAX_CALLS	8

struct apple_aop;
struct apple_rtkit;
struct dentry;

/* one ring inside an endpoint's shared buffer */
struct aop_ring {
	u32 off;	/* of the ring header in the buffer */
	u32 size;	/* header blocks and data */
	u32 bufsz;	/* data */
	u32 blk;	/* block size: rptr at +blk, wptr at +2 blk, data at +3 blk */
	bool valid;
};

struct aop_call {
	struct completion done;
	bool busy;
	u16 tag;
	u16 subtype;
	u32 retcode;
	void *reply;
	size_t reply_cap;
	size_t reply_len;
};

enum aop_ep_state {
	AOP_EP_ABSENT,
	AOP_EP_STARTED,		/* RTKit endpoint started, AFK hello pending */
	AOP_EP_HELLO,		/* hello answered, buffer pending */
	AOP_EP_BUFFER,		/* buffer given, rings pending */
	AOP_EP_STARTING,	/* AFK start sent */
	AOP_EP_UP,
	AOP_EP_STOPPING,
	AOP_EP_STOPPED,
	AOP_EP_FAILED,
};

struct aop_ep {
	struct apple_aop *aop;
	u8 num;
	enum aop_ep_state state;
	struct mutex lock;	/* tx ring, calls, state */
	struct completion state_done;

	void *buf;
	dma_addr_t iova;
	size_t buf_size;
	struct aop_ring tx, rx;
	u16 seq;
	struct aop_call calls[AOP_MAX_CALLS];

	u64 n_msgs, n_reports, n_cmds, n_errors;
};

struct apple_aop_service {
	struct list_head node;
	struct aop_ep *ep;
	u32 channel;
	u32 service_id;
	u32 flags;
	char name[33];

	struct mutex lock;	/* handler */
	apple_aop_report_fn fn;
	void *priv;
	u64 n_reports;
};

struct apple_aop {
	struct device *dev;
	struct apple_rtkit *rtk;
	bool crashed;

	struct aop_ep eps[AOP_NUM_EPS];
	unsigned int n_eps;

	struct mutex svc_lock;	/* services list */
	struct list_head services;
	unsigned int n_services;
	struct work_struct child_work;
	wait_queue_head_t up_wq;

	struct dentry *debugfs;
};

int aop_epic_init(struct apple_aop *aop);
int aop_epic_start(struct apple_aop *aop);
void aop_epic_recv(struct apple_aop *aop, u8 ep, u64 msg);
void aop_epic_crashed(struct apple_aop *aop);
int aop_epic_suspend(struct apple_aop *aop);
int aop_epic_resume(struct apple_aop *aop);

#endif /* _APPLE_AOP_INTERNAL_H_ */
