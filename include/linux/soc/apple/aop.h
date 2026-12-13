/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Services of the Apple always-on processor (AOP), as seen by the drivers
 * of its sensors and of its audio path.
 *
 * The AOP firmware announces each service by name on one of its RTKit
 * endpoints. The AOP driver creates a platform device for every available
 * child node of the AOP node once all services listed in the child's
 * "apple,services" property are there; the child's driver then looks the
 * services up by name.
 */
#ifndef _LINUX_SOC_APPLE_AOP_H_
#define _LINUX_SOC_APPLE_AOP_H_

#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct device;
struct apple_aop_service;

/* EPIC subtypes every service understands (AP to AOP) */
#define APPLE_AOP_SET_PROPERTY		0x04	/* u32 key, value */
#define APPLE_AOP_GET_PROPERTY		0x0a	/* u32 key */
#define APPLE_AOP_WRAPPED_CALL		0x20	/* service specific */

/* property keys shared by the sensor services */
#define APPLE_AOP_PROP_REPORT_INTERVAL	0x00	/* u32 microseconds, 0 stops */
#define APPLE_AOP_PROP_BATCH_INTERVAL	0x16	/* u32 microseconds (motion) */

/*
 * Called for every report of a service, in the context of the AOP driver's
 * message work. @type is the EPIC subtype (0xc1 gyro, 0xc2 accel, 0xc3
 * compass, 0xc4 the others), @data the payload after the EPIC headers.
 * The handler must not wait for the AOP (no apple_aop_call() from here).
 */
typedef void (*apple_aop_report_fn)(void *priv, u16 type, const void *data,
				    size_t len);

struct apple_aop_service *apple_aop_get_service(struct device *dev,
						const char *name);
const char *apple_aop_service_name(const struct apple_aop_service *svc);

/*
 * Sends a command and waits for the reply. Returns a negative errno if the
 * command could not be delivered or got no reply, else 0 with the
 * firmware's return code in *retcode (0 or an IOReturn such as 0xe00002c7)
 * and up to *reply_len bytes of reply data, *reply_len updated.
 */
int apple_aop_call(struct apple_aop_service *svc, u16 subtype,
		   const void *data, size_t len, u32 *retcode,
		   void *reply, size_t *reply_len);

/* SetProperty; a nonzero firmware return code is -EIO unless @retcode */
int apple_aop_set_prop(struct apple_aop_service *svc, u32 key,
		       const void *val, size_t len, u32 *retcode);
int apple_aop_set_prop_u32(struct apple_aop_service *svc, u32 key, u32 val);
int apple_aop_get_prop(struct apple_aop_service *svc, u32 key, void *buf,
		       size_t *len);

int apple_aop_set_report_handler(struct apple_aop_service *svc,
				 apple_aop_report_fn fn, void *priv);

/*
 * A report stream that runs only while somebody reads it: the first use
 * starts it (optional prepare callback, batch interval, report interval)
 * and waits for a first report; it stops again after idle_ms without use,
 * and on apple_aop_stream_stop() (system suspend, remove).
 */
struct apple_aop_stream {
	struct apple_aop_service *svc;
	u32 interval_us;
	u32 batch_us;		/* APPLE_AOP_PROP_BATCH_INTERVAL, 0: not set */
	unsigned int idle_ms;
	int (*prepare)(struct apple_aop_stream *st);
	void *priv;

	/* private */
	struct mutex lock;
	struct delayed_work idle_work;
	struct completion first;
	unsigned long last_use;
	bool on;
};

int devm_apple_aop_stream_init(struct device *dev, struct apple_aop_stream *st);
int apple_aop_stream_use(struct apple_aop_stream *st);
void apple_aop_stream_sample(struct apple_aop_stream *st);
int apple_aop_stream_stop(struct apple_aop_stream *st);

#endif /* _LINUX_SOC_APPLE_AOP_H_ */
