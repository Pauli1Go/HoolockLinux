/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple A12 GPU (AGX G11P). The firmware's structures are described in the
 * badapple docs/gpu.md.
 *
 * Copyright (c) 2026 kiki <kieran@lavato.net>
 */
#ifndef __AGX_H__
#define __AGX_H__

#include <linux/hrtimer.h>
#include <linux/workqueue.h>
#include <drm/drm_device.h>
#include <drm/gpu_scheduler.h>
#include <linux/dmapool.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>

/* The firmware's view of the chunk, through the mem-desc table. */
#define AGX_CHUNK_VA		0xffffffffc0000000ULL
#define AGX_CHUNK_SIZE		SZ_8M
/* The chunk again in every context's GPU VA space, see agx_vm_map_chunk(). */
#define AGX_CHUNK_GVA		0x8000000000ULL

/*
 * GPU VAs. USC (shader) addresses are 32-bit offsets from AGX_USC_BASE,
 * which the firmware loads into RGX 0x10000 at power-up for every context.
 * VMs get MMU contexts from AGX_FIRST_CTX; lower ones belong to the
 * firmware and the parameter manager.
 */
#define AGX_USC_BASE		0x1100000000ULL
#define AGX_FIRST_CTX		16
#define AGX_NR_CTX		64
#define AGX_VM_START		SZ_16K
#define AGX_VM_END		0x8000000000ULL
#define AGX_PAGE		SZ_16K
#define AGX_RN_SETS		2
#define AGX_CP_SETS		2	/* compute jobs in the firmware at once */
#define AGX_RN_CMDS		8

struct agx_vm;
struct apple_rtkit;
struct drm_asahi_cmd_render;
struct asc_segment;
struct drm_gem_object;

struct agx_device {
	struct drm_device drm;
	struct device *dev;
	struct apple_rtkit *rtk;
	const struct asc_segment *segs;
	int nsegs;
	phys_addr_t sgx, fender;
	void __iomem *rgx;		/* read only, for the MMU fault status */

	/* Firmware structures, see agx_fw.c. */
	void *buf;
	dma_addr_t pa;
	u32 off;
	u32 poff;			/* cached part of the chunk */
	bool ready;
	u32 B, C, stats_cp, gen, gen_fw;
	u32 pc[AGX_NR_CTX];		/* page catalogue per context */
	u32 chan_state[17], chan_ring[17];
	struct agx_fwq { u32 info, ring, n; } cpq, taq, fragq;
	u32 nr_cmds;
	struct { u32 cmd, evc, useq, scratch; } slot[4];
	/*
	 * Render: AGX_RN_SETS jobs' commands, tiling buffers and buffer managers,
	 * see agx_fw_render().
	 */
	struct {
		/*
		 * Command structures, used in turn: the firmware still has a
		 * finished job's linked in its queue while a later one waits.
		 */
		struct agx_rn_cmd {
			u32 ta, frag, scratch, init, barrier;
			u32 ta_x, frag_x;	/* event control */
			u32 ta_u, frag_u;	/* microsequence */
		} cmd[AGX_RN_CMDS];
		struct agx_rn_set {
			bool inited;
			u32 bmd, bms, tilemap, tpc, heapmeta, pre;
			/* block list, block control, blocks in the list */
			u32 blist, bctl, blocks;
			/* stamps: TA at +0, 3D at +0x40; their last values */
			u32 stamps, ta_stamp, frag_stamp;
			/* not queued yet, see agx_pending() */
			bool pend_ta, pend_frag, pend_init;
			u32 ctx;	/* context of the render in this set */
			bool ta_seen;	/* its TA job was seen done, at ta_done */
			ktime_t ta_done;
			struct agx_rn_cmd *pend_rc;
		} set[AGX_RN_SETS];
		u32 seq;	/* next command slot */
	} rn;
	bool wedged;
	/* firmware status block and fault info, see agx_recover() */
	u32 fwst, fault_info, faults;
	unsigned long recovered;
	struct mutex rec_lock;
	struct hrtimer gap_timer;	/* see pipe_gap_us */
	struct work_struct gap_work;
	/* a compute command that waits for the one in the firmware, and its record */
	u32 cp_pend, cp_pend_fl;
	u32 ev_seen;	/* event ring entries looked at, see agx_grow_requests() */
	struct mutex grow_lock;
	struct mutex q_lock;	/* the queues' rings and run messages */

	/*
	 * Jobs in the firmware: one per render set, then the compute job. Their
	 * fences are signalled from agx_recv().
	 */
	struct drm_gpu_scheduler sched;
	spinlock_t fence_lock;
	u64 fence_ctx, fence_seqno;
	struct agx_flight {
		struct dma_fence *fence;
		u32 stamp, value;
		u64 seq;
		u64 *ts_end;	/* end timestamp, written as the fence signals */
		bool lost;	/* in flight at a firmware halt, see agx_recover() */
	} fl[AGX_RN_SETS + AGX_CP_SETS];
	/*
	 * The last compute and the last render job submitted: a job waits for
	 * the last one of the other kind, so only jobs of one kind overlap.
	 */
	struct mutex dep_lock;
	struct dma_fence *last[2];
	u64 *ts_next;	/* ts_end of the job agx_run_job() is starting */

	struct mutex ctx_lock;
	unsigned long ctx_used[BITS_TO_LONGS(AGX_NR_CTX)];
	struct dma_pool *pd_pool, *pt_pool;
};

#define to_agx(d) container_of(d, struct agx_device, drm)

/* agx_fw.c */
int agx_fw_init(struct agx_device *agx, void __iomem *asc);
const struct asc_segment *agx_fw_loaded_segs(void);
int agx_fw_load(struct agx_device *agx, void __iomem *boot, void __iomem *window,
		phys_addr_t asc_base);
struct dma_fence *agx_fw_run(struct agx_device *agx, u32 ctx, u64 args, u64 stream);
int agx_fw_render_check(const struct drm_asahi_cmd_render *r);
struct dma_fence *agx_fw_render(struct agx_device *agx, u32 ctx,
				const struct drm_asahi_cmd_render *r);
void agx_fw_timeout(struct agx_device *agx);
unsigned int agx_fw_credits(bool render);
void agx_gap_init(struct agx_device *agx);
void agx_fw_set_instance(struct agx_device *agx);
void agx_fw_suspend(struct agx_device *agx);
void agx_fw_resume(struct agx_device *agx);
void agx_fw_flush_tlb_level(struct agx_device *agx, u32 ctx, int level);
extern unsigned int agx_bind_flush;
void agx_fw_flush_tlb(struct agx_device *agx, u32 ctx);
extern const struct apple_rtkit_ops agx_rtk_ops;

/* agx_vm.c */
int agx_vm_map_chunk(struct agx_device *agx);
struct agx_vm *agx_vm_create(struct agx_device *agx, u64 kernel_start, u64 kernel_end);
struct agx_vm *agx_vm_get(struct agx_vm *vm);
void agx_vm_put(struct agx_vm *vm);
int agx_vm_bind(struct agx_vm *vm, struct drm_gem_object *obj, u64 offset, u64 range,
		u64 addr, bool write, bool single);
int agx_vm_unbind(struct agx_vm *vm, u64 addr, u64 range);
void agx_vm_unmap_object(struct agx_vm *vm, struct drm_gem_object *obj);
struct agx_vm *agx_vm_job_start(struct agx_vm *vm);
void agx_vm_job_end(struct agx_vm *vm);
struct dma_fence *agx_vm_run(struct agx_vm *vm, u64 stream,
			     const struct drm_asahi_cmd_render *render);

#endif
