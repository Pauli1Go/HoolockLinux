// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * AGX G11P firmware: boot, init block, the compute queue and jobs.
 *
 * The firmware's structures live in one physically contiguous chunk. The
 * firmware maps it at AGX_CHUNK_VA through the mem-desc table. Every MMU
 * context from AGX_FIRST_CTX up gets a page catalogue in the chunk at init
 * and is loaded by the firmware at every power-up; agx_vm.c fills them in.
 *
 * Copyright (c) 2026 kiki <kieran@lavato.net>
 */

#include <linux/delay.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/random.h>
#include <linux/sizes.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/slab.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/unaligned.h>
#include <drm/asahi_drm.h>

#include "agx.h"

/*
 * Bring-up aid: 1 boots the firmware but stops before the init block, and
 * probe fails. The firmware cannot be started again in that boot.
 */
static bool stop_before_init;
module_param(stop_before_init, bool, 0444);
MODULE_PARM_DESC(stop_before_init, "bring-up only: stop before the init block, probe fails");

/*
 * Nothing throttles the GPU for heat: the firmware's thermal and PPM limits
 * are pinned below. The top pstate, 1098 MHz, gets the tablet hot under a
 * long load, so the default stops at 740 MHz, about half the power. Read
 * only: there is no thermal protection to fall back on at runtime.
 */
static unsigned int max_pstate = 4;
static struct agx_device *pstate_agx;	/* set once probe succeeded */
static u32 pstate_ha, pstate_hb;
static void agx_write_pstate(struct agx_device *agx, u32 ha, u32 hb);

/* Writes after probe rewrite the firmware's limits (the parameter is 0444) */
static int max_pstate_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_uint(val, kp);
	struct agx_device *agx = READ_ONCE(pstate_agx);

	if (!ret && agx)
		agx_write_pstate(agx, pstate_ha, pstate_hb);
	return ret;
}

static const struct kernel_param_ops max_pstate_ops = {
	.set = max_pstate_set,
	.get = param_get_uint,
};
module_param_cb(max_pstate, &max_pstate_ops, &max_pstate, 0444);
MODULE_PARM_DESC(max_pstate, "highest GPU pstate, 1 (316 MHz) to 6 (1098 MHz)");

/*
 * The firmware powers the GPU down by itself after this many of its 16 ms
 * background ticks without work. RegionC +0x34 is the switch and +0xb38c the
 * delay, but the firmware only copies them when it boots (and after a reset):
 * a later write is not seen (found by static analysis of the firmware: the
 * values are latched behind a dirty flag). +0x38 has to stay 0.
 *
 * The host drives the switch with device control 0x10: on (the firmware
 * may power down) once nothing has been in flight for idle_hold_ms, off
 * before anything is submitted again. Off also powers the GPU up
 * synchronously; the message counts as taken only after that, and only then
 * the job is kicked.
 *
 * The firmware also gates the GPU between frames when its demand is below
 * pstate 1: at the end of a frame it drops to pstate 0 and arms a timer for
 * the next one. The demand is capped by the power limits; with the power
 * limit's override set (hwdata A +0x6d8, see agx_write_pstate()) the cap
 * stays at the top pstate after a power-off. Arming that gating preempts a
 * TA job that is still running, and the restore of the job read address 0 of
 * the client's context and wedged the GPU; RegionC +0x1c keeps TA jobs from
 * being preempted at all (see agx_build()).
 *
 * 6 (about 100 ms) is the default; 0 keeps the GPU on from the next job. The
 * delay is latched at boot, so a runtime write only switches the mechanism
 * on or off.
 */
static unsigned int idle_off = 6;
static unsigned int idle_hold_ms = 100;
module_param(idle_hold_ms, uint, 0444);
MODULE_PARM_DESC(idle_hold_ms, "Idle time before the firmware may power the GPU down");
static bool idle_on;			/* the firmware's switch, under q_lock */
static bool idle_susp;			/* system sleep: no idle message, under q_lock */
static unsigned int idle_cycles, idle_slow;
module_param(idle_cycles, uint, 0444);
MODULE_PARM_DESC(idle_cycles, "statistics: GPU power-ups after an idle power-down");
module_param(idle_slow, uint, 0444);
MODULE_PARM_DESC(idle_slow, "statistics: power-ups that took more than 400 polls (20-40 ms)");
static void agx_write_idle_off(struct agx_device *agx);
static void agx_idle_off_work(struct work_struct *work);
static DECLARE_DELAYED_WORK(idle_off_dwork, agx_idle_off_work);

static int idle_off_set(const char *val, const struct kernel_param *kp)
{
	/* read by the idle work; 0 keeps the GPU on from the next job */
	int ret = param_set_uint(val, kp);

	/* switched on at runtime: start the idle work (not at boot, before the device) */
	if (!ret && idle_off && READ_ONCE(pstate_agx))
		mod_delayed_work(system_wq, &idle_off_dwork, msecs_to_jiffies(READ_ONCE(idle_hold_ms)));
	return ret;
}

static const struct kernel_param_ops idle_off_ops = {
	.set = idle_off_set,
	.get = param_get_uint,
};
module_param_cb(idle_off, &idle_off_ops, &idle_off, 0644);
MODULE_PARM_DESC(idle_off, "firmware ticks of 16 ms before an idle GPU powers down (6: about 100 ms), 0 never; at runtime only on/off");

/*
 * 1: after a fault or hang the firmware halts; let it reset the GPU and go on
 * (agx_recover()). 0: leave it halted, every later job fails until reboot.
 */
static bool recover = true;
module_param(recover, bool, 0644);
MODULE_PARM_DESC(recover, "resume the firmware after a GPU fault");
/* Time for the GPU to settle after a reset, at most RECOVER_SETTLE_MAX_MS */
#define RECOVER_SETTLE_MAX_MS	1000U
static unsigned int recover_settle_ms = 20;
module_param(recover_settle_ms, uint, 0644);
MODULE_PARM_DESC(recover_settle_ms, "settle time after a GPU reset, ms (at most 1000)");

/* Send InitBuffer before every TA job (0: only before a set's first, and after a reset) */
static bool init_every = true;
module_param(init_every, bool, 0444);

/* Parameter heap size in 128K blocks */
static unsigned int rn_blocks = 64;
module_param(rn_blocks, uint, 0444);

/*
 * Out of parameter heap the firmware stops the TA unit and polls the block
 * control for more blocks. 1: a job that times out gets more blocks instead
 * of wedging the GPU.
 */
static unsigned int heap_grow = 1;
module_param(heap_grow, uint, 0444);
/* TA command +0x550: ask the host (event 7) before a partial render */
static unsigned int sync_grow = 1;
module_param(sync_grow, uint, 0444);
/*
 * Buffer manager counters +0 and +0x14: while they differ the firmware waits
 * for an older scene to free pages instead of asking for more.
 * 1: +0 = +0x14 before every TA job, 2: +0 = +0x14 + 1.
 */
static unsigned int ctr_fix = 1;
module_param(ctr_fix, uint, 0444);
/* debugging aid: level the counters of a stalled TA job in the timeout handler */
static unsigned int stall_fix;
module_param(stall_fix, uint, 0444);

/* 2: two compute jobs in the firmware's queue at once, see agx_fw_credits() */
static unsigned int cp_pipeline = 2;
module_param(cp_pipeline, uint, 0444);

/*
 * Renders in the firmware at once. With 2 the next render's TA job runs
 * while the previous one's 3D job does, and its 3D job finds its barrier
 * already open. Compute jobs never overlap renders.
 */
static unsigned int pipeline = 1;
module_param(pipeline, uint, 0444);

/*
 * The firmware maps the chunk through the mem-desc table, uncached with
 * flags 1 and cached with flags 3 (the firmware's mapping code uses 0x41b
 * or 0x11b plus an invalidate). Uncached memory is coherent with this side
 * but every access of the firmware's CPU goes to RAM. The top AGX_PRIV_SIZE
 * of the chunk is mapped cached and holds the classes set here: 1 RegionC,
 * 2 hwdata A and B, 4 queue bookkeeping, 8 job commands, 16 buffer manager,
 * 32 microsequences, 64 event control, 128 job scratch.
 */
static unsigned int cached;
module_param(cached, uint, 0444);
#define AGX_PRIV_SIZE	SZ_1M
#define AGX_PRIV_OFF	(AGX_CHUNK_SIZE - AGX_PRIV_SIZE)
#define CL_C		1
#define CL_HW		2
#define CL_QUEUE	4
#define CL_CMD		8
#define CL_BUF		16
#define CL_USEQ		32	/* microsequences, flushed with their size */
#define CL_EVC		64
#define CL_SCRATCH	128

/*
 * 1: every bind asks the firmware for a TLB flush of the context (the whole
 * context, unless agx.flush_levels=1). 0: binds where nothing was mapped
 * flush nothing, the TLB holds no entry for those pages; a flush asked for
 * while a render of the same context runs made that render draw a few
 * garbage tiles.
 */
unsigned int agx_bind_flush = 1;
module_param_named(bind_flush, agx_bind_flush, uint, 0444);

/*
 * Microseconds a render's TA job stays back after the TA job of the older
 * render of the same context was seen done, which is when the firmware
 * starts that render's 3D job. 0: both go at once. At most PIPE_GAP_MAX_US.
 */
#define PIPE_GAP_MAX_US		10000U
static unsigned int pipe_gap_us;
module_param(pipe_gap_us, uint, 0644);

/*
 * With two renders of one context in the firmware at once, video frames in
 * a browser showed smeared texture coordinates every few frames (none with
 * agx.pipeline=1 or ASAHI_MESA_DEBUG=sync). 1 keeps a render's TA job back
 * until the older render of the same context is done, 2 only while a TLB
 * flush is pending for the context; renders of different contexts still
 * overlap. See agx_same_ctx_waits().
 */
static unsigned int pipe_same;
module_param(pipe_same, uint, 0644);

/*
 * The run message's last word, Asahi's is_new: 1 sets it on every kick, as
 * this driver always did, 0 only on a queue's first.
 */
static unsigned int kick_new = 1;
module_param(kick_new, uint, 0444);

/* KTrace categories at boot, 0xff for all (the ring then wraps in milliseconds) */
static unsigned int ktrace = 1;
module_param(ktrace, uint, 0444);

#define EP_MSGS			0x20
#define EP_INTS			0x21
#define MSG_INIT		(0x81ULL << 48)
#define MSG_DOORBELL		(0x83ULL << 48)
#define MSG_CHECK		(0x42ULL << 48)

#define NR_SLOTS		4	/* job structures, reused in turn */
#define RING_SIZE		0x100

#define CH_TA			0
#define CH_3D			1
#define CH_CP			2
#define CH_DEVCTRL		12
#define CH_EVENT		13
#define CH_KTRACE		15
#define CH_STATS		16
#define NR_CHANNELS		17

#define ASC_CPU_CONTROL		0x44
#define ASC_CPU_CONTROL_RUN	BIT(4)

#define EV			3
#define EV_TA			4
#define EV_3D			7
#define RGX_MMU_FAULT_STATUS	0x17040
#define DONE_STAMP		0xcafe0003
/*
 * Render stamps count up by 0x100 per job, as Apple's do: bits 14:8 are the
 * job's slot in the firmware's table for its event, which must come in
 * order, and a barrier waits while target - stamp is
 * positive as a signed int.
 */
#define STAMP_STEP		0x100

/* One entry of the ADT's segment-ranges. */
struct asc_segment {
	__le64 phys;
	__le64 iova;
	__le64 remap;
	__le32 size;
	__le32 flags;
} __packed;

static u32 agx_alloc(struct agx_device *agx, u32 n, u32 align)
{
	u32 o = ALIGN(agx->off, align);

	if (WARN_ON(o + n > (cached ? AGX_PRIV_OFF : AGX_CHUNK_SIZE))) {
		agx->off = AGX_CHUNK_SIZE + 1;	/* see agx_render_init() */
		return 0;
	}
	agx->off = o + n;
	return o;
}

/* From the cached part of the chunk when the class is selected. */
static u32 agx_alloc_c(struct agx_device *agx, u32 n, u32 align, u32 cl)
{
	u32 o;

	if (!(cached & cl))
		return agx_alloc(agx, n, align);
	o = ALIGN(max_t(u32, agx->poff, AGX_PRIV_OFF), align);
	if (WARN_ON(o + n > AGX_CHUNK_SIZE)) {
		agx->off = AGX_CHUNK_SIZE + 1;
		return 0;
	}
	agx->poff = o + n;
	return o;
}

static u64 fw_va(u32 o)
{
	return AGX_CHUNK_VA + o;
}

static void put32(struct agx_device *agx, u32 o, u32 v)
{
	put_unaligned_le32(v, agx->buf + o);
}

static void put64(struct agx_device *agx, u32 o, u64 v)
{
	put_unaligned_le64(v, agx->buf + o);
}

static u32 get32(struct agx_device *agx, u32 o)
{
	return get_unaligned_le32(agx->buf + o);
}

static u32 fw_off(u64 va)
{
	return va - AGX_CHUNK_VA;
}

/* Idle power-off, see idle_off above */
static void agx_write_idle_off(struct agx_device *agx)
{
	/* latched once, at boot: the delay, and the switch off */
	put32(agx, agx->C + 0xb38c, READ_ONCE(idle_off) ?: 6);
	put32(agx, agx->C + 0x34, 0);
}

/*
 * Power limits in pstate * 100 (hwdata A, then RegionC ones at offsets above
 * 0x2000), the utilization controller's output scale (top - 1) * 100 / 95 per
 * top pstate, and the highest pstate, which the DVFS loop walks down from.
 * See the comments in the hwdata setup below.
 *
 * +0x6d8 overrides the power limit +0x6d4: after a power-off of two or more
 * sample periods the firmware recomputes +0x6d4 from its power budget
 * controller (+0x658..+0x6d0, all 0 here) unless the override is set. Without
 * it the limit became 0 after the first idle power-off, and the firmware
 * duty-cycled the GPU at every frame from then on (2 % of its speed).
 */
static void agx_write_pstate(struct agx_device *agx, u32 ha, u32 hb)
{
	static const u16 lim[] = {
		0x6d4, 0x6d8, 0x72c, 0x770, 0x938, 0x897c, 0x8980, 0x898c,
	};
	static const u32 k[] = {
		0, 0, 0x3f86bca2, 0x4006bca2, 0x404a1af3, 0x4086bca2, 0x40a86bca,
	};
	u32 top = clamp(max_pstate, 1U, 6U);
	int i;

	for (i = 0; i < ARRAY_SIZE(lim); i++)
		put32(agx, (lim[i] > 0x2000 ? agx->C : ha) + lim[i], top * 100);
	put32(agx, ha + 0x7d4, k[top]);
	put32(agx, hb + 0xa6c, top);
}

/*
 * Init block as the firmware reads it. Region layout follows m1n1's G13 InitData
 * where the G11 firmware matches it.
 */
static void agx_build(struct agx_device *agx, void *init, void *table, dma_addr_t table_pa)
{
	static const u32 rings[NR_CHANNELS] = {
		[0 ... 11] = 0x30 * 0x100,
		[12] = 0x30 * 0x100, [13] = 0x38 * 0x100, [14] = 6 * 0xd8 * 0x100,
		[15] = 0x70 * 0x200, [16] = 0x60 * 0x100,
	};
	static const struct { u32 off, size; } bufs[] = {
		/* TA/3D/CP stats, hwdata A, fault info, TLB generations, ... */
		{ 0x170, 0x1000 }, { 0x178, 0x1000 }, { 0x180, 0x1000 },
		{ 0x188, 0x20000 }, { 0x190, 0x80 }, { 0x198, 0xc0 },
		{ 0x1b0, 0x4000 }, { 0x1b8, 0x1000 }, { 0x1c0, 0x300 },
		{ 0x1c8, 0x1000 },
	};
	static const u16 scratch_maps[] = {
		0x680, 0x6e0, 0x700, 0x720, 0x740, 0x760, 0x780, 0x7c0, 0x7e0,
		0x800, 0x820, 0x840, 0x880, 0x8a0, 0x8c0, 0x8e0, 0x900,
	};
	/* ADT sgx/perf-states */
	static const u32 mhz[] = { 0, 316, 456, 612, 740, 900, 1098 };
	static const u32 mv[] = { 400, 609, 675, 734, 790, 859, 965 };
	static const u32 mv_sram[] = { 400, 728, 737, 787, 850, 925, 1046 };
	/*
	 * Utilization controller, offset and value. The ADT's
	 * sgx gpu-perf-* values: filter time constants 5 and 50 periods, gains
	 * 0.197 and 6.85 (it only has the second set, so both use it). Its 95%
	 * target ramped too late and Plasma stuttered; 75% felt as smooth as
	 * the fixed clock. 6 catch-up periods after idle, as on M1.
	 */
	static const struct { u16 off; u32 val; } perf[] = {
		{ 0x788, 75 }, { 0x7ec, 75 },		/* target, % */
		{ 0x7a0, 6 },				/* catch-up periods */
		{ 0x7ac, 0x3f4ccccd }, { 0x7b4, 0x3e4ccccd },	/* 0.8, 0.2 */
		{ 0x7b0, 0x3f7ae148 }, { 0x7b8, 0x3ca3d70a },	/* 0.98, 0.02 */
		{ 0x7bc, 0x3e4a2121 }, { 0x7c0, 0x3e4a2121 },	/* ki */
		{ 0x7cc, 0x40db53d0 }, { 0x7d0, 0x40db53d0 },	/* kp */
		{ 0x7c8, 0x42be0000 },			/* output clamp, 95.0 */
		{ 0x7e0, 100 },				/* base, pstate 1 */
	};
	/* page size, PA shift, index shift, entries, table size, valid, PA mask, index mask */
	static const struct { u8 esz, pas, pas2, ish; u16 n; u16 valid; u64 pam, im; } lv[] = {
		{ 4, 4, 12, 30, 0x1000, 1, 0xfffffff0, 0xffc0000000 },
		{ 8, 10, 10, 21, 0x800, 1, 0xfffffffc00, 0x3fe00000 },
		{ 8, 12, 12, 14, 0x200, 1, 0xfffffff000, 0x1fc000 },
	};
	u32 B, C, st, hb, ha, ttbr;
	int i, j;

	B = agx->B = agx_alloc(agx, 0x8000, 0x4000);	/* RegionB */
	C = agx->C = agx_alloc_c(agx, 0x10000, 0x4000, CL_C);	/* RegionC */
	/* Firmware mem-desc ring: {state, 256 entries of 0x14}. */
	st = agx_alloc(agx, 0x4000, 0x4000);
	put64(agx, st, fw_va(agx_alloc(agx, 0x100, 0x100)));
	put64(agx, st + 8, fw_va(agx_alloc(agx, 0x100 * 0x14, 0x4000)));
	/* 12 run queues, DevCtrl, Event, FWLog, KTrace, Stats */
	for (i = 0; i < NR_CHANNELS; i++) {
		agx->chan_state[i] = agx_alloc(agx, 0x100, 0x100);
		agx->chan_ring[i] = agx_alloc(agx, rings[i], 0x4000);
		put64(agx, B + i * 0x10, fw_va(agx->chan_state[i]));
		put64(agx, B + i * 0x10 + 8, fw_va(agx->chan_ring[i]));
	}
	hb = agx_alloc_c(agx, 0x4000, 0x4000, CL_HW);
	for (i = 0; i < ARRAY_SIZE(bufs); i++)
		put64(agx, B + bufs[i].off, fw_va(agx_alloc_c(agx, bufs[i].size, 0x4000,
							      bufs[i].off == 0x188 ? CL_HW : 0)));
	put64(agx, B + 0x1a0, fw_va(hb));
	put64(agx, B + 0x1a8, fw_va(hb));
	ha = fw_off(get_unaligned_le64(agx->buf + B + 0x188));
	agx->fwst = st;
	agx->fault_info = fw_off(get_unaligned_le64(agx->buf + B + 0x190));
	agx->stats_cp = fw_off(get_unaligned_le64(agx->buf + B + 0x180));
	agx->gen_fw = fw_off(get_unaligned_le64(agx->buf + B + 0x1b0));

	/* hwdata B IO maps, 0x20 each: phys, fw va (firmware fills it), size, rw */
	put64(agx, hb + 0x640, agx->fender);
	put64(agx, hb + 0x650, 0x20000);
	put32(agx, hb + 0x658, 1);
	put64(agx, hb + 0x6a0, agx->sgx);
	put64(agx, hb + 0x6b0, 0x20000);
	put32(agx, hb + 0x6b8, 1);
	/*
	 * The firmware maps the others only when the PA is set
	 * but uses them anyway, so point them at scratch RAM.
	 */
	for (i = 0; i < ARRAY_SIZE(scratch_maps); i++) {
		put64(agx, hb + scratch_maps[i], agx->pa + agx_alloc(agx, 0x8000, 0x4000));
		put64(agx, hb + scratch_maps[i] + 0x10, 0x8000);
		put32(agx, hb + scratch_maps[i] + 0x18, 1);
	}
	/* Real power mode: the firmware asks Fender for a perf state. */
	put32(agx, hb + 0x958, 1);
	put32(agx, hb + 0x960, 1);
	/*
	 * Sample periods in 24 MHz ticks, 16 ms. At 0 the power thread's
	 * timers fire back to back and starve agx_background.
	 */
	put32(agx, hb + 0x988, 16000 * 24);
	put32(agx, ha + 4, 16000 * 24);
	/*
	 * Power limits in pstate * 100; the firmware takes the lowest. Below
	 * 100 the firmware duty-cycles the GPU and at 0 parks every job.
	 * +0x770 pins the thermal and PPM limit. +0x820 is not a limit: when
	 * set, the utilization controller uses it as the demand, which held
	 * the GPU at the top pstate even when idle. See agx_write_pstate().
	 */
	for (i = 0; i < ARRAY_SIZE(perf); i++)
		put32(agx, ha + perf[i].off, perf[i].val);
	agx_write_pstate(agx, ha, hb);
	pstate_ha = ha;
	pstate_hb = hb;
	/* VA bases; power-up loads +0x18 into RGX 0x10000. */
	put64(agx, hb, 0x1400000000);
	put64(agx, hb + 8, 0xffc00000);
	put64(agx, hb + 0x10, AGX_USC_BASE);
	put64(agx, hb + 0x18, AGX_USC_BASE);
	put64(agx, hb + 0x20, 0x18ffff8000);
	/*
	 * Unit masks for TA, 3D and CP, copied by the firmware at power-up. At 0 the
	 * scheduler never finds a free unit.
	 */
	put32(agx, hb + 0x16d0, 3);
	put32(agx, hb + 0x16d4, 7);
	put32(agx, hb + 0x16d8, 1);
	for (i = 0; i < ARRAY_SIZE(mhz); i++) {
		put32(agx, hb + 0xa70 + 4 * i, mhz[i]);
		for (j = 0; j < 8; j++) {
			put32(agx, hb + 0xab0 + 0x20 * i + 4 * j, mv[i]);
			put32(agx, hb + 0xcb0 + 0x20 * i + 4 * j, mv_sram[i]);
		}
	}

	/*
	 * Per-context TLB generations, page catalogues, and the contexts
	 * the firmware loads at every power-up.
	 */
	agx->gen = agx_alloc(agx, 0x100, 0x100);
	put64(agx, C + 0x9150, fw_va(agx->gen));
	ttbr = agx_alloc(agx, 0x4000, 0x4000);
	put64(agx, C + 0x9158, fw_va(ttbr));
	/*
	 * Every context gets an empty page catalogue now and is loaded at every
	 * power-up (32 contexts per mask word), so a new VM only fills one in
	 * and bumps its TLB generation.
	 */
	for (i = 0; i < AGX_NR_CTX; i++) {
		/* 16K aligned: the firmware maps table pages to walk them */
		agx->pc[i] = agx_alloc(agx, 0x1000, AGX_PAGE);
		put64(agx, ttbr + i * 8, agx->pa + agx->pc[i]);
		if (i >= AGX_FIRST_CTX)
			put32(agx, C + 0x9160 + i / 32 * 4,
			      get32(agx, C + 0x9160 + i / 32 * 4) | BIT(i % 32));
	}
	/*
	 * Parameter manager free list descriptors, 16 bytes per buffer manager
	 * slot. Power-up loads the GPU address into RGX 0x14430;
	 * the firmware fills entries through its own address.
	 */
	i = agx_alloc(agx, 0x1000, 0x1000);
	put64(agx, B + 0x21c, AGX_CHUNK_GVA + i);
	put64(agx, B + 0x224, fw_va(i));
	/*
	 * Trace job events only (bit 0); the main loop's and power thread's
	 * periodic entries overwrite a hang's trail in seconds. Drained in
	 * agx_drain().
	 */
	put32(agx, C, ktrace);
	/*
	 * Preemption off for TA jobs, for every reason (bits: 0 TA, 1 3D, 2 CP):
	 * a preempted TA job is restored with its pointers at 0 and faults.
	 */
	put32(agx, C + 0x1c, 1);
	/* The first power-up installs the job handlers only when set. */
	put32(agx, C + 0xb1cc, 1);
	/*
	 * While a barrier waits, the scheduler only looks again when a channel
	 * has a new message, unless this is set.
	 */
	put32(agx, C + 0x8970, 1);
	agx_write_idle_off(agx);

	/* Mem-desc table: va, pa >> 12, 0, 16K pages, flags */
	put_unaligned_le64(AGX_CHUNK_VA, table);
	put_unaligned_le32(agx->pa >> 12, table + 8);
	put_unaligned_le16((cached ? AGX_PRIV_OFF : AGX_CHUNK_SIZE) >> 14, table + 0x10);
	put_unaligned_le16(1, table + 0x12);
	if (cached) {
		put_unaligned_le64(AGX_CHUNK_VA + AGX_PRIV_OFF, table + 0x14);
		put_unaligned_le32((agx->pa + AGX_PRIV_OFF) >> 12, table + 0x14 + 8);
		put_unaligned_le16(AGX_PRIV_SIZE >> 14, table + 0x14 + 0x10);
		put_unaligned_le16(3, table + 0x14 + 0x12);
	}

	put_unaligned_le64(fw_va(B), init + 3 * 8);
	put_unaligned_le64(fw_va(C), init + 4 * 8);
	put_unaligned_le64(fw_va(st), init + 5 * 8);
	/* MMU format for the firmware's own walks */
	put_unaligned_le16(0x4000, init + 0x30);
	*(u8 *)(init + 0x32) = 14;
	*(u8 *)(init + 0x33) = ARRAY_SIZE(lv);
	for (i = 0; i < ARRAY_SIZE(lv); i++) {
		void *p = init + 0x34 + i * 0x20;

		*(u8 *)p = lv[i].esz;
		*(u8 *)(p + 1) = lv[i].pas;
		*(u8 *)(p + 2) = lv[i].pas2;
		*(u8 *)(p + 3) = lv[i].ish;
		put_unaligned_le16(lv[i].n, p + 4);
		put_unaligned_le16(0x4000, p + 6);
		put_unaligned_le64(lv[i].valid, p + 8);
		put_unaligned_le64(lv[i].pam, p + 0x10);
		put_unaligned_le64(lv[i].im, p + 0x18);
	}
	put_unaligned_le64(table_pa, init + 0x13 * 8);
	put_unaligned_le64(cached ? 2 : 1, init + 0x14 * 8);
}

/*
 * Event, KTrace and statistics: mark everything read, so the rings never
 * fill. With the statistics ring full (the firmware adds an entry every
 * 16 ms while the GPU is on) every further entry costs a message to the
 * host, 60 interrupts a second with nothing to do.
 */
static void agx_drain(struct agx_device *agx)
{
	static const struct { int ch; u32 count; } rings[] = {
		{ CH_EVENT, 0x100 }, { CH_KTRACE, 0x200 }, { CH_STATS, 0x100 },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(rings); i++) {
		u32 st = agx->chan_state[rings[i].ch];
		u32 w = READ_ONCE(*(u32 *)(agx->buf + st + 0x20));

		if (w < rings[i].count)
			WRITE_ONCE(*(u32 *)(agx->buf + st), w);
	}
}

static void agx_doorbell(struct agx_device *agx, u32 ch)
{
	wmb();
	apple_rtkit_send_message(agx->rtk, EP_INTS, MSG_DOORBELL | ch, NULL, false);
}

/*
 * A command queue, CommandQueueInfo as in m1n1 with the context pointer at
 * +0xa4. units is info+0x40: 1 sends 3D jobs to unit 2 only, which never
 * finishes them, 0 to units 0 and 1.
 */
static void agx_queue(struct agx_device *agx, struct agx_fwq *q, u32 units)
{
	u32 ptrs, jl, gbuf, ctx, info;

	ptrs = agx_alloc_c(agx, 0x100, 0x100, CL_QUEUE);
	q->ring = agx_alloc(agx, RING_SIZE * 8, 0x100);
	jl = agx_alloc_c(agx, 0x100, 0x100, CL_QUEUE);
	gbuf = agx_alloc_c(agx, 0x4000, 0x4000, CL_QUEUE);
	ctx = agx_alloc_c(agx, 0x100, 0x100, CL_QUEUE);
	info = q->info = agx_alloc_c(agx, 0x100, 0x100, CL_QUEUE);

	put32(agx, ptrs + 0x50, RING_SIZE);
	/* job list, a TAILQ head {first, last = &first} */
	put64(agx, jl + 8, fw_va(jl));
	*(u8 *)(agx->buf + ctx) = 0xff;
	*(u8 *)(agx->buf + ctx + 1) = 0xff;
	*(u8 *)(agx->buf + ctx + 5) = 1;
	*(u8 *)(agx->buf + ctx + 0x1e) = 0xff;
	*(u8 *)(agx->buf + ctx + 0x23) = 2;
	put64(agx, info, fw_va(ptrs));
	put64(agx, info + 8, fw_va(q->ring));
	put64(agx, info + 0x10, fw_va(jl));
	put64(agx, info + 0x18, fw_va(gbuf));
	put32(agx, info + 0x2c, -1);
	put64(agx, info + 0x38, 0xffffffffffff0000);
	put32(agx, info + 0x40, units);
	put32(agx, info + 0x48, 1);
	put32(agx, info + 0x4c, -1);
	put32(agx, info + 0x50, 0x1001);
	put32(agx, info + 0x54, -1);
	put64(agx, info + 0xa4, fw_va(ctx));
}

static void agx_push(struct agx_device *agx, struct agx_fwq *q, u32 cmd)
{
	put64(agx, q->ring + q->n++ % RING_SIZE * 8, fw_va(cmd));
}

/*
 * Device control with one argument, q_lock held. Returns once the firmware
 * has taken it (its read index moves only after the handler is through).
 */
static int agx_devctrl(struct agx_device *agx, u32 type, u32 arg)
{
	u32 st = agx->chan_state[CH_DEVCTRL], w = get32(agx, st + 0x20), i;
	u32 msg = agx->chan_ring[CH_DEVCTRL] + w * 0x30;

	memset(agx->buf + msg, 0, 0x30);
	put32(agx, msg, type);
	put32(agx, msg + 4, arg);
	w = (w + 1) % RING_SIZE;
	put32(agx, st + 0x20, w);
	wmb();
	agx_doorbell(agx, 0x11);
	for (i = 0; i < 4000; i++) {
		if (READ_ONCE(*(u32 *)(agx->buf + st)) == w)
			return i;
		usleep_range(50, 100);
	}
	return -ETIMEDOUT;
}

/* Before anything is kicked, q_lock held: GPU up and the firmware's idle power-off blocked. */
static void agx_power_hold(struct agx_device *agx)
{
	if (idle_on) {
		int ret = agx_devctrl(agx, 0x10, 0);

		idle_on = false;
		idle_cycles++;
		if (ret < 0)
			dev_err_ratelimited(agx->dev, "GPU power-up message not taken\n");
		else if (ret > 400)
			idle_slow++;
	}
	if (READ_ONCE(idle_off) && !idle_susp)
		mod_delayed_work(system_wq, &idle_off_dwork, msecs_to_jiffies(READ_ONCE(idle_hold_ms)));
}

/* q_lock held: let the firmware power the GPU down; false while something is in flight */
static bool agx_idle_off(struct agx_device *agx)
{
	u32 i;

	for (i = 0; i < AGX_RN_SETS + AGX_CP_SETS; i++)
		if (READ_ONCE(agx->fl[i].fence))
			return false;
	if (get32(agx, agx->fwst + 0x20) || get32(agx, agx->fault_info))
		return false;
	if (!idle_on) {
		if (agx_devctrl(agx, 0x10, 1) < 0)
			dev_err_ratelimited(agx->dev, "GPU idle message not taken\n");
		idle_on = true;
	}
	return true;
}

static void agx_idle_off_work(struct work_struct *work)
{
	struct agx_device *agx = READ_ONCE(pstate_agx);

	if (!agx || !READ_ONCE(idle_off) || agx->wedged)
		return;
	mutex_lock(&agx->q_lock);
	if (!idle_susp && !agx_idle_off(agx))
		mod_delayed_work(system_wq, &idle_off_dwork, msecs_to_jiffies(READ_ONCE(idle_hold_ms)));
	mutex_unlock(&agx->q_lock);
}

/*
 * The run message is {type, info, head, event, flush} on the queue's
 * channel: the firmware stores head at info+0x28 and runs the ring up to
 * it. Both rings hold RING_SIZE entries.
 */
static void agx_kick(struct agx_device *agx, struct agx_fwq *q, u32 ch, u32 ev)
{
	u32 st = agx->chan_state[ch], w, msg;

	agx_power_hold(agx);
	w = get32(agx, st + 0x20);
	msg = agx->chan_ring[ch] + w * 0x30;
	memset(agx->buf + msg, 0, 0x30);
	put32(agx, msg, ch);
	put64(agx, msg + 4, fw_va(q->info));
	put32(agx, msg + 0xc, q->n % RING_SIZE);
	put32(agx, msg + 0x10, ev);
	put32(agx, msg + 0x14, kick_new || q->n <= 2);
	put32(agx, st + 0x20, (w + 1) % RING_SIZE);
	agx_doorbell(agx, ch);
}

static const char *agx_fence_name(struct dma_fence *f)
{
	return "agx";
}

static const struct dma_fence_ops agx_fence_ops = {
	.get_driver_name = agx_fence_name,
	.get_timeline_name = agx_fence_name,
};

/* Scheduler credits of a job, of two. */
unsigned int agx_fw_credits(bool render)
{
	return (render ? READ_ONCE(pipeline) : READ_ONCE(cp_pipeline)) >= 2 ? 1 : 2;
}

/* The job in flight record i is in the firmware; stamp reaching value ends it. */
static void agx_fly(struct agx_device *agx, u32 i, struct dma_fence *fence, u32 stamp,
		    u32 value)
{
	spin_lock_irq(&agx->fence_lock);
	agx->fl[i].fence = dma_fence_get(fence);
	agx->fl[i].stamp = stamp;
	agx->fl[i].value = value;
	agx->fl[i].ts_end = agx->ts_next;
	agx->fl[i].seq = agx->fence_seqno;
	agx->fl[i].lost = false;
	spin_unlock_irq(&agx->fence_lock);
}

/*
 * A compute command in MMU context ctx that runs the CDM control stream at
 * GPU VA stream. args is a zeroed scratch page mapped in that context, for
 * RGX 0x14020. Microsequence as Apple's driver builds it:
 * StartCompute, wait for the CDM interrupt, finalize, end, which writes
 * DONE_STAMP and raises event EV.
 *
 * The scheduler runs one job at a time, so this never overtakes a running
 * one. Returns the job's fence, signalled by agx_complete().
 */
struct dma_fence *agx_fw_run(struct agx_device *agx, u32 ctx, u64 args, u64 stream)
{
	struct dma_fence *fence;
	u32 n = agx->nr_cmds;
	u32 cmd = agx->slot[n % NR_SLOTS].cmd, evc = agx->slot[n % NR_SLOTS].evc;
	u32 useq = agx->slot[n % NR_SLOTS].useq;
	u32 scratch = agx->slot[n % NR_SLOTS].scratch;
	u32 fin = useq + 0x64 + 4, k;

	/* After a timeout the firmware may still own a job slot. */
	if (agx->wedged)
		return ERR_PTR(-EIO);
	for (k = AGX_RN_SETS; k < AGX_RN_SETS + AGX_CP_SETS; k++)
		if (!READ_ONCE(agx->fl[k].fence))
			break;
	if (WARN_ON(k == AGX_RN_SETS + AGX_CP_SETS))
		return ERR_PTR(-EBUSY);
	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	if (!fence)
		return ERR_PTR(-ENOMEM);

	memset(agx->buf + cmd, 0, 0x300);
	memset(agx->buf + evc, 0, 0x100);
	memset(agx->buf + useq, 0, 0x200);
	memset(agx->buf + scratch, 0, 0x100);
	put64(agx, scratch + 0x20, 1);			/* kick gate */

	/* StartCompute, 0x64 bytes */
	put32(agx, useq, 0x29);
	put64(agx, useq + 4, fw_va(cmd + 0x1c));
	put64(agx, useq + 0xc, fw_va(cmd + 0x70));
	put64(agx, useq + 0x14, fw_va(agx->stats_cp));
	put64(agx, useq + 0x1c, fw_va(agx->cpq.info));
	put32(agx, useq + 0x24, ctx);
	put32(agx, useq + 0x2c, ctx);
	put64(agx, useq + 0x3c, fw_va(cmd + 0x1fc));
	put64(agx, useq + 0x4c, fw_va(cmd + 0x2d8));
	put64(agx, useq + 0x5c, fw_va(scratch + 0x20));
	/* wait for the CDM interrupt */
	put32(agx, useq + 0x64, 0x41);
	/* finalize, 0x44 bytes */
	put32(agx, fin, 0x2a);
	put64(agx, fin + 4, fw_va(agx->stats_cp));
	put64(agx, fin + 0xc, fw_va(agx->cpq.info));
	put32(agx, fin + 0x14, ctx);
	put64(agx, fin + 0x18, fw_va(cmd + 0x1fc));
	put64(agx, fin + 0x28, fw_va(scratch + 8));
	put32(agx, fin + 0x30, 1);
	put32(agx, fin + 0x38, -(0x64 + 4));
	put64(agx, fin + 0x3c, fw_va(cmd + 0x2d8));
	/* end */
	put32(agx, fin + 0x44, 0x18 | 0x40 << 24);

	put32(agx, cmd, 3);
	put32(agx, cmd + 0x10, ctx);
	put64(agx, cmd + 0x14, fw_va(evc));
	/* event control: +0 points at the counter finalize bumps */
	put64(agx, evc, fw_va(scratch + 8));
	put64(agx, cmd + 0x70, args);
	put64(agx, cmd + 0x78, stream);
	put64(agx, cmd + 0x1f0, fw_va(useq));
	put32(agx, cmd + 0x1f8, fin + 0x48 - useq);
	/* completion stamp {target, ?, value, event} */
	put64(agx, cmd + 0x278, fw_va(scratch + 0x10));
	put32(agx, cmd + 0x288, DONE_STAMP);
	put32(agx, cmd + 0x28c, EV);

	dma_fence_init(fence, &agx_fence_ops, &agx->fence_lock, agx->fence_ctx,
		       ++agx->fence_seqno);
	agx->nr_cmds++;
	/*
	 * Two compute commands in its queue crash the firmware. The second
	 * waits here and goes in from agx_pending() as the first one ends,
	 * which saves the way through the scheduler.
	 */
	mutex_lock(&agx->q_lock);
	/* record k is free, so a command that waited for its job can go */
	if (agx->cp_pend) {
		agx_push(agx, &agx->cpq, agx->cp_pend);
		agx_kick(agx, &agx->cpq, CH_CP, EV);
		agx->cp_pend = 0;
	}
	agx_fly(agx, k, fence, scratch + 0x10, DONE_STAMP);
	if (READ_ONCE(agx->fl[k ^ 1].fence)) {
		agx->cp_pend = cmd;
		agx->cp_pend_fl = k;
	} else {
		agx_push(agx, &agx->cpq, cmd);
		agx_kick(agx, &agx->cpq, CH_CP, EV);
	}
	mutex_unlock(&agx->q_lock);
	return fence;
}

/*
 * Render: a TA (tiling) job on the TA queue, then a 3D (fragment) job on the
 * 3D queue behind a barrier on the TA's stamp. A render set is what one
 * render owns until its 3D job ends: a buffer manager (its heap is outside
 * the chunk) in the firmware slot of the set's number, and
 * tiling buffers sized for the largest target, in the chunk, which every
 * context maps at AGX_CHUNK_GVA. The TA and 3D register layouts follow Apple's
 * driver, the microsequence the firmware.
 */
#define RN_MAX		8192
/*
 * The tiling buffers fit 8192x4096 worth of macrotiles, in any shape. Twice
 * that (16384x4096, 8192x8192) wedges the firmware, so such jobs fail here.
 */
#define RN_BUDGET_W	8192
#define RN_BUDGET_H	4096
#define RN_BLOCKS	clamp(rn_blocks, 16U, 512U)	/* parameter heap, 128K blocks */
#define RN_MAX_BLOCKS	(4 * RN_BLOCKS)	/* list size; the heap grows up to it */
#define RN_ALLOC_BLOCKS	64		/* blocks per allocation, 8M */

static u64 gva(u32 o)
{
	return AGX_CHUNK_GVA + o;
}

struct rn_tiling {
	u32 tiles_x, tiles_y, tpm_x, tpm_y, tpm, rgn, rgn_pages, tpc_pages;
};

/*
 * G11 tiling parameters as Apple's driver computes them,
 * 32x32 pixel tiles: rgn is the region headers per layer in dwords (5 per
 * macrotile utile), rgn_pages and tpc_pages the region array and the TPC
 * per layer in 4K pages (0x50 and 0x80 bytes per macrotile utile).
 */
static void rn_tiling(u32 w, u32 h, u32 uw, u32 uh, struct rn_tiling *t)
{
	u32 upt = (32 / uw) * (32 / uh);

	t->tiles_x = DIV_ROUND_UP(w, 32);
	t->tiles_y = DIV_ROUND_UP(h, 32);
	t->tpm_x = ALIGN(DIV_ROUND_UP(t->tiles_x, 4), 4);
	t->tpm_y = ALIGN(DIV_ROUND_UP(t->tiles_y, 4), 4);
	t->tpm = t->tpm_x * t->tpm_y;
	t->rgn = 5 * t->tpm * upt / 4;
	t->rgn_pages = DIV_ROUND_UP(0x50 * t->tpm * upt, SZ_4K);
	t->tpc_pages = DIV_ROUND_UP(0x80 * t->tpm * upt, SZ_4K);
}

static int agx_render_set_init(struct agx_device *agx, struct agx_rn_set *rs)
{
	struct rn_tiling t;
	u32 bmd, bms, plist, blist, bctl, i;
	dma_addr_t pages;

	rn_tiling(RN_BUDGET_W, RN_BUDGET_H, 16, 16, &t);
	rs->tilemap = agx_alloc(agx, t.rgn_pages * SZ_4K, AGX_PAGE);
	rs->tpc = agx_alloc(agx, t.tpc_pages * SZ_4K, AGX_PAGE);
	rs->heapmeta = agx_alloc(agx, AGX_PAGE, AGX_PAGE);
	rs->pre = agx_alloc(agx, 3 * AGX_PAGE, AGX_PAGE);
	bmd = rs->bmd = agx_alloc_c(agx, 0x100, 0x100, CL_BUF);
	bms = rs->bms = agx_alloc_c(agx, 0x100, 0x100, CL_BUF);
	plist = agx_alloc(agx, RN_MAX_BLOCKS * 32 * 4, AGX_PAGE);
	blist = agx_alloc_c(agx, 0x20 * RN_MAX_BLOCKS, 0x100, CL_BUF);
	/*
	 * Not in the firmware's cached mapping: it polls +4 for blocks added
	 * while a job waits for memory.
	 */
	bctl = agx_alloc(agx, 0x40, 0x40);
	/* Out of chunk: agx_alloc() returned 0; do not write over RegionB. */
	if (agx->off > AGX_CHUNK_SIZE)
		return -ENOMEM;
	rs->blist = blist;
	rs->bctl = bctl;
	rs->blocks = RN_BLOCKS;

	/* 8M of heap is too much for the chunk; 1M ran out at 3000 draws */
	pages = 0;

	/*
	 * The firmware expands the block list into the page list: each 0x20
	 * byte entry is eight 16K chunks of a 128K block, PA >> 12.
	 */
	for (i = 0; i < RN_BLOCKS * 8; i++) {
		if (i % (RN_ALLOC_BLOCKS * 8) == 0 &&
		    !dmam_alloc_coherent(agx->dev,
					 min(RN_ALLOC_BLOCKS, RN_BLOCKS - i / 8) * SZ_128K,
					 &pages, GFP_KERNEL))
			return -ENOMEM;
		put32(agx, blist + i * 4,
		      pages / SZ_4K + (i % (RN_ALLOC_BLOCKS * 8)) * 4);
	}
	put32(agx, bctl, RN_BLOCKS);
	put32(agx, bctl + 4, RN_BLOCKS);

	/* Buffer manager descriptor: Asahi's BufferManagerInfo without unk_1c. */
	put32(agx, bmd + 0xc, -1);
	put64(agx, bmd + 0x1c, gva(plist));
	put32(agx, bmd + 0x24, RN_MAX_BLOCKS * 32 * 4);
	/* the block ring wraps at max_blocks, so it must exceed the count */
	put32(agx, bmd + 0x2c, RN_MAX_BLOCKS);
	put64(agx, bmd + 0x38, gva(blist));
	put64(agx, bmd + 0x40, fw_va(bctl));
	/* as Apple's G11 driver sets it: +0x48 -1, +0x58 the page size */
	put32(agx, bmd + 0x48, -1);
	put32(agx, bmd + 0x58, SZ_16K);
	put64(agx, bmd + 0x64, fw_va(agx_alloc(agx, 0x40, 0x40)));
	put32(agx, bmd + 0x7c, 1);
	put32(agx, bmd + 0x80, RN_MAX_BLOCKS * 32);
	put32(agx, bmd + 0x84, RN_MAX_BLOCKS * 32);

	/*
	 * Buffer manager slot 0, which is Asahi's Scene too: PM state buffers
	 * at +0xa0..+0xb0, stats at +0xbc (zeroed at every 3D retire).
	 */
	/* MTileArray, MList and VHeap table (the parameter scene allocations) */
	put64(agx, bms + 0xa0, gva(agx_alloc(agx, SZ_64K, AGX_PAGE)));
	put64(agx, bms + 0xa8, gva(agx_alloc(agx, SZ_64K, AGX_PAGE)));
	put64(agx, bms + 0xb0, gva(agx_alloc(agx, SZ_64K, AGX_PAGE)));
	put64(agx, bms + 0xbc, fw_va(agx_alloc(agx, 0x100, 0x40)));
	return 0;
}

/*
 * Append blocks to a set's heap. The firmware takes them when the block
 * control names more than it has, also for a TA unit it stopped.
 */
static u32 agx_heap_grow(struct agx_device *agx, struct agx_rn_set *rs, u32 want)
{
	u32 got = 0, n, i;
	dma_addr_t pages;

	/* the block ring wraps at max_blocks, so it must exceed the count */
	want = min(want, RN_MAX_BLOCKS - 1 - rs->blocks);
	while (got < want) {
		n = min(RN_ALLOC_BLOCKS, want - got);
		if (!dmam_alloc_coherent(agx->dev, n * SZ_128K, &pages,
					 GFP_KERNEL | __GFP_NOWARN))
			break;
		for (i = 0; i < n * 8; i++)
			put32(agx, rs->blist + (rs->blocks * 8 + i) * 4,
			      pages / SZ_4K + i * 4);
		rs->blocks += n;
		got += n;
	}
	if (got) {
		wmb();
		put32(agx, rs->bctl, rs->blocks);
		put32(agx, rs->bctl + 4, rs->blocks);
	}
	return got;
}

/* Device control 0xe: the answer to a grow request, with its cookie. */
static void agx_grow_ack(struct agx_device *agx, u32 e, bool grown)
{
	u32 st = agx->chan_state[CH_DEVCTRL], w, msg;

	mutex_lock(&agx->q_lock);
	w = get32(agx, st + 0x20);
	msg = agx->chan_ring[CH_DEVCTRL] + w * 0x30;
	memset(agx->buf + msg, 0, 0x30);
	put32(agx, msg, 0xe);
	put32(agx, msg + 4, grown);
	put32(agx, msg + 8, get32(agx, e + 8));
	put32(agx, msg + 0xc, get32(agx, e + 4));
	put32(agx, msg + 0x10, get32(agx, e + 0xc));
	put32(agx, msg + 0x14, get32(agx, e + 0x10));
	put64(agx, msg + 0x18, get_unaligned_le64(agx->buf + e + 0x14));
	put32(agx, st + 0x20, (w + 1) % RING_SIZE);
	agx_doorbell(agx, 0x11);
	mutex_unlock(&agx->q_lock);
}

/*
 * The firmware halted: on an MMU fault or a hung unit it
 * records the culprit in the fault info (+0 2 for a fault, 1 for a hang;
 * +0x34 the stage), sends event 4, counts the halt at status +0x10, sets
 * "halted" at +0x20 and waits for "resume" at +0x30. Then it resets the GPU,
 * drops the jobs in its units, clears the fault info and goes on with the
 * queues. The status block is G13's FwStatus, 0x10 further down.
 *
 * Every job in flight gets an error and is marked lost: the reset loses
 * them all, and agx_fw_timeout() fails those whose stamp never lands. The
 * render sets' buffers are set up again with the next job.
 */
static bool agx_recover(struct agx_device *agx, bool event);
static void agx_pending(struct agx_device *agx);

static bool agx_recover(struct agx_device *agx, bool event)
{
	u32 st = agx->fwst, fi = agx->fault_info, i, n = 0;
	u64 fs;

	mutex_lock(&agx->rec_lock);
	/* The event comes first, "halted" a moment later. */
	for (i = 0; event && i < 100 && !get32(agx, st + 0x20); i++)
		usleep_range(500, 1000);
	if (!get32(agx, st + 0x20) || agx->wedged) {
		mutex_unlock(&agx->rec_lock);
		return false;
	}
	fs = readq(agx->rgx + RGX_MMU_FAULT_STATUS);
	dev_err_ratelimited(agx->dev, "at halt: fault info %u %u %u %u, power cycle %u, idle switch %d\n",
		get32(agx, fi + 0x24), get32(agx, fi + 0x28), get32(agx, fi + 0x2c), get32(agx, fi + 0x30),
		idle_cycles, idle_on);
	if (!READ_ONCE(recover)) {
		dev_err_once(agx->dev, "firmware halted, agx.recover=0 leaves it so\n");
		mutex_unlock(&agx->rec_lock);
		return false;
	}
	/*
	 * Nothing may go into the queues until the reset is through: the
	 * dropped job's stamp comes before the firmware clears its unit
	 * tables, and a command pushed in between is lost. Taken before the
	 * jobs are marked, so that every job pushed into the halted firmware
	 * is marked lost.
	 */
	mutex_lock(&agx->q_lock);
	spin_lock_irq(&agx->fence_lock);
	for (i = 0; i < AGX_RN_SETS + AGX_CP_SETS; i++) {
		if (agx->fl[i].fence) {
			dma_fence_set_error(agx->fl[i].fence, -EIO);
			agx->fl[i].lost = true;
			n++;
		}
	}
	spin_unlock_irq(&agx->fence_lock);
	agx->faults++;
	agx->recovered = jiffies;
	dev_err_ratelimited(agx->dev,
		"GPU halt %u (%s, stage flags %u/%u/%u/%u), %u jobs lost; MMU fault %#llx: VA %#llx ctx %llu requester %llu %s; resuming\n",
		agx->faults, get32(agx, fi) == 2 ? "fault" : "hang",
		get32(agx, fi + 0x1c), get32(agx, fi + 0x24), get32(agx, fi + 0x2c),
		get32(agx, fi + 0x34), n, fs, (fs >> 24) & ~0x3fULL, (fs >> 16) & 0x3f,
		(fs >> 8) & 0xff, fs & BIT(4) ? "read" : "write");
	for (i = 0; i < AGX_RN_SETS; i++)
		agx->rn.set[i].inited = false;
	put32(agx, st + 0x20, 0);
	wmb();
	put32(agx, st + 0x30, 1);
	wmb();
	for (i = 0; i < 2000 && (get32(agx, st + 0x30) || get32(agx, fi)); i++)
		usleep_range(500, 1000);
	/* then the dropped compute job's stamp, and time to settle */
	for (n = 0; n < 100; n++) {
		u32 k, busy = 0;

		for (k = AGX_RN_SETS; k < AGX_RN_SETS + AGX_CP_SETS; k++)
			if (agx->fl[k].fence && !(agx->cp_pend && agx->cp_pend_fl == k) &&
			    get32(agx, agx->fl[k].stamp) != agx->fl[k].value)
				busy++;
		if (!busy)
			break;
		usleep_range(500, 1000);
	}
	msleep(min(READ_ONCE(recover_settle_ms), RECOVER_SETTLE_MAX_MS));
	mutex_unlock(&agx->q_lock);
	if (i == 2000)
		dev_err(agx->dev, "firmware did not finish the GPU reset\n");
	mutex_unlock(&agx->rec_lock);
	return true;
}

/*
 * Grow requests (event 7: vm slot, buffer slot, counter, TA unit, cookie):
 * a TA job ran out of heap and the firmware stopped its unit. More blocks and
 * the answer let it go on; the answer "not grown" asks for a partial render.
 */
static u32 agx_grow_requests(struct agx_device *agx)
{
	u32 st = agx->chan_state[CH_EVENT], w, e, n, got, handled = 0;
	bool fault = false;

	mutex_lock(&agx->grow_lock);
	w = get32(agx, st + 0x20);
	for (; w < 0x100 && agx->ev_seen != w; agx->ev_seen = (agx->ev_seen + 1) % 0x100) {
		e = agx->chan_ring[CH_EVENT] + agx->ev_seen * 0x38;
		/* event 4: the firmware halted on a fault or a hang */
		if (get32(agx, e) == 4)
			fault = true;
		if (get32(agx, e) != 7)
			continue;
		n = get32(agx, e + 8);
		got = 0;
		if (n < AGX_RN_SETS && READ_ONCE(heap_grow))
			got = agx_heap_grow(agx, &agx->rn.set[n],
					    max(RN_ALLOC_BLOCKS, agx->rn.set[n].blocks / 4));
		if (got)
			dev_info_ratelimited(agx->dev, "set %u: parameter heap grown to %u blocks\n",
					     n, agx->rn.set[n].blocks);
		else
			dev_warn_ratelimited(agx->dev, "set %u: parameter heap full\n", n);
		agx_grow_ack(agx, e, got);
		handled++;
	}
	mutex_unlock(&agx->grow_lock);
	if (fault)
		agx_recover(agx, true);
	return handled;
}

static int agx_render_init(struct agx_device *agx)
{
	int i, ret;

	for (i = 0; i < AGX_RN_CMDS; i++) {
		struct agx_rn_cmd *rc = &agx->rn.cmd[i];

		/*
		 * The firmware flushes its cache for a command's own structure
		 * when it takes it off the ring (0x5e0 bytes
		 * for a TA job, 0x940 for a 3D one), so those can sit in the
		 * cached part. Event control and microsequence stay outside.
		 */
		rc->ta = agx_alloc_c(agx, 0x600, 0x100, CL_CMD);
		rc->ta_x = agx_alloc_c(agx, 0x100, 0x100, CL_EVC);
		rc->ta_u = agx_alloc_c(agx, 0x200, 0x100, CL_USEQ);
		rc->frag = agx_alloc_c(agx, 0xa00, 0x100, CL_CMD);
		rc->frag_x = agx_alloc_c(agx, 0x100, 0x100, CL_EVC);
		rc->frag_u = agx_alloc_c(agx, 0x200, 0x100, CL_USEQ);
		rc->scratch = agx_alloc_c(agx, 0x100, 0x100, CL_SCRATCH);
		rc->init = agx_alloc_c(agx, 0x80, 0x80, CL_CMD);
		rc->barrier = agx_alloc_c(agx, 0x80, 0x80, CL_CMD);
	}
	for (i = 0; i < AGX_RN_SETS; i++) {
		agx->rn.set[i].stamps = agx_alloc(agx, 0x100, 0x100);
		ret = agx_render_set_init(agx, &agx->rn.set[i]);
		if (ret)
			return ret;
	}
	dev_info(agx->dev, "chunk: %#x of %#x used, cached classes %#x up to %#x\n", agx->off,
		 cached ? AGX_PRIV_OFF : AGX_CHUNK_SIZE, cached, agx->poff);
	return agx->off > AGX_CHUNK_SIZE ? -ENOMEM : 0;
}


int agx_fw_render_check(const struct drm_asahi_cmd_render *r)
{
	struct rn_tiling t, b;

	if (r->flags & ~(DRM_ASAHI_RENDER_PROCESS_EMPTY_TILES |
			 DRM_ASAHI_RENDER_NO_VERTEX_CLUSTERING |
			 DRM_ASAHI_RENDER_DBIAS_IS_INT))
		return -EINVAL;
	if (r->vertex_helper.binary || r->fragment_helper.binary || r->layers != 1 ||
	    !r->width_px || r->width_px > RN_MAX || !r->height_px ||
	    r->height_px > RN_MAX || !r->vdm_ctrl_stream_base)
		return -EINVAL;
	if ((r->utile_width_px != 16 && r->utile_width_px != 32) ||
	    (r->utile_height_px != 16 && r->utile_height_px != 32) ||
	    (r->samples != 1 && r->samples != 2 && r->samples != 4))
		return -EINVAL;
	rn_tiling(r->width_px, r->height_px, r->utile_width_px, r->utile_height_px, &t);
	rn_tiling(RN_BUDGET_W, RN_BUDGET_H, 16, 16, &b);
	if (t.rgn_pages > b.rgn_pages || t.tpc_pages > b.tpc_pages)
		return -EINVAL;
	return 0;
}

static u32 rn_stats(struct agx_device *agx, u32 off)
{
	return fw_off(get_unaligned_le64(agx->buf + agx->B + off));
}

/* TA command, 0x5e0, and its microsequence: StartTA, wait, FinalizeTA, end. */
static void rn_ta(struct agx_device *agx, struct agx_rn_set *rs,
		  struct agx_rn_cmd *rc, u32 ctx, const struct drm_asahi_cmd_render *r,
		  const struct rn_tiling *t, u64 utile)
{
	u32 cmd = rc->ta, evc = rc->ta_x, useq = rc->ta_u;
	u32 sc = rc->scratch, bmd = rs->bmd, bms = rs->bms;
	u32 stats = rn_stats(agx, 0x170) + 4, fin = useq + 0x88, i, n = rs - agx->rn.set;
	const u64 r64[] = {
		0x200, 0x1e3ce5081e3ce508, gva(rs->tilemap), gva(rs->tpc), utile,
		r->ppp_multisamplectl, gva(rs->heapmeta),
		gva(rs->pre), gva(rs->pre + AGX_PAGE), 1,
		gva(rs->pre + 2 * AGX_PAGE), r->vdm_ctrl_stream_base, 0,
	};
	const u32 r32[] = {
		t->rgn_pages | 0x20000, 0x88, r->ppp_ctrl | 2,
		(r->width_px - 1) | (r->height_px - 1) << 16,
		(t->tiles_y - 1) << 12 | (t->tiles_x - 1),
		3 * t->tpm_x | 2 * t->tpm_x << 9 | t->tpm_x << 18,
		3 * t->tpm_y | 2 * t->tpm_y << 9 | t->tpm_y << 18,
		t->tpm, t->tpc_pages, 0x100, 0x8000,
	};

	memset(agx->buf + cmd, 0, 0x600);
	memset(agx->buf + evc, 0, 0x100);
	memset(agx->buf + useq, 0, 0x200);
	for (i = 0; i < ARRAY_SIZE(r64); i++)
		put64(agx, cmd + 0x40 + 8 * i, r64[i]);
	for (i = 0; i < ARRAY_SIZE(r32); i++)
		put32(agx, cmd + 0x3c4 + 4 * i, r32[i]);

	put32(agx, cmd, 0);			/* TA */
	put32(agx, cmd + 0xc, ctx);
	put64(agx, cmd + 0x14, fw_va(evc));
	put32(agx, cmd + 0x1c, rs - agx->rn.set);	/* buffer manager slot */
	put64(agx, cmd + 0x24, fw_va(bmd));
	put64(agx, cmd + 0x2c, fw_va(bms));
	put64(agx, evc, fw_va(sc + 8));
	/* stamp record {target, ?, value, event}, retired by the firmware */
	put64(agx, cmd + 0x560, fw_va(rs->stamps));
	put64(agx, cmd + 0x568, fw_va(rs->stamps));
	put32(agx, cmd + 0x570, rs->ta_stamp);
	*(u8 *)(agx->buf + cmd + 0x574) = (EV_TA + n);
	put32(agx, cmd + 0x580, (EV_TA + n));

	/* StartTA, 0x84 bytes */
	put32(agx, useq, 0x22);
	put64(agx, useq + 0x4, fw_va(cmd + 0x3c4));
	put64(agx, useq + 0xc, fw_va(cmd + 0x40));
	put64(agx, useq + 0x14, fw_va(bmd));
	put64(agx, useq + 0x1c, fw_va(bms));
	put64(agx, useq + 0x24, fw_va(stats));
	put64(agx, useq + 0x2c, fw_va(agx->taq.info));
	put32(agx, useq + 0x34, ctx);
	put32(agx, useq + 0x3c, ctx);
	put32(agx, useq + 0x40, rs - agx->rn.set);	/* buffer manager slot */
	put64(agx, useq + 0x54, fw_va(cmd + 0x488));
	put64(agx, useq + 0x5c, fw_va(cmd + 0x58c));
	put32(agx, useq + 0x6c, EV_TA + n);
	put64(agx, useq + 0x78, fw_va(sc + 0x20));	/* kick gate */
	/* wait for the TA interrupt */
	put32(agx, useq + 0x84, 0x40001);
	/* FinalizeTA, 0x54 bytes */
	put32(agx, fin, 0x23);
	put64(agx, fin + 0x4, fw_va(bms));
	put64(agx, fin + 0xc, fw_va(bmd));
	put64(agx, fin + 0x14, fw_va(stats));
	put64(agx, fin + 0x1c, fw_va(agx->taq.info));
	put32(agx, fin + 0x24, ctx);
	put64(agx, fin + 0x2c, fw_va(cmd + 0x488));
	put32(agx, fin + 0x38, EV_TA + n);
	/*
	 * The event control counter: the firmware unlinks the event control
	 * from the queue's list once it equals evc+0xc (1 after job start)
	 * and only then may the structures be reused.
	 */
	put64(agx, fin + 0x3c, fw_va(sc + 8));
	put32(agx, fin + 0x44, 1);
	put32(agx, fin + 0x4c, -(0x84 + 4));
	/* end */
	put32(agx, fin + 0x54, 0x18 | 0x40 << 24);
	put64(agx, cmd + 0x474, fw_va(useq));
	put32(agx, cmd + 0x47c, fin + 0x58 - useq);
	/*
	 * The render's 3D job, by event slot and stamp value (Asahi's
	 * fragment_stamp_slot/value): a TA job that fills the heap marks that
	 * job for a partial render.
	 */
	put32(agx, cmd + 0x480, EV_3D + n);
	put32(agx, cmd + 0x550, !!READ_ONCE(sync_grow));
	put32(agx, cmd + 0x484, rs->frag_stamp);
}

/* 3D command, 0x940: Start3D, wait, Finalize3D, end. */
static void rn_frag(struct agx_device *agx, struct agx_rn_set *rs,
		    struct agx_rn_cmd *rc, u32 ctx, const struct drm_asahi_cmd_render *r,
		    const struct rn_tiling *t, u64 utile)
{
	u32 cmd = rc->frag, evc = rc->frag_x, useq = rc->frag_u;
	u32 sc = rc->scratch, bms = rs->bms;
	u32 stats = rn_stats(agx, 0x178) + 8, fin = useq + 0xa8, i, n = rs - agx->rn.set;
	u32 tib = DIV_ROUND_UP(r->utile_width_px * r->utile_height_px * r->samples *
			       r->sample_size_B, 2048);
	const u64 r64[] = {
		utile, r->bg.rsrc_spec, r->bg.usc, r->ppp_multisamplectl,
		r->isp_scissor_base, r->isp_dbias_base, 0,
		/* G13 AuxFBInfo: isp_ctl, 0, width, height */
		0xc000 | (r->flags & DRM_ASAHI_RENDER_DBIAS_IS_INT),
		(u64)r->height_px << 32 | r->width_px, 0,
		r->isp_zls_pixels, r->isp_oclqry_base & ~0xfULL, r->zls_ctrl,
		r->depth.base, r->depth.base, r->stencil.base, r->stencil.base,
		r->depth.stride, r->depth.stride, r->stencil.stride, r->stencil.stride,
		r->depth.comp_base, r->depth.comp_stride,
		r->depth.comp_base, r->depth.comp_stride,
		r->stencil.comp_base, r->stencil.comp_stride,
		r->stencil.comp_base, r->stencil.comp_stride,
		gva(rs->tilemap), gva(rs->heapmeta),
		/* region headers in dwords, region size in pages */
		t->rgn | (u64)t->rgn_pages << 32,
		0x280 | (r->flags & DRM_ASAHI_RENDER_PROCESS_EMPTY_TILES ? 0x10000 : 0), 0,
	};
	const u32 r32[] = {
		r->eot.rsrc_spec, r->eot.usc, 0, 0, r->isp_merge_upper_x,
		r->isp_merge_upper_y, 0, 0,
		/* utiles per macrotile, G13 JobParameters2 +0x20 */
		t->tpm_y * 32 / r->utile_height_px | t->tpm_x * 32 / r->utile_width_px << 16,
		tib, r->isp_bgobjdepth, r->isp_bgobjvals,
		/* constants as Apple's driver writes them */
		0x1f, 0, 0, 1, 0,
	};

	memset(agx->buf + cmd, 0, 0xa00);
	memset(agx->buf + evc, 0, 0x100);
	memset(agx->buf + useq, 0, 0x200);
	for (i = 0; i < ARRAY_SIZE(r64); i++)
		put64(agx, cmd + 0x80 + 8 * i, r64[i]);
	for (i = 0; i < ARRAY_SIZE(r32); i++)
		put32(agx, cmd + 0x3c8 + 4 * i, r32[i]);

	put32(agx, cmd, 1);			/* 3D */
	put32(agx, cmd + 0xc, ctx);
	put64(agx, cmd + 0x20, fw_va(evc));
	put64(agx, cmd + 0x28, fw_va(rs->bmd));
	put64(agx, cmd + 0x30, fw_va(bms));	/* scene, read on retire */
	put64(agx, evc, fw_va(sc + 0x48));
	put64(agx, cmd + 0x8c4, fw_va(rs->stamps + 0x40));
	put64(agx, cmd + 0x8cc, fw_va(rs->stamps + 0x40));
	put32(agx, cmd + 0x8d4, rs->frag_stamp);
	*(u8 *)(agx->buf + cmd + 0x8d8) = (EV_3D + n);
	put32(agx, cmd + 0x8e4, (EV_3D + n));

	/* Start3D, 0xa4 bytes */
	put32(agx, useq, 0x24);
	put64(agx, useq + 0x4, fw_va(cmd + 0x3c8));
	put64(agx, useq + 0xc, fw_va(cmd + 0x80));
	put64(agx, useq + 0x14, fw_va(bms));
	put64(agx, useq + 0x1c, fw_va(stats));
	put64(agx, useq + 0x24, fw_va(cmd + 0x888));
	put64(agx, useq + 0x2c, fw_va(cmd + 0x88c));
	put64(agx, useq + 0x34, fw_va(cmd + 0x8b8));
	put64(agx, useq + 0x3c, fw_va(agx->fragq.info));
	put64(agx, useq + 0x44, fw_va(cmd));
	put32(agx, useq + 0x4c, ctx);
	put32(agx, useq + 0x54, ctx);
	put32(agx, useq + 0x58, rs - agx->rn.set);	/* buffer manager slot */
	put64(agx, useq + 0x6c, fw_va(cmd + 0x770));
	put64(agx, useq + 0x74, fw_va(cmd + 0x8f0));
	put32(agx, useq + 0x90, (EV_3D + n));
	put64(agx, useq + 0x9c, fw_va(sc + 0x60));	/* kick gate */
	/* wait for the 3D interrupt */
	put32(agx, useq + 0xa4, 0x401);
	/* Finalize3D, 0x7c bytes */
	put32(agx, fin, 0x25);
	put32(agx, fin + 0x4, (EV_3D + n));
	put64(agx, fin + 0xc, fw_va(sc + 0x48));	/* event control counter */
	put32(agx, fin + 0x14, 1);
	put64(agx, fin + 0x1c, fw_va(bms));
	put64(agx, fin + 0x24, fw_va(sc + 0x80));
	put64(agx, fin + 0x2c, 1);
	put64(agx, fin + 0x34, fw_va(stats));
	put64(agx, fin + 0x3c, fw_va(cmd + 0x8b8));
	put64(agx, fin + 0x44, fw_va(cmd + 0x888));
	put64(agx, fin + 0x4c, fw_va(agx->fragq.info));
	put64(agx, fin + 0x54, fw_va(cmd));
	put32(agx, fin + 0x5c, ctx);
	put64(agx, fin + 0x64, fw_va(cmd + 0x770));
	put32(agx, fin + 0x78, -(0xa4 + 4));
	/* end */
	put32(agx, fin + 0x7c, 0x18 | 0x40 << 24);
	put64(agx, cmd + 0x14, fw_va(useq));
	put32(agx, cmd + 0x1c, fin + 0x80 - useq);
}

/*
 * Must a render's TA job wait for the older render of its own context?
 * pipe_same 1: always. 2: only while a TLB flush is pending for the context
 * (agx_fw_flush_tlb(): the driver's generation is ahead of the firmware's).
 * The firmware flushes as it starts the context's next job, and a job of the
 * same context that is running then reads through a context that is being
 * reloaded.
 */
static bool agx_same_ctx_waits(struct agx_device *agx, u32 ctx)
{
	u32 m = READ_ONCE(pipe_same);

	if (m == 2)
		return get32(agx, agx->gen + ctx * 4) != get32(agx, agx->gen_fw + ctx * 4);
	return m;
}

/*
 * Push what the renders in flight still have to queue, the older render
 * first. Two renders are never in the same stage: the sets' TA jobs would
 * run at once on the two TA units, where a real page's job never ended, and
 * the 3D jobs must stay in order. The firmware did not release two barriers
 * in a row, so the other set is waited for here: a TA job goes in once the
 * render before it has finished its own, the 3D job (behind the barrier on
 * its TA job) once that render is done. Called with q_lock held, from
 * agx_fw_render() and after every event.
 */
static void agx_pending(struct agx_device *agx)
{
	u32 k, first = agx->fl[0].seq > agx->fl[1].seq;

	if (agx->cp_pend && !READ_ONCE(agx->fl[agx->cp_pend_fl ^ 1].fence)) {
		agx_push(agx, &agx->cpq, agx->cp_pend);
		agx_kick(agx, &agx->cpq, CH_CP, EV);
		agx->cp_pend = 0;
	}
	for (k = 0; k < AGX_RN_SETS; k++) {
		u32 n = k ^ first;
		struct agx_rn_set *rs = &agx->rn.set[n], *o = &agx->rn.set[n ^ 1];
		bool older = READ_ONCE(agx->fl[n ^ 1].fence) && agx->fl[n ^ 1].seq < agx->fl[n].seq;

		bool o_ta = older && !o->pend_ta && (s32)(get32(agx, o->stamps) - o->ta_stamp) >= 0;
		u32 gap = min(READ_ONCE(pipe_gap_us), PIPE_GAP_MAX_US);
		s64 since;

		if (!READ_ONCE(agx->fl[n].fence))
			rs->pend_ta = rs->pend_frag = false;
		if (o_ta && !o->ta_seen) {
			o->ta_seen = true;
			o->ta_done = ktime_get();
		}
		if (rs->pend_ta && o_ta && gap && o->ctx == rs->ctx) {
			since = ktime_us_delta(ktime_get(), o->ta_done);
			if (since < gap) {
				hrtimer_start(&agx->gap_timer, us_to_ktime(gap - since),
					      HRTIMER_MODE_REL);
				o_ta = false;
			}
		}
		if (rs->pend_ta &&
		    (!older || (o_ta &&
				!(o->ctx == rs->ctx && agx_same_ctx_waits(agx, rs->ctx))))) {
			rs->pend_ta = false;
			if (rs->pend_init)
				agx_push(agx, &agx->taq, rs->pend_rc->init);
			agx_push(agx, &agx->taq, rs->pend_rc->ta);
			agx_kick(agx, &agx->taq, CH_TA, EV_TA + n);
		}
		if (rs->pend_frag && !rs->pend_ta && !older) {
			rs->pend_frag = false;
			agx_push(agx, &agx->fragq, rs->pend_rc->barrier);
			agx_push(agx, &agx->fragq, rs->pend_rc->frag);
			agx_kick(agx, &agx->fragq, CH_3D, EV_3D + n);
		}
	}
}

static void agx_gap_work(struct work_struct *w)
{
	struct agx_device *agx = container_of(w, struct agx_device, gap_work);

	mutex_lock(&agx->q_lock);
	agx_pending(agx);
	mutex_unlock(&agx->q_lock);
}

static enum hrtimer_restart agx_gap_timer(struct hrtimer *t)
{
	struct agx_device *agx = container_of(t, struct agx_device, gap_timer);

	queue_work(system_highpri_wq, &agx->gap_work);
	return HRTIMER_NORESTART;
}

/*
 * Queue the TA job behind an InitBuffer, and the 3D job behind a barrier on
 * the TA's stamp, which the firmware resolves itself.
 */
struct dma_fence *agx_fw_render(struct agx_device *agx, u32 ctx,
				const struct drm_asahi_cmd_render *r)
{
	struct agx_rn_set *rs;
	struct agx_rn_cmd *rc;
	struct dma_fence *fence;
	struct rn_tiling t;
	u32 sc, init, bar, n;
	u64 utile = (r->utile_width_px / 16) << 12 | (r->utile_height_px / 16) << 14 |
		    ilog2(r->samples);

	if (agx->wedged)
		return ERR_PTR(-EIO);
	/* The scheduler's credits leave a set free, see agx_fw_credits(). */
	for (n = 0; n < AGX_RN_SETS; n++)
		if (!READ_ONCE(agx->fl[n].fence))
			break;
	if (WARN_ON(n == AGX_RN_SETS))
		return ERR_PTR(-EBUSY);
	mutex_lock(&agx->q_lock);
	rs = &agx->rn.set[n];
	rc = &agx->rn.cmd[agx->rn.seq++ % AGX_RN_CMDS];
	sc = rc->scratch;
	init = rc->init;
	bar = rc->barrier;
	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	if (!fence) {
		mutex_unlock(&agx->q_lock);
		return ERR_PTR(-ENOMEM);
	}

	rn_tiling(r->width_px, r->height_px, r->utile_width_px, r->utile_height_px, &t);
	rs->ta_stamp += STAMP_STEP;
	rs->frag_stamp += STAMP_STEP;
	memset(agx->buf + sc, 0, 0x100);
	put64(agx, sc + 0x20, 1);
	put64(agx, sc + 0x60, 1);
	if (READ_ONCE(ctr_fix))
		put32(agx, rs->bmd, get32(agx, rs->bmd + 0x14) + (READ_ONCE(ctr_fix) == 2));
	rn_ta(agx, rs, rc, ctx, r, &t, utile);
	rn_frag(agx, rs, rc, ctx, r, &t, utile);

	dma_fence_init(fence, &agx_fence_ops, &agx->fence_lock, agx->fence_ctx,
		       ++agx->fence_seqno);
	agx_fly(agx, n, fence, rs->stamps + 0x40, rs->frag_stamp);

	/*
	 * InitBuffer {6, ctx, slot, start, flag, descriptor, stamp} before every
	 * TA job.
	 */
	memset(agx->buf + init, 0, 0x40);
	put32(agx, init, 6);
	put32(agx, init + 4, ctx);
	put32(agx, init + 8, n);
	put64(agx, init + 0x14, fw_va(rs->bmd));
	put32(agx, init + 0x1c, rs->ta_stamp);
	/*
	 * Barrier {4, u64 stamp, target, event slot waited on, this queue's next
	 * stamp, uuid, type}: the stamp's bits 14:8 pick the job slot on each
	 * side. Type 0 links the jobs in the firmware's DAG,
	 * which never released the 3D job. Other types have the scheduler poll
	 * the stamp before starting the job, see RegionC +0x8970.
	 */
	memset(agx->buf + bar, 0, 0x40);
	put32(agx, bar, 4);
	put64(agx, bar + 0x4, fw_va(rs->stamps));
	put32(agx, bar + 0xc, rs->ta_stamp);
	put32(agx, bar + 0x10, EV_TA + n);
	put32(agx, bar + 0x14, rs->frag_stamp);
	put32(agx, bar + 0x1c, 1);

	rs->pend_init = init_every || !rs->inited;
	rs->inited = true;
	rs->pend_rc = rc;
	rs->ctx = ctx;
	rs->ta_seen = false;
	rs->pend_ta = rs->pend_frag = true;
	agx_pending(agx);
	mutex_unlock(&agx->q_lock);
	return fence;
}

/*
 * Signal the fences of the jobs whose stamps have landed, the older render
 * first.
 */
static bool agx_complete(struct agx_device *agx)
{
	struct dma_fence *done[AGX_RN_SETS + AGX_CP_SETS];
	unsigned long flags;
	u32 i, k, n = 0, first = 0, cfirst = 0;

	spin_lock_irqsave(&agx->fence_lock, flags);
	if (agx->fl[0].fence && agx->fl[1].fence && agx->fl[0].seq > agx->fl[1].seq)
		first = 1;
	if (agx->fl[AGX_RN_SETS].fence && agx->fl[AGX_RN_SETS + 1].fence &&
	    agx->fl[AGX_RN_SETS].seq > agx->fl[AGX_RN_SETS + 1].seq)
		cfirst = 1;
	for (k = 0; k < AGX_RN_SETS + AGX_CP_SETS; k++) {
		struct agx_flight *f;
		u32 v;

		i = k < AGX_RN_SETS ? k ^ first : AGX_RN_SETS + ((k - AGX_RN_SETS) ^ cfirst);
		f = &agx->fl[i];
		if (!f->fence)
			continue;
		v = READ_ONCE(*(u32 *)(agx->buf + f->stamp));
		if (i < AGX_RN_SETS ? (s32)(v - f->value) < 0 : v != f->value)
			continue;
		dma_rmb();
		if (f->ts_end)
			WRITE_ONCE(*f->ts_end, ktime_get_ns());
		/*
		 * Free the record first: the signal frees a scheduler credit,
		 * and agx_fw_render() looks for a free set without this lock.
		 */
		done[n] = f->fence;
		WRITE_ONCE(f->fence, NULL);
		f->ts_end = NULL;
		dma_fence_signal_locked(done[n++]);
	}
	spin_unlock_irqrestore(&agx->fence_lock, flags);
	for (i = 0; i < n; i++)
		dma_fence_put(done[i]);
	return n;
}

/*
 * The oldest job timed out. The firmware cannot be reset, so unless a job
 * finished unnoticed this fails every job in flight and every later one.
 */
/*
 * The last firmware trace entries other than the power thread's, which
 * otherwise overwrite a hang's trail in seconds. Entries are {5, u64 ts,
 * 4 x u64 args, code | thread << 24, arg}, 0x38 bytes, 0x200 of them.
 */
static void agx_dump_trace(struct agx_device *agx)
{
	u32 w = get32(agx, agx->chan_state[CH_KTRACE] + 0x20), i, n = 0;

	for (i = 1; i < 0x200 && n < 24; i++) {
		u32 e = agx->chan_ring[CH_KTRACE] + (w + 0x200 - i) % 0x200 * 0x38;
		u32 code = get32(agx, e + 0x2c);

		/* skip the power thread and the main loop's idle entries */
		if (get32(agx, e) != 5 || code >> 24 == 3 ||
		    (code >> 24 == 1 && ((code & 0xfffffe) == 0x100 ||
					 (code & 0xfffffe) == 0x104 ||
					 (code & 0xffffff) == 0x106 ||
					 (code & 0xffffff) == 0x112 ||
					 (code & 0xffffff) == 0x11a)))
			continue;
		dev_err(agx->dev, "trace %#x thr %u: %llx %llx %llx %llx\n",
			code & 0xffffff, code >> 24,
			get_unaligned_le64(agx->buf + e + 0xc),
			get_unaligned_le64(agx->buf + e + 0x14),
			get_unaligned_le64(agx->buf + e + 0x1c),
			get_unaligned_le64(agx->buf + e + 0x24));
		n++;
	}
}

/* Is a job in flight that a firmware reset dropped (agx_recover())? */
static bool agx_any_lost(struct agx_device *agx)
{
	bool lost = false;
	u32 i;

	spin_lock_irq(&agx->fence_lock);
	for (i = 0; i < AGX_RN_SETS + AGX_CP_SETS; i++)
		lost |= agx->fl[i].fence && agx->fl[i].lost;
	spin_unlock_irq(&agx->fence_lock);
	return lost;
}

void agx_fw_timeout(struct agx_device *agx)
{
	struct dma_fence *fence;
	u64 st;
	u32 i;

	if (agx_complete(agx)) {
		dev_warn(agx->dev, "job finished without an event\n");
		return;
	}
	/*
	 * Halted without an event seen, or a job the reset lost without a
	 * stamp: wait for the firmware, then fail the jobs that were in flight
	 * at the halt without giving up the GPU. Jobs started after the reset
	 * are left alone: the firmware may still be running them, and failing
	 * them would hand their memory back while the GPU uses it.
	 */
	if (agx_recover(agx, false) || agx_any_lost(agx)) {
		u32 fi = agx->fault_info, st = agx->fwst, left = 0, k;

		for (i = 0; i < 200 && (get32(agx, st + 0x30) || get32(agx, fi)); i++)
			msleep(10);
		/* the dropped jobs' stamps, and the commands that waited for them */
		for (k = 0; k < 100; k++) {
			agx_complete(agx);
			mutex_lock(&agx->q_lock);
			agx_pending(agx);
			mutex_unlock(&agx->q_lock);
			if (!agx_any_lost(agx))
				return;
			msleep(10);
		}
		for (i = 0; i < AGX_RN_SETS + AGX_CP_SETS; i++)
			if (agx->fl[i].fence)
				dev_warn(agx->dev, "flight %u: stamp %#x, wants %#x, seq %llu; cp held %#x for %u, faults %u, fw halts %u, info %x\n",
					 i, get32(agx, agx->fl[i].stamp), agx->fl[i].value,
					 agx->fl[i].seq, agx->cp_pend, agx->cp_pend_fl, agx->faults,
					 get32(agx, st + 0x10), get32(agx, fi));
		agx_dump_trace(agx);
		mutex_lock(&agx->q_lock);
		if (agx->cp_pend && agx->fl[agx->cp_pend_fl].lost)
			agx->cp_pend = 0;
		for (i = 0; i < AGX_RN_SETS; i++)
			if (agx->fl[i].lost)
				agx->rn.set[i].pend_ta = agx->rn.set[i].pend_frag = false;
		mutex_unlock(&agx->q_lock);
		for (i = 0; i < AGX_RN_SETS + AGX_CP_SETS; i++) {
			spin_lock_irq(&agx->fence_lock);
			fence = agx->fl[i].lost ? agx->fl[i].fence : NULL;
			if (fence) {
				agx->fl[i].fence = NULL;
				agx->fl[i].ts_end = NULL;
				dma_fence_set_error(fence, -EIO);
				dma_fence_signal_locked(fence);
				left++;
			}
			spin_unlock_irq(&agx->fence_lock);
			if (fence)
				dma_fence_put(fence);
		}
		dev_warn(agx->dev, "after a GPU reset: %u jobs without a stamp failed, firmware %s\n",
			 left, get32(agx, st + 0x30) || get32(agx, fi) ? "still resetting" : "running");
		if (!(get32(agx, st + 0x30) || get32(agx, fi))) {
			mutex_lock(&agx->q_lock);
			agx_pending(agx);
			mutex_unlock(&agx->q_lock);
			return;
		}
	}
	/*
	 * A TA job that ran out of heap: the firmware keeps the unit stopped
	 * until the block control names more blocks.
	 */
	for (i = 0; i < AGX_RN_SETS; i++) {
		struct agx_rn_set *rs = &agx->rn.set[i];
		u32 k, got;

		if (!agx->fl[i].fence || (s32)(get32(agx, rs->stamps) - rs->ta_stamp) >= 0)
			continue;
		dev_warn(agx->dev,
			 "set %u: TA stalled, heap %u blocks (fw %u, pages %u), counters %u/%u, ctl %u/%u, rgx 0x14648 %#x\n",
			 i, rs->blocks, get32(agx, rs->bmd + 0x30), get32(agx, rs->bmd + 0x28),
			 get32(agx, rs->bmd), get32(agx, rs->bmd + 0x14),
			 get32(agx, rs->bctl), get32(agx, rs->bctl + 4),
			 readl(agx->rgx + 0x14648));
		{
			u32 st = agx->chan_state[CH_EVENT], w = get32(agx, st + 0x20);

			for (k = 3; k >= 1; k--) {
				u32 e = agx->chan_ring[CH_EVENT] + (w + 0x100 - k) % 0x100 * 0x38;

				dev_warn(agx->dev, "event[-%u]: %x %x %x %x %x %llx\n", k,
					 get32(agx, e), get32(agx, e + 4), get32(agx, e + 8),
					 get32(agx, e + 0xc), get32(agx, e + 0x10),
					 get_unaligned_le64(agx->buf + e + 0x14));
			}
		}
		got = agx_grow_requests(agx);
		if (!got && READ_ONCE(stall_fix)) {
			put32(agx, rs->bmd, get32(agx, rs->bmd + 0x14));
			dev_warn(agx->dev, "set %u: counters levelled at %u\n", i, get32(agx, rs->bmd));
		}
		for (k = 0; got && k < 30; k++) {
			msleep(10);
			if ((s32)(get32(agx, rs->stamps) - rs->ta_stamp) >= 0) {
				agx_complete(agx);
				return;
			}
		}
	}
	st = readq(agx->rgx + RGX_MMU_FAULT_STATUS);
	dev_err(agx->dev,
		"job timed out, GPU wedged; MMU fault %#llx: VA %#llx ctx %llu requester %llu %s type %llu\n",
		st, (st >> 24) & ~0x3fULL, (st >> 16) & 0x3f, (st >> 8) & 0xff,
		st & BIT(4) ? "read" : "write", (st >> 1) & 7);
	/*
	 * Interrupt status and the TA units' memory handshake: the firmware
	 * pauses a unit that ran out of heap pages (0x14ce0), then resumes it
	 * with new blocks (0x14ce8) or after a partial render (0x14cd8).
	 */
	{
		static const u32 regs[] = {
			0x10a08, 0x10a10, 0x14648, 0x146a8, 0x146b8, 0x14cd8, 0x14ce0,
			0x14ce8, 0x19000, 0x19028,
		};

		for (i = 0; i < ARRAY_SIZE(regs); i++)
			dev_err(agx->dev, "rgx %#x = %#x\n", regs[i], readl(agx->rgx + regs[i]));
	}
	for (i = 0; i < AGX_RN_SETS; i++)
		dev_err(agx->dev, "set %u: ta %#x of %#x, 3d %#x of %#x, in flight %d\n", i,
			get32(agx, agx->rn.set[i].stamps), agx->rn.set[i].ta_stamp,
			get32(agx, agx->rn.set[i].stamps + 0x40), agx->rn.set[i].frag_stamp,
			!!agx->fl[i].fence);
	dev_err(agx->dev, "status: halts %u halted %u resume %u; fault info %x %x %x .. %x %x %x %x %x %x %x; cp held %#x\n",
		get32(agx, agx->fwst + 0x10), get32(agx, agx->fwst + 0x20),
		get32(agx, agx->fwst + 0x30), get32(agx, agx->fault_info),
		get32(agx, agx->fault_info + 4), get32(agx, agx->fault_info + 8),
		get32(agx, agx->fault_info + 0x18), get32(agx, agx->fault_info + 0x1c),
		get32(agx, agx->fault_info + 0x20), get32(agx, agx->fault_info + 0x24),
		get32(agx, agx->fault_info + 0x28), get32(agx, agx->fault_info + 0x2c),
		get32(agx, agx->fault_info + 0x34), agx->cp_pend);
	agx_dump_trace(agx);
	agx->wedged = true;
	for (i = 0; i < AGX_RN_SETS + AGX_CP_SETS; i++) {
		spin_lock_irq(&agx->fence_lock);
		fence = agx->fl[i].fence;
		agx->fl[i].fence = NULL;
		agx->fl[i].ts_end = NULL;
		if (fence) {
			dma_fence_set_error(fence, -ETIMEDOUT);
			dma_fence_signal_locked(fence);
		}
		spin_unlock_irq(&agx->fence_lock);
		if (fence)
			dma_fence_put(fence);
	}
}

static int agx_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct agx_device *agx = cookie;
	int i;

	/* Address 0 asks the host to pick one. */
	if (!bfr->iova) {
		bfr->buffer = dmam_alloc_coherent(agx->dev, bfr->size, &bfr->iova,
						  GFP_KERNEL);
		return bfr->buffer ? 0 : -ENOMEM;
	}

	for (i = 0; i < agx->nsegs; i++) {
		u64 iova = le64_to_cpu(agx->segs[i].iova);
		u32 size = le32_to_cpu(agx->segs[i].size);

		u64 phys = le64_to_cpu(agx->segs[i].phys);

		/* the G11G firmware (J417) names its buffers by physical address */
		if (bfr->iova >= phys && bfr->iova + bfr->size <= phys + size) {
			bfr->buffer = devm_memremap(agx->dev, bfr->iova, bfr->size,
						    MEMREMAP_WB);
			return PTR_ERR_OR_ZERO(bfr->buffer);
		}
		if (bfr->iova < iova || bfr->iova + bfr->size > iova + size)
			continue;

		bfr->buffer = devm_memremap(agx->dev, phys + bfr->iova - iova,
					    bfr->size, MEMREMAP_WB);
		return PTR_ERR_OR_ZERO(bfr->buffer);
	}

	dev_warn(agx->dev, "refusing buffer of %#zx bytes at %pad\n", bfr->size,
		 &bfr->iova);
	return -ENOMEM;
}

/*
 * devm frees and unmaps the buffers with the device. Without this rtkit
 * would dma_free_coherent() them itself.
 */
static void agx_shmem_destroy(void *cookie, struct apple_rtkit_shmem *bfr)
{
}

static void agx_recv(void *cookie, u8 ep, u64 msg)
{
	struct agx_device *agx = cookie;

	/* 0x42 only says "check the channels"; a job's end is one reason. */
	if (msg == MSG_CHECK && READ_ONCE(agx->ready)) {
		agx_grow_requests(agx);
		agx_drain(agx);
		agx_complete(agx);
		mutex_lock(&agx->q_lock);
		agx_pending(agx);
		mutex_unlock(&agx->q_lock);
	} else if (msg != MSG_CHECK)
		dev_info(agx->dev, "ep %#x: %#018llx\n", ep, msg);
}

static void agx_crashed(void *cookie, const void *log, size_t size)
{
	struct agx_device *agx = cookie;

	dev_err(agx->dev, "firmware crashed\n");
}

const struct apple_rtkit_ops agx_rtk_ops = {
	.crashed = agx_crashed,
	.recv_message = agx_recv,
	.shmem_setup = agx_shmem_setup,
	.shmem_destroy = agx_shmem_destroy,
};

/*
 * Boot the firmware, hand it the init block and bring the GPU up. The
 * firmware cannot be restarted, so this runs once per boot.
 */
/*
 * A12Z: load the GPU firmware without iBoot (no ticket, RUN542).
 *
 * iBoot loads gfxf only with an APTicket that lists it. What it does then:
 * copies __TEXT and __DATA to DRAM, writes the __DATA physical address into
 * the __TEXT word at 0x423c, fills the patchbay in __DATA (stack guard,
 * SoC and revision, the ASC bases, DEVf), adds segment-ranges to the ADT
 * and sets the 64 bit boot register (ADT gfx-asc reg[1], 0x206050000) to
 * the __TEXT physical address with bit 0, which locks it; before that it
 * sets the ASC memory window. The firmware starts with its MMU off at that
 * address. This does the same from the plain Mach-O of armfw_g11g (20G81),
 * __DATA 16 KiB behind __TEXT. All wrapper writes must be non-posted.
 */
#define AGX_FW_NAME		"apple/agx-g11g-20G81.bin"
#define AGX_FW_DATA_WORD	0x423c
#define AGX_BOOT_LOCK		BIT_ULL(0)

static const u8 *agx_fw_seg(const struct firmware *fw, const char *name,
			    u64 *vm, u64 *vmsize, u64 *filesize)
{
	u32 ncmds, i, off = 32;

	if (fw->size < 32 || get_unaligned_le32(fw->data) != 0xfeedfacf)
		return NULL;
	ncmds = get_unaligned_le32(fw->data + 16);
	for (i = 0; i < ncmds && off + 72 <= fw->size; i++) {
		u32 cmd = get_unaligned_le32(fw->data + off);
		u32 len = get_unaligned_le32(fw->data + off + 4);
		u64 fileoff;

		if (len < 8 || off + len > fw->size)
			return NULL;
		if (cmd == 0x19 && !strncmp(fw->data + off + 8, name, 16)) {
			*vm = get_unaligned_le64(fw->data + off + 24);
			*vmsize = get_unaligned_le64(fw->data + off + 32);
			fileoff = get_unaligned_le64(fw->data + off + 40);
			*filesize = get_unaligned_le64(fw->data + off + 48);
			if (*filesize > *vmsize || fileoff > fw->size ||
			    *filesize > fw->size - fileoff)
				return NULL;
			return fw->data + fileoff;
		}
		off += len;
	}
	return NULL;
}

struct agx_patch {
	const char *key;
	u32 size;
	u64 val;
	bool random;
};

static int agx_patchbay(struct device *dev, u8 *data, size_t len,
			const struct agx_patch *p, int n)
{
	static const u8 first[8] = { 'G', 'K', 'T', 'S', 8, 0, 0, 0 };
	size_t off, start;
	int i, done = 0;

	for (start = 0; start + sizeof(first) <= len; start += 4)
		if (!memcmp(data + start, first, sizeof(first)))
			break;
	if (start + sizeof(first) > len)
		return dev_err_probe(dev, -EINVAL, "firmware has no patchbay\n");
	for (off = start; off + 8 <= len;) {
		u32 size = get_unaligned_le32(data + off + 4);
		u8 key[4];

		for (i = 0; i < 4; i++)
			key[i] = data[off + 3 - i];
		if (!size || size > 256 || off + 8 + size > len ||
		    key[0] < 0x20 || key[0] > 0x7e || key[3] < 0x20 || key[3] > 0x7e)
			break;
		for (i = 0; i < n; i++) {
			u64 v = p[i].val;

			if (memcmp(key, p[i].key, 4) || size != p[i].size)
				continue;
			if (p[i].random) {
				get_random_bytes(&v, sizeof(v));
				/* low byte 0 as in iBoot's value; bit 8 keeps it nonzero */
				v = (v & ~0xffULL) | BIT_ULL(8);
			}
			memcpy(data + off + 8, &v, size);
			done++;
		}
		off += 8 + size;
	}
	if (done != n)
		return dev_err_probe(dev, -EINVAL, "patchbay: %d of %d entries found\n", done, n);
	return 0;
}

/*
 * The ASC memory window iBoot sets before the boot address (iBSS
 * 11881.140.96; values read back in RUN542): r1 = __TEXT, r2 = the gap up
 * to __DATA, each as first and last 4 KiB page, 64 bit stores, then the
 * permissions (0x53: r1 only) and bit 0 of +0x38, which locks it until
 * reset. Locked already: leave it if r1 matches.
 */
static int agx_window(struct device *dev, void __iomem *w, u64 text, u64 text_end, u64 data)
{
	if (readq(w + 0x38) & BIT(0)) {
		if (readq(w + 0x10) != text)
			return dev_err_probe(dev, -EBUSY, "ASC window locked at %#llx\n",
					     readq(w + 0x10));
		return 0;
	}
	writeq(text, w + 0x10);
	writeq(text_end - SZ_4K, w + 0x18);
	writeq(text_end, w + 0x20);
	writeq(data - SZ_4K, w + 0x28);
	writeq(0x53, w + 0x30);
	writeq(1, w + 0x38);
	return 0;
}

/*
 * The segment list of a firmware this driver loaded. Kept past a failed
 * probe like the pages: once the boot register is locked, a later probe
 * can only use what was loaded then.
 */
static struct asc_segment *agx_loaded_segs;

const struct asc_segment *agx_fw_loaded_segs(void)
{
	return agx_loaded_segs;
}

int agx_fw_load(struct agx_device *agx, void __iomem *boot, void __iomem *window,
		phys_addr_t asc_base)
{
	struct device *dev = agx->dev;
	const struct firmware *fw;
	u64 tvm, tsize, tfile, dvm, dsize, dfile, text_len, total;
	struct asc_segment *segs;
	phys_addr_t phys, data_phys;
	struct page *pages;
	const u8 *text, *data;
	dma_addr_t tmp;
	u8 *p;
	int ret;

	ret = request_firmware(&fw, AGX_FW_NAME, dev);
	if (ret)
		return dev_err_probe(dev, ret, "firmware not preloaded and no %s\n", AGX_FW_NAME);
	ret = -EINVAL;
	text = agx_fw_seg(fw, "__TEXT", &tvm, &tsize, &tfile);
	data = agx_fw_seg(fw, "__DATA", &dvm, &dsize, &dfile);
	if (!text || !data || tvm || tfile < AGX_FW_DATA_WORD + 8 ||
	    get_unaligned_le64(text + AGX_FW_DATA_WORD) || dvm != ALIGN(tsize, SZ_16K)) {
		dev_err(dev, "%s: not the expected Mach-O\n", AGX_FW_NAME);
		goto out;
	}
	text_len = ALIGN(tsize, SZ_16K);
	/* a 16 KiB gap after __TEXT, window r2, as iBoot leaves it */
	total = text_len + SZ_16K + ALIGN(dsize, SZ_16K);

	ret = -ENOMEM;
	/*
	 * The pages stay with the firmware until reboot; they are not reserved
	 * memory, so a kexec'd kernel must not be used while the GPU runs.
	 */
	pages = alloc_pages(GFP_KERNEL | __GFP_ZERO, get_order(total));
	if (!pages)
		goto out;
	phys = page_to_phys(pages);
	data_phys = phys + text_len + SZ_16K;
	p = page_address(pages);
	memcpy(p, text, tfile);
	memcpy(p + text_len + SZ_16K, data, dfile);
	put_unaligned_le64(data_phys, p + AGX_FW_DATA_WORD);
	{
		/* the values iBoot writes on J417 (RUN542) */
		const struct agx_patch patches[] = {
			{ "STKG", 8, 0, true },
			{ "SOC_", 4, 0x8027 },
			{ "SOCR", 4, 1 },
			{ "CpAd", 8, asc_base - 0x400000 },
			{ "WrAd", 8, asc_base },
			{ "DEVf", 1, 1 },
		};

		ret = agx_patchbay(dev, p + text_len + SZ_16K, dfile, patches, ARRAY_SIZE(patches));
		if (ret)
			goto out_free;
	}
	/* clean and invalidate: the driver reads __DATA back through the linear map */
	tmp = dma_map_page(dev, pages, 0, total, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(dev, tmp)) {
		ret = -ENOMEM;
		goto out_free;
	}
	dma_unmap_page(dev, tmp, total, DMA_BIDIRECTIONAL);

	/* what iBoot puts in the ADT's segment-ranges; the driver finds buffers by it */
	ret = -ENOMEM;
	segs = kcalloc(2, sizeof(*segs), GFP_KERNEL);
	if (!segs)
		goto out_free;
	segs[0].phys = cpu_to_le64(phys);
	segs[0].iova = cpu_to_le64(0);
	segs[0].remap = cpu_to_le64(phys);
	segs[0].size = cpu_to_le32(tsize);
	segs[0].flags = cpu_to_le32(1);
	segs[1].phys = cpu_to_le64(data_phys);
	segs[1].iova = cpu_to_le64(dvm);
	segs[1].remap = cpu_to_le64(data_phys);
	segs[1].size = cpu_to_le32(dsize);
	segs[1].flags = cpu_to_le32(0);

	/*
	 * As iBoot (iBSS 11881.140.96): after the GFX domain is on, wait for
	 * fender +0x1018 bits 4:0 to clear, then store addr | 1 with the upper
	 * bits 0. Writing back the 0x0102 the register reads in bits 63:48
	 * hangs the AP (RUN542). The register keeps bits 35:11.
	 */
	{
		/* non-posted, as all SoC MMIO here: posted writes hang the AP */
		void __iomem *fender = ioremap_np(agx->fender + 0x1000, 0x100);
		u32 st = 0;

		if (!fender) {
			ret = -ENOMEM;
			goto out_segs;
		}
		ret = readl_poll_timeout(fender + 0x18, st, !(st & 0x1f), 10, 100000);
		iounmap(fender);
		if (ret) {
			dev_err(dev, "fender not ready (%#x)\n", st);
			goto out_segs;
		}
	}
	ret = agx_window(dev, window, phys, phys + text_len, data_phys);
	if (ret)
		goto out_segs;
	writeq(phys | AGX_BOOT_LOCK, boot);
	if ((readq(boot) & (GENMASK_ULL(35, 11) | AGX_BOOT_LOCK)) != (phys | AGX_BOOT_LOCK)) {
		dev_err(dev, "boot address did not stick (%#llx)\n", readq(boot));
		ret = -EIO;
		goto out_segs;
	}
	agx_loaded_segs = segs;
	agx->segs = segs;
	agx->nsegs = 2;
	dev_info(dev, "loaded %s: __TEXT %#llx bytes at %pa, __DATA %#llx at %pa\n",
		 AGX_FW_NAME, tsize, &phys, dsize, &data_phys);
	ret = 0;
	goto out;
out_segs:
	kfree(segs);
out_free:
	__free_pages(pages, get_order(total));
out:
	release_firmware(fw);
	return ret;
}

int agx_fw_init(struct agx_device *agx, void __iomem *asc)
{
	struct device *dev = agx->dev;
	dma_addr_t init_pa, table_pa;
	void *init, *table, *buf;
	u32 v;
	int i, ret;

	spin_lock_init(&agx->fence_lock);
	agx->fence_ctx = dma_fence_context_alloc(1);
	agx->rtk = devm_apple_rtkit_init(dev, agx, NULL, 0, &agx_rtk_ops);
	if (IS_ERR(agx->rtk))
		return dev_err_probe(dev, PTR_ERR(agx->rtk), "RTKit init failed\n");

	dev_info(dev, "step: ASC cpu control reads %#x, setting RUN\n",
		 readl(asc + ASC_CPU_CONTROL));
	msleep(300);
	writel(ASC_CPU_CONTROL_RUN, asc + ASC_CPU_CONTROL);
	dev_info(dev, "step: RUN set, RTKit boot\n");
	msleep(300);

	ret = apple_rtkit_boot(agx->rtk);
	if (ret)
		return dev_err_probe(dev, ret, "firmware did not boot\n");
	dev_info(dev, "step: RTKit booted, starting endpoints\n");
	msleep(300);
	ret = apple_rtkit_start_ep(agx->rtk, EP_MSGS);
	if (!ret)
		ret = apple_rtkit_start_ep(agx->rtk, EP_INTS);
	if (ret)
		return dev_err_probe(dev, ret, "endpoints did not start\n");
	msleep(500);
	dev_info(dev, "step: endpoints up, building init block\n");
	msleep(300);

	/*
	 * Not device managed: once the firmware and agx_recv() may see these,
	 * they must outlive a failed probe (the RTKit instance is torn down
	 * after devm memory allocated later, and the firmware keeps running).
	 * They are only freed here, before anyone knows them.
	 */
	init = dma_alloc_coherent(dev, SZ_16K, &init_pa, GFP_KERNEL);
	table = dma_alloc_coherent(dev, SZ_16K, &table_pa, GFP_KERNEL);
	buf = dma_alloc_coherent(dev, AGX_CHUNK_SIZE, &agx->pa, GFP_KERNEL);
	if (!init || !table || !buf) {
		if (init)
			dma_free_coherent(dev, SZ_16K, init, init_pa);
		if (table)
			dma_free_coherent(dev, SZ_16K, table, table_pa);
		if (buf)
			dma_free_coherent(dev, AGX_CHUNK_SIZE, buf, agx->pa);
		return -ENOMEM;
	}
	agx->buf = buf;
	mutex_init(&agx->q_lock);
	mutex_init(&agx->grow_lock);
	mutex_init(&agx->rec_lock);
	agx_gap_init(agx);
	mutex_init(&agx->dep_lock);
	agx_build(agx, init, table, table_pa);
	ret = agx_vm_map_chunk(agx);
	if (ret)
		return ret;
	wmb();
	WRITE_ONCE(agx->ready, true);
	if (stop_before_init) {
		dev_info(dev, "stopping before the init block (agx.stop_before_init), its memory stays allocated\n");
		return -ECANCELED;
	}
	dev_info(dev, "step: sending init block\n");
	msleep(300);

	apple_rtkit_send_message(agx->rtk, EP_MSGS, MSG_INIT | init_pa, NULL, false);
	ret = readx_poll_timeout(READ_ONCE, *(u32 *)(buf + agx->C + 0xb198), v, v,
				 10000, 2000000);
	if (ret && !(cached & CL_C))
		return dev_err_probe(dev, ret, "firmware did not take the init block\n");
	dev_info(dev, "step: init block taken, device control\n");
	msleep(300);

	/*
	 * Device control type 0x1b only stores its argument, but it also
	 * brings the GPU up, which sets up the scheduler state jobs need and
	 * loads every context's page catalogue.
	 */
	put32(agx, agx->chan_ring[CH_DEVCTRL], 0x1b);
	put64(agx, agx->chan_ring[CH_DEVCTRL] + 4, 0x1122334455667788);
	put32(agx, agx->chan_state[CH_DEVCTRL] + 0x20, 1);
	agx_doorbell(agx, 0x11);
	ret = readx_poll_timeout(READ_ONCE, *(u32 *)(buf + agx->chan_state[CH_DEVCTRL]), v,
				 v == 1, 10000, 3000000);
	if (ret)
		return dev_err_probe(dev, ret, "device control message not taken\n");
	msleep(1000);

	agx_queue(agx, &agx->cpq, 1);
	agx_queue(agx, &agx->taq, 1);
	agx_queue(agx, &agx->fragq, 0);
	for (i = 0; i < NR_SLOTS; i++) {
		agx->slot[i].cmd = agx_alloc_c(agx, 0x300, 0x100, CL_CMD);
		agx->slot[i].evc = agx_alloc_c(agx, 0x100, 0x100, CL_EVC);
		agx->slot[i].useq = agx_alloc_c(agx, 0x200, 0x100, CL_USEQ);
		agx->slot[i].scratch = agx_alloc_c(agx, 0x100, 0x100, CL_SCRATCH);
	}
	ret = agx_render_init(agx);
	if (ret)
		return ret;
	dev_info(dev, "firmware up, chunk at %pad\n", &agx->pa);
	return 0;
}

/*
 * After a page table change. The firmware compares each context's
 * generation with its own copy (RegionB+0x1b0) before the context's next
 * job, flushes the TLB if they differ and copies ours over; bits 31:22 ask
 * for the full flush. Starting from its copy keeps them different however
 * many changes come before that job.
 */
void agx_fw_flush_tlb(struct agx_device *agx, u32 ctx)
{
	wmb();
	WRITE_ONCE(*(u32 *)(agx->buf + agx->gen + ctx * 4),
		   READ_ONCE(*(u32 *)(agx->buf + agx->gen_fw + ctx * 4)) + BIT(22));
}

/*
 * After pages were added where nothing was mapped. The firmware's flush
 * has three kinds, by the highest field of the generation
 * that differs from its copy: bits 31:22 the whole context, 21:12 and 11:0
 * less. The whole-context kind, asked for while a render of that context is
 * running, makes that render draw garbage (smeared texture coordinates in
 * browser video frames), so ask only for the level that changed:
 * 1 a page catalogue entry, 2 a page directory entry, 3 page table entries.
 * agx.flush_levels=0: always the whole context, as before.
 */
unsigned int agx_flush_levels;
module_param_named(flush_levels, agx_flush_levels, uint, 0444);

void agx_fw_flush_tlb_level(struct agx_device *agx, u32 ctx, int level)
{
	u32 *gen = agx->buf + agx->gen + ctx * 4;
	u32 fw = READ_ONCE(*(u32 *)(agx->buf + agx->gen_fw + ctx * 4));
	u32 cur = READ_ONCE(*gen), shift = level == 2 ? 12 : 0;
	u32 mask = (level == 2 ? 0x3ff : 0xfff) << shift, f;

	if (level <= 1 || !READ_ONCE(agx_flush_levels)) {
		agx_fw_flush_tlb(agx, ctx);
		return;
	}
	/* a pending flush of a higher level covers this one */
	if ((cur ^ fw) & (~0U << (level == 2 ? 22 : 12)))
		return;
	f = (cur & mask) + (1 << shift);
	if (!((f ^ fw) & mask))
		f += 1 << shift;
	wmb();
	WRITE_ONCE(*gen, (cur & ~mask) | (f & mask));
}

void agx_gap_init(struct agx_device *agx)
{
	INIT_WORK(&agx->gap_work, agx_gap_work);
	hrtimer_setup(&agx->gap_timer, agx_gap_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
}

/* The device the module parameter callbacks and the idle work act on, or NULL */
void agx_fw_set_instance(struct agx_device *agx)
{
	WRITE_ONCE(pstate_agx, agx);
}

/*
 * System sleep, with the scheduler stopped: no delayed push and no idle
 * message while the system sleeps. The firmware may power the GPU down once
 * the jobs still in flight are done (a TA job that finishes still kicks the
 * 3D job of its render); waits up to 100 ms for that, else the GPU stays on.
 */
void agx_fw_suspend(struct agx_device *agx)
{
	bool want = READ_ONCE(idle_off), done = false;
	int i;

	cancel_delayed_work_sync(&idle_off_dwork);
	for (i = 0; ; i++) {
		mutex_lock(&agx->q_lock);
		idle_susp = true;
		if (want && !agx->wedged)
			done = agx_idle_off(agx);
		mutex_unlock(&agx->q_lock);
		if (!want || done || agx->wedged || i == 20)
			break;
		msleep(5);
	}
	if (want && done)
		dev_dbg(agx->dev, "suspend: GPU may power down (%d waits)\n", i);
	else if (want)
		dev_info(agx->dev, "suspend: GPU busy or wedged, it stays on in the sleep\n");
	/* armed by a kick between the cancel and idle_susp */
	cancel_delayed_work_sync(&idle_off_dwork);
	hrtimer_cancel(&agx->gap_timer);
	cancel_work_sync(&agx->gap_work);
}

void agx_fw_resume(struct agx_device *agx)
{
	mutex_lock(&agx->q_lock);
	idle_susp = false;
	mutex_unlock(&agx->q_lock);
	/* a render held back by pipe_gap_us is pushed by agx_pending() */
	if (READ_ONCE(pipe_gap_us))
		queue_work(system_highpri_wq, &agx->gap_work);
	if (READ_ONCE(idle_off))
		mod_delayed_work(system_wq, &idle_off_dwork,
				 msecs_to_jiffies(READ_ONCE(idle_hold_ms)));
}
