// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * DRM driver for the Apple A12 GPU (AGX G11P). It speaks the
 * Asahi uAPI (include/uapi/drm/asahi_drm.h) where the hardware allows:
 *
 *  - USC addresses are relative to AGX_USC_BASE, which the firmware loads
 *    for every context, so queues must use it as usc_exec_base.
 *  - No helper programs, or layered or very large renders yet.
 *    Sampler heaps are accepted and ignored. Timestamps are the CPU's
 *    ktime in ns as the job starts and as its fence signals.
 *  - Each compute or render command is one scheduler job. Every queue is an entity
 *    on the one scheduler. A compute job runs alone; with agx.pipeline=2 two
 *    renders are in the firmware at once, their TA and 3D jobs each in
 *    order. In-syncs gate the first, out-syncs get the
 *    last one's fence.
 *
 * Copyright (c) 2026 kiki <kieran@lavato.net>
 */

#include <linux/dma-fence-array.h>
#include <drm/asahi_drm.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_syncobj.h>
#include <drm/gpu_scheduler.h>
#include <linux/delay.h>
#include <linux/dma-fence-chain.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/xarray.h>

#include "agx.h"

#define MAX_COMMANDS	64
#define MAX_SYNCS	64
#define JOB_TIMEOUT_MS	5000

struct agx_queue {
	struct agx_vm *vm;
	struct drm_sched_entity entity;
};

/* A timestamp target, mapped from submit until the job is freed. */
struct agx_ts {
	struct drm_gem_object *obj;
	struct iosys_map map;
	u32 offset;
};

struct agx_job {
	struct drm_sched_job base;
	struct agx_vm *vm;
	u64 stream;
	struct drm_asahi_cmd_render *render;	/* or a compute stream */
	struct agx_ts ts[2];			/* start, end */
};

#define to_job(j) container_of(j, struct agx_job, base)

struct agx_file {
	struct xarray vms;
	struct xarray queues;
	struct xarray objects;	/* GEM objects bound for timestamps */
	struct mutex lock;	/* VMs against the queues that use them */
};

/* Waits up to the timeout for the queue's jobs, then drops the rest. */
static void agx_queue_free(struct agx_queue *q)
{
	drm_sched_entity_destroy(&q->entity);
	agx_vm_put(q->vm);
	kfree(q);
}

static int agx_open(struct drm_device *drm, struct drm_file *file)
{
	struct agx_file *af = kzalloc(sizeof(*af), GFP_KERNEL);

	if (!af)
		return -ENOMEM;
	xa_init_flags(&af->vms, XA_FLAGS_ALLOC1);
	xa_init_flags(&af->queues, XA_FLAGS_ALLOC1);
	xa_init_flags(&af->objects, XA_FLAGS_ALLOC1);
	mutex_init(&af->lock);
	file->driver_priv = af;
	return 0;
}

static void agx_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct agx_file *af = file->driver_priv;
	struct drm_gem_object *obj;
	struct agx_queue *q;
	struct agx_vm *vm;
	unsigned long id;

	xa_for_each(&af->objects, id, obj)
		drm_gem_object_put(obj);
	xa_for_each(&af->queues, id, q)
		agx_queue_free(q);
	xa_for_each(&af->vms, id, vm)
		agx_vm_put(vm);
	xa_destroy(&af->objects);
	xa_destroy(&af->queues);
	xa_destroy(&af->vms);
	kfree(af);
}

static int agx_get_params(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_get_params *args = data;
	struct drm_asahi_params_global p = {
		.gpu_generation = 11,
		.gpu_variant = 'P',
		.gpu_revision = 0x11,
		.chip_id = 0x8020,
		.num_dies = 1,
		.num_clusters_total = 1,
		.num_cores_per_cluster = 8,
		.max_frequency_khz = 1098000,
		.core_masks = { 0xff },
		.vm_start = AGX_VM_START,
		.vm_end = AGX_VM_END,
		.vm_kernel_min_size = AGX_PAGE,
		.max_commands_per_submission = MAX_COMMANDS,
		.command_timestamp_frequency_hz = 1000000000,
	};

	if (args->param_group || args->pad)
		return -EINVAL;
	if (copy_to_user(u64_to_user_ptr(args->pointer), &p, min_t(u64, args->size, sizeof(p))))
		return -EFAULT;
	return 0;
}

static int agx_get_time(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_get_time *args = data;

	if (args->flags)
		return -EINVAL;
	args->gpu_timestamp = ktime_get_ns();
	return 0;
}

static int agx_vm_create_ioctl(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_vm_create *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_vm *vm;
	int ret;

	if (args->pad)
		return -EINVAL;
	vm = agx_vm_create(to_agx(drm), args->kernel_start, args->kernel_end);
	if (IS_ERR(vm))
		return PTR_ERR(vm);
	ret = xa_alloc(&af->vms, &args->vm_id, vm, xa_limit_32b, GFP_KERNEL);
	if (ret)
		agx_vm_put(vm);
	return ret;
}

/* Queues and jobs keep their own references. */
static int agx_vm_destroy_ioctl(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_vm_destroy *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_vm *vm;

	if (args->pad)
		return -EINVAL;
	mutex_lock(&af->lock);
	vm = xa_erase(&af->vms, args->vm_id);
	mutex_unlock(&af->lock);
	if (!vm)
		return -ENOENT;
	agx_vm_put(vm);
	return 0;
}

static int agx_vm_bind_ioctl(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_vm_bind *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_vm *vm;
	u32 i;
	int ret = 0;

	if (args->pad || args->stride < sizeof(struct drm_asahi_gem_bind_op) ||
	    args->num_binds > 256)
		return -EINVAL;

	mutex_lock(&af->lock);
	vm = xa_load(&af->vms, args->vm_id);
	if (!vm) {
		ret = -ENOENT;
		goto out;
	}
	for (i = 0; i < args->num_binds && !ret; i++) {
		struct drm_asahi_gem_bind_op op;
		struct drm_gem_object *obj;

		if (copy_from_user(&op, u64_to_user_ptr(args->userptr + (u64)i * args->stride),
				   sizeof(op))) {
			ret = -EFAULT;
			break;
		}
		if (op.flags & ~(DRM_ASAHI_BIND_UNBIND | DRM_ASAHI_BIND_READ |
				 DRM_ASAHI_BIND_WRITE | DRM_ASAHI_BIND_SINGLE_PAGE)) {
			ret = -EINVAL;
			break;
		}
		if (op.flags & DRM_ASAHI_BIND_UNBIND) {
			ret = agx_vm_unbind(vm, op.addr, op.range);
			continue;
		}
		if (!(op.flags & DRM_ASAHI_BIND_READ)) {
			ret = -EINVAL;
			break;
		}
		obj = drm_gem_object_lookup(file, op.handle);
		if (!obj) {
			ret = -ENOENT;
			break;
		}
		ret = agx_vm_bind(vm, obj, op.offset, op.range, op.addr,
				  op.flags & DRM_ASAHI_BIND_WRITE,
				  op.flags & DRM_ASAHI_BIND_SINGLE_PAGE);
		drm_gem_object_put(obj);
	}
out:
	mutex_unlock(&af->lock);
	return ret;
}

static int agx_gem_bind_object(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_gem_bind_object *args = data;
	struct agx_file *af = file->driver_priv;
	struct drm_gem_object *obj;
	int ret;

	if (args->vm_id || args->pad)
		return -EINVAL;
	switch (args->op) {
	case DRM_ASAHI_BIND_OBJECT_OP_BIND:
		if (args->flags != DRM_ASAHI_BIND_OBJECT_USAGE_TIMESTAMPS)
			return -EINVAL;
		obj = drm_gem_object_lookup(file, args->handle);
		if (!obj)
			return -ENOENT;
		if (args->offset >= obj->size || args->range > obj->size - args->offset) {
			drm_gem_object_put(obj);
			return -EINVAL;
		}
		ret = xa_alloc(&af->objects, &args->object_handle, obj, xa_limit_32b, GFP_KERNEL);
		if (ret)
			drm_gem_object_put(obj);
		return ret;
	case DRM_ASAHI_BIND_OBJECT_OP_UNBIND:
		obj = xa_erase(&af->objects, args->object_handle);
		if (!obj)
			return -ENOENT;
		drm_gem_object_put(obj);
		return 0;
	default:
		return -EINVAL;
	}
}

static void agx_gem_close(struct drm_gem_object *obj, struct drm_file *file)
{
	struct agx_file *af = file->driver_priv;
	struct agx_vm *vm;
	unsigned long id;

	mutex_lock(&af->lock);
	xa_for_each(&af->vms, id, vm)
		agx_vm_unmap_object(vm, obj);
	mutex_unlock(&af->lock);
}

static const struct drm_gem_object_funcs agx_gem_funcs = {
	.free = drm_gem_shmem_object_free,
	.close = agx_gem_close,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

/* The GPU does not snoop, so CPU mappings are always write-combined. */
static struct drm_gem_object *agx_gem_create_object(struct drm_device *drm, size_t size)
{
	struct drm_gem_shmem_object *shmem = kzalloc(sizeof(*shmem), GFP_KERNEL);

	if (!shmem)
		return ERR_PTR(-ENOMEM);
	shmem->base.funcs = &agx_gem_funcs;
	shmem->map_wc = true;
	return &shmem->base;
}

static int agx_gem_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_gem_create *args = data;
	struct drm_gem_shmem_object *shmem;
	int ret;

	if (args->pad || !args->size ||
	    (args->flags & ~(DRM_ASAHI_GEM_WRITEBACK | DRM_ASAHI_GEM_VM_PRIVATE)))
		return -EINVAL;

	shmem = drm_gem_shmem_create(drm, round_up(args->size, AGX_PAGE));
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);
	/*
	 * WRITEBACK is only a performance hint. Pin and map the pages now: that
	 * cleans the cache lines left by zeroing them, which would otherwise
	 * land on top of whatever userspace writes before the first bind.
	 */
	ret = PTR_ERR_OR_ZERO(drm_gem_shmem_get_pages_sgt(shmem));
	if (!ret)
		ret = drm_gem_handle_create(file, &shmem->base, &args->handle);
	drm_gem_object_put(&shmem->base);
	return ret;
}

static int agx_gem_mmap_offset(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_gem_mmap_offset *args = data;
	struct drm_gem_object *obj;
	int ret;

	if (args->flags)
		return -EINVAL;
	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;
	ret = drm_gem_create_mmap_offset(obj);
	if (!ret)
		args->offset = drm_vma_node_offset_addr(&obj->vma_node);
	drm_gem_object_put(obj);
	return ret;
}

static int agx_queue_create(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_queue_create *args = data;
	struct agx_file *af = file->driver_priv;
	struct drm_gpu_scheduler *sched = &to_agx(drm)->sched;
	struct agx_queue *q;
	int ret;

	if (args->flags || args->priority > DRM_ASAHI_PRIORITY_MEDIUM ||
	    args->usc_exec_base != AGX_USC_BASE)
		return -EINVAL;

	q = kzalloc(sizeof(*q), GFP_KERNEL);
	if (!q)
		return -ENOMEM;
	ret = drm_sched_entity_init(&q->entity, DRM_SCHED_PRIORITY_NORMAL, &sched, 1, NULL);
	if (ret) {
		kfree(q);
		return ret;
	}
	mutex_lock(&af->lock);
	q->vm = xa_load(&af->vms, args->vm_id);
	if (q->vm)
		agx_vm_get(q->vm);
	ret = q->vm ? xa_alloc(&af->queues, &args->queue_id, q, xa_limit_32b, GFP_KERNEL) : -ENOENT;
	mutex_unlock(&af->lock);
	if (ret) {
		drm_sched_entity_destroy(&q->entity);
		if (q->vm)
			agx_vm_put(q->vm);
		kfree(q);
	}
	return ret;
}

static int agx_queue_destroy(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_queue_destroy *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_queue *q;

	if (args->pad)
		return -EINVAL;
	mutex_lock(&af->lock);
	q = xa_erase(&af->queues, args->queue_id);
	mutex_unlock(&af->lock);
	if (!q)
		return -ENOENT;
	agx_queue_free(q);
	return 0;
}

/*
 * Check the command buffer and collect its commands: compute streams, or
 * render commands, which point into cmdbuf. Attachment commands are only
 * hints and are skipped. Returns the number of commands.
 */
static int agx_walk(const u8 *cmdbuf, u32 size, u64 *streams,
		    const struct drm_asahi_cmd_render **renders,
		    struct drm_asahi_timestamps *ts)
{
	u32 o = 0, n = 0;

	while (o < size) {
		struct drm_asahi_cmd_header h;
		struct drm_asahi_cmd_compute c = {};

		if (size - o < sizeof(h))
			return -EINVAL;
		memcpy(&h, cmdbuf + o, sizeof(h));
		o += sizeof(h);
		if (h.size > size - o)
			return -EINVAL;

		switch (h.cmd_type) {
		case DRM_ASAHI_CMD_COMPUTE:
			memcpy(&c, cmdbuf + o, min_t(u32, h.size, sizeof(c)));
			if (c.flags || c.helper.binary || !c.cdm_ctrl_stream_base)
				return -EINVAL;
			if (n == MAX_COMMANDS)
				return -EINVAL;
			ts[n] = c.ts;
			streams[n++] = c.cdm_ctrl_stream_base;
			break;
		case DRM_ASAHI_CMD_RENDER:
			if (h.size != sizeof(**renders) || n == MAX_COMMANDS ||
			    agx_fw_render_check((const void *)(cmdbuf + o)))
				return -EINVAL;
			renders[n] = (const void *)(cmdbuf + o);
			ts[n].start = renders[n]->ts_vtx.start.handle ?
				      renders[n]->ts_vtx.start : renders[n]->ts_frag.start;
			ts[n].end = renders[n]->ts_frag.end.handle ?
				    renders[n]->ts_frag.end : renders[n]->ts_vtx.end;
			n++;
			break;
		case DRM_ASAHI_SET_VERTEX_ATTACHMENTS:
		case DRM_ASAHI_SET_FRAGMENT_ATTACHMENTS:
		case DRM_ASAHI_SET_COMPUTE_ATTACHMENTS:
			break;
		default:
			return -EINVAL;
		}
		o += h.size;
	}
	return n ?: -EINVAL;
}

/* An out-sync, looked up before anything is queued so that nothing fails after. */
struct agx_out {
	struct drm_syncobj *syncobj;
	struct dma_fence_chain *chain;
	u64 point;
};

static int agx_get_outs(struct drm_file *file, const struct drm_asahi_sync *syncs, u32 n,
			struct agx_out *outs)
{
	u32 i;

	for (i = 0; i < n; i++) {
		if (syncs[i].sync_type > DRM_ASAHI_SYNC_TIMELINE_SYNCOBJ)
			return -EINVAL;
		outs[i].syncobj = drm_syncobj_find(file, syncs[i].handle);
		if (!outs[i].syncobj)
			return -ENOENT;
		if (syncs[i].sync_type == DRM_ASAHI_SYNC_TIMELINE_SYNCOBJ) {
			outs[i].chain = dma_fence_chain_alloc();
			if (!outs[i].chain)
				return -ENOMEM;
			outs[i].point = syncs[i].timeline_value;
		}
	}
	return 0;
}

static void agx_put_outs(struct agx_out *outs, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++) {
		dma_fence_chain_free(outs[i].chain);
		if (outs[i].syncobj)
			drm_syncobj_put(outs[i].syncobj);
	}
}

static int agx_ts_get(struct agx_file *af, const struct drm_asahi_timestamp *t,
		      struct agx_ts *ts)
{
	struct drm_gem_object *obj;
	int ret;

	if (!t->handle)
		return 0;
	xa_lock(&af->objects);
	obj = xa_load(&af->objects, t->handle);
	if (obj)
		drm_gem_object_get(obj);
	xa_unlock(&af->objects);
	if (!obj)
		return -ENOENT;
	if (t->offset % 8 || t->offset >= obj->size) {
		drm_gem_object_put(obj);
		return -EINVAL;
	}
	ret = drm_gem_vmap(obj, &ts->map);
	if (ret) {
		drm_gem_object_put(obj);
		return ret;
	}
	ts->obj = obj;
	ts->offset = t->offset;
	return 0;
}

static u64 *agx_ts_ptr(struct agx_ts *ts)
{
	return ts->obj ? ts->map.vaddr + ts->offset : NULL;
}

static void agx_job_free(struct agx_job *job)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(job->ts); i++) {
		if (job->ts[i].obj) {
			drm_gem_vunmap(job->ts[i].obj, &job->ts[i].map);
			drm_gem_object_put(job->ts[i].obj);
		}
	}
	drm_sched_job_cleanup(&job->base);
	agx_vm_job_end(job->vm);
	kfree(job->render);
	kfree(job);
}

/*
 * Make job wait for the end of the job behind fence. The scheduler drops a
 * dependency on a job of the same entity (a queue here) and shortens one on
 * another entity of the same scheduler to "scheduled", so the fence goes
 * into an array of one, which has a context of its own.
 */
static int agx_order_dep(struct drm_sched_job *job, struct dma_fence *fence)
{
	struct dma_fence_array *array;
	struct dma_fence **f;

	f = kmalloc(sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;
	f[0] = dma_fence_get(fence);
	array = dma_fence_array_create(1, f, dma_fence_context_alloc(1), 1);
	if (!array) {
		dma_fence_put(f[0]);
		kfree(f);
		return -ENOMEM;
	}
	return drm_sched_job_add_dependency(job, &array->base);
}

static int agx_submit(struct drm_device *drm, void *data, struct drm_file *file)
{
	struct drm_asahi_submit *args = data;
	struct agx_file *af = file->driver_priv;
	struct agx_device *agx = to_agx(drm);
	struct drm_asahi_sync *syncs = NULL;
	struct agx_job *jobs[MAX_COMMANDS] = {};
	struct agx_out *outs = NULL;
	struct dma_fence *done;
	const struct drm_asahi_cmd_render **renders = NULL;
	struct drm_asahi_timestamps *ts = NULL;
	struct agx_queue *q;
	u64 *streams;
	u8 *cmdbuf;
	int i, n, ret;

	if (args->flags || args->pad || !args->cmdbuf_size || args->cmdbuf_size > SZ_64K ||
	    args->in_sync_count > MAX_SYNCS || args->out_sync_count > MAX_SYNCS)
		return -EINVAL;

	cmdbuf = memdup_user(u64_to_user_ptr(args->cmdbuf), args->cmdbuf_size);
	if (IS_ERR(cmdbuf))
		return PTR_ERR(cmdbuf);
	streams = kcalloc(MAX_COMMANDS, sizeof(*streams), GFP_KERNEL);
	renders = kcalloc(MAX_COMMANDS, sizeof(*renders), GFP_KERNEL);
	ts = kcalloc(MAX_COMMANDS, sizeof(*ts), GFP_KERNEL);
	outs = kcalloc(args->out_sync_count, sizeof(*outs), GFP_KERNEL);
	if (!streams || !renders || !ts || (args->out_sync_count && !outs)) {
		ret = -ENOMEM;
		goto out_free;
	}
	if (args->in_sync_count + args->out_sync_count) {
		syncs = memdup_array_user(u64_to_user_ptr(args->syncs),
					  args->in_sync_count + args->out_sync_count, sizeof(*syncs));
		if (IS_ERR(syncs)) {
			ret = PTR_ERR(syncs);
			syncs = NULL;
			goto out_free;
		}
	}
	n = ret = agx_walk(cmdbuf, args->cmdbuf_size, streams, renders, ts);
	if (ret < 0)
		goto out_free;
	ret = agx_get_outs(file, syncs + args->in_sync_count, args->out_sync_count, outs);
	if (ret)
		goto out_outs;

	/* The file lock keeps the queue alive until its jobs are pushed. */
	mutex_lock(&af->lock);
	q = xa_load(&af->queues, args->queue_id);
	if (!q) {
		ret = -ENOENT;
		goto out_unlock;
	}
	for (i = 0; i < n; i++) {
		jobs[i] = kzalloc(sizeof(*jobs[i]), GFP_KERNEL);
		if (!jobs[i]) {
			ret = -ENOMEM;
			goto out_jobs;
		}
		ret = drm_sched_job_init(&jobs[i]->base, &q->entity,
					 agx_fw_credits(renders[i]), q, file->client_id);
		if (ret) {
			kfree(jobs[i]);
			jobs[i] = NULL;
			goto out_jobs;
		}
		jobs[i]->vm = agx_vm_job_start(q->vm);
		jobs[i]->stream = streams[i];
		ret = agx_ts_get(af, &ts[i].start, &jobs[i]->ts[0]);
		if (!ret)
			ret = agx_ts_get(af, &ts[i].end, &jobs[i]->ts[1]);
		if (ret)
			goto out_jobs;
		if (renders[i]) {
			jobs[i]->render = kmemdup(renders[i], sizeof(*renders[i]), GFP_KERNEL);
			if (!jobs[i]->render) {
				ret = -ENOMEM;
				goto out_jobs;
			}
		}
	}
	for (i = 0; i < args->in_sync_count; i++) {
		if (syncs[i].sync_type > DRM_ASAHI_SYNC_TIMELINE_SYNCOBJ) {
			ret = -EINVAL;
			goto out_jobs;
		}
		ret = drm_sched_job_add_syncobj_dependency(&jobs[0]->base, file, syncs[i].handle,
							   syncs[i].timeline_value);
		if (ret)
			goto out_jobs;
	}

	/*
	 * Nothing fails from here on. Each job waits for the end of the last
	 * job of the other kind: the firmware runs their queues side by side,
	 * and a render and a compute job must not overlap.
	 */
	mutex_lock(&agx->dep_lock);
	for (i = 0; i < n; i++) {
		bool kind = jobs[i]->render;

		if (agx->last[!kind] && !dma_fence_is_signaled(agx->last[!kind]) &&
		    agx_order_dep(&jobs[i]->base, agx->last[!kind]))
			dev_warn_once(drm->dev, "job without its order dependency\n");
		drm_sched_job_arm(&jobs[i]->base);
		/*
		 * All queues run on the one scheduler, which takes a dependency
		 * on one of its own jobs as met once that job is scheduled. The
		 * firmware runs compute and render side by side, so whoever waits
		 * for this job (the order above, an in-sync) must wait for its end.
		 */
		set_bit(DRM_SCHED_FENCE_DONT_PIPELINE,
			&jobs[i]->base.s_fence->finished.flags);
		dma_fence_put(agx->last[kind]);
		agx->last[kind] = dma_fence_get(&jobs[i]->base.s_fence->finished);
		if (i == n - 1)
			done = dma_fence_get(&jobs[i]->base.s_fence->finished);
		drm_sched_entity_push_job(&jobs[i]->base);
	}
	mutex_unlock(&agx->dep_lock);
	mutex_unlock(&af->lock);

	for (i = 0; i < args->out_sync_count; i++) {
		if (outs[i].chain) {
			drm_syncobj_add_point(outs[i].syncobj, outs[i].chain, done, outs[i].point);
			outs[i].chain = NULL;
		} else {
			drm_syncobj_replace_fence(outs[i].syncobj, done);
		}
	}
	dma_fence_put(done);
	ret = 0;
	goto out_outs;

out_jobs:
	for (i = 0; i < n && jobs[i]; i++)
		agx_job_free(jobs[i]);
out_unlock:
	mutex_unlock(&af->lock);
out_outs:
	agx_put_outs(outs, args->out_sync_count);
out_free:
	kfree(syncs);
	kfree(outs);
	kfree(ts);
	kfree(renders);
	kfree(streams);
	kfree(cmdbuf);
	return ret;
}

static struct dma_fence *agx_run_job(struct drm_sched_job *sj)
{
	struct agx_device *agx = container_of(sj->sched, struct agx_device, sched);
	struct agx_job *job = to_job(sj);
	u64 *start = agx_ts_ptr(&job->ts[0]);
	struct dma_fence *fence;

	if (start)
		WRITE_ONCE(*start, ktime_get_ns());
	/* The job's flight record takes this over, see agx_fly(). */
	agx->ts_next = agx_ts_ptr(&job->ts[1]);
	fence = agx_vm_run(job->vm, job->stream, job->render);
	agx->ts_next = NULL;
	return fence;
}

/*
 * The GPU cannot be reset: agx_fw_timeout() either finds the job done or
 * fails it and wedges the GPU. Either way its fence is signalled, and
 * NO_HANG puts it back on the pending list to be freed.
 */
static enum drm_gpu_sched_stat agx_timedout_job(struct drm_sched_job *sj)
{
	agx_fw_timeout(container_of(sj->sched, struct agx_device, sched));
	return DRM_GPU_SCHED_STAT_NO_HANG;
}

static void agx_free_job(struct drm_sched_job *sj)
{
	agx_job_free(to_job(sj));
}

static const struct drm_sched_backend_ops agx_sched_ops = {
	.run_job = agx_run_job,
	.timedout_job = agx_timedout_job,
	.free_job = agx_free_job,
};

static const struct drm_ioctl_desc agx_ioctls[] = {
	DRM_IOCTL_DEF_DRV(ASAHI_GET_PARAMS, agx_get_params, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_GET_TIME, agx_get_time, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_VM_CREATE, agx_vm_create_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_VM_DESTROY, agx_vm_destroy_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_VM_BIND, agx_vm_bind_ioctl, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_GEM_CREATE, agx_gem_create, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_GEM_BIND_OBJECT, agx_gem_bind_object, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_GEM_MMAP_OFFSET, agx_gem_mmap_offset, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_QUEUE_CREATE, agx_queue_create, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_QUEUE_DESTROY, agx_queue_destroy, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(ASAHI_SUBMIT, agx_submit, DRM_RENDER_ALLOW),
};

DEFINE_DRM_GEM_FOPS(agx_fops);

static const struct drm_driver agx_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER | DRIVER_SYNCOBJ |
			   DRIVER_SYNCOBJ_TIMELINE,
	.open = agx_open,
	.postclose = agx_postclose,
	.ioctls = agx_ioctls,
	.num_ioctls = ARRAY_SIZE(agx_ioctls),
	.fops = &agx_fops,
	.gem_create_object = agx_gem_create_object,
	/* Imports map their pages for the GPU (agx_vm_bind uses the table) */
	.gem_prime_import_sg_table = drm_gem_shmem_prime_import_sg_table,
	.dumb_create = drm_gem_shmem_dumb_create,
	/* Mesa picks its driver by this name; this is the Asahi uAPI. */
	.name = "asahi",
	.desc = "Apple A12 GPU",
	.major = 0,
	.minor = 1,
};

static void agx_sched_fini(void *sched)
{
	drm_sched_fini(sched);
}

/*
 * Bring-up aid: with agx.autostart=0 on the command line the GPU is not
 * touched at all. The firmware cannot be started a second time, so there is
 * no way to bind the device later in that boot.
 */
static bool autostart = true;
module_param(autostart, bool, 0444);
MODULE_PARM_DESC(autostart, "start the GPU at probe (0: leave it alone this boot)");

static int agx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct agx_device *agx;
	struct resource *res;
	void __iomem *asc;
	int len, ret;

	if (!autostart) {
		dev_info(dev, "not started (agx.autostart=0)\n");
		return -ENODEV;
	}

	agx = devm_drm_dev_alloc(dev, &agx_drm_driver, struct agx_device, drm);
	if (IS_ERR(agx))
		return PTR_ERR(agx);
	agx->dev = dev;
	mutex_init(&agx->ctx_lock);

	agx->segs = of_get_property(dev->of_node, "apple,segment-ranges", &len);
	agx->nsegs = agx->segs ? len / 32 : 0;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sgx");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no sgx registers\n");
	agx->sgx = res->start;
	/* The firmware owns these; only read the fault status after a hang. */
	agx->rgx = devm_ioremap(dev, res->start, resource_size(res));
	if (!agx->rgx)
		return -ENOMEM;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "fender");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no fender registers\n");
	agx->fender = res->start;

	/* DRAM starts at 0x800000000, past the default 32 bit mask. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;
	asc = devm_platform_ioremap_resource_byname(pdev, "asc");
	if (IS_ERR(asc))
		return PTR_ERR(asc);

	/* Page directories hold 512 u64s, page tables 128. */
	/*
	 * 16K aligned, as the firmware maps each table page into its own MMU
	 * when it walks a context.
	 */
	agx->pd_pool = dmam_pool_create("agx-pd", dev, 0x1000, AGX_PAGE, 0);
	agx->pt_pool = dmam_pool_create("agx-pt", dev, 0x400, AGX_PAGE, 0);
	if (!agx->pd_pool || !agx->pt_pool)
		return -ENOMEM;

	dev_info(dev, "step: power domain on (%d segments)\n", agx->nsegs);
	msleep(300);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	dev_info(dev, "step: power domain is on\n");
	msleep(300);

	/* RUN542: no ticket, no iBoot upload: load the firmware here */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "boot");
	if (res) {
		struct resource *ascres = platform_get_resource_byname(pdev, IORESOURCE_MEM, "asc");
		/* the platform helper maps non-posted (nonposted-mmio); posted writes hang the AP */
		void __iomem *boot = devm_platform_ioremap_resource_byname(pdev, "boot");
		void __iomem *window = devm_platform_ioremap_resource_byname(pdev, "window");

		if (IS_ERR(boot))
			return PTR_ERR(boot);
		if (IS_ERR(window))
			return PTR_ERR(window);
		if (!ascres)
			return -EINVAL;
		if (readq(boot) & BIT_ULL(0)) {
			/* locked: iBoot loaded it, or an earlier probe of ours did */
			if (!agx->nsegs && agx_fw_loaded_segs()) {
				agx->segs = agx_fw_loaded_segs();
				agx->nsegs = 2;
				dev_info(dev, "firmware loaded by an earlier probe\n");
			} else {
				dev_info(dev, "firmware preloaded by iBoot\n");
			}
		} else {
			ret = agx_fw_load(agx, boot, window, ascres->start);
			if (ret)
				return ret;
		}
	}
	if (!agx->nsegs)
		return dev_err_probe(dev, -ENODEV, "no firmware segments\n");

	ret = agx_fw_init(agx, asc);
	if (ret)
		return ret;
	ret = drm_sched_init(&agx->sched, &(struct drm_sched_init_args){
		.ops = &agx_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		.credit_limit = 2,
		.timeout = msecs_to_jiffies(JOB_TIMEOUT_MS),
		.name = "agx",
		.dev = dev,
	});
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, agx_sched_fini, &agx->sched);
	if (ret)
		return ret;
	/* the module parameter callbacks and the idle work find the device here */
	agx_fw_set_instance(agx);
	ret = drm_dev_register(&agx->drm, 0);
	if (ret) {
		agx_fw_set_instance(NULL);
		return ret;
	}
	platform_set_drvdata(pdev, agx);
	return 0;
}

/*
 * System sleep. The firmware is loaded by iBSS and cannot be started a second
 * time, so the GPU's power domain has to stay on: being on the wakeup path is
 * what tells the domain code that. User space is frozen by then, so nothing
 * new is submitted.
 */
static int agx_suspend(struct device *dev)
{
	struct agx_device *agx = dev_get_drvdata(dev);

	if (agx) {
		drm_sched_wqueue_stop(&agx->sched);
		agx_fw_suspend(agx);
	}
	device_set_wakeup_path(dev);
	return 0;
}

static int agx_resume(struct device *dev)
{
	struct agx_device *agx = dev_get_drvdata(dev);

	if (agx) {
		agx_fw_resume(agx);
		drm_sched_wqueue_start(&agx->sched);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(agx_pm_ops, agx_suspend, agx_resume);

static const struct of_device_id agx_of_match[] = {
	{ .compatible = "apple,t8020-agx" },
	{ }
};
MODULE_DEVICE_TABLE(of, agx_of_match);

static struct platform_driver agx_driver = {
	.driver = {
		.name = "agx",
		.of_match_table = agx_of_match,
		.pm = pm_sleep_ptr(&agx_pm_ops),
		/* The firmware cannot be restarted. */
		.suppress_bind_attrs = true,
	},
	.probe = agx_probe,
};

/*
 * No module_exit: there is no remove path, the firmware keeps running and
 * cannot be started again, so the module stays loaded once it is.
 */
static int __init agx_init(void)
{
	return platform_driver_register(&agx_driver);
}
module_init(agx_init);

MODULE_AUTHOR("kiki <kieran@lavato.net>");
MODULE_DESCRIPTION("DRM driver for the Apple A12 GPU (AGX G11P)");
MODULE_LICENSE("Dual MIT/GPL");
