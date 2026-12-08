/*
==========================================================================
    Copyright (C) 2025, 2026 Axel Sandstedt 

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
==========================================================================
*/

#include "ds_float.h"
#include "ds_vector.h"
#include "ds_job.h"
#include "ds_init.h"

struct ds_DynamicsWorker *g_dynamics_worker;

void ds_DynamicsStaticAssert(void)
{
    ds_StaticAssert(sizeof(struct ds_BodyCompute) == DS_CACHE_LINE, "");
    ds_StaticAssert(sizeof(struct ds_Body) <= 64, "Not required, but nice to keep bodies cache-aligned when body-walking.");
    ds_StaticAssert(sizeof(struct ds_Contact) == 64, "Not required, but nice to keep contacts cache-aligned when contact-walking.");
    ds_StaticAssert(sizeof(struct ds_RebuildThreadCompute) == DS_CACHE_LINE, "");
    ds_StaticAssert(sizeof(struct ds_RebuildJob) == DS_CACHE_LINE, "");
    ds_StaticAssert(sizeof(struct ds_RemovalJob) == DS_CACHE_LINE, "");
    ds_StaticAssert(sizeof(struct ds_SensorJob) == DS_CACHE_LINE, "");
    ds_StaticAssert(sizeof(struct ds_DeprecatedRebuildJobPhase) % DS_CACHE_LINE == 0, "");
    ds_StaticAssert(sizeof(struct ds_DynamicsWorker) % DS_CACHE_LINE == 0, "");
}

const struct ds_DynamicsConfig *g_dynamics_config = NULL;

void ds_DynamicsConfigPush(struct ds_Dynamics *pipeline)
{
    g_dynamics_worker = pipeline->runtime.worker;
    g_dynamics_config = &pipeline->config;
    g_numerics_config = &pipeline->config.numerics;
    g_solver_config = &pipeline->config.solver;
}

void ds_DynamicsConfigPop(struct ds_Dynamics *pipeline)
{
    ds_Assert(g_dynamics_config == &pipeline->config);
    g_dynamics_config = NULL;
    g_numerics_config = NULL;
    g_solver_config = NULL;
}

struct ds_DynamicsConfig ds_DynamicsConfigDerive(const struct ds_DynamicsConfig *pending)
{
    struct ds_DynamicsConfig config = *pending;

    config.initial_size = (u32) PowerOfTwoCeil(U32Clamp(config.initial_size, 1, 1u << 31));
    config.solver = ds_SolverConfigDerive(&config.solver);
    config.numerics = ds_NumericsConfigDerive(&config.numerics);

    return config;
}

struct ds_DynamicsConfig ds_DynamicsConfigDefault(void)
{
    struct ds_DynamicsConfig config = { 0 };

    config.initial_size = 1024;

    config.solver = ds_SolverConfigDefault();
    config.numerics = ds_NumericsConfigDefault();

    config = ds_DynamicsConfigDerive(&config);
    return config;
}

void ds_DynamicsConfigUpdatePending(struct ds_Dynamics *pipeline)
{
    struct ds_DynamicsConfig config = ds_DynamicsConfigDerive(&pipeline->config_pending);

    /* alloc-time only */
    config.initial_size = pipeline->config.initial_size;

    if (config.solver.sleep_enabled != pipeline->config.solver.sleep_enabled)
    {
        (config.solver.sleep_enabled)
            ? ds_DynamicsSleepEnable(pipeline)
            : ds_DynamicsSleepDisable(pipeline);
    }

    pipeline->config = config;
    pipeline->config_pending = config;
}

#define DS_DYNAMICS_PROFILE_LENGTH 8192

void ds_DynamicsRuntimeAlloc(struct arena *mem, struct ds_DynamicsRuntime *runtime)
{
    const u32 worker_count = g_config->thread_count;
    const u64 worker_frame_size = g_config->dynamics_worker_framesize;

    *runtime = (struct ds_DynamicsRuntime) { 0 };
    runtime->heap_allocated = (mem == NULL);
    runtime->draw_config = ds_DynamicsDrawConfigDefault();

    if (mem)
    {
        runtime->broad_phase = ArenaPushAligned(mem, sizeof(struct ds_BroadJobPhase), DS_CACHE_LINE);
        runtime->narrow_phase = ArenaPushAligned(mem, sizeof(struct ds_NarrowJobPhase), DS_CACHE_LINE);
        runtime->solver_phase = ArenaPushAligned(mem, sizeof(struct ds_SolverJobPhase), DS_CACHE_LINE);
        runtime->deprecated_rebuild_phase = ArenaPushAligned(mem, sizeof(struct ds_DeprecatedRebuildJobPhase), DS_CACHE_LINE);
        runtime->removal_phase = ArenaPushAligned(mem, sizeof(struct ds_RemovalJobPhase), DS_CACHE_LINE);
        runtime->sensor_phase = ArenaPushAligned(mem, sizeof(struct ds_SensorJobPhase), DS_CACHE_LINE);
        runtime->rebuild_phase = ArenaPushAligned(mem, sizeof(struct ds_RebuildJobPhase), DS_CACHE_LINE);
        runtime->worker = ArenaPushAligned(mem, worker_count*sizeof(struct ds_DynamicsWorker), DS_CACHE_LINE);
        runtime->profile_buf = ArenaPushZero(mem, DS_DYNAMICS_PROFILE_LENGTH*sizeof(struct ds_DynamicsProfile));
    }
    else
    {
        runtime->broad_phase = ds_Alloc(sizeof(struct ds_BroadJobPhase), DS_CACHE_LINE);
        runtime->narrow_phase = ds_Alloc(sizeof(struct ds_NarrowJobPhase), DS_CACHE_LINE);
        runtime->solver_phase = ds_Alloc(sizeof(struct ds_SolverJobPhase), DS_CACHE_LINE);
        runtime->deprecated_rebuild_phase = ds_Alloc(sizeof(struct ds_DeprecatedRebuildJobPhase), DS_CACHE_LINE);
        runtime->removal_phase = ds_Alloc(sizeof(struct ds_RemovalJobPhase), DS_CACHE_LINE);
        runtime->sensor_phase = ds_Alloc(sizeof(struct ds_SensorJobPhase), DS_CACHE_LINE);
        runtime->rebuild_phase = ds_Alloc(sizeof(struct ds_RebuildJobPhase), DS_CACHE_LINE);
        runtime->worker = ds_Alloc(worker_count*sizeof(struct ds_DynamicsWorker), DS_CACHE_LINE);
        runtime->profile_buf = ds_Alloc(DS_DYNAMICS_PROFILE_LENGTH*sizeof(struct ds_DynamicsProfile), DEFAULT_MEMORY_ALIGNMENT);
        memset(runtime->profile_buf, 0, DS_DYNAMICS_PROFILE_LENGTH*sizeof(struct ds_DynamicsProfile));
    }
    ds_JobPhaseAlloc(mem, &runtime->broad_phase->phase, BROAD_JOB_COUNT, ds_BroadJobPhaseDispatch);
    ds_JobPhaseAlloc(mem, &runtime->narrow_phase->phase, NARROW_JOB_COUNT, ds_NarrowJobPhaseDispatch);
    ds_JobPhaseAlloc(mem, &runtime->solver_phase->phase, SOLVER_JOB_COUNT, ds_SolverJobPhaseDispatch);
    ds_JobPhaseAlloc(mem, &runtime->deprecated_rebuild_phase->phase, DEPRECATED_REBUILD_JOB_COUNT, ds_DeprecatedRebuildJobPhaseDispatch);
    ds_JobPhaseAlloc(mem, &runtime->removal_phase->phase, REMOVAL_JOB_COUNT, ds_RemovalJobPhaseDispatch);
    ds_JobPhaseAlloc(mem, &runtime->sensor_phase->phase, SENSOR_JOB_COUNT, ds_SensorJobPhaseDispatch);
    ds_JobPhaseAlloc(mem, &runtime->rebuild_phase->phase, REBUILD_JOB_COUNT, ds_RebuildJobPhaseDispatch);

    runtime->worker_count = worker_count;
    for (u32 i = 0; i < worker_count; ++i)
    {
        runtime->worker[i].frame_arr[0] = ArenaAlloc(NULL, worker_frame_size);
        runtime->worker[i].frame_arr[1] = ArenaAlloc(NULL, worker_frame_size);
        runtime->worker[i].frame = NULL;
        ds_CPoolAlloc(NULL, runtime->worker[i].draw.segment, 0, GROWABLE);
        ds_CPoolAlloc(NULL, runtime->worker[i].draw.point, 0, GROWABLE);
        ds_CPoolAlloc(NULL, runtime->worker[i].draw.force, 0, GROWABLE);
        ds_DynamicsMetricsFlush(&runtime->worker[i].metrics);
        runtime->worker[i].joint_breaking_set = (struct ds_BitSet) { .growable = GROWABLE };
        runtime->worker[i].contact_promote_demote_set = (struct ds_BitSet) { .growable = GROWABLE };
    }
    ds_CPoolAlloc(NULL, runtime->draw.segment, 0, GROWABLE);
    ds_CPoolAlloc(NULL, runtime->draw.point, 0, GROWABLE);
    ds_CPoolAlloc(NULL, runtime->draw.force, 0, GROWABLE);

    runtime->profile_length = DS_DYNAMICS_PROFILE_LENGTH;
    runtime->profile_next = runtime->profile_length;
}

void ds_DynamicsRuntimeDealloc(struct ds_DynamicsRuntime *runtime)
{
    for (u32 i = 0; i < runtime->worker_count; ++i)
    {
        ArenaFree(runtime->worker[i].frame_arr + 0);
        ArenaFree(runtime->worker[i].frame_arr + 1);
        ds_CPoolDealloc(runtime->worker[i].draw.segment);
        ds_CPoolDealloc(runtime->worker[i].draw.point);
        ds_CPoolDealloc(runtime->worker[i].draw.force);
        ds_BitSetDealloc(&runtime->worker[i].joint_breaking_set);
        ds_BitSetDealloc(&runtime->worker[i].contact_promote_demote_set);
    }
    ds_CPoolDealloc(runtime->draw.segment);
    ds_CPoolDealloc(runtime->draw.point);
    ds_CPoolDealloc(runtime->draw.force);

    if (runtime->broad_phase)
    {
        ds_JobPhaseDealloc(&runtime->broad_phase->phase);
        ds_JobPhaseDealloc(&runtime->narrow_phase->phase);
        ds_JobPhaseDealloc(&runtime->solver_phase->phase);
        ds_JobPhaseDealloc(&runtime->deprecated_rebuild_phase->phase);
        ds_JobPhaseDealloc(&runtime->removal_phase->phase);
        ds_JobPhaseDealloc(&runtime->sensor_phase->phase);
        ds_JobPhaseDealloc(&runtime->rebuild_phase->phase);
    }
    if (runtime->heap_allocated)
    {
        ds_Free(runtime->broad_phase);
        ds_Free(runtime->narrow_phase);
        ds_Free(runtime->solver_phase);
        ds_Free(runtime->deprecated_rebuild_phase);
        ds_Free(runtime->removal_phase);
        ds_Free(runtime->sensor_phase);
        ds_Free(runtime->rebuild_phase);
        ds_Free(runtime->worker);
        ds_Free(runtime->profile_buf);
    }
    *runtime = (struct ds_DynamicsRuntime) { 0 };
}

/* the mouse joints' anchor gets the fixed id DS_BODY_MOUSE_ANCHOR_ID: the first add into an empty pool */
static void ds_DynamicsMouseAnchorAdd(struct ds_Dynamics *pipeline)
{
    ds_Assert(pipeline->body_pool.count == 0);
    const struct ds_BodyPrefab prefab = { .motion = DS_MOTION_STATIC };
    const ds_TransformWorld t_world = ds_TransformWorldIdentity();
    const ds_BodyId id = ds_BodyAdd(pipeline, &prefab, &t_world, DS_EXTERNAL_ID_NULL);
    ds_Assert(ds_BodyIdEqual(id, DS_BODY_MOUSE_ANCHOR_ID));
}

struct ds_Dynamics ds_DynamicsAllocDefault(const struct ds_DynamicsExternal *external, const u64 ns_tick)
{
	const struct ds_DynamicsConfig config = ds_DynamicsConfigDefault();
	return ds_DynamicsAlloc(&config, external, ns_tick);
}

struct ds_Dynamics ds_DynamicsAlloc(const struct ds_DynamicsConfig *config, const struct ds_DynamicsExternal *external, const u64 ns_tick)
{
	const struct ds_DynamicsConfig derived = ds_DynamicsConfigDerive(config);
	const u32 initial_size = derived.initial_size;

	struct ds_Dynamics pipeline =
	{
		.ns_tick = ns_tick,
        .timestep = (f32) ns_tick / NSEC_PER_SEC,
		.external = external,
		.island_to_split = ds_IslandIdNull(),
	};
	DLLFlush(pipeline.event_list);
    ds_DynamicsRuntimeAlloc(NULL, &pipeline.runtime);
	pipeline.config_pending = derived;
	pipeline.config = derived;

	ds_PoolAlloc(NULL, pipeline.body_pool, initial_size, GROWABLE);
	ds_CPoolAlloc(NULL, pipeline.body_external_pool, initial_size, GROWABLE);
    pipeline.body_usage_set = ds_BitSetAlloc(NULL, initial_size, 0, GROWABLE);

    ds_PoolAlloc(NULL, pipeline.joint_pool, initial_size, GROWABLE);
    ds_CPoolAlloc(NULL, pipeline.joint_external_pool, initial_size, GROWABLE);
    for (u32 i = 0; i < pipeline.runtime.worker_count; ++i)
    {
        pipeline.runtime.worker[i].joint_breaking_set = ds_BitSetAlloc(NULL, pipeline.joint_pool.length, 0, GROWABLE);
    }

	ds_PoolAlloc(NULL, pipeline.shape_pool, initial_size, GROWABLE);
	ds_CPoolAlloc(NULL, pipeline.shape_auxilliary_pool, initial_size, GROWABLE);
	ds_PoolAlloc(NULL, pipeline.sensor_pool, 256, GROWABLE);
    pipeline.sensor_usage_set = ds_BitSetAlloc(NULL, 256, 0, GROWABLE);
	ds_PoolAlloc(NULL, pipeline.sensor_body_pair_pool, 256, GROWABLE);
	ds_PoolAlloc(NULL, pipeline.sensor_shape_pair_pool, 256, GROWABLE);
    pipeline.sensor_body_pair_map = ds_HashMapAlloc(NULL, 8*initial_size, 8*initial_size, GROWABLE);
    pipeline.sensor_shape_pair_map = ds_HashMapAlloc(NULL, 8*initial_size, 8*initial_size, GROWABLE);
    pipeline.sensor_shape_pair_usage_set = ds_BitSetAlloc(NULL, 256, 0, GROWABLE);
    pipeline.shape_dynamic_usage_set = ds_BitSetAlloc(NULL, initial_size, 0, GROWABLE);
	pipeline.bvh[DS_MOTION_DYNAMIC] = DBVHAlloc(NULL, 2*initial_size, GROWABLE);
	pipeline.bvh[DS_MOTION_STATIC] = DBVHAlloc(NULL, 2*initial_size, GROWABLE);
	pipeline.bvh[DS_MOTION_KINEMATIC] = DBVHAlloc(NULL, 2*initial_size, GROWABLE);
    pipeline.dbvh3 = DBVH3Alloc(NULL, initial_size, 512, 1, GROWABLE);
    u64 dbvh_node_slots = g_config->vm_size_dbvh_node_allocator / sizeof(struct DBVHWideNode);
    if (dbvh_node_slots > DBVH_WIDE_LEAF)
    {
        dbvh_node_slots = DBVH_WIDE_LEAF;
    }

    pipeline.dbvh_wide = DBVHWideAlloc(NULL, initial_size, (u32) dbvh_node_slots, g_config->thread_count, GROWABLE);
    pipeline.dbvh_wide_walk = (struct DBVHWideWalk) { .next = DBVH_WIDE_UP };
    pipeline.shape_dirty_set = ds_BitSetAlloc(NULL, initial_size, 0, GROWABLE);
    ds_CPoolAlloc(NULL, pipeline.dirty_shape_query, initial_size, GROWABLE);

	ds_PoolAlloc(NULL, pipeline.event_pool, 256, GROWABLE);

    ds_PoolAlloc(NULL, pipeline.contact_pool, 8*initial_size, GROWABLE);
    ds_CPoolAlloc(NULL, pipeline.contact_narrow_pool, 8*initial_size, GROWABLE);
    pipeline.contact_map = ds_HashMapAlloc(NULL, 8*initial_size, 8*initial_size, GROWABLE);
    pipeline.contact_usage_set = ds_BitSetAlloc(NULL, 8*initial_size, 0, GROWABLE);
    const u64 tri_cache_slots = g_config->vm_size_tri_cache_allocator / sizeof(struct ds_TriCache);
    if (!ds_TSlabAlloc(NULL, pipeline.tri_cache_slab, (tri_cache_slots < U32_MAX) ? (u32) tri_cache_slots : U32_MAX - 1, g_config->thread_count))
    {
        Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
        FatalCleanupAndExit();
    }

    const u64 manifold_slots = g_config->vm_size_manifold_allocator / sizeof(struct ds_SolverManifold);
    if (!ds_TSlabAlloc(NULL, pipeline.manifold_slab, (manifold_slots < U32_MAX) ? (u32) manifold_slots : U32_MAX - 1, g_config->thread_count))
    {
        Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
        FatalCleanupAndExit();
    }

	ds_PoolAlloc(NULL, pipeline.island_pool, initial_size, GROWABLE);
    pipeline.island_high_energy_set = ds_BitSetAlloc(NULL, initial_size, 0, GROWABLE);

    ds_CGraphAlloc(&pipeline, 4096);

    ds_PoolAlloc(NULL, pipeline.solver_set_pool, 4096, GROWABLE);
    const struct slot set_disabled = ds_SolverSetAdd(NULL, &pipeline, 0, 0, 4096, 0, 0);
    const struct slot set_static = ds_SolverSetAdd(NULL, &pipeline, 256, 0, 0, 0, 0);
    const struct slot set_active = ds_SolverSetAdd(NULL, &pipeline, 4096, 4096, 4096, 0, 4096);
    ds_Assert(set_disabled.index == SOLVER_SET_DISABLED);
    ds_Assert(set_static.index == SOLVER_SET_STATIC);
    ds_Assert(set_active.index == SOLVER_SET_ACTIVE);

    ds_DynamicsMouseAnchorAdd(&pipeline);

	return pipeline;
}

void ds_DynamicsDealloc(struct ds_Dynamics *pipeline)
{
    ds_TSlabDealloc(pipeline->tri_cache_slab);
    ds_TSlabDealloc(pipeline->manifold_slab);
    ds_DynamicsRuntimeDealloc(&pipeline->runtime);

    ds_BitSetDealloc(&pipeline->shape_dynamic_usage_set);
    ds_BitSetDealloc(&pipeline->shape_dirty_set);
    ds_CPoolDealloc(pipeline->dirty_shape_query);
	BVHFree(&pipeline->bvh[DS_MOTION_DYNAMIC]);
	BVHFree(&pipeline->bvh[DS_MOTION_STATIC]);
	BVHFree(&pipeline->bvh[DS_MOTION_KINEMATIC]);
    DBVH3Free(&pipeline->dbvh3);
    DBVHWideFree(&pipeline->dbvh_wide);
    ds_PoolDealloc(pipeline->contact_pool);
    ds_CPoolDealloc(pipeline->contact_narrow_pool);
    ds_HashMapDealloc(&pipeline->contact_map);
    ds_BitSetDealloc(&pipeline->contact_usage_set);
	ds_PoolDealloc(pipeline->island_pool);
    ds_BitSetDealloc(&pipeline->island_high_energy_set);
	ds_PoolDealloc(pipeline->body_pool);
	ds_CPoolDealloc(pipeline->body_external_pool);
	ds_PoolDealloc(pipeline->event_pool);
	ds_PoolDealloc(pipeline->shape_pool);
	ds_CPoolDealloc(pipeline->shape_auxilliary_pool);
	ds_PoolDealloc(pipeline->sensor_pool);
    ds_BitSetDealloc(&pipeline->sensor_usage_set);
	ds_PoolDealloc(pipeline->sensor_body_pair_pool);
	ds_PoolDealloc(pipeline->sensor_shape_pair_pool);
    ds_HashMapDealloc(&pipeline->sensor_body_pair_map);
    ds_HashMapDealloc(&pipeline->sensor_shape_pair_map);
    ds_BitSetDealloc(&pipeline->sensor_shape_pair_usage_set);
    ds_PoolDealloc(pipeline->joint_pool);
    ds_CPoolDealloc(pipeline->joint_external_pool);
    ds_CGraphDealloc(pipeline);
    ds_BitSetDealloc(&pipeline->body_usage_set);
    
    for (u32 i = 0; i < pipeline->solver_set_pool.count_max; ++i)
    {
        const struct ds_SolverSet *set = pipeline->solver_set_pool.buf + i;
        if (ds_PoolSlotAllocated(set))
        {
            ds_SolverSetRemove(pipeline, i);
        }
    }
    ds_PoolDealloc(pipeline->solver_set_pool);
}

static void ds_DynamicsClearFrame(struct ds_Dynamics *pipeline)
{
    struct ds_DynamicsRuntime *runtime = &pipeline->runtime;
    const u64 f = pipeline->frames_completed & 0x1;
    for (u32 i = 0; i < runtime->worker_count; ++i)
    {
        ArenaFlush(runtime->worker[i].frame_arr + f);
        runtime->worker[i].frame = runtime->worker[i].frame_arr + f;
        ds_DynamicsMetricsFlush(&runtime->worker[i].metrics);
        ds_CPoolFlush(runtime->worker[i].draw.segment);
        ds_CPoolFlush(runtime->worker[i].draw.point);
        ds_CPoolFlush(runtime->worker[i].draw.force);
    }
    ds_DynamicsMetricsFlush(&runtime->metrics);
    ds_CPoolFlush(runtime->draw.segment);
    ds_CPoolFlush(runtime->draw.point);
    ds_CPoolFlush(runtime->draw.force);
    ds_BitSetClear(&pipeline->island_high_energy_set, 0);
}

void ds_DynamicsFlush(struct ds_Dynamics *pipeline)
{
    ds_TSlabFlush(pipeline->tri_cache_slab);
    ds_TSlabFlush(pipeline->manifold_slab);
    for (u32 i = 0; i < pipeline->runtime.worker_count; ++i)
    {
        ArenaFlush(pipeline->runtime.worker[i].frame_arr + 0);
        ArenaFlush(pipeline->runtime.worker[i].frame_arr + 1);
        ds_BitSetClear(&pipeline->runtime.worker[i].joint_breaking_set, 0);
        ds_BitSetClear(&pipeline->runtime.worker[i].contact_promote_demote_set, 0);
    }

    memset(pipeline->runtime.profile_buf, 0, pipeline->runtime.profile_length*sizeof(struct ds_DynamicsProfile));
    pipeline->runtime.profile_next = pipeline->runtime.profile_length;

    ds_SolverSetFlush(pipeline, SOLVER_SET_DISABLED);
    ds_SolverSetFlush(pipeline, SOLVER_SET_STATIC);
    ds_SolverSetFlush(pipeline, SOLVER_SET_ACTIVE);
    for (u32 i = SOLVER_SET_SLEEPING_FIRST; i < pipeline->solver_set_pool.count_max; ++i)
    {
        const struct ds_SolverSet *set = pipeline->solver_set_pool.buf + i;
        if (ds_PoolSlotAllocated(set))
        {
            ds_SolverSetRemove(pipeline, i);
        }
    }

    ds_PoolFlush(pipeline->contact_pool);
    ds_CPoolFlush(pipeline->contact_narrow_pool);
    ds_HashMapFlush(&pipeline->contact_map);
    ds_BitSetClear(&pipeline->contact_usage_set, 0);

	ds_PoolFlush(pipeline->island_pool);
	
	ds_PoolFlush(pipeline->body_pool);
	ds_CPoolFlush(pipeline->body_external_pool);
    ds_BitSetClear(&pipeline->body_usage_set, 0);

    ds_BitSetClear(&pipeline->shape_dynamic_usage_set, 0);
    ds_BitSetClear(&pipeline->shape_dirty_set, 0);
    ds_CPoolFlush(pipeline->dirty_shape_query);
	DBVHFlush(&pipeline->bvh[DS_MOTION_DYNAMIC]);
	DBVHFlush(&pipeline->bvh[DS_MOTION_STATIC]);
	DBVHFlush(&pipeline->bvh[DS_MOTION_KINEMATIC]);
    DBVH3Flush(&pipeline->dbvh3);
    pipeline->dbvh3_sweep_debt = 0;
    DBVHWideFlush(&pipeline->dbvh_wide);
    pipeline->dbvh_wide_walk = (struct DBVHWideWalk) { .next = DBVH_WIDE_UP };
	ds_PoolFlush(pipeline->shape_pool);
	ds_CPoolFlush(pipeline->shape_auxilliary_pool);
	ds_PoolFlush(pipeline->sensor_pool);
    ds_BitSetClear(&pipeline->sensor_usage_set, 0);
	ds_PoolFlush(pipeline->sensor_body_pair_pool);
	ds_PoolFlush(pipeline->sensor_shape_pair_pool);
    ds_HashMapFlush(&pipeline->sensor_body_pair_map);
    ds_HashMapFlush(&pipeline->sensor_shape_pair_map);
    ds_BitSetClear(&pipeline->sensor_shape_pair_usage_set, 0);

	ds_PoolFlush(pipeline->event_pool);
	DLLFlush(pipeline->event_list);

    ds_PoolFlush(pipeline->joint_pool);
    ds_CPoolFlush(pipeline->joint_external_pool);
    ds_CGraphFlush(pipeline);

	pipeline->frames_completed = 0;
    pipeline->island_to_split = ds_IslandIdNull();

    ds_DynamicsMouseAnchorAdd(pipeline);
}

void ds_DynamicsValidate(const struct ds_Dynamics *pipeline)
{
	ProfZone;

    /* a side pool holds an entry for every slot its resource pool has handed out */
    ds_Assert(pipeline->body_external_pool.count == pipeline->body_pool.count_max);
    ds_Assert(pipeline->shape_auxilliary_pool.count == pipeline->shape_pool.count_max);
    ds_Assert(pipeline->joint_external_pool.count == pipeline->joint_pool.count_max);

    /* a sensor shape and its sensor name each other and hold the same flags; a solid shape names none */
    u32 sensor_shape_count = 0;
    u32 dynamic_shape_count = 0;
    for (u32 i = 0; i < pipeline->shape_pool.count_max; ++i)
    {
        const struct ds_Shape *shape = pipeline->shape_pool.buf + i;
        if (!ds_PoolSlotAllocated(shape))
        {
            continue;
        }

        /* a shape's leaf names it and its body, and carries its flags */
        const struct BVHNode *leaf = pipeline->bvh[ ds_ShapeMotion(shape) ].pool.buf + shape->proxy;
        ds_Assert(leaf->bt_child[0] == i);
        ds_Assert(leaf->bt_child[1] == shape->body);
        ds_Assert(leaf->pool_flags == shape->pool_flags);
        if (ds_ShapeDynamicCheck(shape))
        {
            const struct DBVH3Leaf *leaf_dbvh3 = pipeline->dbvh3.leaf.buf + shape->proxy_dbvh3;
            ds_Assert(shape->proxy_dbvh3 < pipeline->dbvh3.leaf.count_max && ds_PoolSlotAllocated(leaf_dbvh3));
            ds_Assert(leaf_dbvh3->shape == i);
            ds_Assert(leaf_dbvh3->pool_flags == shape->body);
            ds_Assert(leaf_dbvh3->category == shape->pool_flags);

            const struct DBVHWideLeaf *leaf_wide = pipeline->dbvh_wide.leaf.buf + shape->proxy_dbvh_wide;
            ds_Assert(shape->proxy_dbvh_wide < pipeline->dbvh_wide.leaf.count_max && ds_PoolSlotAllocated(leaf_wide));
            ds_Assert(leaf_wide->shape == i);
            ds_Assert(leaf_wide->pool_flags == shape->body);
            ds_Assert(leaf_wide->category == shape->pool_flags);
            dynamic_shape_count += 1;
        }

        ds_Assert((ds_ShapeConcaveCheck(shape) != 0) == (shape->cshape_type == C_SHAPE_TRI_MESH));
        if (ds_ShapeSensorCheck(shape))
        {
            const struct ds_Sensor *sensor = pipeline->sensor_pool.buf + shape->sensor;
            ds_Assert(shape->sensor < pipeline->sensor_pool.count_max);
            ds_Assert(ds_PoolSlotAllocated(sensor));
            ds_Assert(sensor->shape == i);
            ds_Assert(sensor->pool_flags == shape->pool_flags);
            sensor_shape_count += 1;
        }
        else
        {
            ds_Assert(shape->sensor == POOL_NULL);
        }
    }
    ds_Assert(pipeline->dbvh3.leaf.count == dynamic_shape_count);
    DBVH3Validate(&pipeline->dbvh3);
    ds_Assert(pipeline->dbvh_wide.leaf.count == dynamic_shape_count);
    DBVHWideValidate(&pipeline->dbvh_wide);
    ds_Assert(sensor_shape_count == pipeline->sensor_pool.count);
    for (u32 i = 0; i < pipeline->sensor_pool.count_max; ++i)
    {
        ds_Assert(ds_BitSetGet(&pipeline->sensor_usage_set, i) == ds_PoolSlotAllocated(pipeline->sensor_pool.buf + i));
    }

    /* a shape pair in use is found through the map and names a live sensor and a body pair of that sensor */
    for (u32 i = 0; i < pipeline->sensor_shape_pair_pool.count_max; ++i)
    {
        const struct ds_SensorShapePair *pair = pipeline->sensor_shape_pair_pool.buf + i;
        if (!ds_PoolSlotAllocated(pair))
        {
            ds_Assert(ds_BitSetGet(&pipeline->sensor_shape_pair_usage_set, i) == 0);
            continue;
        }

        ds_Assert(ds_BitSetGet(&pipeline->sensor_shape_pair_usage_set, i) == 1);
        ds_Assert(ds_SensorShapePairLookup(pipeline, ds_SensorPairKeyInit(pair->sensor, pair->shape.val)).index == i);
        ds_Assert(pair->sensor < pipeline->sensor_pool.count_max && ds_PoolSlotAllocated(pipeline->sensor_pool.buf + pair->sensor));
        const struct ds_SensorBodyPair *body_pair = pipeline->sensor_body_pair_pool.buf + pair->body_pair;
        ds_Assert(pair->body_pair < pipeline->sensor_body_pair_pool.count_max && ds_PoolSlotAllocated(body_pair));
        ds_Assert(body_pair->sensor == pair->sensor);
    }

    /* a body pair holds at least one shape pair */
    for (u32 i = 0; i < pipeline->sensor_body_pair_pool.count_max; ++i)
    {
        const struct ds_SensorBodyPair *pair = pipeline->sensor_body_pair_pool.buf + i;
        if (!ds_PoolSlotAllocated(pair))
        {
            continue;
        }

        ds_Assert(pair->shape_pair_list.count > 0);
        ds_Assert(ds_SensorBodyPairLookup(pipeline, ds_SensorPairKeyInit(pair->sensor, pair->body.val)).index == i);
    }

    for (u32 i = 0; i < pipeline->solver_set_pool.count_max; ++i)
    {
        const struct ds_SolverSet *set = pipeline->solver_set_pool.buf + i;
        if (ds_PoolSlotAllocated(set))
        {
            ds_SolverSetValidate(pipeline, i);
        }
    }

    ds_CGraphValidate(pipeline);
	ds_ContactValidateAll(pipeline);
	ds_JointValidateAll(pipeline);
	ds_IslandValidateAll(pipeline);

	ProfZoneEnd;
}

u32 ds_BroadJobPhaseDispatch(const ds_JobId job)
{
    ProfZone;

    struct ds_BroadJobPhase *phase = (struct ds_BroadJobPhase *) g_scheduler->phase;
    struct ds_Dynamics *pipeline = phase->pipeline;
    struct ds_ParallelForChain *chain = &phase->pf;
    struct ds_ParallelFor *pf = chain->parallel_for + 0;
    struct ds_BitSet *dirty = &pipeline->shape_dirty_set;
    struct ds_ProxyQuery *query = pipeline->dirty_shape_query.buf;
    struct arena *frame = pipeline->runtime.worker[ds_ThreadSelfIndex()].frame;
    struct arena *tmp = ArenaPushScratch();
    u32 low, high;

    ds_ParallelFor(pf, range_index)
    {
        ds_ParallelForRange(&low, &high, pf, range_index);
        for (u64 block = low; block < high; ++block)
        {
            struct ds_BitBlock it = ds_BitBlockInit(dirty->bits[block], block);
		    while (ds_BitBlockHasNext(&it))
		    {
                ArenaPushRecord(tmp);

                const u32 si = (u32) ds_BitBlockNext(&it);
                const struct ds_Shape *shape = pipeline->shape_pool.buf + si;
                const struct BVHNode *node = pipeline->bvh[ ds_ShapeMotion(shape) ].pool.buf + shape->proxy;

                memset(query + si, 0, sizeof(struct ds_ProxyQuery));

                /* a sensor whose proxy moved asks for no pairs */
                if (ds_ShapeSensorCheck(shape))
                {
                    ArenaPopRecord(tmp);
                    continue;
                }

                /* a kinematic shape pairs with dynamic shapes only; a dirty one reports the pair itself */
                if (ds_ShapeMotion(shape) == DS_MOTION_KINEMATIC)
                {
                    const ds_Array(u32) hits = BVHQuery(tmp, pipeline->bvh + DS_MOTION_DYNAMIC, &node->bbox, DS_SHAPE_SENSOR);
                    query[si].query[DS_MOTION_DYNAMIC] = ArenaPushPacked(frame, hits.length*sizeof(u32));
                    for (u32 qi = 0; qi < hits.length; ++qi)
                    {
                        const struct ds_ContactKey key = ds_ContactKeyCanonical(si, hits.buf[qi]);
                        if (!ds_BitSetGet(dirty, hits.buf[qi]) && !ds_ContactKeyLookup(pipeline, key).address)
                        {
                            query[si].query[DS_MOTION_DYNAMIC][ query[si].count[DS_MOTION_DYNAMIC] ] =  hits.buf[qi];
                            query[si].count[DS_MOTION_DYNAMIC] += 1;
                        }
                    }
                    ArenaPopPacked(frame, (hits.length - query[si].count[DS_MOTION_DYNAMIC])*sizeof(u32));
                }
                /* a dynamic shape: every bvh in turn */
                else
                {
                    for (u32 m = 0; m < 3; ++m)
                    {
                        const ds_Array(u32) hits = (m == DS_MOTION_DYNAMIC) 
                                                 ? DBVHQueryOnGreaterBody(tmp, pipeline->bvh + m, node, dirty, DS_SHAPE_SENSOR) 
                                                 : BVHQuery(tmp, pipeline->bvh + m, &node->bbox, DS_SHAPE_SENSOR);
                        query[si].query[m] = ArenaPushPacked(frame, hits.length*sizeof(u32));
                        for (u32 qi = 0; qi < hits.length; ++qi)
                        {
                            const struct ds_ContactKey key = ds_ContactKeyCanonical(si, hits.buf[qi]);
                            if (!ds_ContactKeyLookup(pipeline, key).address)
                            {
                                query[si].query[m][ query[si].count[m] ] =  hits.buf[qi];
                                query[si].count[m] += 1;
                            }
                        }
                        ArenaPopPacked(frame, (hits.length - query[si].count[m])*sizeof(u32));
                    }
                }

                ArenaPopRecord(tmp);
		    }
        }
    }

    ArenaPopScratch();

    ProfZoneEnd;

    return U32_MAX;
}

u32 ds_NarrowJobPhaseDispatch(const ds_JobId job)
{
    ProfZone;

    struct ds_NarrowJobPhase *phase = (struct ds_NarrowJobPhase *) g_scheduler->phase;
    struct ds_Dynamics *pipeline = phase->pipeline;
    struct ds_DynamicsWorker *worker = pipeline->runtime.worker + ds_ThreadSelfIndex();
    struct arena *frame = worker->frame;
    struct ds_BitSet *promote_demote_set = &worker->contact_promote_demote_set;
    struct ds_ParallelForChain *chain;
    struct ds_ParallelFor *pf;
    u32 low, high;

    for (u32 i = 0; i < CG_COLOR_COUNT; ++i)
    {
        ProfZoneNamed("Color");
        struct ds_CGraphColor *color = pipeline->cgraph.color + i;
        chain = phase->pf + i;
        {
            pf = chain->parallel_for + 0;
            ds_ParallelFor(pf, range_index)
            {
                ds_ParallelForRange(&low, &high, pf, range_index);
                for (u32 si = low; si < high; ++si)
                {
                    const u32 ci = color->contact_pool.buf[si];
                    ds_ShapeContact(frame, pipeline, ci);
                    if (pipeline->contact_narrow_pool.buf[ci].count == 0)
                    {
                        ds_BitSetSet(promote_demote_set, ci, 1);
                    }
                }
            }
        }
        ProfZoneEnd;
    }

    chain = phase->pf + CG_COLOR_COUNT;
    {
        ProfZoneNamed("Active");
        struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
        pf = chain->parallel_for + 0;
        ds_ParallelFor(pf, range_index)
        {
            ds_ParallelForRange(&low, &high, pf, range_index);
            for (u32 si = low; si < high; ++si)
            {
                const u32 ci = active->contact_pool.buf[si];
                ds_ShapeContact(frame, pipeline, ci);
                if (pipeline->contact_narrow_pool.buf[ci].count > 0)
                {
                    ds_BitSetSet(promote_demote_set, ci, 1);
                }
            }
        }
        ProfZoneEnd;
    }

    ProfZoneEnd;

    return U32_MAX;
}

static void CollisionDetection(struct ds_Dynamics *pipeline)
{
    /*
     * Achieving Determinism and Parallelization in the Broadphase
     * ===========================================================
     *
     * A shape is dirty when its proxy box changed since the last broadphase: its bit in
     * shape_dirty_set is set when the shape is added, when its proxy moves (the rebuild phase) and
     * for every shape in use after a rebuild of the dynamic bvh; the set is cleared below once the
     * contacts are added. The broadphase is a parallel-for over the bitset: each thread takes a
     * range of blocks and queries their shapes against the pipeline's bounding volume hierarchies.
     * Only dirty shapes query, so a sleeping island costs nothing here. The dynamic bvh query
     * reports a pair once, and never two shapes of one body:
     *
     *          overlap : (s0, s1)  => (shape[s0].body < shape[s1].body) || (dirty[s0] && !dirty[s1])
     *
     * so a pair of two dirty shapes is reported by the smaller body index and a pair with one dirty
     * shape by that shape, since the other does not query. Two proxy boxes that did not change
     * cannot start overlapping, so the shapes that are not dirty find no new pairs.
     *
     * A dirty dynamic shape also takes every overlap in the static and the kinematic bvh. A dirty
     * kinematic shape queries the dynamic bvh only and skips the dirty shapes it finds, which report
     * the pair themselves: a kinematic-dynamic pair is reported once as well.
     *
     * To achieve determinism, after a thread has queried a shape si, it stores the resulting query
     * data in
     *
     *      pipeline->dirty_shape_query.buf[si],
     *
     * and the master thread then traverses the results from low to high, adding the contacts in a
     * canonical way.
     */
    struct ds_BroadJobPhase *broad_phase = pipeline->runtime.broad_phase;
    {
    	ProfZoneNamed("JobPhase(Broadphase)");
        pipeline->runtime.profile->ns_broadphase_start = ds_TimeNs();

        ds_JobPhaseBegin(&broad_phase->phase);

        broad_phase->pf = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 1); 
        
        //TODO: this range size is random hardcoded value, change
        ds_ParallelForInit(broad_phase->pf.parallel_for, (u32) pipeline->shape_dirty_set.block_count, 1);

        broad_phase->pipeline = pipeline;
        broad_phase->job_count = g_scheduler->worker_count;
        broad_phase->job = ArenaPushZero(pipeline->runtime.mem_tick, broad_phase->job_count*sizeof(struct ds_BroadJob));
        ds_JobPhaseReserve(&broad_phase->phase, BROAD_JOB_SEED, broad_phase->job_count);

        for (u32 i = 0; i < broad_phase->job_count; ++i)
        {
            ds_WSDequePushBottom(g_scheduler->seed_deque, ds_JobIdInit(BROAD_JOB_SEED, i));
        }

        AtomicStoreRlx32(&g_scheduler->a_seeds_remaining, broad_phase->job_count);
        ds_JobPhaseAddFetchRemaining(&broad_phase->phase, broad_phase->job_count);
        ds_WSDequePublish(g_scheduler->seed_deque);
        for (u32 i = 1; i < g_scheduler->worker_count; ++i)
        {
            SemaphorePost(&g_scheduler->jobs_are_available);
        }

	    ds_MasterRunAvailableJobs();
        
        ds_JobPhaseEnd();

        pipeline->runtime.profile->ns_broadphase_end = ds_TimeNs();
        ProfZoneEnd;
    }

    {
        /* Allocate new contacts and update query[q].dynamic/static_shape to contact index. */
        ProfZoneNamed("Contact Allocation");
        
        struct ds_BitSet *dirty = &pipeline->shape_dirty_set;
        for (u64 block = 0; block < dirty->block_count; ++block)
        {
            struct ds_BitBlock it = ds_BitBlockInit(dirty->bits[block], block);
		    while (ds_BitBlockHasNext(&it))
		    {
                const u32 si = (u32) ds_BitBlockNext(&it);
                const struct ds_ProxyQuery *query = pipeline->dirty_shape_query.buf + si;

                for (u32 m = 0; m < 3; ++m)
                {
                    for (u32 q = 0; q < query->count[m]; ++q)
                    {
                        const struct ds_ContactKey key = ds_ContactKeyCanonical(si, query->query[m][q]);
                        ds_ContactTryAdd(pipeline, key);
                    }
                }
		    }
        }

        /* consumed: the rebuild phase marks the shapes whose proxies move this tick */
        ds_BitSetClear(&pipeline->shape_dirty_set, 0);

        ProfZoneEnd;
    }

    struct ds_NarrowJobPhase *narrow_phase = pipeline->runtime.narrow_phase;
    {
    	ProfZoneNamed("JobPhase(Narrowphase)");
        pipeline->runtime.profile->ns_narrowphase_start = ds_TimeNs();

        ds_JobPhaseBegin(&narrow_phase->phase);

        for (u32 i = 0; i < pipeline->runtime.worker_count; ++i)
        {
            struct ds_BitSet *set = &pipeline->runtime.worker[i].contact_promote_demote_set;
            if (set->bit_count < pipeline->contact_pool.length)
            {
                ds_BitSetIncreaseSize(set, U64Max(2*set->bit_count, pipeline->contact_pool.length), 0);
            }
        }

        for (u32 i = 0; i < CG_COLOR_COUNT + 1; ++i)
        {
            narrow_phase->pf[i] = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 1); 
        }

        struct ds_ParallelFor *pf;
        for (u32 i = 0; i < CG_COLOR_COUNT; ++i)
        {
            const struct ds_CGraphColor *color = pipeline->cgraph.color + i;
            pf = narrow_phase->pf[i].parallel_for;
            //TODO: this range size is random hardcoded value, change
            ds_ParallelForInit(pf + 0, color->contact_pool.count, 8);
        }

        pf = narrow_phase->pf[CG_COLOR_COUNT].parallel_for;
        //TODO: this range size is random hardcoded value, change
        ds_ParallelForInit(pf + 0, pipeline->solver_set_pool.buf[SOLVER_SET_ACTIVE].contact_pool.count, 8);

        narrow_phase->pipeline = pipeline;
        narrow_phase->job_count = g_scheduler->worker_count;
        narrow_phase->job = ArenaPushZero(pipeline->runtime.mem_tick, narrow_phase->job_count*sizeof(struct ds_NarrowJob));
        ds_JobPhaseReserve(&narrow_phase->phase, NARROW_JOB_SEED, narrow_phase->job_count);

        for (u32 i = 0; i < narrow_phase->job_count; ++i)
        {
            ds_WSDequePushBottom(g_scheduler->seed_deque, ds_JobIdInit(NARROW_JOB_SEED, i));
        }

        AtomicStoreRlx32(&g_scheduler->a_seeds_remaining, narrow_phase->job_count);
        ds_JobPhaseAddFetchRemaining(&narrow_phase->phase, narrow_phase->job_count);
        ds_WSDequePublish(g_scheduler->seed_deque);
        for (u32 i = 1; i < g_scheduler->worker_count; ++i)
        {
            SemaphorePost(&g_scheduler->jobs_are_available);
        }

	    ds_MasterRunAvailableJobs();
        
        ds_JobPhaseEnd();

        pipeline->runtime.profile->ns_narrowphase_end = ds_TimeNs();
    	ProfZoneEnd;
    }

    {
    	ProfZoneNamed("Contact Promotion/Demotion");
        struct ds_DynamicsWorker *worker = pipeline->runtime.worker;
        const u64 block_count = worker[0].contact_promote_demote_set.block_count;
        for (u64 bi = 0; bi < block_count; ++bi)
        {
            u64 block = 0;
            for (u32 w = 0; w < pipeline->runtime.worker_count; ++w)
            {
                block |= worker[w].contact_promote_demote_set.bits[bi];
                worker[w].contact_promote_demote_set.bits[bi] = 0;
            }

            struct ds_BitBlock it = ds_BitBlockInit(block, bi);
            while (ds_BitBlockHasNext(&it))
            {
                const u32 ci = (u32) ds_BitBlockNext(&it);
                (pipeline->contact_narrow_pool.buf[ci].count > 0)
                    ? ds_ContactPromote(pipeline, ci)
                    : ds_ContactDemote(pipeline, ci);
            }
        }
    	ProfZoneEnd;
    }

    {
        if (!ds_IslandIdNullCheck(pipeline->island_to_split))
        {
            const u32 split_index = ds_IslandIdIndex(pipeline->island_to_split);
            if (ds_PoolSlotAllocated(pipeline->island_pool.buf + split_index) 
                    && ds_IslandIdEqual(pipeline->island_to_split, pipeline->island_pool.buf[split_index].id))
            {
                ds_IslandSplit(pipeline, split_index);
            }
        }
    }
}

u32 ds_SolverJobPhaseDispatch(const ds_JobId job)
{
    ProfZone;

    struct ds_SolverJobPhase *phase = (struct ds_SolverJobPhase *) g_scheduler->phase;
    struct ds_Dynamics *pipeline = phase->pipeline;
    struct ds_ParallelForChain *chain;
    struct ds_ParallelFor *pf;
    u32 low, high;

    chain = &phase->pf_body_update;
    {
        ProfZoneNamed("Body Update");
        pf = chain->parallel_for + 0;
        ds_ParallelFor(pf, range_index)
        {
            ds_ParallelForRange(&low, &high, pf, range_index);
            ds_BodyUpdateSolverDataRange(pipeline, low, high);
        }
        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    chain = &phase->pf_contact_init;
    {
        ProfZoneNamed("Constraint Initialization");
        for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
        {
            pf = chain->parallel_for + ci;
            ds_ParallelFor(pf, range_index)
            {
                ds_ParallelForRange(&low, &high, pf, range_index);
                ds_ContactConstraintInitRange(pipeline, ci, low, high);
            }
        }
        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    chain = &phase->pf_joint_init;
    {
        ProfZoneNamed("Joint Initialization");
        for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
        {
            pf = chain->parallel_for + ci;
            ds_ParallelFor(pf, range_index)
            {
                ds_ParallelForRange(&low, &high, pf, range_index);
                ds_JointConstraintInitRange(pipeline, ci, low, high);
            }
        }
        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    chain = &phase->pf_external_forces;
    {
        ProfZoneNamed("External Forces");
        pf = chain->parallel_for + 0;
        ds_ParallelFor(pf, range_index)
        {
            ds_ParallelForRange(&low, &high, pf, range_index);
            ds_BodyIntegrateExternalForcesRange(pipeline, low, high);
        }
        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    if (g_solver_config->warmup_solver)
    {
        chain = &phase->pf_contact_warmup;
        {
            ProfZoneNamed("Constraint Warmup");
            for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
            {
                pf = chain->parallel_for + ci;
                ds_ParallelFor(pf, range_index)
                {
                    ds_ParallelForRange(&low, &high, pf, range_index);
                    if (ci <= CG_KINEMATIC_COLOR_LAST)
                    {
                        ds_ContactConstraintWarmupNonDynamicRange(pipeline, ci, low, high);
                    }
                    else
                    {
                        ds_ContactConstraintWarmupRange(pipeline, ci, low, high);
                    }
                }
            }
            ProfZoneEnd;
        }
        ds_ParallelForChainWait(chain);

        chain = &phase->pf_joint_warmup;
        {
            ProfZoneNamed("Joint Warmup");
            for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
            {
                pf = chain->parallel_for + ci;
                ds_ParallelFor(pf, range_index)
                {
                    ds_ParallelForRange(&low, &high, pf, range_index);
                    ds_JointConstraintWarmupRange(pipeline, ci, low, high);
                }
            }
            ProfZoneEnd;
        }
        ds_ParallelForChainWait(chain);
    }

    chain = &phase->pf_velocity_solve;
    {
        ProfZoneNamed("Velocity Solve")
        for (u32 i = 0; i < g_solver_config->pgs_iteration_count; ++i)
        {
            ProfZoneNamed("Iteration");
            for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
            {
                ProfZoneNamed("Color");

                const u32 pfi = 2*(i*CG_COLOR_COUNT + ci);
                pf = chain->parallel_for + pfi;
                ds_ParallelFor(pf, range_index)
                {
                    ds_ParallelForRange(&low, &high, pf, range_index);
                    ds_JointConstraintIterateRange(pipeline, ci, low, high);
                    /* the accumulated impulses are final after the last iteration */
                    if (i + 1 == g_solver_config->pgs_iteration_count)
                    {
                        ds_JointBreakingCheckRange(pipeline, ci, low, high);
                    }
                }

                pf = chain->parallel_for + pfi + 1;
                ds_ParallelFor(pf, range_index)
                {
                    ds_ParallelForRange(&low, &high, pf, range_index);
                    if (ci <= CG_STATIC_COLOR_LAST)
                    {
                        ds_ContactConstraintIterateStaticRange(pipeline, ci, low, high);
                    }
                    else if (ci <= CG_KINEMATIC_COLOR_LAST)
                    {
                        ds_ContactConstraintIterateKinematicRange(pipeline, ci, low, high);
                    }
                    else
                    {
                        ds_ContactConstraintIterateRange(pipeline, ci, low, high);
                    }
                }
                ProfZoneEnd;
            }
            ProfZoneEnd;
        }
        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    chain = &phase->pf_integrate;
    {
        ProfZoneNamed("Velocity Integrate");
        pf = chain->parallel_for + 0;
        ds_ParallelFor(pf, range_index)
        {
            ds_ParallelForRange(&low, &high, pf, range_index);
            ds_BodyIntegrateVelocitiesRange(pipeline, low, high);
        }
        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    chain = &phase->pf_cache_impulse_and_position_init;
    {
        ProfZoneNamed("Cache Impulses and Initalize Position Constraints");
        for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
        {
            pf = chain->parallel_for + ci;
            ds_ParallelFor(pf, range_index)
            {
                ds_ParallelForRange(&low, &high, pf, range_index);
                ds_PositionConstraintInitAndCacheImpulsesRange(pipeline, ci, low, high);
            }
        }
        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    chain = &phase->pf_position_solve;
    {
        ProfZoneNamed("Position Solve")
        for (u32 i = 0; i < g_solver_config->ngs_iteration_count; ++i)
        {
            ProfZoneNamed("Iteration");
            for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
            {
                ProfZoneNamed("Color");

                const u32 pfi = 2*(i*CG_COLOR_COUNT + ci);
                pf = chain->parallel_for + pfi;
                ds_ParallelFor(pf, range_index)
                {
                    ds_ParallelForRange(&low, &high, pf, range_index);
                    ds_JointPositionConstraintIterateRange(pipeline, ci, low, high);
                }
                pf = chain->parallel_for + pfi + 1;
                ds_ParallelFor(pf, range_index)
                {
                    ds_ParallelForRange(&low, &high, pf, range_index);
                    if (ci <= CG_STATIC_COLOR_LAST)
                    {
                        ds_PositionConstraintIterateStaticRange(pipeline, ci, low, high);
                    }
                    else if (ci <= CG_KINEMATIC_COLOR_LAST)
                    {
                        ds_PositionConstraintIterateKinematicRange(pipeline, ci, low, high);
                    }
                    else
                    {
                        ds_PositionConstraintIterateRange(pipeline, ci, low, high);
                    }
                }
                ProfZoneEnd;
            }
            ProfZoneEnd;
        }
        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    chain = &phase->pf_orientation;
    {
        ProfZoneNamed("Position Update");
        pf = chain->parallel_for + 0;
        ds_ParallelFor(pf, range_index)
        {
            struct ds_ProxyRange *proxy_range = phase->proxy_range + range_index;
            ds_ParallelForRange(&low, &high, pf, range_index);
            ds_BodyUpdateOrientationRange(pipeline, proxy_range, low, high);
        }
        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    ProfZoneEnd;

    return U32_MAX;
}

static void ds_RebuildThreadComputeInit(struct ds_RebuildThreadCompute *t)
{
    t->count[0] = 0;
    t->count[1] = 0;
    t->min[0] = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
    t->max[0] = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
    t->min[1] = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
    t->max[1] = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
}

static struct ds_RebuildRange ds_RebuildRangeInit(const u32 node_index, const u32 base, const u32 count, const u32 axis, const f32 pivot)
{
    struct ds_RebuildRange range =
    {
        .low = base,
        .high = base + count,
        .internal_index = node_index,
        .axis = axis,
        .pivot = pivot,
    };

    return range;
}

static void ds_RebuildJobPushDeque(struct ds_DeprecatedRebuildJobPhase *phase, const struct ds_RebuildRange *range)
{
    const u32 i = ds_JobPhaseReserve(&phase->phase, DEPRECATED_REBUILD_JOB_RANGE, 1);
    if (i >= phase->range_job_length)
    {
        LogString(T_PHYSICS, S_FATAL, "RebuildPhase: range job max count reached, Exiting.");
        FatalCleanupAndExit();
    }

    struct ds_RebuildJob *job = phase->range_job + i;
    job->range = *range;

    ds_WSDequePushBottom(g_scheduler->deque + ds_ThreadSelfIndex(), ds_JobIdInit(DEPRECATED_REBUILD_JOB_RANGE, i));
}

static u32 ds_RebuildJobPush(struct ds_DeprecatedRebuildJobPhase *phase, const struct ds_RebuildRange *range)
{
    u32 job_pushed = 0;
    u32 seed_count = AtomicLoadRlx32(&phase->a_range_seed_count);
    if (seed_count < phase->setup_job_length)
    {
        seed_count = AtomicFetchAddRlx32(&phase->a_range_seed_count, 1); 
    }

    if (seed_count < phase->setup_job_length)
    {
        u32 i = 0;
        for (; i < phase->setup_job_length; ++i)
        {
            struct ds_RebuildJob *job = phase->setup_job + i;
            u32 lock = 0;
            if (AtomicCompareExchangeRlxRlx32(&job->a_range_ready, &lock, U32_MAX))
            {
                job->range = *range;
                AtomicStoreRel32(&job->a_range_ready, 1);
                break;
            }
        }
        ds_Assert(i < phase->setup_job_length);
    }
    else
    {
        job_pushed += 1;
        ds_RebuildJobPushDeque(phase, range);
    }

    return job_pushed;
}

static void ds_RebuildLeafSetMinMax(v3 *min, v3 *max, const struct ds_RebuildLeaf *base, const u32 count)
{
	*min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
	*max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
	for (u32 i = 0; i < count; ++i)
	{
        *min = V3Min(*min, base[i].center);
        *max = V3Max(*max, base[i].center);
	}
}

static void ds_RebuildAxisPivot(u32 axis[2], f32 pivot[2], const v3 min[2], const v3 max[2])
{
    for (u32 i = 0; i < 2; ++i)
    {
        const v3 diff = V3Sub(max[i], min[i]);
        axis[i] = 0;
        for (u32 a = 1; a < 3; ++a)
        {
            if (diff.buf[axis[i]] < diff.buf[a])
            {
                axis[i] = a;
            }
        }
        pivot[i] = min[i].buf[axis[i]] + diff.buf[axis[i]] / 2.0f;
    }
}

static u32 ds_RebuildJobSetup(const u32 job_index)
{
    /*
     *  Dispatch Strategy:
     *
     *      After the initial bounding boxes calculations, each worker waits until either the rebuild phase
     *      has been completed (The dynamic bvh has been rebuilt), or it is assigned an initial range to work 
     *      within (which will seed the worker's work-stealing deque with new range jobs). The worker that 
     *      finalizes the bounding box pass is the first to be assigned range work.
     *
     *      Any further work generated is first prioritized to seed waiting workers, after which any remaining
     *      work generated by a worker is pushed onto its work-stealing deque.
     */

    ProfZone;

    struct ds_DeprecatedRebuildJobPhase *phase = (struct ds_DeprecatedRebuildJobPhase *) g_scheduler->phase;
    struct ds_RebuildJob *job = phase->setup_job + job_index;
    struct ds_Dynamics *pipeline = phase->pipeline;
    struct BVH *bvh = pipeline->bvh + DS_MOTION_DYNAMIC;
    struct ds_ParallelForChain *chain;
    struct ds_ParallelFor *pf;
    u32 low, high;

    ds_Assert(bvh->pool.count >= 2);
    
    /* Update DBVH leaf bounding boxes */
    chain = &phase->pf_proxy_update;
    {
        ProfZoneNamed("Leaf Array Setup");

        struct ds_RebuildThreadCompute *thread = phase->setup_compute + job_index;

        pf = chain->parallel_for + 0;
        ds_ParallelFor(pf, range_index)
        {
            ds_ParallelForRange(&low, &high, pf, range_index);
            for (u32 li = low; li < high; ++li)
            {
                struct ds_RebuildLeaf *leaf = phase->leaf_buf + li;
                struct BVHNode *node = bvh->pool.buf + leaf->index;
                const struct ds_Shape *shape = pipeline->shape_pool.buf + node->bt_child[0];
                node->bbox = ds_ShapeWorldBbox(pipeline, shape);
                node->bbox.min = V3AddConstant(node->bbox.min, -(pipeline->config.solver.speculative_distance + shape->margin));
                node->bbox.max = V3AddConstant(node->bbox.max, pipeline->config.solver.speculative_distance + shape->margin);
                leaf->center = V3Scale(V3Add(node->bbox.min, node->bbox.max), 0.5f);
                thread->min[0] = V3Min(thread->min[0], leaf->center);
                thread->max[0] = V3Max(thread->max[0], leaf->center);
            }
        }

        ProfZoneEnd;
    }
    ds_ParallelForChainWait(chain);

    u32 lock = 0;
    if (AtomicCompareExchangeRlxRlx32(&phase->a_setup_completed, &lock, U32_MAX))
    {
        v3 min[2] = 
        {
            V3(F32_INFINITY, F32_INFINITY, F32_INFINITY),
            V3(F32_INFINITY, F32_INFINITY, F32_INFINITY),
        };
    
        v3 max[2] = 
        {
            V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY),
            V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY),
        };
    
        for (u32 t = 0; t < phase->setup_job_length; ++t)
        {
            min[0] = V3Min(min[0], phase->setup_compute[t].min[0]);
            max[0] = V3Max(max[0], phase->setup_compute[t].max[0]);
        }

        u32 axis[2];
        f32 pivot[2];
        ds_RebuildAxisPivot(axis, pivot, min, max);

        const u32 next = AtomicFetchAddRlx32(&phase->a_internal_next, 1);
        const u32 index = phase->internal_buf[next];
        ds_Assert(next < phase->internal_count);
        bvh->bt.root = index;
        bvh->pool.buf[index].bt_parent = BT_INDEX_NULL;

        job->range = ds_RebuildRangeInit(index, 0, phase->leaf_count, axis[0], pivot[0]);
        AtomicFetchAddRlx32(&phase->a_range_seed_count, 1);
        AtomicStoreRlx32(&job->a_range_ready, 1);
    }

    u32 push_job;
    ds_Spin(    (push_job = AtomicLoadAcq32(&job->a_range_ready)) != 1
             && AtomicLoadRlx32(&phase->a_leaves_completed) < phase->leaf_count
            , 64
            , U32_MAX);

    if (push_job)
    {
        ds_RebuildJobPushDeque(phase, &job->range);
    }

    ProfZoneEnd;

    return push_job;
}

static u32 ds_RebuildJobRange(const u32 job_index)
{
    ProfZone;

    struct ds_DeprecatedRebuildJobPhase *phase = (struct ds_DeprecatedRebuildJobPhase *) g_scheduler->phase;
    struct BVH *bvh = phase->pipeline->bvh + DS_MOTION_DYNAMIC;
    struct ds_RebuildJob *job = phase->range_job + job_index;
    struct ds_RebuildLeaf *leaf = phase->leaf_buf;
    struct ds_Dynamics *pipeline = phase->pipeline;

    struct arena *mem = ArenaPushScratch();
    const struct memArray range_arr = ArenaPushAlignedAll(mem, sizeof(struct ds_RebuildRange), 4);
    struct ds_RebuildRange *range_buf = range_arr.addr;

    range_buf[0] = job->range;
    u32 work_count = 1;
    u32 jobs_pushed = 0;
    u32 leaves_completed = 0;
    while (work_count--)
    {
        struct ds_RebuildThreadCompute t;
        ds_RebuildThreadComputeInit(&t);
        
        const struct ds_RebuildRange *range = range_buf + work_count;
        u32 low = range->low;
        u32 high = range->high;

        while (low < high)
        {
            while (low < high)
            {
                if (leaf[low].center.buf[range->axis] >= range->pivot)
                {
                    break;
                }

                t.min[0] = V3Min(t.min[0], leaf[low].center);
                t.max[0] = V3Max(t.max[0], leaf[low].center);
                low += 1;
            }

            while (low < high)
            {
                if (leaf[high-1].center.buf[range->axis] < range->pivot)
                {
                    const struct ds_RebuildLeaf tmp = leaf[low];
                    leaf[low] = leaf[high-1];
                    leaf[high-1] = tmp;
                    t.min[0] = V3Min(t.min[0], leaf[low].center);
                    t.max[0] = V3Max(t.max[0], leaf[low].center);
                    t.min[1] = V3Min(t.min[1], leaf[high-1].center);
                    t.max[1] = V3Max(t.max[1], leaf[high-1].center);
                    low += 1;
                    high -= 1;
                    break;
                }

                t.min[1] = V3Min(t.min[1], leaf[high-1].center);
                t.max[1] = V3Max(t.max[1], leaf[high-1].center);
                high -= 1;
            }
        }

        t.count[0] = low - range->low;
        t.count[1] = range->high - low;
        if (t.count[0] == 0 || t.count[1] == 0)
        {
            t.count[0] = (range->high - range->low) / 2;
            t.count[1] = range->high - range->low - t.count[0];
            ds_RebuildLeafSetMinMax(&t.min[0], &t.max[0], leaf + range->low, t.count[0]);
            ds_RebuildLeafSetMinMax(&t.min[1], &t.max[1], leaf + range->low + t.count[0], t.count[1]);
        }
 
        const u32 parent = range->internal_index;
        const u32 base[2] =
        {
            range->low,
            range->low + t.count[0],
        };

        u32 axis[2];
        f32 pivot[2];
        ds_RebuildAxisPivot(axis, pivot, t.min, t.max);

        for (u32 s = 0; s < 2; ++s)
        {
            if (t.count[s] <= 1)
            {
                leaves_completed += 1;
                const u32 index = leaf[base[s]].index;
                bvh->pool.buf[parent].bt_child[s] = index;
                bvh->pool.buf[index].bt_parent = BT_LEAF_MASK | parent;
            }
            else
            {
                const u32 next = AtomicFetchAddRlx32(&phase->a_internal_next, 1);
                const u32 index = phase->internal_buf[next];
                ds_Assert(next < phase->internal_count);
                bvh->pool.buf[parent].bt_child[s] = index;
                bvh->pool.buf[index].bt_parent = parent;
                if (t.count[s] <= phase->small_leaf_limit || work_count == 0)
                {
                    range_buf[ work_count++ ] = ds_RebuildRangeInit(index, base[s], t.count[s], axis[s], pivot[s]);
                }
                else
                {
                    struct ds_RebuildRange new_range = ds_RebuildRangeInit(index, base[s], t.count[s], axis[s], pivot[s]);
                    jobs_pushed += ds_RebuildJobPush(phase, &new_range);
                }
            }
        }
    }

    AtomicFetchAddRlx32(&phase->a_leaves_completed, leaves_completed);

    ArenaPopScratch();

    ProfZoneEnd;

    return jobs_pushed;
}

u32 ds_DeprecatedRebuildJobPhaseDispatch(const ds_JobId job_id)
{
    const u32 job_index = ds_JobIdIndex(job_id);

    u32 jobs_pushed = 0;
    switch (ds_JobIdTag(job_id))
    {
        case DEPRECATED_REBUILD_JOB_SETUP:
        {
            jobs_pushed = ds_RebuildJobSetup(job_index);
        } break;

        case DEPRECATED_REBUILD_JOB_RANGE:
        {
            jobs_pushed = ds_RebuildJobRange(job_index);
        } break;

        default:
        { 
            ds_AssertString(0, "Unreachable");
        } break;
    }

    return U32_MAX + jobs_pushed;
}

u32 ds_RemovalJobPhaseDispatch(const ds_JobId job_id)
{
    ProfZone;

    struct ds_RemovalJobPhase *phase = (struct ds_RemovalJobPhase *) g_scheduler->phase;
    struct ds_ParallelForChain *chain = &phase->pf;
    struct ds_ParallelFor *pf = chain->parallel_for + 0;
    struct ds_RemovalJob *job = phase->job + ds_JobIdIndex(job_id);
    struct ds_Dynamics *pipeline = phase->pipeline;
    u32 low, high;

    struct arena *frame = g_dynamics_worker[ ds_ThreadSelfIndex() ].frame;
    job->removal_set = ds_BitSetAlloc(frame, pipeline->contact_usage_set.bit_count, 0, NOT_GROWABLE);

    struct ds_BitSet *dirty = &pipeline->shape_dirty_set;
    ds_ParallelFor(pf, range_index)
    {
        ds_ParallelForRange(&low, &high, pf, range_index);
        for (u32 bi = low; bi < high; ++bi)
        {
            struct ds_BitBlock it = ds_BitBlockInit(dirty->bits[bi], bi);
            while (ds_BitBlockHasNext(&it))
            {
                const u32 si = (u32) ds_BitBlockNext(&it);
                const struct ds_Shape *shape = pipeline->shape_pool.buf + si;
                i32 ci = shape->contact_list.first;
                while (ci != DLL_SENTINEL)
                {
                    /*
                     * TODO If both shapes dynamic, we can skip overlap check
                     * if we are iterating over shape 1. 
                     */
                    struct ds_Contact *c = pipeline->contact_pool.buf + ci;
                    const i32 next = (si == c->key.shape[0])
                                   ? c->shape_contact[0].next
                                   : c->shape_contact[1].next;
                    if (!ds_ContactCheckBVHOverlap(pipeline, ci))
                    {
                        ds_BitSetSet(&job->removal_set, ci, 1);
                    }
                    ci = next;
                }
            }
        }
    }

    ProfZoneEnd;

    return U32_MAX;
}

u32 ds_RebuildJobPhaseDispatch(const ds_JobId job_id)
{
    ProfZone;

    struct ds_RebuildJobPhase *phase = (struct ds_RebuildJobPhase *) g_scheduler->phase;
    struct ds_ParallelForChain *chain = &phase->pf;
    struct ds_ParallelFor *pf = chain->parallel_for + 0;
    struct DBVHWide *bvh = phase->bvh;
    u32 low, high;

    struct arena *frame = g_dynamics_worker[ ds_ThreadSelfIndex() ].frame;
    ds_ParallelFor(pf, range_index)
    {
        ds_ParallelForRange(&low, &high, pf, range_index);
        for (u32 si = low; si < high; ++si)
        {
            DBVHWideSubtreeRebuild(frame, bvh, phase->subtrees.buf[si]);
        }
    }

    ProfZoneEnd;

    return U32_MAX;
}

static void RebuildSubtrees(struct ds_Dynamics *pipeline, struct DBVHWide *bvh, struct DBVHWideWalk *walk, const u32 subtree_limit, const u32 leaf_rebuild_budget)
{
    struct ds_RebuildJobPhase *rebuild_phase = pipeline->runtime.rebuild_phase;
    {
        ProfZoneNamed("JobPhase(Rebuild)");

        ArenaPushRecord(pipeline->runtime.mem_tick);

        ds_JobPhaseBegin(&rebuild_phase->phase);

        rebuild_phase->bvh = bvh;
        rebuild_phase->subtrees = DBVHWideSubtreesOnWalk(pipeline->runtime.mem_tick, walk, bvh, subtree_limit, leaf_rebuild_budget);
        rebuild_phase->pf = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 1);
        ds_ParallelForInit(rebuild_phase->pf.parallel_for, (u32) rebuild_phase->subtrees.length, 1);

        const u32 job_count = g_scheduler->worker_count;
        ds_JobPhaseReserve(&rebuild_phase->phase, REBUILD_JOB, job_count);
        for (u32 i = 0; i < job_count; ++i)
        {
            ds_WSDequePushBottom(g_scheduler->seed_deque, ds_JobIdInit(REBUILD_JOB, i));
        }

        AtomicStoreRlx32(&g_scheduler->a_seeds_remaining, job_count);
        ds_JobPhaseAddFetchRemaining(&rebuild_phase->phase, job_count);
        ds_WSDequePublish(g_scheduler->seed_deque);
        for (u32 i = 1; i < g_scheduler->worker_count; ++i)
        {
            SemaphorePost(&g_scheduler->jobs_are_available);
        }

        ds_MasterRunAvailableJobs();

        ds_JobPhaseEnd();

        ArenaPopRecord(pipeline->runtime.mem_tick);

        ProfZoneEnd;
    }
}

static void SolveConstraints(struct ds_Dynamics *pipeline) 
{
    struct ds_SolverJobPhase *solver_phase = pipeline->runtime.solver_phase;
    {
    	ProfZoneNamed("JobPhase(Solve)");
        pipeline->runtime.profile->ns_solverphase_start = ds_TimeNs();

        ds_JobPhaseBegin(&solver_phase->phase);

        solver_phase->pf_body_update = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 1);
        solver_phase->pf_contact_init = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, CG_COLOR_COUNT);
        solver_phase->pf_joint_init = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, CG_COLOR_COUNT);
        solver_phase->pf_external_forces = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 1);
        solver_phase->pf_contact_warmup = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, CG_COLOR_COUNT);
        solver_phase->pf_joint_warmup = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, CG_COLOR_COUNT);
        solver_phase->pf_velocity_solve = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 2*g_solver_config->pgs_iteration_count*CG_COLOR_COUNT);
        solver_phase->pf_integrate = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 1);
        solver_phase->pf_cache_impulse_and_position_init = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, CG_COLOR_COUNT);
        solver_phase->pf_position_solve = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 2*g_solver_config->ngs_iteration_count*CG_COLOR_COUNT);
        solver_phase->pf_orientation = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 1);

        struct ds_ParallelFor *pfb = solver_phase->pf_body_update.parallel_for;
        struct ds_ParallelFor *pfef = solver_phase->pf_external_forces.parallel_for;
        struct ds_ParallelFor *pfin = solver_phase->pf_integrate.parallel_for;
        struct ds_ParallelFor *pfo = solver_phase->pf_orientation.parallel_for;
        //TODO: this range size is random hardcoded value, change
        ds_ParallelForInit(pfb + 0, pipeline->solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.count, 32);
        ds_ParallelForInit(pfef + 0, pipeline->solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.count, 32);
        ds_ParallelForInit(pfin + 0, pipeline->solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.count, 32);
        ds_ParallelForInit(pfo + 0, pipeline->solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.count, 32);
        solver_phase->proxy_range = ArenaPush(pipeline->runtime.mem_tick, pfo->range_count*sizeof(struct ds_ProxyRange));

        struct ds_ParallelFor *pfci = solver_phase->pf_contact_init.parallel_for;
        struct ds_ParallelFor *pfji = solver_phase->pf_joint_init.parallel_for;
        struct ds_ParallelFor *pfcw = solver_phase->pf_contact_warmup.parallel_for;
        struct ds_ParallelFor *pfjw = solver_phase->pf_joint_warmup.parallel_for;
        struct ds_ParallelFor *pfvs = solver_phase->pf_velocity_solve.parallel_for;
        struct ds_ParallelFor *pfcp = solver_phase->pf_cache_impulse_and_position_init.parallel_for;
        struct ds_ParallelFor *pfps = solver_phase->pf_position_solve.parallel_for;
        for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
        {
            struct ds_CGraphColor *color = pipeline->cgraph.color + ci;
            const u32 cc_count = color->contact_pool.count;
            const u32 js_count = color->joint_sim_pool.count;
            //TODO: this range size is random hardcoded value, change
            u32 cc_per_range = (ci == CG_SERIAL_COLOR)
                ? cc_count + 1
                : 8;
            u32 js_per_range = (ci == CG_SERIAL_COLOR)
                ? js_count + 1
                : 8;

            ds_ParallelForInit(pfci + ci, cc_count, cc_per_range);
            ds_ParallelForInit(pfji + ci, js_count, js_per_range);
            ds_ParallelForInit(pfcw + ci, cc_count, cc_per_range);
            ds_ParallelForInit(pfjw + ci, js_count, js_per_range);
            ds_ParallelForInit(pfcp + ci, cc_count, cc_per_range);

            /* the iteration chains hold the colour's joints at 2*(iteration*colours + colour), its contacts after */
            for (u32 pgsi = 0; pgsi < g_solver_config->pgs_iteration_count; ++pgsi)
            {
                const u32 pfi = 2*(pgsi*CG_COLOR_COUNT + ci);
                ds_ParallelForInit(pfvs + pfi, js_count, js_per_range);
                ds_ParallelForInit(pfvs + pfi + 1, cc_count, cc_per_range);
            }

            for (u32 pgsi = 0; pgsi < g_solver_config->ngs_iteration_count; ++pgsi)
            {
                const u32 pfi = 2*(pgsi*CG_COLOR_COUNT + ci);
                ds_ParallelForInit(pfps + pfi, js_count, js_per_range);
                ds_ParallelForInit(pfps + pfi + 1, cc_count, cc_per_range);
            }
        }

        solver_phase->pipeline = pipeline;
        solver_phase->job_count = g_scheduler->worker_count;
        solver_phase->job = ArenaPushZero(pipeline->runtime.mem_tick, solver_phase->job_count*sizeof(struct ds_SolverJob));
        ds_JobPhaseReserve(&solver_phase->phase, SOLVER_JOB_SEED, solver_phase->job_count);

        for (u32 i = 0; i < solver_phase->job_count; ++i)
        {
            ds_WSDequePushBottom(g_scheduler->seed_deque, ds_JobIdInit(SOLVER_JOB_SEED, i));
        }

        AtomicStoreRlx32(&g_scheduler->a_seeds_remaining, solver_phase->job_count);
        ds_JobPhaseAddFetchRemaining(&solver_phase->phase, solver_phase->job_count);
        ds_WSDequePublish(g_scheduler->seed_deque);
        for (u32 i = 1; i < g_scheduler->worker_count; ++i)
        {
            SemaphorePost(&g_scheduler->jobs_are_available);
        }

	    ds_MasterRunAvailableJobs();
        
        ds_JobPhaseEnd();

        pipeline->runtime.profile->ns_solverphase_end = ds_TimeNs();
    	ProfZoneEnd;
    }

    /* joint breaking events: OR the workers' sets block by block (clearing them), the bits walked in joint index order */
    {
        const struct ds_BitSet *set = &pipeline->runtime.worker[0].joint_breaking_set;
        for (u64 b = 0; b < set->block_count; ++b)
        {
            u64 block = 0;
            for (u32 w = 0; w < pipeline->runtime.worker_count; ++w)
            {
                u64 *bits = pipeline->runtime.worker[w].joint_breaking_set.bits + b;
                block |= *bits;
                *bits = 0;
            }

            struct ds_BitBlock it = ds_BitBlockInit(block, b);
            while (ds_BitBlockHasNext(&it))
            {
                const u64 joint_index = ds_BitBlockNext(&it);
                PhysicsEventJointBreaking(pipeline, pipeline->joint_pool.buf[joint_index].id);
            }
        }
    }

    {
        struct ds_ParallelFor *pf = solver_phase->pf_orientation.parallel_for + 0;
        /* the rebuild decision counts the dynamic proxies only: the kinematic tree is never rebuilt */
        f32 dirty_count = 0; 
        f32 reinsert_count = 0;
        u32 kinematic_count = 0;
        for (u32 ri = 0; ri < pf->range_count; ++ri)
        {
            const struct ds_ProxyRange *range = solver_phase->proxy_range + ri;
            dirty_count += range->count - range->kinematic_count;
            reinsert_count += range->reinsert_count;
            kinematic_count += range->kinematic_count;
        }

        ds_Assert(dirty_count >= reinsert_count);
        if (dirty_count || kinematic_count)
        {
            pipeline->runtime.profile->ns_rebuildphase_start = ds_TimeNs();

            const u32 rebuild = !(dirty_count <= 1 || reinsert_count / dirty_count < g_numerics_config->dbvh_reinsert_threshold);
            if (!rebuild)
            {
                ProfZoneNamed("DBVH Update");
                for (u32 ri = 0; ri < pf->range_count; ++ri)
                {
                    const struct ds_ProxyRange *range = solver_phase->proxy_range + ri;
                    for (u32 pi = 0; pi < range->count; ++pi)
                    {
                        const struct ds_ProxyDirty *dirty = range->proxy + pi;
                        ds_BitSetSet(&pipeline->shape_dirty_set, dirty->shape, 1);
                        if (dirty->reinsert)
                        {
                            ProfZoneNamed("Reinsert");
                            struct ds_Shape *shape = pipeline->shape_pool.buf + dirty->shape;
                            struct BVH *bvh = pipeline->bvh + ds_ShapeMotion(shape);
                    	    DBVHRemove(bvh, shape->proxy);
                    	    shape->proxy = DBVHInsert(bvh, shape->body, dirty->shape, shape->pool_flags, &dirty->bbox);
                            ProfZoneEnd;
                        }
                    }
                }
                ProfZoneEnd;
            }
            else
            {       
                /* 
                 * the rebuild sets every dynamic leaf. Kinematic proxies must still be
                 * dirtied and possibly reset. 
                 */
                for (u32 ri = 0; ri < pf->range_count; ++ri)
                {
                    const struct ds_ProxyRange *range = solver_phase->proxy_range + ri;
                    if (range->kinematic_count == 0)
                    {
                        continue;
                    }

                    for (u32 pi = 0; pi < range->count; ++pi)
                    {
                        const struct ds_ProxyDirty *dirty = range->proxy + pi;
                        struct ds_Shape *shape = pipeline->shape_pool.buf + dirty->shape;
                        if (ds_ShapeDynamicCheck(shape))
                        {
                            continue;
                        }

                        ds_BitSetSet(&pipeline->shape_dirty_set, dirty->shape, 1);
                        if (dirty->reinsert)
                        {
                            struct BVH *bvh = pipeline->bvh + DS_MOTION_KINEMATIC;
                            DBVHRemove(bvh, shape->proxy);
                            shape->proxy = DBVHInsert(bvh, shape->body, dirty->shape, shape->pool_flags, &dirty->bbox);
                        }
                    }
                }

                struct ds_DeprecatedRebuildJobPhase *deprecated_rebuild_phase = pipeline->runtime.deprecated_rebuild_phase;
                {
                	ProfZoneNamed("JobPhase(DeprecatedRebuild)");

                    ArenaPushRecord(pipeline->runtime.mem_tick);

                    ds_JobPhaseBegin(&deprecated_rebuild_phase->phase);

                    deprecated_rebuild_phase->pf_proxy_update = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 1); 
                    {
                        ProfZoneNamed("LeafArray Ordering");

                        const struct ds_BitSet *leaf_usage = &pipeline->bvh[DS_MOTION_DYNAMIC].leaf_set;
                        deprecated_rebuild_phase->leaf_count = BTLeafCount(pipeline->bvh[DS_MOTION_DYNAMIC].bt);
                        deprecated_rebuild_phase->leaf_buf = ArenaPushAligned(pipeline->runtime.mem_tick, deprecated_rebuild_phase->leaf_count*sizeof(struct ds_RebuildLeaf), DS_CACHE_LINE);

                        u32 li = 0;
                        for (u32 block = 0; block < leaf_usage->block_count; ++block)
                        {
                            struct ds_BitBlock it = ds_BitBlockInit(leaf_usage->bits[block], block);
                            while (ds_BitBlockHasNext(&it))
                            {
                                deprecated_rebuild_phase->leaf_buf[li++].index = (u32) ds_BitBlockNext(&it);
                            }
                        }

                        ProfZoneEnd;
                    }

                    {
                        ProfZoneNamed("InternalArray Setup");

                        const struct ds_BitSet *internal_usage = &pipeline->bvh[DS_MOTION_DYNAMIC].internal_set;
                        deprecated_rebuild_phase->internal_count = pipeline->bvh[DS_MOTION_DYNAMIC].bt.count - deprecated_rebuild_phase->leaf_count;
                        deprecated_rebuild_phase->internal_buf = ArenaPushAligned(pipeline->runtime.mem_tick, deprecated_rebuild_phase->internal_count*sizeof(u32), DS_CACHE_LINE);

                        u32 ii = 0;
                        for (u32 block = 0; block < internal_usage->block_count; ++block)
                        {
                            struct ds_BitBlock it = ds_BitBlockInit(internal_usage->bits[block], block);
                            while (ds_BitBlockHasNext(&it))
                            {
                                deprecated_rebuild_phase->internal_buf[ii++] = (u32) ds_BitBlockNext(&it);
                            }
                        }

                        ProfZoneEnd;
                    }

                    //TODO: this range size and limit are non-tested values (for performance)
                    deprecated_rebuild_phase->leaf_block_size = 8;
                    ds_ParallelForInit(deprecated_rebuild_phase->pf_proxy_update.parallel_for, deprecated_rebuild_phase->leaf_count, deprecated_rebuild_phase->leaf_block_size);

                    deprecated_rebuild_phase->small_leaf_limit = 256;
                    deprecated_rebuild_phase->pipeline = pipeline;
                    deprecated_rebuild_phase->setup_job_length = g_scheduler->worker_count;
                    deprecated_rebuild_phase->setup_job = ArenaPushAlignedZero(pipeline->runtime.mem_tick, deprecated_rebuild_phase->setup_job_length*sizeof(struct ds_RebuildJob), DS_CACHE_LINE);
                    AtomicStoreRlx32(&deprecated_rebuild_phase->a_setup_completed, 0);
                    AtomicStoreRlx32(&deprecated_rebuild_phase->a_leaves_completed, 0);
                    AtomicStoreRlx32(&deprecated_rebuild_phase->a_internal_next, 0);
                    AtomicStoreRlx32(&deprecated_rebuild_phase->a_range_seed_count, 0);

                    deprecated_rebuild_phase->setup_compute = ArenaPushAligned(pipeline->runtime.mem_tick, deprecated_rebuild_phase->setup_job_length*sizeof(struct ds_RebuildThreadCompute), DS_CACHE_LINE);
                    for (u32 i = 0; i < deprecated_rebuild_phase->setup_job_length; ++i)
                    {
                        AtomicStoreRlx32(&deprecated_rebuild_phase->setup_job[i].a_range_ready, 0);
                        ds_RebuildThreadComputeInit(deprecated_rebuild_phase->setup_compute + i);
                    }

                    struct memArray range_arr = ArenaPushAlignedAll(pipeline->runtime.mem_tick, sizeof(struct ds_RebuildJob), DS_CACHE_LINE);
                    deprecated_rebuild_phase->range_job = range_arr.addr;
                    deprecated_rebuild_phase->range_job_length = (u32) range_arr.len;

                    ds_JobPhaseReserve(&deprecated_rebuild_phase->phase, DEPRECATED_REBUILD_JOB_SETUP, deprecated_rebuild_phase->setup_job_length);

                    for (u32 i = 0; i < deprecated_rebuild_phase->setup_job_length; ++i)
                    {
                        ds_WSDequePushBottom(g_scheduler->seed_deque, ds_JobIdInit(DEPRECATED_REBUILD_JOB_SETUP, i));
                    }

                    AtomicStoreRlx32(&g_scheduler->a_seeds_remaining, deprecated_rebuild_phase->setup_job_length);
                    ds_JobPhaseAddFetchRemaining(&deprecated_rebuild_phase->phase, deprecated_rebuild_phase->setup_job_length);
                    ds_WSDequePublish(g_scheduler->seed_deque);
                    for (u32 i = 1; i < g_scheduler->worker_count; ++i)
                    {
                        SemaphorePost(&g_scheduler->jobs_are_available);
                    }

	                ds_MasterRunAvailableJobs();
                    
                    ds_JobPhaseEnd();

                    /* 
                     * Note: We can essentially make this cost-free by extending RebuildPhase to also
                     * have threads doing thin range work derive the root-box withing that thin range.
                     * The master thread would then gather all thin boxes + necessary leaves and from
                     * there propagate bounding boxes up to the root. However, the serial propagation 
                     * is quite cheap so we skip the parallelization work for now.
                     */
                    BVHPropagateBoundingBoxesFromLeaves(&pipeline->bvh[DS_MOTION_DYNAMIC]);

                    ArenaPopRecord(pipeline->runtime.mem_tick);

                    ProfZoneEnd;
                }
            } 

            pipeline->runtime.profile->ns_rebuildphase_end = ds_TimeNs();

            pipeline->runtime.profile->ns_removalphase_start = ds_TimeNs();

            struct ds_RemovalJobPhase *removal_phase = pipeline->runtime.removal_phase;
            {
            	ProfZoneNamed("JobPhase(ContactRemoval)");

                ArenaPushRecord(pipeline->runtime.mem_tick);

                ds_JobPhaseBegin(&removal_phase->phase);

                removal_phase->pipeline = pipeline;
                removal_phase->pf = ds_ParallelForChainAlloc(pipeline->runtime.mem_tick, 1); 
                ds_ParallelForInit(removal_phase->pf.parallel_for, (u32) pipeline->shape_dirty_set.block_count, 1);
                removal_phase->job_count = g_scheduler->worker_count;
                removal_phase->job = ArenaPushAlignedZero(pipeline->runtime.mem_tick, removal_phase->job_count*sizeof(struct ds_RemovalJob), DS_CACHE_LINE);

                ds_JobPhaseReserve(&removal_phase->phase, REMOVAL_JOB, removal_phase->job_count);
                for (u32 i = 0; i < removal_phase->job_count; ++i)
                {
                    ds_WSDequePushBottom(g_scheduler->seed_deque, ds_JobIdInit(REMOVAL_JOB, i));
                }

                AtomicStoreRlx32(&g_scheduler->a_seeds_remaining, removal_phase->job_count);
                ds_JobPhaseAddFetchRemaining(&removal_phase->phase, removal_phase->job_count);
                ds_WSDequePublish(g_scheduler->seed_deque);
                for (u32 i = 1; i < g_scheduler->worker_count; ++i)
                {
                    SemaphorePost(&g_scheduler->jobs_are_available);
                }

	            ds_MasterRunAvailableJobs();
                
                ds_JobPhaseEnd();

                {
                    ProfZoneNamed("Contact Deallocation");

                    for (u64 bi = 0; bi < pipeline->contact_usage_set.block_count; ++bi)
                    {
                        u64 block = removal_phase->job[0].removal_set.bits[bi];
                        for (u32 ji = 1; ji < g_scheduler->worker_count; ++ji)
                        {
                            block |= removal_phase->job[ji].removal_set.bits[bi];
                        }

                        struct ds_BitBlock it = ds_BitBlockInit(block, bi);
                        while (ds_BitBlockHasNext(&it))
                        {
                            ds_ContactRemove(pipeline, (u32) ds_BitBlockNext(&it), 1);
                        }
                    }

                    ProfZoneEnd;
                }

                ArenaPopRecord(pipeline->runtime.mem_tick);

                ProfZoneEnd;
            } 

            if (rebuild)
            {
                const struct ds_BitSet *usage = &pipeline->shape_dynamic_usage_set;
                for (u64 block = 0; block < usage->block_count; ++block)
                {
                    pipeline->shape_dirty_set.bits[block] = usage->bits[block];
                }
            }

            pipeline->runtime.profile->ns_removalphase_end = ds_TimeNs();
        }
    }
        
    /* DBVH3 and DBVHWide beside the dynamic tree: re-insert the shapes that left their leaf, sweep, and measure the trees */
    {
        const struct ds_SolverSet *awake = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
        struct ds_DynamicsProfile *profile = pipeline->runtime.profile;
        struct DBVH3 *dbvh3 = &pipeline->dbvh3;

        ArenaPushRecord(pipeline->runtime.mem_tick);
        struct memArray arr = ArenaPushAlignedAll(pipeline->runtime.mem_tick, sizeof(struct ds_ProxyDirty), 8);
        struct ds_ProxyDirty *dirty = arr.addr;
        u32 dirty_count = 0;
        const struct ds_Shape *shape = NULL;
        for (u32 i = 0; i < awake->body_sim_pool.count; ++i)
        {
            const struct ds_Body *body = pipeline->body_pool.buf + awake->body_sim_pool.buf[i].body;
            if (!ds_BodyDynamicCheck(body))
            {
                continue;
            }

            for (u32 j = body->shape_list.first; (i32) j != DLL_SENTINEL; j = shape->body_shape.next)
            {
                shape = pipeline->shape_pool.buf + j;
                struct aabb bbox = ds_ShapeWorldBbox(pipeline, shape);
                bbox.min = V3AddConstant(bbox.min, -g_solver_config->speculative_distance);
                bbox.max = V3AddConstant(bbox.max, g_solver_config->speculative_distance);
                if (AabbContains(&dbvh3->leaf.buf[shape->proxy_dbvh3].bbox, &bbox))
                {
                    continue;
                }

                if (dirty_count == arr.len)
                {
                    Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
                    FatalCleanupAndExit();
                }

                dirty[dirty_count] = (struct ds_ProxyDirty)
                {
                    .bbox =
                    {
                        .min = V3AddConstant(bbox.min, -shape->margin),
                        .max = V3AddConstant(bbox.max, shape->margin),
                    },
                    .shape = j,
                };
                dirty_count += 1;
            }
        }

        const u64 ns_reinsert_start = ds_TimeNs();
        {
            ProfZoneNamed("DBVH3 Reinsert");
            for (u32 i = 0; i < dirty_count; ++i)
            {
                DBVH3Reinsert(dbvh3, pipeline->shape_pool.buf[dirty[i].shape].proxy_dbvh3, &dirty[i].bbox);
            }
            ProfZoneEnd;
        }

        {
            ProfZoneNamed("DBVHWide Reinsert");
            for (u32 i = 0; i < dirty_count; ++i)
            {
                DBVHWideReinsertGreedy(&pipeline->dbvh_wide, pipeline->shape_pool.buf[dirty[i].shape].proxy_dbvh_wide, &dirty[i].bbox);
            }
            ProfZoneEnd;
        }

        const u64 ns_partial_start = ds_TimeNs();
        /* a re-insert buys 4 nodes of the rebuild sweep, paid 1024 at a time; unpaid nodes carry over, up to about one sweep */
        pipeline->dbvh3_sweep_debt = U32Min(pipeline->dbvh3_sweep_debt + 4*dirty_count, 8*dbvh3->node.count);
        if (pipeline->dbvh3_sweep_debt >= 1024)
        {
            ProfZoneNamed("DBVH3 Partial3");
            pipeline->dbvh3_sweep_debt -= 1024;
            DBVH3RebuildPartial3(dbvh3, dbvh3->rebuild_window_size, 1024);
            ProfZoneEnd;
        }
        const u64 ns_partial_end = ds_TimeNs();
        ArenaPopRecord(pipeline->runtime.mem_tick);

        /* the walk is back at the root: the top is rebuilt, alone in its tick, and the next tick starts a new round */
        if (pipeline->dbvh_wide_walk.depth == 0 && pipeline->dbvh_wide_walk.next == DBVH_WIDE_UP)
        {
            ArenaPushRecord(pipeline->runtime.mem_tick);
            ds_Array(u32) line;
            ds_Array(u32) free;
            DBVHWideSubtreeLine(pipeline->runtime.mem_tick, &line, &free, &pipeline->dbvh_wide, g_config->dynamics_top_rebuild_limit);
            DBVHWideTopRebuild(pipeline->runtime.mem_tick, &pipeline->dbvh_wide, line, free);
            ArenaPopRecord(pipeline->runtime.mem_tick);
            pipeline->dbvh_wide_walk = (struct DBVHWideWalk) { 0 };
        }
        else
        {
            RebuildSubtrees(pipeline, &pipeline->dbvh_wide, &pipeline->dbvh_wide_walk, g_config->dynamics_subtree_limit, g_config->dynamics_leaf_rebuild_budget);
        }

        /* a tree's area: the boxes of its internal nodes, summed */
        const struct BVH *dbvh = pipeline->bvh + DS_MOTION_DYNAMIC;
        f32 dbvh_area = 0.0f;
        for (u32 i = 0; i < dbvh->pool.count_max; ++i)
        {
            const struct BVHNode *node = dbvh->pool.buf + i;
            if (ds_PoolSlotAllocated(node) && !BTLeafCheck(node))
            {
                const v3 hw = V3Scale(V3Sub(node->bbox.max, node->bbox.min), 0.5f);
                dbvh_area += hw.x*(hw.y + hw.z) + hw.y*hw.z;
            }
        }

        f32 dbvh3_area = 0.0f;
        for (u32 i = 0; i < dbvh3->node.count; ++i)
        {
            const struct DBVH3Node *node = dbvh3->node.buf + i;
            const v3 hw = V3Scale(V3Sub(node->bbox.max, node->bbox.min), 0.5f);
            dbvh3_area += hw.x*(hw.y + hw.z) + hw.y*hw.z;
        }

        profile->ns_dbvh3_reinsert_duration = ns_partial_start - ns_reinsert_start;
        profile->ns_dbvh3_partial_duration = ns_partial_end - ns_partial_start;
        profile->dbvh3_reinsert_count = dirty_count;
        profile->dbvh_area = dbvh_area;
        profile->dbvh3_area = dbvh3_area;

        fprintf(stderr, "dbvh: %f\t dbhv3: %f\t New/Old: %f\n", dbvh_area, dbvh3_area, dbvh3_area / dbvh_area);
    }

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    ds_BitSetClear(&pipeline->island_high_energy_set, 0);
    pipeline->island_to_split = ds_IslandIdNull();

    /* sleeping off: the rest timers stay zero (ds_DynamicsSleepDisable), no island is split or put to sleep */
    if (!g_solver_config->sleep_enabled)
    {
        return;
    }

    /*
     * Fallback split candidate: a high-energy island with a removed constraint holding a body that has rested
     * past the threshold. The island may have fallen apart (a cut rope, a box rolled off a pile), and the
     * resting part can only sleep once the split has made it its own island. The sleepiest body wins.
     */
    ds_IslandId fallback_island = ds_IslandIdNull();
    f32 fallback_low_velocity_time = F32_MIN_NEGATIVE_NORMAL;
    f32 global_max_low_velocity_time = F32_MIN_NEGATIVE_NORMAL;

    for (u32 i = 0; i < active->island_pool.count; ++i)
    {
        const u32 isi = active->island_pool.buf[i];
        const struct ds_Island *island = pipeline->island_pool.buf + isi; 
		f32 min_low_velocity_time = F32_MAX_POSITIVE_NORMAL;
		f32 max_low_velocity_time = F32_MIN_NEGATIVE_NORMAL;

        struct ds_Body *body;
        for (i32 bi = island->body_list.first; bi != DLL_SENTINEL; bi = body->island_body.next)
        {
            body = pipeline->body_pool.buf + bi;
            const struct ds_BodyCompute *compute = active->body_compute_pool.buf + body->sim;
			const f32 lv_sq = V3Dot(compute->linear_velocity, compute->linear_velocity);
			const f32 av_sq = V3Dot(compute->angular_velocity, compute->angular_velocity);
            /* a kinematic body rests only at exactly zero velocity: below the limits it would sleep and stop */
			u32 resting = (lv_sq <= g_solver_config->sleep_linear_velocity_sq_limit && av_sq <= g_solver_config->sleep_angular_velocity_sq_limit);
            if (ds_BodyKinematicCheck(body))
            {
                resting = (lv_sq == 0.0f && av_sq == 0.0f);
            }

			if (resting)
			{
				body->low_velocity_time += pipeline->timestep;
			}
            else
            {
                body->low_velocity_time = 0.0f;
            }
			min_low_velocity_time = F32Min(min_low_velocity_time, body->low_velocity_time);
			max_low_velocity_time = F32Max(max_low_velocity_time, body->low_velocity_time);
        }

        /* integrate final solver velocities and update bodies and find lowest low_velocity time */
	    if (min_low_velocity_time < g_solver_config->sleep_time_threshold)
	    {
            ds_BitSetSet(&pipeline->island_high_energy_set, i, 1);
            if (island->constraint_remove_count
                    && max_low_velocity_time >= g_solver_config->sleep_time_threshold
                    && fallback_low_velocity_time < max_low_velocity_time)
            {
                fallback_low_velocity_time = max_low_velocity_time;
                fallback_island = island->id;
            }
	    }
        else if (global_max_low_velocity_time < min_low_velocity_time && island->constraint_remove_count)
        {
            global_max_low_velocity_time = min_low_velocity_time;
            pipeline->island_to_split = island->id; 
        }
    }

    /* a low-energy island first: it sleeps right after its split */
    if (ds_IslandIdNullCheck(pipeline->island_to_split))
    {
        pipeline->island_to_split = fallback_island;
    }

    for (u64 block = 0; block < pipeline->island_high_energy_set.block_count; ++block)
	{
        const u64 sleep_block = ~pipeline->island_high_energy_set.bits[block];
        struct ds_BitBlock it = ds_BitBlockInit(sleep_block, block);
		while (ds_BitBlockHasNext(&it))
		{

            const u32 i = (u32) ds_BitBlockPeekNext(&it);
            if (i >= active->island_pool.count)
            {
                goto DONE;
            }

            u32 pop = 1;
            const u32 isi = active->island_pool.buf[i];
            const struct ds_Island *island = pipeline->island_pool.buf + isi;
            if (island->constraint_remove_count == 0)
            {
                if (i != active->island_pool.count-1 && ds_BitSetGet(&pipeline->island_high_energy_set, active->island_pool.count-1) == 0)
                {
                    pop = 0;
                }
                ds_SolverSetSleep(pipeline, isi);
	            PhysicsEventIslandAsleep(pipeline, island->id);
                active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
            }

            if (pop)
            {
                ds_BitBlockNext(&it);
            }
		}
	}
DONE:;
}

void ds_DynamicsSleepEnable(struct ds_Dynamics *pipeline)
{
	ds_Assert(pipeline->config.solver.sleep_enabled == 0);
	if (pipeline->config.solver.sleep_enabled)
	{
        return;
    }

	pipeline->config.solver.sleep_enabled = 1;
}

void ds_DynamicsSleepDisable(struct ds_Dynamics *pipeline)
{
	ds_Assert(pipeline->config.solver.sleep_enabled == 1);
	if (!pipeline->config.solver.sleep_enabled)
    {
        return;
    }
	
	pipeline->config.solver.sleep_enabled = 0;
    for (u32 set_index = 0; set_index < pipeline->solver_set_pool.count_max; ++set_index)
    {
        struct ds_SolverSet *set = pipeline->solver_set_pool.buf + set_index;
        if (ds_PoolSlotAllocated(set))
        {
            ds_SolverSetWakeUp(pipeline, set_index);
        }
	}

    const struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    for (u32 i = 0; i < active->body_sim_pool.count; ++i)
    {
        pipeline->body_pool.buf[ active->body_sim_pool.buf[i].body ].low_velocity_time = 0.0f;
    }
}

void ds_DynamicsSimulateFrame(struct ds_Dynamics *pipeline)
{
    pipeline->runtime.profile->ns_frame_start = ds_TimeNs();

	/* broadphase => narrowphase => solve => integrate */
    CollisionDetection(pipeline);
	SolveConstraints(pipeline);
    ds_SensorPhase(pipeline);

    ds_DynamicsDrawFrameEnd(pipeline);

    for (u32 i = 0; i < pipeline->runtime.worker_count; ++i)
    {
        ds_DynamicsMetricsAdd(&pipeline->runtime.metrics, &pipeline->runtime.worker[i].metrics);
    }
    //ds_DynamicsMetricsPrint(stderr, &pipeline->runtime.metrics);

	PHYSICS_PIPELINE_VALIDATE(pipeline);

    pipeline->runtime.profile->ns_frame_end = ds_TimeNs();
}

static void ds_DynamicsProfileBegin(struct ds_Dynamics *pipeline)
{
    ds_Assert(PowerOfTwoCheck(pipeline->runtime.profile_length));
    const u32 pi = (u32) (pipeline->runtime.profile_next & (pipeline->runtime.profile_length-1));
    pipeline->runtime.profile = pipeline->runtime.profile_buf + pi;
    pipeline->runtime.profile_next += 1;
}

static void ds_DynamicsProfileEnd(struct ds_Dynamics *pipeline)
{
    struct ds_DynamicsProfile *p = pipeline->runtime.profile;

    p->ns_frame_duration = p->ns_frame_end - p->ns_frame_start;
    p->ns_broadphase_duration = p->ns_broadphase_end - p->ns_broadphase_start;
    p->ns_narrowphase_duration = p->ns_narrowphase_end - p->ns_narrowphase_start;
    p->ns_solverphase_duration = p->ns_solverphase_end - p->ns_solverphase_start;
    p->ns_rebuildphase_duration = p->ns_rebuildphase_end - p->ns_rebuildphase_start;
    p->ns_removalphase_duration = p->ns_removalphase_end - p->ns_removalphase_start;

    //ds_DynamicsProfilePrint(stderr, p);

    if (p->ns_frame_duration > pipeline->ns_tick)
    {
        const f32 ms_frame_duration = (f32) p->ns_frame_duration / NSEC_PER_MSEC;
        const f32 ms_frame_budget = (f32) pipeline->ns_tick / NSEC_PER_MSEC;
        Log(T_PHYSICS, S_ERROR, "Dynamics time budget surpassed! %f > %f (ms)", ms_frame_duration, ms_frame_budget);
    }
}

void ds_DynamicsProfilePrint(FILE *file, const struct ds_DynamicsProfile *p)
{
    const f32 ms_frame_duration = (f32) p->ns_frame_duration / NSEC_PER_MSEC;
    const f32 ms_broadphase_duration = (f32) p->ns_broadphase_duration / NSEC_PER_MSEC;
    const f32 ms_narrowphase_duration = (f32) p->ns_narrowphase_duration / NSEC_PER_MSEC;
    const f32 ms_solverphase_duration = (f32) p->ns_solverphase_duration / NSEC_PER_MSEC;
    const f32 ms_rebuildphase_duration = (f32) p->ns_rebuildphase_duration / NSEC_PER_MSEC;
    const f32 ms_removalphase_duration = (f32) p->ns_removalphase_duration / NSEC_PER_MSEC;

    const f32 ms_broadphase_perc = 100.0f * ms_broadphase_duration / ms_frame_duration;
    const f32 ms_narrowphase_perc = 100.0f * ms_narrowphase_duration / ms_frame_duration;
    const f32 ms_solverphase_perc = 100.0f * ms_solverphase_duration / ms_frame_duration;
    const f32 ms_rebuildphase_perc = 100.0f * ms_rebuildphase_duration / ms_frame_duration;
    const f32 ms_removalphase_perc = 100.0f * ms_removalphase_duration / ms_frame_duration;

    fprintf(file, "================= Profile ==============\n");
    fprintf(file, "        Time: %fms (100.0%%)\n", ms_frame_duration);
    fprintf(file, "  Broadphase: %fms (%f%%)\n", ms_broadphase_duration, ms_broadphase_perc);
    fprintf(file, " Narrowphase: %fms (%f%%)\n", ms_narrowphase_duration, ms_narrowphase_perc);
    fprintf(file, " Solverphase: %fms (%f%%)\n", ms_solverphase_duration, ms_solverphase_perc);
    fprintf(file, "Rebuildphase: %fms (%f%%)\n", ms_rebuildphase_duration, ms_rebuildphase_perc);
    fprintf(file, "Removalphase: %fms (%f%%)\n", ms_removalphase_duration, ms_removalphase_perc);
    fprintf(file, "   DBVH area: %f\n", p->dbvh_area);
    fprintf(file, "  DBVH3 area: %f\n", p->dbvh3_area);
    fprintf(file, "DBVH3 insert: %fms (%u re-inserts)\n", (f32) p->ns_dbvh3_reinsert_duration / NSEC_PER_MSEC, p->dbvh3_reinsert_count);
    fprintf(file, " DBVH3 sweep: %fms\n", (f32) p->ns_dbvh3_partial_duration / NSEC_PER_MSEC);
}


void ds_DynamicsTick(struct arena *tmp, struct ds_Dynamics *pipeline, const u64 ns_tick)
{
	ProfZone;

    ds_Assert(g_dynamics_config == &pipeline->config);
    pipeline->ns_tick = ns_tick;
    pipeline->timestep = (f32) ns_tick / NSEC_PER_SEC;
    ds_Assert(pipeline->runtime.mem_tick == NULL);
    pipeline->runtime.mem_tick = tmp;
    ArenaPushRecord(tmp);
	pipeline->frames_completed += 1;
    ds_DynamicsClearFrame(pipeline);

    ds_DynamicsProfileBegin(pipeline);
    {
	    ds_DynamicsSimulateFrame(pipeline);
    }
    ds_DynamicsProfileEnd(pipeline);

    ArenaPopRecord(tmp);
    pipeline->runtime.mem_tick = NULL;
	ProfZoneEnd;
}

u64 ds_DynamicsHash(const struct ds_Dynamics *pipeline)
{
    XXH3_state_t* state = XXH3_createState();
    if (!state)
    {
	    Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
	    FatalCleanupAndExit();
    }

    XXH3_64bits_reset(state);
    for (u32 i = 0; i < pipeline->body_pool.count_max; ++i)
    {
        const struct ds_Body *body = pipeline->body_pool.buf + i;
        if (!ds_PoolSlotAllocated(body))
        {
            continue;
        }

        const struct ds_SolverSet *set = pipeline->solver_set_pool.buf + body->set;
        const struct ds_BodySim *sim = set->body_sim_pool.buf + body->sim;

        XXH3_64bits_update(state, &i, sizeof(u32));
        XXH3_64bits_update(state, &body->pool_flags, sizeof(body->pool_flags));
        XXH3_64bits_update(state, &sim->world.position, sizeof(v3f64));
        XXH3_64bits_update(state, &sim->world.rotation, sizeof(q));
        if (body->set == SOLVER_SET_ACTIVE)
        {
            const struct ds_BodyCompute *compute = set->body_compute_pool.buf + body->sim;
            XXH3_64bits_update(state, &compute->linear_velocity, sizeof(v3));
            XXH3_64bits_update(state, &compute->angular_velocity, sizeof(v3));
        }
    }

    const u64 hash = XXH3_64bits_digest(state);
    XXH3_freeState(state);
    return hash;
}

u32f32 ds_DynamicsRayCastParameter(const struct ds_Dynamics *pipeline, const struct rayWorld *ray, const u32 filter)
{
    /* the one direction check for the whole query: the per-shape raycasts assume dir != 0 (a NaN
     * direction passes on to their asserts instead of being hidden as a miss) */
    if (V3Dot(ray->dir, ray->dir) <= 0.0f)
    {
        return u32f32_inline(U32_MAX, F32_INFINITY);
    }

    /* the BVHs hold f32 world boxes, searched with the demoted ray; shapes test the f64 ray */
    const struct ray ray_bvh = { .origin = V3F64Demote(ray->origin), .dir = ray->dir };
    struct arena *tmp = ArenaPushScratch();

    u32f32 hit = u32f32_inline(U32_MAX, F32_INFINITY);
    for (u32 b = 0; b < 3; ++b)
    {
        struct BVHCastInfo info = BVHRayCastInit(tmp, pipeline->bvh + b, &ray_bvh);
        info.hit = hit;
        while (info.hit_queue.count)
        {
            const u32f32 tuple = MQPop(&info.hit_queue);
            if (info.hit.f < tuple.f)
            {
                break;
            }

            if (BTLeafCheck(info.node + tuple.u))
            {
                if (info.node[tuple.u].pool_flags & filter)
                {
                    continue;
                }

                const u32 si = info.node[tuple.u].bt_child[0];
                const struct ds_Shape *shape = pipeline->shape_pool.buf + si;
                const f32 t = ds_ShapeRayCastParameter(pipeline, shape, ray);
                if (t < info.hit.f)
                {
                    info.hit = u32f32_inline(si, t);
                }
            }
            else
            {
                BVHCastTestAndPushChildren(&info, tuple);
            }
        }

        hit = info.hit;
        ArenaFlush(tmp);
    }

    ArenaPopScratch();

    return hit;
}

struct ds_PhysicsEvent *ds_PhysicsEventPush(struct ds_Dynamics *pipeline)
{
	struct slot slot = ds_PoolAdd(pipeline->event_pool);
    DLLAppend(pipeline->event_list, pipeline->event_pool.buf, slot.index, node);
	struct ds_PhysicsEvent *event = slot.address;
	event->ns = pipeline->frames_completed * pipeline->ns_tick;
	return event;
}

void ds_DynamicsPrintUsage(const struct ds_Dynamics *pipeline)
{
    fprintf(stderr, "Physics:\n");
    fprintf(stderr, "\tbodies:                      %u\n", pipeline->body_pool.count);
    fprintf(stderr, "\tshapes:                      %u\n", pipeline->shape_pool.count);
    fprintf(stderr, "\tdynamic_bvh nodes:           %u\n", pipeline->bvh[DS_MOTION_DYNAMIC].pool.count);
    fprintf(stderr, "\tevents:                      %u\n", pipeline->event_pool.count);
    fprintf(stderr, "\tislands:                     %u\n", pipeline->island_pool.count);
    fprintf(stderr, "\tcontacts:                    %u\n", pipeline->contact_pool.count);
}
