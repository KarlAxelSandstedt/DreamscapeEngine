/*
==========================================================================
    Copyright (C) 2026 Axel Sandstedt 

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


struct slot ds_SensorLookup(const struct ds_Dynamics *pipeline, const ds_ShapeId sensor)
{
    struct slot slot = { .address = NULL, .index = U32_MAX };
    const struct ds_Shape *shape = ds_ShapeLookup(pipeline, sensor).address;
    if (shape && ds_ShapeSensorCheck(shape))
    {
        slot.address = pipeline->sensor_pool.buf + shape->sensor;
        slot.index = shape->sensor;
    }

    return slot;
}

ds_Array(ds_SensorData) ds_SensorFetchBodyData(struct arena *mem, const struct ds_Dynamics *pipeline, const ds_ShapeId sensor, const u64 ns_sim)
{
    ds_Array(ds_SensorData) data = { .buf = NULL, .length = 0, .base = U32_MAX };
    const struct ds_Sensor *s = ds_SensorLookup(pipeline, sensor).address;
    if (!s || s->body_pair_list.count == 0)
    {
        return data;
    }

    data.buf = ArenaPush(mem, s->body_pair_list.count*sizeof(struct ds_SensorData));
    if (!data.buf)
    {
        return data;
    }

    const struct ds_SensorBodyPair *pair = NULL;
    for (i32 i = s->body_pair_list.first; i != DLL_SENTINEL; i = pair->sensor_body_pair.next)
    {
        pair = pipeline->sensor_body_pair_pool.buf + i;

        /* removed since the last phase: its pair goes with the next one */
        if (!ds_BodyLookup(pipeline, pair->body).address)
        {
            continue;
        }

        ds_Assert(ns_sim >= pair->ns_overlap_start);
        data.buf[data.length] = (struct ds_SensorData)
        {
            .body = pair->body,
            .external_id = pipeline->body_external_pool.buf[ ds_BodyIdIndex(pair->body) ].id,
            .ns_overlap_start = pair->ns_overlap_start,
            .ns_overlap = ns_sim - pair->ns_overlap_start,
        };
        data.length += 1;
    }

    ArenaPopPacked(mem, (s->body_pair_list.count - data.length)*sizeof(struct ds_SensorData));
    return data;
}

ds_Array(ds_SensorData) ds_SensorFetchShapeData(struct arena *mem, const struct ds_Dynamics *pipeline, const ds_ShapeId sensor, const u64 ns_sim)
{
    ds_Array(ds_SensorData) data = { .buf = NULL, .length = 0, .base = U32_MAX };
    const struct ds_Sensor *s = ds_SensorLookup(pipeline, sensor).address;
    if (!s || s->shape_pair_list.count == 0)
    {
        return data;
    }

    data.buf = ArenaPush(mem, s->shape_pair_list.count*sizeof(struct ds_SensorData));
    if (!data.buf)
    {
        return data;
    }

    const struct ds_SensorShapePair *pair = NULL;
    for (i32 i = s->shape_pair_list.first; i != DLL_SENTINEL; i = pair->sensor_shape_pair.next)
    {
        pair = pipeline->sensor_shape_pair_pool.buf + i;

        /* removed since the last phase: its pair goes with the next one */
        if (!ds_ShapeLookup(pipeline, pair->shape).address)
        {
            continue;
        }

        ds_Assert(ns_sim >= pair->ns_overlap_start);
        data.buf[data.length] = (struct ds_SensorData)
        {
            .shape = pair->shape,
            .external_id = pipeline->shape_auxilliary_pool.buf[ ds_ShapeIdIndex(pair->shape) ].external.id,
            .ns_overlap_start = pair->ns_overlap_start,
            .ns_overlap = ns_sim - pair->ns_overlap_start,
        };
        data.length += 1;
    }

    ArenaPopPacked(mem, (s->shape_pair_list.count - data.length)*sizeof(struct ds_SensorData));
    return data;
}

struct ds_SensorPairKey ds_SensorPairKeyInit(const u32 sensor, const u64 visitor)
{
    return (struct ds_SensorPairKey) { .visitor = visitor, .sensor = sensor };
}

u32 ds_SensorPairKeyHash(const struct ds_SensorPairKey key)
{
    /* the fields as two words: the struct's own bytes include its padding */
    const u64 words[2] = { key.visitor, key.sensor };
    return (u32) XXH3_64bits(words, sizeof(words));
}

struct slot ds_SensorBodyPairLookup(const struct ds_Dynamics *pipeline, const struct ds_SensorPairKey key)
{
    struct slot slot = { .address = NULL, .index = U32_MAX };
    const u32 hash = ds_SensorPairKeyHash(key);
    for (u32 i = ds_HashMapFirst(&pipeline->sensor_body_pair_map, hash); i != HASH_NULL; i = ds_HashMapNext(&pipeline->sensor_body_pair_map, i))
    {
        struct ds_SensorBodyPair *pair = pipeline->sensor_body_pair_pool.buf + i;
        if (pair->sensor == key.sensor && pair->body.val == key.visitor)
        {
            slot.address = pair;
            slot.index = i;
            break;
        }
    }

    return slot;
}

struct slot ds_SensorBodyPairAdd(struct ds_Dynamics *pipeline, const u32 sensor_index, const u32 body_index)
{
    struct ds_Sensor *sensor = pipeline->sensor_pool.buf + sensor_index;
    const struct ds_Body *body = pipeline->body_pool.buf + body_index;

    const u32 old_max = pipeline->sensor_body_pair_pool.count_max;
    const struct slot slot = ds_PoolAdd(pipeline->sensor_body_pair_pool);
    struct ds_SensorBodyPair *pair = slot.address;
    if (old_max != pipeline->sensor_body_pair_pool.count_max)
    {
        pair->generation = 0;
    }
    pair->generation += 1;

    pair->ns_overlap_start = pipeline->frames_completed * pipeline->ns_tick;
    pair->body = ds_BodyIdInit(body_index, body->generation);
    pair->sensor = sensor_index;
    DLLFlush(pair->shape_pair_list);
    DLLAppend(sensor->body_pair_list, pipeline->sensor_body_pair_pool.buf, slot.index, sensor_body_pair);
    ds_HashMapAdd(&pipeline->sensor_body_pair_map, ds_SensorPairKeyHash(ds_SensorPairKeyInit(sensor_index, pair->body.val)), slot.index);

    if (sensor->pool_flags & DS_SENSOR_EMIT_BODY_OVERLAP)
    {
        const ds_ShapeId sensor_id = pipeline->shape_pool.buf[sensor->shape].id;
        const u64 sensor_external = pipeline->shape_auxilliary_pool.buf[sensor->shape].external.id;
        const u64 external = pipeline->body_external_pool.buf[body_index].id;
        PhysicsEventSensorBodyBegin(pipeline, sensor_id, pair->body, sensor_external, external);
    }

    return slot;
}

void ds_SensorBodyPairRemove(struct ds_Dynamics *pipeline, const u32 body_pair_index)
{
    struct ds_SensorBodyPair *pair = pipeline->sensor_body_pair_pool.buf + body_pair_index;
    struct ds_Sensor *sensor = pipeline->sensor_pool.buf + pair->sensor;
    ds_Assert(pair->shape_pair_list.count == 0);

    if (sensor->pool_flags & DS_SENSOR_EMIT_BODY_OVERLAP)
    {
        const ds_ShapeId sensor_id = pipeline->shape_pool.buf[sensor->shape].id;
        const u64 sensor_external = pipeline->shape_auxilliary_pool.buf[sensor->shape].external.id;
        u64 external = DS_EXTERNAL_ID_NULL;
        if (ds_BodyLookup(pipeline, pair->body).address)
        {
            external = pipeline->body_external_pool.buf[ ds_BodyIdIndex(pair->body) ].id;
        }

        PhysicsEventSensorBodyEnd(pipeline, sensor_id, pair->body, sensor_external, external);
    }

    DLLRemove(sensor->body_pair_list, pipeline->sensor_body_pair_pool.buf, body_pair_index, sensor_body_pair);
    ds_HashMapRemove(&pipeline->sensor_body_pair_map, ds_SensorPairKeyHash(ds_SensorPairKeyInit(pair->sensor, pair->body.val)), body_pair_index);
    ds_PoolRemove(pipeline->sensor_body_pair_pool, body_pair_index);
}

struct slot ds_SensorShapePairLookup(const struct ds_Dynamics *pipeline, const struct ds_SensorPairKey key)
{
    struct slot slot = { .address = NULL, .index = U32_MAX };
    const u32 hash = ds_SensorPairKeyHash(key);
    for (u32 i = ds_HashMapFirst(&pipeline->sensor_shape_pair_map, hash); i != HASH_NULL; i = ds_HashMapNext(&pipeline->sensor_shape_pair_map, i))
    {
        struct ds_SensorShapePair *pair = pipeline->sensor_shape_pair_pool.buf + i;
        if (pair->sensor == key.sensor && pair->shape.val == key.visitor)
        {
            slot.address = pair;
            slot.index = i;
            break;
        }
    }

    return slot;
}

struct slot ds_SensorShapePairAdd(struct ds_Dynamics *pipeline, const u32 sensor_index, const u32 shape_index)
{
    struct ds_Sensor *sensor = pipeline->sensor_pool.buf + sensor_index;
    const struct ds_Shape *visitor = pipeline->shape_pool.buf + shape_index;
    const struct ds_Body *visitor_body = pipeline->body_pool.buf + visitor->body;

    const ds_BodyId body_id = ds_BodyIdInit(visitor->body, visitor_body->generation);
    u32 body_pair_index = ds_SensorBodyPairLookup(pipeline, ds_SensorPairKeyInit(sensor_index, body_id.val)).index;
    if (body_pair_index == U32_MAX)
    {
        body_pair_index = ds_SensorBodyPairAdd(pipeline, sensor_index, visitor->body).index;
    }

    /* after the add: it may move the body pair pool */
    struct ds_SensorBodyPair *body_pair = pipeline->sensor_body_pair_pool.buf + body_pair_index;

    const u32 old_max = pipeline->sensor_shape_pair_pool.count_max;
    const struct slot slot = ds_PoolAdd(pipeline->sensor_shape_pair_pool);
    struct ds_SensorShapePair *pair = slot.address;
    if (old_max != pipeline->sensor_shape_pair_pool.count_max)
    {
        pair->generation = 0;
    }
    pair->generation += 1;

    if (pipeline->sensor_shape_pair_usage_set.bit_count <= slot.index)
    {
        ds_BitSetIncreaseSize(&pipeline->sensor_shape_pair_usage_set, pipeline->sensor_shape_pair_usage_set.bit_count << 1, 0);
    }
    ds_BitSetSet(&pipeline->sensor_shape_pair_usage_set, slot.index, 1);

    const u64 ns = pipeline->frames_completed * pipeline->ns_tick;
    if (sensor->shape_pair_list.count == 0)
    {
        sensor->ns_overlap_start = ns;
    }

    pair->ns_overlap_start = ns;
    pair->shape = visitor->id;
    pair->sensor = sensor_index;
    pair->body_pair = body_pair_index;
    DLLAppend(sensor->shape_pair_list, pipeline->sensor_shape_pair_pool.buf, slot.index, sensor_shape_pair);
    DLLAppend(body_pair->shape_pair_list, pipeline->sensor_shape_pair_pool.buf, slot.index, body_shape_pair);
    ds_HashMapAdd(&pipeline->sensor_shape_pair_map, ds_SensorPairKeyHash(ds_SensorPairKeyInit(sensor_index, pair->shape.val)), slot.index);

    if (sensor->pool_flags & DS_SENSOR_EMIT_SHAPE_OVERLAP)
    {
        const ds_ShapeId sensor_id = pipeline->shape_pool.buf[sensor->shape].id;
        const u64 sensor_external = pipeline->shape_auxilliary_pool.buf[sensor->shape].external.id;
        const u64 external = pipeline->shape_auxilliary_pool.buf[shape_index].external.id;
        PhysicsEventSensorShapeBegin(pipeline, sensor_id, pair->shape, sensor_external, external);
    }

    return slot;
}

void ds_SensorShapePairRemove(struct ds_Dynamics *pipeline, const u32 shape_pair_index)
{
    struct ds_SensorShapePair *pair = pipeline->sensor_shape_pair_pool.buf + shape_pair_index;
    struct ds_Sensor *sensor = pipeline->sensor_pool.buf + pair->sensor;
    struct ds_SensorBodyPair *body_pair = pipeline->sensor_body_pair_pool.buf + pair->body_pair;

    if (sensor->pool_flags & DS_SENSOR_EMIT_SHAPE_OVERLAP)
    {
        const ds_ShapeId sensor_id = pipeline->shape_pool.buf[sensor->shape].id;
        const u64 sensor_external = pipeline->shape_auxilliary_pool.buf[sensor->shape].external.id;
        u64 external = DS_EXTERNAL_ID_NULL;
        if (ds_ShapeLookup(pipeline, pair->shape).address)
        {
            external = pipeline->shape_auxilliary_pool.buf[ ds_ShapeIdIndex(pair->shape) ].external.id;
        }

        PhysicsEventSensorShapeEnd(pipeline, sensor_id, pair->shape, sensor_external, external);
    }

    DLLRemove(sensor->shape_pair_list, pipeline->sensor_shape_pair_pool.buf, shape_pair_index, sensor_shape_pair);
    DLLRemove(body_pair->shape_pair_list, pipeline->sensor_shape_pair_pool.buf, shape_pair_index, body_shape_pair);
    if (body_pair->shape_pair_list.count == 0)
    {
        ds_SensorBodyPairRemove(pipeline, pair->body_pair);
    }

    ds_HashMapRemove(&pipeline->sensor_shape_pair_map, ds_SensorPairKeyHash(ds_SensorPairKeyInit(pair->sensor, pair->shape.val)), shape_pair_index);
    ds_BitSetSet(&pipeline->sensor_shape_pair_usage_set, shape_pair_index, 0);
    ds_PoolRemove(pipeline->sensor_shape_pair_pool, shape_pair_index);
}

/*
 * The sensors in blocks [low, high) of sensor_usage_set: the pairs found again get their bit in touched; the
 * overlaps without a pair are pushed on mem, in sensor order, and returned with their count. Reads the pipeline
 * only.
 */
static struct ds_SensorHit *ds_SensorSearchRange(struct arena *mem, u32 *hit_count, struct ds_BitSet *touched, const struct ds_Dynamics *pipeline, const u32 low, const u32 high)
{
    struct memArray arr = ArenaPushAlignedAll(mem, sizeof(struct ds_SensorHit), sizeof(u32));
    struct ds_SensorHit *hit = arr.addr;
    u32 count = 0;

    struct arena *tmp = ArenaPushScratch();
    for (u64 block = low; block < high; ++block)
    {
        struct ds_BitBlock it = ds_BitBlockInit(pipeline->sensor_usage_set.bits[block], block);
        while (ds_BitBlockHasNext(&it))
        {
            const u32 si = (u32) ds_BitBlockNext(&it);
            const struct ds_Sensor *sensor = pipeline->sensor_pool.buf + si;
            const struct ds_Shape *shape = pipeline->shape_pool.buf + sensor->shape;
            const struct BVH *sensor_bvh = ds_ShapeStaticCheck(shape) ? &pipeline->static_sensor_bvh : &pipeline->moving_sensor_bvh;
            const struct BVHLeaf *leaf = sensor_bvh->leaf.buf + shape->proxy;
            for (u32 m = 0; m < 3; ++m)
            {
                ArenaPushRecord(tmp);
                const ds_Array(u32) hits = BVHQuery(tmp, pipeline->bvh + m, &leaf->bbox, 0, leaf->filter, 0);
                for (u32 h = 0; h < hits.length; ++h)
                {
                    const u32 vi = hits.buf[h];
                    const struct ds_Shape *visitor = pipeline->shape_pool.buf + vi;
                    ds_Assert(!(pipeline->bvh[m].leaf.buf[visitor->proxy].category & leaf->filter));
                    if (visitor->body == shape->body)
                    {
                        continue;
                    }

                    if (!ds_ShapeTest(pipeline, shape, visitor))
                    {
                        continue;
                    }

                    const u32 pair = ds_SensorShapePairLookup(pipeline, ds_SensorPairKeyInit(si, visitor->id.val)).index;
                    if (pair != U32_MAX)
                    {
                        ds_BitSetSet(touched, pair, 1);
                    }
                    else
                    {
                        if (count == arr.len)
                        {
                            Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
                            FatalCleanupAndExit();
                        }

                        hit[count] = (struct ds_SensorHit) { .sensor = si, .shape = vi };
                        count += 1;
                    }
                }
                ArenaPopRecord(tmp);
            }
        }
    }
    ArenaPopScratch();

    ArenaPopPacked(mem, sizeof(struct ds_SensorHit)*(arr.len - count));
    *hit_count = count;
    return hit;
}

u32 ds_SensorJobPhaseDispatch(const ds_JobId job_id)
{
    ProfZone;

    struct ds_SensorJobPhase *phase = (struct ds_SensorJobPhase *) g_scheduler->phase;
    struct ds_ParallelForChain *chain = &phase->pf;
    struct ds_ParallelFor *pf = chain->parallel_for + 0;
    struct ds_SensorJob *job = phase->job + ds_JobIdIndex(job_id);
    const struct ds_Dynamics *pipeline = phase->pipeline;
    u32 low, high;

    struct arena *frame = g_dynamics_worker[ ds_ThreadSelfIndex() ].frame;
    job->touched = ds_BitSetAlloc(frame, pipeline->sensor_shape_pair_usage_set.bit_count, 0, NOT_GROWABLE);

    ds_ParallelFor(pf, range_index)
    {
        ProfZoneNamed("Sensor Block");

        ds_ParallelForRange(&low, &high, pf, range_index);
        struct ds_SensorRange *range = phase->range + range_index;
        range->hit = ds_SensorSearchRange(frame, &range->count, &job->touched, pipeline, low, high);

        ProfZoneEnd;
    }

    ProfZoneEnd;

    return U32_MAX;
}

void ds_SensorPhase(struct ds_Dynamics *pipeline)
{
    if (pipeline->sensor_pool.count)
    {
        ProfZoneNamed("JobPhase(Sensor)");

        struct ds_SensorJobPhase *phase = pipeline->runtime.sensor_phase;
        struct arena *mem = pipeline->runtime.mem_tick;
        ArenaPushRecord(mem);

        /* the CCD's new pairs first, in range order */
        const struct ds_SolverJobPhase *solver_phase = pipeline->runtime.solver_phase;
        const struct ds_ParallelFor *pfo = solver_phase->pf_orientation.parallel_for + 0;
        for (u32 ri = 0; ri < pfo->range_count; ++ri)
        {
            const ds_Array(ds_SensorHit) sensors_hit = solver_phase->proxy_range[ri].sensors_hit;
            for (u32 i = 0; i < sensors_hit.length; ++i)
            {
                const struct ds_SensorHit *hit = sensors_hit.buf + i;
                ds_Assert(ds_SensorShapePairLookup(pipeline, ds_SensorPairKeyInit(hit->sensor, pipeline->shape_pool.buf[hit->shape].id.val)).index == U32_MAX);
                ds_SensorShapePairAdd(pipeline, hit->sensor, hit->shape);
            }
        }

        ds_JobPhaseBegin(&phase->phase);

        phase->pipeline = pipeline;
        phase->pf = ds_ParallelForChainAlloc(mem, 1);
        ds_ParallelForInit(phase->pf.parallel_for, (u32) pipeline->sensor_usage_set.block_count, 1);
        phase->range = ArenaPush(mem, phase->pf.parallel_for->range_count*sizeof(struct ds_SensorRange));
        phase->job_count = g_scheduler->worker_count;
        phase->job = ArenaPushAlignedZero(mem, phase->job_count*sizeof(struct ds_SensorJob), DS_CACHE_LINE);

        ds_JobPhaseReserve(&phase->phase, SENSOR_JOB, phase->job_count);
        for (u32 i = 0; i < phase->job_count; ++i)
        {
            ds_WSDequePushBottom(g_scheduler->seed_deque, ds_JobIdInit(SENSOR_JOB, i));
        }

        AtomicStoreRlx32(&g_scheduler->a_seeds_remaining, phase->job_count);
        ds_JobPhaseAddFetchRemaining(&phase->phase, phase->job_count);
        ds_WSDequePublish(g_scheduler->seed_deque);
        for (u32 i = 1; i < g_scheduler->worker_count; ++i)
        {
            SemaphorePost(&g_scheduler->jobs_are_available);
        }

        ds_MasterRunAvailableJobs();

        ds_JobPhaseEnd();

        /* in use and touched by no job: removed */
        for (u64 bi = 0; bi < pipeline->sensor_shape_pair_usage_set.block_count; ++bi)
        {
            u64 block = phase->job[0].touched.bits[bi];
            for (u32 ji = 1; ji < phase->job_count; ++ji)
            {
                block |= phase->job[ji].touched.bits[bi];
            }

            struct ds_BitBlock it = ds_BitBlockInit(pipeline->sensor_shape_pair_usage_set.bits[bi] & ~block, bi);
            while (ds_BitBlockHasNext(&it))
            {
                ds_SensorShapePairRemove(pipeline, (u32) ds_BitBlockNext(&it));
            }
        }

        /* the new pairs, in range order */
        for (u32 r = 0; r < phase->pf.parallel_for->range_count; ++r)
        {
            const struct ds_SensorRange *range = phase->range + r;
            for (u32 i = 0; i < range->count; ++i)
            {
                ds_SensorShapePairAdd(pipeline, range->hit[i].sensor, range->hit[i].shape);
            }
        }

        ArenaPopRecord(mem);

        ProfZoneEnd;
    }
}
