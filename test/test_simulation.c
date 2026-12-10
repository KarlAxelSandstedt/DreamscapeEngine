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

#include "ds_test.h"
#include "ds_init.h"
#include "ds_simulation.h"
#include "ds_server.h"
#include "ds_compact_size.h"
#include "ds_geometry.h"

/* 1 if every field of a and b is the same (floats by their bits) */
static u32 SimConfigTestEqual(const struct ds_SimConfig *a, const struct ds_SimConfig *b)
{
    u32 equal = 1;
    for (u32 i = 0; i < 4; ++i)
    {
        equal = equal && a->seed[i] == b->seed[i];
    }

    for (u32 i = 0; i < SIM_SYSTEM_COUNT; ++i)
    {
        equal = equal && a->us_system_tick[i] == b->us_system_tick[i];
    }

    return equal;
}

/*
 * Round trip of the default config and of a config with every field changed (given and generated seeds);
 * the stream advances by exactly ds_SimConfigSerializeBitPackedSize. Reads that must fail with the config zeroed and the
 * stream unchanged: a truncated stream, a wrong version word, a stream off its byte boundary, and every
 * out-of-range value (zero seed, nonzero external tick, zero and too-slow system ticks).
 */
static struct test_Output SimConfigSerializeTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_SimConfig changed = ds_SimConfigDefault();
    const u64 seed[4] = { 0x1234, 0, 0xabcdef, U64_MAX };
    ds_SimConfigSeed(&changed, seed);
    TEST_TRUE(changed.seed[0] == 0x1234 && changed.seed[3] == U64_MAX);

    /* the all-zero seed is rejected: the default seed instead */
    const u64 zero[4] = { 0, 0, 0, 0 };
    struct ds_SimConfig rejected = changed;
    ds_SimConfigSeed(&rejected, zero);
    const struct ds_SimConfig def = ds_SimConfigDefault();
    TEST_TRUE(rejected.seed[0] == def.seed[0] && rejected.seed[1] == def.seed[1] && rejected.seed[2] == def.seed[2] && rejected.seed[3] == def.seed[3]);
    for (u32 i = 0; i < SIM_SYSTEM_COUNT; ++i)
    {
        changed.us_system_tick[i] = 1000 * (i + 1);
    }

    struct ds_SimConfig generated = ds_SimConfigDefault();
    ds_SimConfigGenerateSeed(&generated);
    TEST_TRUE((generated.seed[0] | generated.seed[1] | generated.seed[2] | generated.seed[3]) != 0);

    const struct ds_SimConfig valid[3] = { ds_SimConfigDefault(), changed, generated };
    for (u32 c = 0; c < 3; ++c)
    {
        const u64 size = ds_SimConfigSerializeBitPackedSize(&valid[c]) / 8;
        struct SS ss = SSAlloc(env->mem_1, size + 16);
        TEST_NOT_EQUAL(NULL, ss.buf);

        ds_SimConfigSerializeBitPacked(&ss, &valid[c]);
        TEST_EQUAL(8*size, ss.bit_index);

        struct ds_SimConfig read = { 0 };
        ss.bit_index = 0;
        TEST_EQUAL(1, ds_SimConfigTryDeserializeBitPacked(&ss, &read));
        TEST_EQUAL(8*size, ss.bit_index);
        TEST_EQUAL(1, SimConfigTestEqual(&valid[c], &read));

        /* truncated: one byte short */
        struct SS truncated = SSBuffered(ss.buf, size - 1);
        read = changed;
        TEST_EQUAL(0, ds_SimConfigTryDeserializeBitPacked(&truncated, &read));
        TEST_EQUAL(0, truncated.bit_index);
        TEST_EQUAL(0, read.seed[0] | read.us_system_tick[SIM_SYSTEM_DYNAMICS]);

        /* wrong version: the first word */
        ss.bit_index = 0;
        SSWriteU32Le(&ss, 0xffffffffu);
        ss.bit_index = 0;
        TEST_EQUAL(0, ds_SimConfigTryDeserializeBitPacked(&ss, &read));
        TEST_EQUAL(0, ss.bit_index);
    }

    /* out-of-range values survive the write and fail the read */
    struct ds_SimConfig invalid[3];
    for (u32 i = 0; i < 3; ++i)
    {
        invalid[i] = changed;
    }
    invalid[0].seed[0] = invalid[0].seed[1] = invalid[0].seed[2] = invalid[0].seed[3] = 0;
    invalid[1].us_system_tick[SIM_SYSTEM_DYNAMICS] = 0;
    invalid[2].us_system_tick[SIM_SYSTEM_GAME] = DS_SIM_TICK_US_MAX + 1;

    for (u32 i = 0; i < 3; ++i)
    {
        const u64 size = ds_SimConfigSerializeBitPackedSize(&invalid[i]) / 8;
        struct SS ss = SSAlloc(env->mem_1, size);
        TEST_NOT_EQUAL(NULL, ss.buf);
        ds_SimConfigSerializeBitPacked(&ss, &invalid[i]);
        ss.bit_index = 0;

        struct ds_SimConfig read = changed;
        TEST_EQUAL(0, ds_SimConfigTryDeserializeBitPacked(&ss, &read));
        TEST_EQUAL(0, ss.bit_index);
        TEST_EQUAL(0, read.seed[0] | read.us_system_tick[SIM_SYSTEM_DYNAMICS]);
    }

    /* the valid boundaries pass */
    struct ds_SimConfig edge = changed;
    edge.us_system_tick[SIM_SYSTEM_DYNAMICS] = 1;
    edge.us_system_tick[SIM_SYSTEM_GAME] = DS_SIM_TICK_US_MAX;
    {
        const u64 size = ds_SimConfigSerializeBitPackedSize(&edge) / 8;
        struct SS ss = SSAlloc(env->mem_1, size);
        ds_SimConfigSerializeBitPacked(&ss, &edge);
        ss.bit_index = 0;
        struct ds_SimConfig read = { 0 };
        TEST_EQUAL(1, ds_SimConfigTryDeserializeBitPacked(&ss, &read));
        TEST_EQUAL(1, SimConfigTestEqual(&edge, &read));
    }

	return output;
}

/* 1 if a and b serialize to the same bytes: every field compared through the stream, floats by their bits */
static u32 DynamicsConfigTestEqual(struct arena *mem, const struct ds_DynamicsConfig *a, const struct ds_DynamicsConfig *b)
{
    const u64 size = ds_DynamicsConfigSerializeBitPackedSize(a) / 8;
    struct SS sa = SSAlloc(mem, size);
    struct SS sb = SSAlloc(mem, size);
    ds_DynamicsConfigSerializeBitPacked(&sa, a);
    ds_DynamicsConfigSerializeBitPacked(&sb, b);

    u32 equal = (sa.bit_index == sb.bit_index);
    for (u64 i = 0; equal && i < size; ++i)
    {
        equal = (sa.buf[i] == sb.buf[i]);
    }

    return equal;
}

/*
 * The default config round trips (the stream advances by exactly the serialize size, the read-back is
 * field-for-field the same), as does a config with the pipeline, solver and numerics values changed. Reads that
 * fail with the config zeroed and the stream unchanged: truncated, off the byte boundary, a wrong version in the
 * config and in each contained config. Out-of-range values are clamped by Derive, on read as well (a capacity
 * rounds up to a power of two, zero iterations to one, baumgarte above 1 to 1, a NaN gravity to 0, an angle above
 * 45 to 45). The draw config round trips on its own, clamped the same way (a flag of 2 to 1, a mode past its
 * count to the last, a negative point size to 0, an infinite colour component to 1).
 */
static struct test_Output DynamicsConfigSerializeTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const struct ds_DynamicsConfig def = ds_DynamicsConfigDefault();

    struct ds_DynamicsConfig changed = def;
    changed.solver.gravity = V3(0.5f, -1.0f, 2.0f);
    changed.initial_size = 64;
    changed.solver.pgs_iteration_count = 2;
    changed.solver.ngs_iteration_count = 1;
    changed.solver.warmup_solver = 0;
    changed.solver.baumgarte_constant = 1.0f;
    changed.solver.max_linear_velocity_magnitude = 0.0f;
    changed.solver.linear_slop = 0.001f;
    changed.solver.sleep_enabled = 0;
    changed.solver.enable_continuous = 0;
    changed.solver.ccd_safe_advancement_factor = 0.25f;
    changed.numerics.gjk_max_iterations = 7;
    changed.numerics.edge_parallel_max_degrees = 45.0f;
    changed.numerics.sat_face_bias = 0.0f;
    changed = ds_DynamicsConfigDerive(&changed);
    TEST_EQUAL(0, DynamicsConfigTestEqual(env->mem_1, &def, &changed));

    const struct ds_DynamicsConfig valid[2] = { def, changed };
    for (u32 c = 0; c < 2; ++c)
    {
        const u64 size = ds_DynamicsConfigSerializeBitPackedSize(&valid[c]) / 8;
        struct SS ss = SSAlloc(env->mem_1, size + 16);
        TEST_NOT_EQUAL(NULL, ss.buf);

        ds_DynamicsConfigSerializeBitPacked(&ss, &valid[c]);
        TEST_EQUAL(8*size, ss.bit_index);

        struct ds_DynamicsConfig read = { 0 };
        ss.bit_index = 0;
        TEST_EQUAL(1, ds_DynamicsConfigTryDeserializeBitPacked(&ss, &read));
        TEST_EQUAL(8*size, ss.bit_index);
        TEST_EQUAL(1, DynamicsConfigTestEqual(env->mem_1, &valid[c], &read));

        struct SS truncated = SSBuffered(ss.buf, size - 1);
        read = changed;
        TEST_EQUAL(0, ds_DynamicsConfigTryDeserializeBitPacked(&truncated, &read));
        TEST_EQUAL(0, truncated.bit_index);
        TEST_EQUAL(0, read.initial_size | read.solver.pgs_iteration_count);

        /* a wrong version word: the config's, then each contained config's (at their offsets in the stream) */
        const u64 version_offset[3] =
        {
            0,
            4 + 4,
            4 + 4 + ds_SolverConfigSerializeBitPackedSize(&valid[c].solver) / 8,
        };
        for (u32 v = 0; v < 3; ++v)
        {
            ss.bit_index = 8*version_offset[v];
            const u32 version = SSReadU32Le(&ss);
            ss.bit_index = 8*version_offset[v];
            SSWriteU32Le(&ss, 0xffffffffu);
            ss.bit_index = 0;
            TEST_EQUAL(0, ds_DynamicsConfigTryDeserializeBitPacked(&ss, &read));
            TEST_EQUAL(0, ss.bit_index);
            ss.bit_index = 8*version_offset[v];
            SSWriteU32Le(&ss, version);
        }
    }

    const f32 nan = (b32) { .u = 0x7fc00000u }.f;
    const f32 inf = (b32) { .u = 0x7f800000u }.f;
    struct ds_DynamicsConfig out = def;
    out.solver.gravity.y = nan;
    out.initial_size = 1000;
    out.solver.pgs_iteration_count = 0;
    out.solver.baumgarte_constant = 1.5f;
    out.solver.linear_slop = 0.0f;
    out.solver.enable_continuous = 2;
    out.solver.ccd_safe_advancement_factor = 2.0f;
    out.numerics.capsule_parallel_max_degrees = 46.0f;

    const struct ds_DynamicsConfig derived = ds_DynamicsConfigDerive(&out);
    const u64 size = ds_DynamicsConfigSerializeBitPackedSize(&out) / 8;
    struct SS ss = SSAlloc(env->mem_1, size);
    TEST_NOT_EQUAL(NULL, ss.buf);
    ds_DynamicsConfigSerializeBitPacked(&ss, &out);
    ss.bit_index = 0;
    struct ds_DynamicsConfig read = changed;
    TEST_EQUAL(1, ds_DynamicsConfigTryDeserializeBitPacked(&ss, &read));
    TEST_EQUAL(8*size, ss.bit_index);
    TEST_EQUAL(1, DynamicsConfigTestEqual(env->mem_1, &derived, &read));

    TEST_TRUE(read.solver.gravity.y == 0.0f);
    TEST_EQUAL(1024u, read.initial_size);
    TEST_EQUAL(1u, read.solver.pgs_iteration_count);
    TEST_TRUE(read.solver.baumgarte_constant == 1.0f);
    TEST_TRUE(read.solver.linear_slop > 0.0f);
    TEST_EQUAL(1u, read.solver.enable_continuous);
    TEST_TRUE(read.solver.ccd_safe_advancement_factor == 1.0f);
    TEST_TRUE(read.numerics.capsule_parallel_max_degrees == 45.0f);

    /* the draw config on its own */
    struct ds_DynamicsDrawConfig draw = ds_DynamicsDrawConfigDefault();
    draw.shape_color_mode = DRAW_COLOR_TOUCHING;
    draw.point_color_mode = DRAW_POINT_GRAPH_COLOR;
    draw.refinement = 3;
    draw.color_point[DRAW_POINT_COLOR_COUNT - 1] = V4(0.1f, 0.2f, 0.3f, 0.4f);
    draw.color_mass_center = V4(0.0f, 0.0f, 0.0f, 0.0f);
    draw.draw_joints = 2;
    draw.point_size = -1.0f;
    draw.color_awake.z = inf;
    draw.color_sensor = V4(0.5f, 0.25f, 0.125f, 0.0625f);
    draw.color_sensed.w = 2.0f;
    draw.draw_kbvh = 3;
    draw.color_kbvh = V4(0.25f, 0.5f, 0.75f, 0.125f);
    const u64 draw_size = ds_DynamicsDrawConfigSerializeSize(&draw);
    struct SS dss = SSAlloc(env->mem_1, draw_size);
    TEST_NOT_EQUAL(NULL, dss.buf);
    ds_DynamicsDrawConfigSerialize(&dss, &draw);
    TEST_EQUAL(8*draw_size, dss.bit_index);
    dss.bit_index = 0;
    struct ds_DynamicsDrawConfig draw_read = { 0 };
    TEST_EQUAL(1, ds_DynamicsDrawConfigTryDeserialize(&dss, &draw_read));
    TEST_EQUAL(8*draw_size, dss.bit_index);
    TEST_EQUAL((u32) DRAW_COLOR_TOUCHING, (u32) draw_read.shape_color_mode);
    TEST_EQUAL((u32) DRAW_POINT_GRAPH_COLOR, (u32) draw_read.point_color_mode);
    TEST_EQUAL(3u, draw_read.refinement);
    TEST_TRUE(draw_read.color_point[DRAW_POINT_COLOR_COUNT - 1].w == 0.4f && draw_read.color_mass_center.w == 0.0f);
    TEST_EQUAL(1u, draw_read.draw_joints);
    TEST_TRUE(draw_read.point_size == 0.0f);
    TEST_TRUE(draw_read.color_awake.z == 1.0f);
    TEST_TRUE(draw_read.color_sensor.x == 0.5f && draw_read.color_sensor.w == 0.0625f);
    TEST_TRUE(draw_read.color_sensed.w == 1.0f && draw_read.color_sensed.x == draw.color_sensed.x);
    TEST_EQUAL(1u, draw_read.draw_kbvh);
    TEST_TRUE(draw_read.color_kbvh.x == 0.25f && draw_read.color_kbvh.w == 0.125f);
    dss.bit_index = 0;
    SSWriteU32Le(&dss, 0xffffffffu);
    dss.bit_index = 0;
    TEST_EQUAL(0, ds_DynamicsDrawConfigTryDeserialize(&dss, &draw_read));
    TEST_EQUAL(0, dss.bit_index);
    TEST_EQUAL(0u, draw_read.refinement);

	return output;
}

/*
 * ds_SimAlloc from the default config (which runs the seed batch) then ds_SimTick with simulation-time deltas and no
 * commands: nothing ticks at time 0 or before the first period, a frame of one dynamics period runs one physics tick
 * and a frame of two runs two, and ds_SimFlush restarts at 0.
 */
static struct test_Output SimTickTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u64 period = config.us_system_tick[SIM_SYSTEM_DYNAMICS];

    struct ds_Sim sim;
    ds_SimAlloc(&sim, &config, &external);
    TEST_EQUAL(0, sim.us_time);
    TEST_EQUAL(1000 * period, sim.dynamics.ns_tick);
    /* the seed batch ran inside ds_SimAlloc: time still 0, the first dynamics tick a period out */
    TEST_EQUAL(1, sim.initialized);
    TEST_EQUAL(0, sim.dynamics.frames_completed);

    ds_CPool(ds_SimCmd) none;
    ds_CPoolAlloc(env->mem_1, none, 1, NOT_GROWABLE);

    /* no time: no tick */
    ds_SimTick(env->mem_2, &sim, NULL, &none, 0);
    TEST_EQUAL(0, sim.us_time);
    TEST_EQUAL(0, sim.dynamics.frames_completed);

    /* no physics tick before its period */
    ds_SimTick(env->mem_2, &sim, NULL, &none, 1);
    TEST_EQUAL(1, sim.us_time);
    TEST_EQUAL(0, sim.dynamics.frames_completed);

    /* one period: the first physics tick; two periods: two */
    ds_SimTick(env->mem_2, &sim, NULL, &none, period - 1);
    TEST_EQUAL(period, sim.us_time);
    TEST_EQUAL(1, sim.dynamics.frames_completed);
    ds_SimTick(env->mem_2, &sim, NULL, &none, 2 * period);
    TEST_EQUAL(3 * period, sim.us_time);
    TEST_EQUAL(3, sim.dynamics.frames_completed);

    /* flush: back to 0, reseeded (the seed batch ran) */
    ds_SimFlush(&sim);
    TEST_EQUAL(0, sim.us_time);
    TEST_EQUAL(0, sim.dynamics.frames_completed);

    ds_SimDealloc(&sim);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * Payloads round trip on hand-written 13-bit pseudo commands (the command serializers are not in yet): the serialized
 * form is dst, cmd_count, the command bits and the bytes holding them. TryDeserializeAndAlias views the stream's bytes and
 * fails on a short stream and nonzero bits past the last command, leaving the stream as before and the payload
 * empty; Append copies a view bit-exact (mid-byte included) into a payload with room, on the heap or an arena, and
 * refuses another dst or a payload without room.
 */
static struct test_Output SimCmdPayloadSerializeTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const u64 cmd_bits = 13;
    const u32 cmd_count = 3;
    const u64 bits = cmd_count * cmd_bits;     /* 39: ends mid-byte */
    const u64 bytes = (bits + 7) / 8;

    struct ds_SimCmdPayload payload = ds_SimCmdPayloadAlloc(NULL, ds_SimIdInit(3, 2), 64);
    for (u32 i = 0; i < cmd_count; ++i)
    {
        SSWriteU64Partial(&payload.stream, i + 1, cmd_bits);
    }
    payload.cmd_count = cmd_count;

    const u64 size = ds_SimCmdPayloadSerializeSize(&payload);
    TEST_EQUAL(16 + bytes, size);
    struct SS ss = SSAlloc(NULL, size);
    ds_SimCmdPayloadSerialize(&ss, &payload);
    TEST_EQUAL(8*size, ss.bit_index);
    TEST_EQUAL(0, ss.buf[size - 1] >> (bits & 7));     /* the unused bits of the last byte are zero */

    /* a view: whatever the payload held is replaced, the bits read back in place */
    ss.bit_index = 0;
    struct ds_SimCmdPayload view = ds_SimCmdPayloadEmpty(ds_SimIdInit(4, 2));
    TEST_EQUAL(1, ds_SimCmdPayloadTryDeserializeAndAlias(&ss, &view));
    TEST_EQUAL(8*size, ss.bit_index);
    TEST_TRUE(ds_SimIdEqual(payload.dst, view.dst) && view.stream.buf == ss.buf + 16 && !view.stream.heap_allocated);
    TEST_EQUAL(cmd_count, view.cmd_count);
    TEST_TRUE(view.stream.bit_index == bits && view.stream.bit_count == bits);
    struct SS back = SSBuffered(view.stream.buf, bytes);
    for (u32 i = 0; i < cmd_count; ++i)
    {
        TEST_EQUAL(i + 1, SSReadU64Partial(&back, cmd_bits));
    }

    /* short streams: the header cut, the bytes cut; nonzero bits past the last command */
    struct ds_SimCmdPayload bad = ds_SimCmdPayloadEmpty(payload.dst);
    struct SS truncated = SSBuffered(ss.buf, 15);
    TEST_EQUAL(0, ds_SimCmdPayloadTryDeserializeAndAlias(&truncated, &bad));
    TEST_EQUAL(0, truncated.bit_index);
    truncated = SSBuffered(ss.buf, size - 1);
    TEST_EQUAL(0, ds_SimCmdPayloadTryDeserializeAndAlias(&truncated, &bad));
    TEST_EQUAL(0, truncated.bit_index);
    ss.buf[size - 1] |= 0x80;
    ss.bit_index = 0;
    TEST_EQUAL(0, ds_SimCmdPayloadTryDeserializeAndAlias(&ss, &bad));
    TEST_TRUE(ss.bit_index == 0 && bad.stream.buf == NULL && bad.cmd_count == 0);
    ss.buf[size - 1] &= 0x7f;

    /* the view appended twice into a heap payload sized for both: six commands, the second three mid-byte */
    struct ds_SimCmdPayload fused = ds_SimCmdPayloadAlloc(NULL, payload.dst, 2*bytes);
    TEST_EQUAL(1, ds_SimCmdPayloadAppend(&fused, &view));
    TEST_EQUAL(1, ds_SimCmdPayloadAppend(&fused, &view));
    TEST_EQUAL(2*cmd_count, fused.cmd_count);
    TEST_EQUAL(2*bits, fused.stream.bit_index);
    back = SSBuffered(fused.stream.buf, (2*bits + 7) / 8);
    for (u32 i = 0; i < 2*cmd_count; ++i)
    {
        TEST_EQUAL(i % cmd_count + 1, SSReadU64Partial(&back, cmd_bits));
    }
    TEST_EQUAL(0, ds_SimCmdPayloadAppend(&fused, &view));      /* no room */
    struct ds_SimCmdPayload other = view;
    other.dst = ds_SimIdInit(4, 2);
    struct ds_SimCmdPayload roomy = ds_SimCmdPayloadAlloc(NULL, payload.dst, 2*bytes);
    TEST_EQUAL(1, ds_SimCmdPayloadAppend(&roomy, &other));     /* dst is the caller's: another dst appends too */
    TEST_TRUE(roomy.stream.bit_index == view.stream.bit_index && roomy.cmd_count == view.cmd_count && ds_SimIdEqual(roomy.dst, payload.dst));
    ds_SimCmdPayloadDealloc(&roomy);
    ds_SimCmdPayloadDealloc(&fused);
    TEST_TRUE(fused.stream.buf == NULL && fused.cmd_count == 0);

    /* on an arena sized for both; on one with room for one payload the second append and a fresh payload are refused */
    struct arena arena = ArenaAlloc(NULL, 4*size);
    fused = ds_SimCmdPayloadAlloc(&arena, payload.dst, 2*bytes);
    TEST_EQUAL(1, ds_SimCmdPayloadAppend(&fused, &view));
    TEST_EQUAL(1, ds_SimCmdPayloadAppend(&fused, &view));
    TEST_EQUAL(2*bits, fused.stream.bit_index);
    back = SSBuffered(fused.stream.buf, (2*bits + 7) / 8);
    for (u32 i = 0; i < 2*cmd_count; ++i)
    {
        TEST_EQUAL(i % cmd_count + 1, SSReadU64Partial(&back, cmd_bits));
    }
    ArenaFree(&arena);

    struct arena tight = ArenaAlloc(NULL, bytes);
    struct ds_SimCmdPayload one = ds_SimCmdPayloadAlloc(&tight, payload.dst, bytes);
    TEST_TRUE(tight.mem_left == 0 && one.stream.buf != NULL);
    TEST_EQUAL(1, ds_SimCmdPayloadAppend(&one, &view));
    TEST_EQUAL(0, ds_SimCmdPayloadAppend(&one, &view));
    TEST_TRUE(one.stream.bit_index == bits && one.cmd_count == cmd_count);
    struct ds_SimCmdPayload none = ds_SimCmdPayloadAlloc(&tight, payload.dst, bytes);
    TEST_TRUE(none.stream.buf == NULL);
    TEST_EQUAL(0, ds_SimCmdPayloadAppend(&none, &view));
    ArenaFree(&tight);

    SSDealloc(&ss);
    ds_SimCmdPayloadDealloc(&payload);
	return output;
}

/* Write a ConfigLoad by hand at ss's bit offset: type, size bytes of body (then pad zero bytes). */
static void SimCmdTestWriteConfigLoad(struct SS *ss, const u64 type, const u8 *body, const u64 size, const u64 pad)
{
    SSWriteU64Partial(ss, type, 8);
    struct SS from = SSBuffered((void *) body, size);
    while (SSBitsLeft(&from))
    {
        const u64 bit_count = U64Min(SSBitsLeft(&from), 64);
        SSWriteU64Partial(ss, SSReadU64Partial(&from, bit_count), bit_count);
    }

    for (u64 i = 0; i < pad; ++i)
    {
        SSWriteU64Partial(ss, 0, 8);
    }
}

/*
 * ConfigLoad commands through ds_SimCmdPayloadPushAll and back through ds_SimCmdTryDeserializeBitPacked: two commands pack to
 * exactly their bit size and read back equal, the stream ends after them, and a read at a 3-bit offset works. Malformed
 * commands are refused with the stream position untouched: unknown type, a truncated body and a body that is not a
 * config.
 */
static struct test_Output SimCmdSerializeTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct ds_SimConfig changed = ds_SimConfigDefault();
    changed.us_system_tick[SIM_SYSTEM_DYNAMICS] = 20000;
    const u64 seed[4] = { 7, 8, 9, 10 };
    ds_SimConfigSeed(&changed, seed);
    const u64 body_size = ds_SimConfigSerializeBitPackedSize(&changed) / 8;
    const u64 cmd_bits = 8 + 8*body_size;

    ds_CPool(ds_SimCmd) pool;
    ds_CPoolAlloc(env->mem_1, pool, 2, NOT_GROWABLE);
    const struct ds_SimConfig def = ds_SimConfigDefault();
    const struct ds_SimCmd first = { .type = SIM_CMD_CONFIG_LOAD, .load_config.config = &def };
    const struct ds_SimCmd second = { .type = SIM_CMD_CONFIG_LOAD, .load_config.config = &changed };
    ds_CPoolPushValue(pool, first);
    ds_CPoolPushValue(pool, second);

    struct ds_SimCmdPayload payload = ds_SimCmdPayloadPushAll(env->mem_1, ds_SimIdInit(1, 0), &pool);
    TEST_EQUAL(2, payload.cmd_count);
    TEST_EQUAL(2*cmd_bits, payload.stream.bit_index);

    /* read back in order, then the stream is empty */
    struct SSView view;
    TEST_EQUAL(1, SSTryView(&view, &payload.stream, 0, payload.stream.bit_index));
    struct SS ss = SSSubstreamFromView(&view);
    struct ds_SimCmd read = { 0 };
    TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &ss, &read));
    TEST_EQUAL(SIM_CMD_CONFIG_LOAD, read.type);
    TEST_EQUAL(1, SimConfigTestEqual(&def, read.load_config.config));
    TEST_EQUAL(1, ds_SimCmdFormVerify(&read));
    const struct ds_SimConfig *first_read = read.load_config.config;
    TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &ss, &read));
    TEST_EQUAL(1, SimConfigTestEqual(&changed, read.load_config.config));
    TEST_TRUE(first_read != read.load_config.config && SimConfigTestEqual(&def, first_read));  /* each decode has its own copy on mem */
    TEST_EQUAL(0, SSBitsLeft(&ss));
    TEST_EQUAL(0, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &ss, &read));
    TEST_EQUAL(2*cmd_bits, ss.bit_index);

    read.type = SIM_CMD_COUNT;
    TEST_EQUAL(0, ds_SimCmdFormVerify(&read));

    /* the scene commands round trip through a payload: prefab ids, transforms, entities, the joint's inputs */
    {
        ds_CPool(ds_SimCmd) scene;
        ds_CPoolAlloc(env->mem_1, scene, 3, NOT_GROWABLE);
        q rotation = QIdentity();
        rotation.x = 0.1f; rotation.y = 0.2f; rotation.z = 0.3f; rotation.w = 0.9f;
        const ds_TransformWorld t_world = { .rotation = rotation, .position = V3F64(1.5, -2.5, 1000000.25) };
        const ds_Transform t_local = { .rotation = QIdentity(), .position = V3(0.25f, 0.5f, -0.75f) };
        const struct ds_SimCmd body_add = { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("crate"), .t_world = t_world, .linear_velocity = V3(1.5f, -2.5f, 3.0f), .angular_velocity = V3(0.0f, 0.5f, -1.0f), .entity = 7 } };
        const struct ds_SimCmd shape_add =
        {
            .type = SIM_CMD_SHAPE_ADD,
            .shape_add =
            {
                .prefab = Utf8Inline("crate_box"),
                .t_local = t_local,
                .entity = 7,
                .category = (u32) 1 << 31,
                .filter = (u32) 1 << 7,
                .group = -3,
            },
        };
        const struct ds_SimCmd joint_add = { .type = SIM_CMD_JOINT_ADD, .joint_add = { .collide_connected = 1, .target = 2.0f, .range = Intv(1.0f, 3.0f), .enable_spring = 1, .hertz = 4.0f, .damping_ratio = 0.5f, .breakage = ds_BreakageOption(10.0f, 20.0f), .entity = { 7, 9 }, .local_frame = { t_local, ds_TransformIdentity() } } };
        ds_CPoolPushValue(scene, body_add);
        ds_CPoolPushValue(scene, shape_add);
        ds_CPoolPushValue(scene, joint_add);
        TEST_EQUAL(1, ds_SimCmdFormVerify(&body_add));
        TEST_EQUAL(1, ds_SimCmdFormVerify(&shape_add));
        TEST_EQUAL(1, ds_SimCmdFormVerify(&joint_add));

        const struct ds_SimCmdPayload scene_payload = ds_SimCmdPayloadPushAll(env->mem_1, ds_SimIdInit(1, 0), &scene);
        TEST_EQUAL(3, scene_payload.cmd_count);
        TEST_EQUAL(1, SSTryView(&view, &scene_payload.stream, 0, scene_payload.stream.bit_index));
        struct SS cmds = SSSubstreamFromView(&view);

        TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &read));
        TEST_EQUAL(SIM_CMD_BODY_ADD, read.type);
        TEST_EQUAL(1, Utf8Equivalence(Utf8Inline("crate"), read.body_add.prefab));
        TEST_EQUAL(7, read.body_add.entity);
        TEST_TRUE(read.body_add.t_world.position.z == 1000000.25 && read.body_add.t_world.rotation.w == 0.9f && read.body_add.t_world.position.y == -2.5);
        TEST_TRUE(read.body_add.linear_velocity.x == 1.5f && read.body_add.linear_velocity.y == -2.5f && read.body_add.linear_velocity.z == 3.0f);
        TEST_TRUE(read.body_add.angular_velocity.x == 0.0f && read.body_add.angular_velocity.y == 0.5f && read.body_add.angular_velocity.z == -1.0f);

        TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &read));
        TEST_EQUAL(SIM_CMD_SHAPE_ADD, read.type);
        TEST_EQUAL(1, Utf8Equivalence(Utf8Inline("crate_box"), read.shape_add.prefab));
        TEST_TRUE(read.shape_add.t_local.position.z == -0.75f && read.shape_add.t_local.rotation.w == 1.0f && read.shape_add.entity == 7);
        TEST_TRUE(read.shape_add.category == ((u32) 1 << 31) && read.shape_add.filter == ((u32) 1 << 7) && read.shape_add.group == -3);

        TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &read));
        TEST_EQUAL(SIM_CMD_JOINT_ADD, read.type);
        TEST_TRUE(read.joint_add.enable_spring == 1 && read.joint_add.target == 2.0f && read.joint_add.range.low == 1.0f && read.joint_add.range.high == 3.0f);
        TEST_TRUE(read.joint_add.hertz == 4.0f && read.joint_add.damping_ratio == 0.5f && read.joint_add.breakage.force_threshold == 10.0f && read.joint_add.breakage.torque_threshold == 20.0f);
        TEST_TRUE(read.joint_add.collide_connected == 1 && read.joint_add.entity[0] == 7 && read.joint_add.entity[1] == 9 && read.joint_add.local_frame[0].position.x == 0.25f && read.joint_add.local_frame[1].rotation.w == 1.0f);
        TEST_EQUAL(0, SSBitsLeft(&cmds));

        /* malformed: an empty prefab id, a joint between one entity and itself, a NaN position */
        struct ds_SimCmd bad = body_add;
        bad.body_add.prefab.size = 0;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
        bad = joint_add;
        bad.joint_add.entity[1] = 7;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
        bad = shape_add;
        bad.shape_add.t_local.position.x = (b32) { .u = 0x7fc00000u }.f;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));

        /* malformed: a NaN linear and an infinite angular velocity */
        bad = body_add;
        bad.body_add.linear_velocity.y = (b32) { .u = 0x7fc00000u }.f;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
        bad = body_add;
        bad.body_add.angular_velocity.z = (b32) { .u = 0x7f800000u }.f;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));

        /* malformed: a shape category holding DS_CONCAVE */
        bad = shape_add;
        bad.shape_add.category |= DS_CONCAVE;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
    }

    /* the grab commands round trip; malformed: a negative scale, a NaN target */
    {
        ds_CPool(ds_SimCmd) grab;
        ds_CPoolAlloc(env->mem_1, grab, 3, NOT_GROWABLE);
        const struct ds_SimCmd mouse_add = { .type = SIM_CMD_MOUSE_JOINT_ADD, .mouse_joint_add = { .joint_entity = 77, .entity = 7, .target = V3F64(1.5, -2.5, 1000000.25), .hertz = 3.0f, .damping_ratio = 1.0f, .force_scale = 10.0f, .torque_scale = 0.5f } };
        const struct ds_SimCmd target_set = { .type = SIM_CMD_MOUSE_JOINT_TARGET_SET, .mouse_joint_target_set = { .joint_entity = 77, .target = V3F64(-0.125, 4.0, 8.0) } };
        const struct ds_SimCmd joint_remove = { .type = SIM_CMD_JOINT_REMOVE, .joint_remove = { .joint_entity = 77 } };
        ds_CPoolPushValue(grab, mouse_add);
        ds_CPoolPushValue(grab, target_set);
        ds_CPoolPushValue(grab, joint_remove);
        TEST_EQUAL(1, ds_SimCmdFormVerify(&mouse_add));
        TEST_EQUAL(1, ds_SimCmdFormVerify(&target_set));
        TEST_EQUAL(1, ds_SimCmdFormVerify(&joint_remove));

        const struct ds_SimCmdPayload grab_payload = ds_SimCmdPayloadPushAll(env->mem_1, ds_SimIdInit(1, 0), &grab);
        TEST_EQUAL(3, grab_payload.cmd_count);
        TEST_EQUAL(1, SSTryView(&view, &grab_payload.stream, 0, grab_payload.stream.bit_index));
        struct SS cmds = SSSubstreamFromView(&view);

        TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &read));
        TEST_EQUAL(SIM_CMD_MOUSE_JOINT_ADD, read.type);
        TEST_TRUE(read.mouse_joint_add.joint_entity == 77 && read.mouse_joint_add.entity == 7 && read.mouse_joint_add.target.z == 1000000.25 && read.mouse_joint_add.target.y == -2.5);
        TEST_TRUE(read.mouse_joint_add.hertz == 3.0f && read.mouse_joint_add.damping_ratio == 1.0f && read.mouse_joint_add.force_scale == 10.0f && read.mouse_joint_add.torque_scale == 0.5f);

        TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &read));
        TEST_EQUAL(SIM_CMD_MOUSE_JOINT_TARGET_SET, read.type);
        TEST_TRUE(read.mouse_joint_target_set.joint_entity == 77 && read.mouse_joint_target_set.target.x == -0.125 && read.mouse_joint_target_set.target.z == 8.0);

        TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &read));
        TEST_EQUAL(SIM_CMD_JOINT_REMOVE, read.type);
        TEST_EQUAL(77, read.joint_remove.joint_entity);
        TEST_EQUAL(0, SSBitsLeft(&cmds));

        struct ds_SimCmd bad = mouse_add;
        bad.mouse_joint_add.force_scale = -1.0f;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
        bad = target_set;
        bad.mouse_joint_target_set.target.y = (b64) { .u = 0x7ff8000000000000ull }.f;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
    }

    /* the mover commands round trip; malformed: a zero radius, an infinite position, a throttle beyond 1, a NaN throttle, jump 2 */
    {
        ds_CPool(ds_SimCmd) mover;
        ds_CPoolAlloc(env->mem_1, mover, 2, NOT_GROWABLE);
        const struct ds_SimCmd spawn = { .type = SIM_CMD_MOVER_SPAWN, .mover_spawn = { .position = V3F64(1.5, -2.5, 1000000.25), .capsule = { .half_height = 0.5f, .radius = 0.4f } } };
        const struct ds_SimCmd input = { .type = SIM_CMD_MOVER_INPUT, .mover_input = { .throttle = V2(-1.0f, 0.75f), .yaw = -2.5f, .jump = 1 } };
        ds_CPoolPushValue(mover, spawn);
        ds_CPoolPushValue(mover, input);
        TEST_EQUAL(1, ds_SimCmdFormVerify(&spawn));
        TEST_EQUAL(1, ds_SimCmdFormVerify(&input));

        const struct ds_SimCmdPayload mover_payload = ds_SimCmdPayloadPushAll(env->mem_1, ds_SimIdInit(1, 0), &mover);
        TEST_EQUAL(2, mover_payload.cmd_count);
        TEST_EQUAL(1, SSTryView(&view, &mover_payload.stream, 0, mover_payload.stream.bit_index));
        struct SS cmds = SSSubstreamFromView(&view);

        TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &read));
        TEST_EQUAL(SIM_CMD_MOVER_SPAWN, read.type);
        TEST_TRUE(read.mover_spawn.position.x == 1.5 && read.mover_spawn.position.y == -2.5 && read.mover_spawn.position.z == 1000000.25);
        TEST_TRUE(read.mover_spawn.capsule.half_height == 0.5f && read.mover_spawn.capsule.radius == 0.4f);

        TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &read));
        TEST_EQUAL(SIM_CMD_MOVER_INPUT, read.type);
        TEST_TRUE(read.mover_input.throttle.x == -1.0f && read.mover_input.throttle.y == 0.75f && read.mover_input.yaw == -2.5f && read.mover_input.jump == 1);
        TEST_EQUAL(0, SSBitsLeft(&cmds));

        struct ds_SimCmd bad = spawn;
        bad.mover_spawn.capsule.radius = 0.0f;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
        bad = spawn;
        bad.mover_spawn.position.x = (b64) { .u = 0x7ff0000000000000ull }.f;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
        bad = input;
        bad.mover_input.throttle.y = 1.5f;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
        bad = input;
        bad.mover_input.throttle.x = (b32) { .u = 0x7fc00000u }.f;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
        bad = input;
        bad.mover_input.jump = 2;
        TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));
    }

    /* the serialized config by itself, for the hand-written cases */
    struct SS body = SSAlloc(env->mem_1, body_size);
    ds_SimConfigSerializeBitPacked(&body, &changed);

    /* at a 3-bit offset */
    struct SS hand = SSAlloc(env->mem_1, body_size + 16);
    SSWriteU64Partial(&hand, 5, 3);
    SimCmdTestWriteConfigLoad(&hand, SIM_CMD_CONFIG_LOAD, body.buf, body_size, 0);
    TEST_EQUAL(1, SSTryView(&view, &hand, 3, cmd_bits));
    ss = SSSubstreamFromView(&view);
    TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &ss, &read));
    TEST_EQUAL(1, SimConfigTestEqual(&changed, read.load_config.config));
    TEST_EQUAL(0, SSBitsLeft(&ss));

    /* unknown type */
    hand.bit_index = 0;
    SimCmdTestWriteConfigLoad(&hand, SIM_CMD_COUNT, body.buf, body_size, 0);
    ss = SSBuffered(hand.buf, body_size + 16);
    TEST_EQUAL(0, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &ss, &read));
    TEST_EQUAL(0, ss.bit_index);

    /* truncated: the stream ends inside the body */
    hand.bit_index = 0;
    SimCmdTestWriteConfigLoad(&hand, SIM_CMD_CONFIG_LOAD, body.buf, body_size, 0);
    TEST_EQUAL(1, SSTryView(&view, &hand, 0, cmd_bits - 8));
    ss = SSSubstreamFromView(&view);
    TEST_EQUAL(0, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &ss, &read));
    TEST_EQUAL(0, ss.bit_index);

    /* a body that is no config (zeroed) */
    u8 *zero = ArenaPush(env->mem_1, body_size);
    memset(zero, 0, body_size);
    hand.bit_index = 0;
    SimCmdTestWriteConfigLoad(&hand, SIM_CMD_CONFIG_LOAD, zero, body_size, 0);
    ss = SSBuffered(hand.buf, body_size + 16);
    TEST_EQUAL(0, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &ss, &read));
    TEST_EQUAL(0, ss.bit_index);

	return output;
}

/* Run a zero-delta frame with the pool as the frame's commands. */
static void SimTestBatch(struct ds_Sim *sim, const ds_CPool(ds_SimCmd) *pool)
{
    struct arena *tmp = ArenaPushScratch();
    ds_SimTick(tmp, sim, NULL, pool, 0);
    ArenaPopScratch();
}

/*
 * ConfigLoad through the tick: ds_SimAlloc's seed batch applied the config (initialized); a frame batch with more
 * solver iterations is applied to the dynamics and leaves the tick periods alone; a batch of two commands runs in
 * order (the second wins); one with another dynamics period is rejected and changes nothing; ds_SimFlush clears
 * initialized and reseeds.
 */
static struct test_Output SimConfigLoadTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u32 iterations = config.dynamics.solver.pgs_iteration_count;
    struct ds_Sim sim;
    ds_SimAlloc(&sim, &config, &external);
    TEST_EQUAL(1, sim.initialized);     /* the seed batch ran */
    TEST_EQUAL(iterations, sim.dynamics.config.solver.pgs_iteration_count);

    ds_CPool(ds_SimCmd) pool;
    ds_CPoolAlloc(env->mem_1, pool, 2, NOT_GROWABLE);
    struct ds_SimCmd cmd = { .type = SIM_CMD_CONFIG_LOAD };

    /* a runtime load: more iterations */
    struct ds_SimConfig runtime = config;
    runtime.dynamics.solver.pgs_iteration_count = iterations + 3;
    cmd.load_config.config = &runtime;
    ds_CPoolPushValue(pool, cmd);
    SimTestBatch(&sim, &pool);
    TEST_EQUAL(iterations + 3, sim.dynamics.config.solver.pgs_iteration_count);
    TEST_EQUAL(iterations + 3, sim.dynamics.config_pending.solver.pgs_iteration_count);

    /* two commands in one batch run in order: the second wins */
    struct ds_SimConfig second = config;
    second.dynamics.solver.pgs_iteration_count = iterations + 5;
    cmd.load_config.config = &second;
    ds_CPoolPushValue(pool, cmd);
    SimTestBatch(&sim, &pool);
    TEST_EQUAL(iterations + 5, sim.dynamics.config.solver.pgs_iteration_count);

    /* an alloc-time value changed: rejected whole */
    ds_CPoolFlush(pool);
    struct ds_SimConfig rejected = runtime;
    rejected.dynamics.solver.pgs_iteration_count = iterations + 7;
    rejected.us_system_tick[SIM_SYSTEM_DYNAMICS] = 2 * config.us_system_tick[SIM_SYSTEM_DYNAMICS];
    cmd.load_config.config = &rejected;
    ds_CPoolPushValue(pool, cmd);
    SimTestBatch(&sim, &pool);
    TEST_EQUAL(iterations + 5, sim.dynamics.config.solver.pgs_iteration_count);
    TEST_EQUAL(config.us_system_tick[SIM_SYSTEM_DYNAMICS], sim.us_system_tick[SIM_SYSTEM_DYNAMICS]);
    rejected = runtime;
    rejected.dynamics.initial_size = 64;
    SimTestBatch(&sim, &pool);
    TEST_EQUAL(iterations + 5, sim.dynamics.config.solver.pgs_iteration_count);

    ds_SimFlush(&sim);
    TEST_EQUAL(1, sim.initialized);     /* reseeded */
    TEST_EQUAL(iterations, sim.dynamics.config.solver.pgs_iteration_count);

    ds_SimDealloc(&sim);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * The mover commands through the tick: an input before any spawn is stored, its jump kept by a later input without
 * one; a spawn places the mover at rest with its capsule and impulses on; a second spawn respawns it at rest;
 * ds_SimFlush clears the mover, the input and the ground state.
 */
static struct test_Output SimMoverCmdTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    struct ds_Sim sim;
    ds_SimAlloc(&sim, &config, &external);
    TEST_EQUAL(0, sim.game.spawned);

    ds_CPool(ds_SimCmd) pool;
    ds_CPoolAlloc(env->mem_1, pool, 1, NOT_GROWABLE);

    const struct ds_SimCmd input = { .type = SIM_CMD_MOVER_INPUT, .mover_input = { .throttle = V2(0.5f, -1.0f), .yaw = 1.25f, .jump = 1 } };
    ds_CPoolPushValue(pool, input);
    SimTestBatch(&sim, &pool);
    TEST_EQUAL(0, sim.game.spawned);
    TEST_TRUE(sim.game.throttle.x == 0.5f && sim.game.throttle.y == -1.0f && sim.game.yaw == 1.25f);
    TEST_EQUAL(1, sim.game.jump);

    /* a later input without the jump keeps the request for the next tick */
    struct ds_SimCmd no_jump = input;
    no_jump.mover_input.jump = 0;
    ds_CPoolFlush(pool);
    ds_CPoolPushValue(pool, no_jump);
    SimTestBatch(&sim, &pool);
    TEST_EQUAL(1, sim.game.jump);

    ds_CPoolFlush(pool);
    const struct ds_SimCmd spawn = { .type = SIM_CMD_MOVER_SPAWN, .mover_spawn = { .position = V3F64(1.0, 2.0, 1000000.5), .capsule = { .half_height = 0.5f, .radius = 0.4f } } };
    ds_CPoolPushValue(pool, spawn);
    SimTestBatch(&sim, &pool);
    TEST_EQUAL(1, sim.game.spawned);
    TEST_TRUE(sim.game.mover.position.x == 1.0 && sim.game.mover.position.y == 2.0 && sim.game.mover.position.z == 1000000.5);
    TEST_TRUE(sim.game.mover.velocity.x == 0.0f && sim.game.mover.velocity.y == 0.0f && sim.game.mover.velocity.z == 0.0f);
    TEST_TRUE(sim.game.mover.capsule.half_height == 0.5f && sim.game.mover.capsule.radius == 0.4f);
    TEST_EQUAL(1, sim.game.mover.apply_impulse);
    TEST_TRUE(sim.game.throttle.x == 0.5f && sim.game.yaw == 1.25f);

    ds_CPoolFlush(pool);
    struct ds_SimCmd respawn = spawn;
    respawn.mover_spawn.position = V3F64(-3.0, 0.5, 4.0);
    ds_CPoolPushValue(pool, respawn);
    sim.game.mover.velocity = V3(1.0f, 2.0f, 3.0f);
    SimTestBatch(&sim, &pool);
    TEST_EQUAL(1, sim.game.spawned);
    TEST_TRUE(sim.game.mover.position.x == -3.0 && sim.game.mover.position.y == 0.5 && sim.game.mover.position.z == 4.0);
    TEST_TRUE(sim.game.mover.velocity.x == 0.0f && sim.game.mover.velocity.y == 0.0f && sim.game.mover.velocity.z == 0.0f);

    ds_SimFlush(&sim);
    TEST_EQUAL(0, sim.game.spawned);
    TEST_TRUE(sim.game.mover.position.x == 0.0 && sim.game.mover.capsule.radius == 0.0f && sim.game.mover.apply_impulse == 0);
    TEST_TRUE(sim.game.throttle.x == 0.0f && sim.game.throttle.y == 0.0f && sim.game.yaw == 0.0f);
    TEST_TRUE(sim.game.jump == 0 && sim.game.on_ground == 0 && sim.game.pogo_velocity == 0.0f);

    ds_SimDealloc(&sim);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/* the mover test's run: the scene batch with the first period, then ticks - 1 empty periods; one hash per system tick */
static void SimMoverTestRun(struct ds_Sim *sim, ds_CPool(u64) *hashes, const ds_CPool(ds_SimCmd) *scene, const ds_CPool(ds_SimCmd) *empty, const u64 period, const u32 ticks)
{
    struct arena *tmp = ArenaPushScratch();
    ds_SimTick(tmp, sim, hashes, scene, period);
    for (u32 i = 1; i < ticks; ++i)
    {
        ds_SimTick(tmp, sim, hashes, empty, period);
    }
    ArenaPopScratch();
}

/*
 * The game tick: a static slab (top at y = 0) through commands, a mover spawned 0.7 m above it and held at full
 * forward throttle at yaw 0.5 for 3 s. It lands on the pogo: on the ground, the lower core point held at
 * rest - g h (2 zeta / omega + h) above the slab (the spring-damper's fixed point while the pogo cancels one tick
 * of gravity; 0.3319 m, the capsule's bottom 3 cm over it), the stored vertical velocity -g h; it runs at the
 * maximum speed (6 m/s) along the yaw's forward with no sideways velocity and has moved along forward. The game's
 * hash is 0 until the spawn. After ds_SimFlush the same run gives the same hashes. Then a jump: airborne at 5 m/s
 * less one tick of gravity, more than 0.5 m above the rest after 20 ticks, back at rest on the ground 3 s later.
 */
static struct test_Output SimMoverTickTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct c_Shape slab_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, V3(20.0f, 0.5f, 20.0f)) };
    const struct slot slab_shape = c_ShapeDBAdd(&cshape_db, Utf8Inline("slab"), &slab_hull);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    struct ds_ShapePrefab *slab_prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, Utf8Inline("slab_shape")).address;
    slab_prefab->cshape = slab_shape.index; slab_prefab->density = 1.0f; slab_prefab->friction = 0.5f; slab_prefab->restitution = 0.0f; slab_prefab->pool_flags = 0;
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    struct ds_BodyPrefab *static_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("static")).address;
    static_prefab->motion = DS_MOTION_STATIC;
    static_prefab->gravity_scale = 1.0f;
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u64 period = config.us_system_tick[SIM_SYSTEM_GAME];
    const u32 ticks = 180;
    const f32 yaw = 0.5f;
    struct ds_Sim sim;
    ds_SimAlloc(&sim, &config, &external);
    TEST_EQUAL(0, ds_GameHash(&sim.game));

    const ds_Transform identity = ds_TransformIdentity();
    const struct capsule capsule = { .half_height = 0.5f, .radius = 0.3f };
    const struct ds_SimCmd scene_cmds[] =
    {
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("static"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, -0.5, 0.0) }, .entity = 1 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("slab_shape"), .t_local = identity, .entity = 1 } },
        { .type = SIM_CMD_MOVER_SPAWN, .mover_spawn = { .position = V3F64(0.0, 1.5, 0.0), .capsule = capsule } },
        { .type = SIM_CMD_MOVER_INPUT, .mover_input = { .throttle = V2(0.0f, 1.0f), .yaw = yaw } },
    };
    ds_CPool(ds_SimCmd) scene;
    ds_CPoolAlloc(env->mem_1, scene, 4, NOT_GROWABLE);
    for (u32 i = 0; i < 4; ++i)
    {
        ds_CPoolPushValue(scene, scene_cmds[i]);
    }
    ds_CPool(ds_SimCmd) empty;
    ds_CPoolAlloc(env->mem_1, empty, 1, NOT_GROWABLE);

    ds_CPool(u64) hashes[2];
    ds_CPoolAlloc(env->mem_1, hashes[0], 2*ticks + 2, NOT_GROWABLE);
    ds_CPoolAlloc(env->mem_1, hashes[1], 2*ticks + 2, NOT_GROWABLE);

    SimMoverTestRun(&sim, hashes + 0, &scene, &empty, period, ticks);
    TEST_EQUAL(1, sim.game.spawned);
    TEST_TRUE(ds_GameHash(&sim.game) != 0);

    const struct ds_GeometricMover *mover = &sim.game.mover;
    const v3 forward = V3(F32Sin(yaw), 0.0f, F32Cos(yaw));
    const v3 right = V3(-F32Cos(yaw), 0.0f, F32Sin(yaw));
    const f32 h = (f32) ((f64) (1000 * period) / 1000000000.0);
    const f32 omega = 2.0f * F32_PI * 4.0f;
    const f64 rest_y = (f64) (capsule.half_height + 0.35f - 15.0f * h * (2.0f * 0.7f / omega + h));
    TEST_EQUAL(1, sim.game.on_ground);
    TEST_TRUE(mover->position.y > rest_y - 1e-3 && mover->position.y < rest_y + 1e-3);
    TEST_TRUE(F32Abs(V3Dot(mover->velocity, forward) - 6.0f) < 1e-3f);
    TEST_TRUE(F32Abs(V3Dot(mover->velocity, right)) < 1e-3f);
    TEST_TRUE(F32Abs(mover->velocity.y + 15.0f * h) < 1e-4f);
    const v3 moved = V3(mover->position.x, 0.0f, mover->position.z);
    TEST_TRUE(V3Length(moved) > 15.0f && V3Length(moved) < 18.0f);
    TEST_TRUE(V3Dot(V3Normalize(moved), forward) > 0.9999f);

    ds_SimFlush(&sim);
    TEST_EQUAL(0, sim.game.spawned);
    SimMoverTestRun(&sim, hashes + 1, &scene, &empty, period, ticks);
    TEST_EQUAL(hashes[0].count, hashes[1].count);
    TEST_EQUAL(2*ticks, hashes[0].count);
    u32 equal = 1;
    for (u32 i = 0; i < hashes[0].count; ++i)
    {
        equal = equal && hashes[0].buf[i] == hashes[1].buf[i];
    }
    TEST_EQUAL(1, equal);

    ds_CPool(ds_SimCmd) jump;
    ds_CPoolAlloc(env->mem_1, jump, 1, NOT_GROWABLE);
    const struct ds_SimCmd jump_input = { .type = SIM_CMD_MOVER_INPUT, .mover_input = { .throttle = V2(0.0f, 0.0f), .yaw = yaw, .jump = 1 } };
    ds_CPoolPushValue(jump, jump_input);
    SimMoverTestRun(&sim, NULL, &jump, &empty, period, 1);
    TEST_EQUAL(0, sim.game.on_ground);
    TEST_TRUE(F32Abs(mover->velocity.y - (5.0f - 15.0f * h)) < 1e-4f);
    SimMoverTestRun(&sim, NULL, &empty, &empty, period, 19);
    TEST_TRUE(mover->position.y > rest_y + 0.5);
    SimMoverTestRun(&sim, NULL, &empty, &empty, period, 180);
    TEST_EQUAL(1, sim.game.on_ground);
    TEST_TRUE(mover->position.y > rest_y - 1e-3 && mover->position.y < rest_y + 1e-3);

    ds_SimDealloc(&sim);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * The server's clock: a hosted simulation ticked through ds_ServerTick with wall-clock deltas. Sub-microsecond
 * deltas accumulate in the host's remainder until they make a microsecond, the budget caps a long frame at the sum
 * of the periods, speed 0 holds time still and speed 2 doubles it.
 */
static struct test_Output ServerClockTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u64 period = config.us_system_tick[SIM_SYSTEM_DYNAMICS];

    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_NONE, NULL, NULL, &external);
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;
    struct ds_Sim *sim = &host->sim;
    TEST_TRUE(host != NULL && host->record_mode == SIM_MODE_NONE && host->speed == 1.0 && sim->initialized);

    /* sub-microsecond deltas: the remainder carries them */
    ds_ServerTick(&srv, 600);
    TEST_EQUAL(0, sim->us_time);
    TEST_EQUAL(600, host->ns_remainder);
    ds_ServerTick(&srv, 600);
    TEST_EQUAL(200, host->ns_remainder);
    TEST_EQUAL(1, sim->us_time);
    TEST_EQUAL(0, sim->dynamics.frames_completed);

    /* one period: the first physics tick */
    ds_ServerTick(&srv, 1000 * (period - 1));
    TEST_EQUAL(period, sim->us_time);
    TEST_EQUAL(1, sim->dynamics.frames_completed);

    /* the budget caps a long frame at the sum of the periods: two ticks, not twenty */
    ds_ServerTick(&srv, 20 * 1000 * period);
    TEST_EQUAL(period + host->ns_budget / 1000, sim->us_time);
    TEST_EQUAL(1 + host->ns_budget / (1000 * period), sim->dynamics.frames_completed);

    /* speed 0: time stands still, the remainder too */
    host->speed = 0.0;
    ds_ServerTick(&srv, 1000 * period);
    TEST_EQUAL(period + host->ns_budget / 1000, sim->us_time);
    host->speed = 2.0;
    ds_ServerTick(&srv, 500 * period);
    TEST_EQUAL(2*period + host->ns_budget / 1000, sim->us_time);

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * The server's door: a server with one simulation and five arrivals in payload_pool (built on the server's frame
 * arena), a ConfigLoad, a payload for an unknown id, a payload whose command bits are corrupt, a payload whose
 * command count is wrong, and a second ConfigLoad. One ds_ServerTick: the two good payloads are decoded onto the simulation's pool in arrival order
 * and executed by its tick (the last wins), the bad ones are dropped before the fuse (the fused payload holds the two
 * good ones), payload_pool and cmd_pool are empty afterwards. An empty frame changes nothing.
 */
static struct test_Output ServerDoorTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u32 iterations = config.dynamics.solver.pgs_iteration_count;

    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_NONE, NULL, NULL, &external);
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;
    struct ds_Sim *sim = &host->sim;
    TEST_EQUAL(NULL, ds_SimHostLookup(&srv, ds_SimIdInit(1, 0)).address);

    /* the arrivals */
    struct ds_SimConfig load[2] = { config, config };
    load[0].dynamics.solver.pgs_iteration_count = iterations + 3;
    load[1].dynamics.solver.pgs_iteration_count = iterations + 5;
    ds_CPool(ds_SimCmd) pool;
    ds_CPoolAlloc(env->mem_1, pool, 1, NOT_GROWABLE);
    struct ds_SimCmd cmd = { .type = SIM_CMD_CONFIG_LOAD, .load_config.config = &load[0] };
    ds_CPoolPushValue(pool, cmd);

    /* arrivals built on the server's frame arena, as a local producer would between ticks */
    struct ds_SimCmdPayload good_first = ds_SimCmdPayloadPushAll(&srv.frame, host->id, &pool);
    struct ds_SimCmdPayload unknown = ds_SimCmdPayloadPushAll(&srv.frame, ds_SimIdInit(1, 0), &pool);
    struct ds_SimCmdPayload corrupt = ds_SimCmdPayloadPushAll(&srv.frame, host->id, &pool);
    corrupt.stream.buf[0] = 0xff;                                               /* the type */
    struct ds_SimCmdPayload miscounted = ds_SimCmdPayloadPushAll(&srv.frame, host->id, &pool);
    miscounted.cmd_count = 2;
    cmd.load_config.config = &load[1];
    ds_CPoolFlush(pool);
    ds_CPoolPushValue(pool, cmd);
    struct ds_SimCmdPayload good_second = ds_SimCmdPayloadPushAll(&srv.frame, host->id, &pool);
    const u64 cmd_bits = good_first.stream.bit_index;

    ds_CPoolPushValue(srv.payload_pool, good_first);
    ds_CPoolPushValue(srv.payload_pool, unknown);
    ds_CPoolPushValue(srv.payload_pool, corrupt);
    ds_CPoolPushValue(srv.payload_pool, miscounted);
    ds_CPoolPushValue(srv.payload_pool, good_second);

    ds_ServerTick(&srv, 0);
    TEST_EQUAL(iterations + 5, sim->dynamics.config.solver.pgs_iteration_count);
    TEST_EQUAL(2, host->frame_payload.cmd_count);
    TEST_EQUAL(2*cmd_bits, host->frame_payload.stream.bit_index);
    TEST_EQUAL(0, srv.payload_pool.count);
    TEST_EQUAL(0, host->cmd_pool.count);

    /* an empty frame */
    ds_ServerTick(&srv, 0);
    TEST_EQUAL(iterations + 5, sim->dynamics.config.solver.pgs_iteration_count);
    TEST_EQUAL(0, host->frame_payload.cmd_count);

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/* Read the record file back: n entries of (delta, count, first command's solver iterations), every command a ConfigLoad of config. */
static struct test_Output RecordTestRead(struct test_Environment *env, const struct ds_SimConfig *config, const u64 *deltas, const u64 *counts, const u32 *first_iterations, const u32 n)
{
	struct test_Output output = { .success = 1, .id = __func__ };
    const u64 cmd_bits = 8 + ds_SimConfigSerializeBitPackedSize(config);
    const struct dsBuffer file = FileDumpAtCwd(env->mem_1, "agent_test_record.bin");
    TEST_TRUE(file.size > 0);
    struct SS ss = SSBuffered(file.data, file.size);
    for (u32 e = 0; e < n; ++e)
    {
        u64 delta = 1, count = 0, bit_count = 0;
        TEST_EQUAL(1, ds_CompactSizeTryDeserialize(&ss, &delta));
        TEST_EQUAL(1, ds_CompactSizeTryDeserialize(&ss, &count));
        TEST_EQUAL(1, ds_CompactSizeTryDeserialize(&ss, &bit_count));
        TEST_EQUAL(deltas[e], delta);
        TEST_EQUAL(counts[e], count);
        TEST_EQUAL(counts[e] * cmd_bits, bit_count);

        struct SSView view;
        TEST_EQUAL(1, SSTryView(&view, &ss, ss.bit_index, bit_count));
        struct SS cmds = SSSubstreamFromView(&view);
        struct ds_SimCmd cmd;
        TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &cmd));
        TEST_EQUAL(first_iterations[e], cmd.load_config.config->dynamics.solver.pgs_iteration_count);
        TEST_EQUAL(1, SimConfigTestEqual(config, cmd.load_config.config));
        for (u32 c = 1; c < counts[e]; ++c)
        {
            TEST_EQUAL(1, ds_SimCmdTryDeserializeBitPacked(env->mem_1, &cmds, &cmd));
        }
        TEST_EQUAL(0, SSBitsLeft(&cmds));
        ss.bit_index += 8 * ((bit_count + 7) / 8);
    }
    TEST_EQUAL(0, SSBitsLeft(&ss));
    return output;
}

/*
 * Recording: a RECORD simulation writes its record file in the build directory. Entries: the seed (delta 0, one
 * ConfigLoad equal to the config), a frame with two commands at delta 0 (no time passed yet), nothing for an
 * empty frame, and a frame with one command a period later. ds_SimHostReset truncates the record to a new seed
 * entry and restarts the timeline; a frame after it is the second entry. Removing the simulation closes the file.
 */
static struct test_Output ServerRecordTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u32 iterations = config.dynamics.solver.pgs_iteration_count;
    const u64 period = config.us_system_tick[SIM_SYSTEM_DYNAMICS];
    const u64 cmd_bits = 8 + ds_SimConfigSerializeBitPackedSize(&config);

    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_RECORD, "agent_test_record.bin", NULL, &external);
    TEST_EQUAL(0, ds_SimIdNullCheck(id));
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;
    TEST_EQUAL(SIM_MODE_RECORD, host->record_mode);

    /* frame 1: two commands at time 0; frame 2: a period, no commands; frame 3: one command */
    struct ds_SimConfig load[3] = { config, config, config };
    ds_CPool(ds_SimCmd) pool;
    ds_CPoolAlloc(env->mem_1, pool, 2, NOT_GROWABLE);
    for (u32 i = 0; i < 3; ++i)
    {
        load[i].dynamics.solver.pgs_iteration_count = iterations + 3 + 2*i;
        const struct ds_SimCmd cmd = { .type = SIM_CMD_CONFIG_LOAD, .load_config.config = &load[i] };
        ds_CPoolPushValue(pool, cmd);
        if (i == 1)
        {
            ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(env->mem_1, id, &pool));
            ds_ServerTick(&srv, 0);
            ds_ServerTick(&srv, 1000 * period);
            ds_CPoolFlush(pool);
        }
    }
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(env->mem_1, id, &pool));
    ds_ServerTick(&srv, 0);
    TEST_EQUAL(iterations + 7, host->sim.dynamics.config.solver.pgs_iteration_count);
    TEST_EQUAL(period, host->sim.us_time);

    const u64 deltas[3] = { 0, 0, period };
    const u64 counts[3] = { 1, 2, 1 };
    const u32 first_iterations[3] = { iterations, iterations + 3, iterations + 7 };
    const struct test_Output read = RecordTestRead(env, &config, deltas, counts, first_iterations, 3);
    TEST_TRUE(read.success);

    /* reset: a new seed entry, then one frame */
    ds_SimHostReset(&srv, id);
    TEST_EQUAL(0, host->sim.us_time);
    TEST_EQUAL(iterations, host->sim.dynamics.config.solver.pgs_iteration_count);
    ds_CPoolFlush(pool);
    load[0].dynamics.solver.pgs_iteration_count = iterations + 9;
    const struct ds_SimCmd after = { .type = SIM_CMD_CONFIG_LOAD, .load_config.config = &load[0] };
    ds_CPoolPushValue(pool, after);
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(env->mem_1, id, &pool));
    ds_ServerTick(&srv, 0);
    TEST_EQUAL(iterations + 9, host->sim.dynamics.config.solver.pgs_iteration_count);

    ds_SimHostRemove(&srv, id);
    TEST_EQUAL(NULL, ds_SimHostLookup(&srv, id).address);
    TEST_EQUAL(0, srv.sim_list.count);
    const u64 deltas_reset[2] = { 0, 0 };
    const u64 counts_reset[2] = { 1, 1 };
    const u32 first_iterations_reset[2] = { iterations, iterations + 9 };
    const struct test_Output read_reset = RecordTestRead(env, &config, deltas_reset, counts_reset, first_iterations_reset, 2);
    TEST_TRUE(read_reset.success);

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * Replay: a run is recorded (frames of half a period, ConfigLoads before frames 1, 3 and 6; a changed seed in the
 * config), then replayed from the file with another frame cadence: the config comes from the record's seed entry,
 * after every replay frame the applied config is the last recorded load at or before the simulation's time and the
 * physics ticks match the time, a live payload for the replaying simulation is dropped, the end of the record is
 * reached at the same final state (time, ticks, config, dynamics hash), after which a live payload is applied
 * (the fork); ds_SimHostReset rewinds the replay. The recording generates a hash file (one hash per system tick),
 * the replay compares against it without a mismatch (a mismatch is fatal), and a bare run's hash request is dropped.
 */
static struct test_Output ServerReplayTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u64 seed[4] = { 11, 22, 33, 44 };
    ds_SimConfigSeed(&config, seed);
    const u32 iterations = config.dynamics.solver.pgs_iteration_count;
    const u64 period = config.us_system_tick[SIM_SYSTEM_DYNAMICS];
    const u64 half = period / 2;
    struct ds_SimConfig load[3] = { config, config, config };
    const u32 load_frame[3] = { 1, 3, 6 };
    u64 load_time[3];
    for (u32 i = 0; i < 3; ++i)
    {
        load[i].dynamics.solver.pgs_iteration_count = iterations + 3 + 2*i;
        load_time[i] = load_frame[i] * half;
    }
    ds_CPool(ds_SimCmd) pool;
    ds_CPoolAlloc(env->mem_1, pool, 1, NOT_GROWABLE);

    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);

    /* record: 8 frames of half a period */
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_RECORD, "agent_test_replay.bin", "agent_test_hash.bin", &external);
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;
    for (u32 frame = 0, l = 0; frame < 8; ++frame)
    {
        if (l < 3 && load_frame[l] == frame)
        {
            ds_CPoolFlush(pool);
            const struct ds_SimCmd cmd = { .type = SIM_CMD_CONFIG_LOAD, .load_config.config = &load[l] };
            ds_CPoolPushValue(pool, cmd);
            ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(env->mem_1, id, &pool));
            l += 1;
        }
        ds_ServerTick(&srv, 1000 * half);
    }
    const u64 us_end = host->sim.us_time;
    const u64 ticks_end = host->sim.dynamics.frames_completed;
    const u64 hash_end = ds_SimHash(&host->sim);
    const u64 hash_count = host->hash_count;
    TEST_EQUAL(8 * half, us_end);
    TEST_EQUAL(iterations + 7, host->sim.dynamics.config.solver.pgs_iteration_count);
    TEST_TRUE(hash_count >= ticks_end);     /* one hash per system tick: dynamics and game */
    ds_SimHostRemove(&srv, id);

    /* replay: frames of 12499 us, then the rest */
    const ds_SimId id_replay = ds_SimHostAdd(&srv, NULL, SIM_MODE_REPLAY, "agent_test_replay.bin", "agent_test_hash.bin", &external);
    TEST_EQUAL(0, ds_SimIdNullCheck(id_replay));
    struct ds_SimHost *replay = ds_SimHostLookup(&srv, id_replay).address;
    TEST_EQUAL(SIM_MODE_REPLAY, replay->record_mode);
    TEST_EQUAL(1, SimConfigTestEqual(&config, &replay->sim.config_seed));
    TEST_EQUAL(iterations, replay->sim.dynamics.config.solver.pgs_iteration_count);

    struct ds_SimConfig live = config;
    live.dynamics.solver.pgs_iteration_count = iterations + 11;
    const struct ds_SimCmd live_cmd = { .type = SIM_CMD_CONFIG_LOAD, .load_config.config = &live };
    ds_CPoolFlush(pool);
    ds_CPoolPushValue(pool, live_cmd);

    const u64 step = 12499;
    while (replay->sim.us_time < us_end)
    {
        if (replay->sim.us_time == 2 * step)
        {
            ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(env->mem_1, id_replay, &pool));   /* dropped: replaying */
        }
        const u64 us_delta = U64Min(step, us_end - replay->sim.us_time);
        ds_ServerTick(&srv, 1000 * us_delta);

        u32 expected = iterations;
        for (u32 i = 0; i < 3; ++i)
        {
            expected = (load_time[i] <= replay->sim.us_time) ? load[i].dynamics.solver.pgs_iteration_count : expected;
        }
        TEST_EQUAL(expected, replay->sim.dynamics.config.solver.pgs_iteration_count);
        TEST_EQUAL(replay->sim.us_time / period, replay->sim.dynamics.frames_completed);
    }
    TEST_EQUAL(us_end, replay->sim.us_time);
    TEST_EQUAL(ticks_end, replay->sim.dynamics.frames_completed);
    TEST_EQUAL(hash_end, ds_SimHash(&replay->sim));
    TEST_EQUAL(1, replay->replay_ended);
    /* the hash file: every tick's hash compared, none differed */
    TEST_EQUAL(hash_count, replay->hash_count);
    TEST_EQUAL(1, replay->hash_success);
    TEST_EQUAL(0, replay->hash);

    /* the fork: live payloads apply from here on */
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(env->mem_1, id_replay, &pool));
    ds_ServerTick(&srv, 0);
    TEST_EQUAL(iterations + 11, replay->sim.dynamics.config.solver.pgs_iteration_count);

    /* reset: the replay restarts from the seed */
    ds_SimHostReset(&srv, id_replay);
    TEST_EQUAL(0, replay->sim.us_time);
    TEST_EQUAL(0, replay->replay_ended);
    TEST_EQUAL(0, replay->hash_count);
    TEST_EQUAL(0, replay->hash_success);
    TEST_EQUAL(iterations, replay->sim.dynamics.config.solver.pgs_iteration_count);
    ds_ServerTick(&srv, 1000 * (half + 1));
    TEST_EQUAL(iterations + 3, replay->sim.dynamics.config.solver.pgs_iteration_count);
    ds_SimHostRemove(&srv, id_replay);

    /* hashing pairs with recording: a bare run's hash request is dropped */
    const ds_SimId id_bare = ds_SimHostAdd(&srv, &config, SIM_MODE_NONE, NULL, "agent_test_hash.bin", &external);
    TEST_EQUAL(0, ((struct ds_SimHost *) ds_SimHostLookup(&srv, id_bare).address)->hash);
    ds_SimHostRemove(&srv, id_bare);

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * A scene through commands: shape and body prefabs in their databases, then a batch of BodyAdd, ShapeAdd and
 * JointAdd (a static slab, two boxes above it joined by a distance joint) with four rejected commands among them
 * (unknown body prefab, a second body for an entity, a shape for an unknown entity, a joint to an unknown entity).
 * Recorded with hashes; the boxes fall; the replay matches every hash and the final state.
 */
static struct test_Output ServerSceneTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    /* the databases: a slab and a unit box hull, a shape prefab for each, a static and a dynamic body prefab */
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct c_Shape slab_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, V3(10.0f, 0.5f, 10.0f)) };
    const struct c_Shape box_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, V3(0.5f, 0.5f, 0.5f)) };
    const struct slot slab_shape = c_ShapeDBAdd(&cshape_db, Utf8Inline("slab"), &slab_hull);
    const struct slot box_shape = c_ShapeDBAdd(&cshape_db, Utf8Inline("box"), &box_hull);

    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    struct ds_ShapePrefab *slab_prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, Utf8Inline("slab_shape")).address;
    struct ds_ShapePrefab *box_prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, Utf8Inline("box_shape")).address;
    slab_prefab->cshape = slab_shape.index; slab_prefab->density = 1.0f; slab_prefab->friction = 0.5f; slab_prefab->restitution = 0.0f; slab_prefab->pool_flags = 0;
    box_prefab->cshape = box_shape.index; box_prefab->density = 1.0f; box_prefab->friction = 0.5f; box_prefab->restitution = 0.0f; box_prefab->pool_flags = 0;

    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };
    struct ds_BodyPrefab *static_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("static")).address;
    static_prefab->motion = DS_MOTION_STATIC;
    static_prefab->gravity_scale = 1.0f;
    struct ds_BodyPrefab *dynamic_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("dynamic")).address;
    dynamic_prefab->motion = DS_MOTION_DYNAMIC;
    dynamic_prefab->gravity_scale = 1.0f;

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u64 period = config.us_system_tick[SIM_SYSTEM_DYNAMICS];

    /* the batch */
    ds_CPool(ds_SimCmd) cmds;
    ds_CPoolAlloc(env->mem_1, cmds, 16, NOT_GROWABLE);
    const ds_Transform identity = ds_TransformIdentity();
    const struct ds_SimCmd scene[] =
    {
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("static"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) }, .entity = 1 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("slab_shape"), .t_local = identity, .entity = 1 } },
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("dynamic"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 3.0, 0.0) }, .entity = 2 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("box_shape"), .t_local = identity, .entity = 2 } },
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("dynamic"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 6.0, 0.0) }, .entity = 3 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("box_shape"), .t_local = identity, .entity = 3 } },
        { .type = SIM_CMD_JOINT_ADD, .joint_add = { .target = 3.0f, .range = Intv(3.0f, 3.0f), .breakage = ds_BreakageOptionNone(), .entity = { 2, 3 }, .local_frame = { identity, identity } } },
        /* rejected */
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("nothing"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 9.0, 0.0) }, .entity = 4 } },
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("dynamic"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 9.0, 0.0) }, .entity = 2 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("box_shape"), .t_local = identity, .entity = 9 } },
        { .type = SIM_CMD_JOINT_ADD, .joint_add = { .target = 1.0f, .range = Intv(1.0f, 1.0f), .breakage = ds_BreakageOptionNone(), .entity = { 2, 9 }, .local_frame = { identity, identity } } },
    };
    for (u32 i = 0; i < sizeof(scene) / sizeof(scene[0]); ++i)
    {
        ds_CPoolPushValue(cmds, scene[i]);
    }

    /* record */
    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_RECORD, "agent_test_scene.bin", "agent_test_scene_hash.bin", &external);
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;
    const u32 bodies_before = host->sim.dynamics.body_pool.count;    /* the mouse anchor */
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(&srv.frame, id, &cmds));
    ds_ServerTick(&srv, 0);
    TEST_EQUAL(bodies_before + 3, host->sim.dynamics.body_pool.count);
    TEST_EQUAL(3, host->sim.dynamics.shape_pool.count);
    TEST_EQUAL(1, host->sim.dynamics.joint_pool.count);
    TEST_EQUAL(0, ds_BodyIdNullCheck(ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 2)));
    TEST_EQUAL(1, ds_BodyIdNullCheck(ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 4)));
    TEST_EQUAL(1, ds_BodyIdNullCheck(ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 9)));

    for (u32 frame = 0; frame < 120; ++frame)
    {
        ds_ServerTick(&srv, 1000 * period);
    }
    const struct ds_Body *box = ds_BodyLookup(&host->sim.dynamics, ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 2)).address;
    const struct ds_BodySim *box_sim = host->sim.dynamics.solver_set_pool.buf[box->set].body_sim_pool.buf + box->sim;
    TEST_TRUE(box_sim->world.position.y < 2.0 && box_sim->world.position.y > 0.5);     /* it fell onto the slab */
    const u64 us_end = host->sim.us_time;
    const u64 hash_end = ds_SimHash(&host->sim);
    const u64 hash_count = host->hash_count;
    ds_SimHostRemove(&srv, id);

    /* replay */
    const ds_SimId id_replay = ds_SimHostAdd(&srv, NULL, SIM_MODE_REPLAY, "agent_test_scene.bin", "agent_test_scene_hash.bin", &external);
    struct ds_SimHost *replay = ds_SimHostLookup(&srv, id_replay).address;
    while (replay->sim.us_time < us_end)
    {
        ds_ServerTick(&srv, 1000 * U64Min(3 * period / 2, us_end - replay->sim.us_time));
    }
    TEST_EQUAL(bodies_before + 3, replay->sim.dynamics.body_pool.count);
    TEST_EQUAL(hash_end, ds_SimHash(&replay->sim));
    TEST_EQUAL(hash_count, replay->hash_count);
    TEST_EQUAL(1, replay->hash_success);

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * A grab through the commands, recorded and replayed: a box resting on a slab is grabbed at its top, the target
 * is lifted a little per frame, the joint is removed and the box falls. Rejected: a grab of a static body, a second
 * joint for the same joint entity, a target or a removal for an unknown joint entity. The replay ends on the same
 * hash with every tick hash matched.
 */
static struct test_Output ServerGrabTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct c_Shape slab_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, V3(10.0f, 0.5f, 10.0f)) };
    const struct c_Shape box_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, V3(0.5f, 0.5f, 0.5f)) };
    const struct slot slab_shape = c_ShapeDBAdd(&cshape_db, Utf8Inline("slab"), &slab_hull);
    const struct slot box_shape = c_ShapeDBAdd(&cshape_db, Utf8Inline("box"), &box_hull);

    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    struct ds_ShapePrefab *slab_prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, Utf8Inline("slab_shape")).address;
    struct ds_ShapePrefab *box_prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, Utf8Inline("box_shape")).address;
    slab_prefab->cshape = slab_shape.index; slab_prefab->density = 1.0f; slab_prefab->friction = 0.5f; slab_prefab->restitution = 0.0f; slab_prefab->pool_flags = 0;
    box_prefab->cshape = box_shape.index; box_prefab->density = 1.0f; box_prefab->friction = 0.5f; box_prefab->restitution = 0.0f; box_prefab->pool_flags = 0;

    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };
    struct ds_BodyPrefab *static_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("static")).address;
    static_prefab->motion = DS_MOTION_STATIC;
    static_prefab->gravity_scale = 1.0f;
    struct ds_BodyPrefab *dynamic_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("dynamic")).address;
    dynamic_prefab->motion = DS_MOTION_DYNAMIC;
    dynamic_prefab->gravity_scale = 1.0f;

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u64 period = config.us_system_tick[SIM_SYSTEM_DYNAMICS];

    ds_CPool(ds_SimCmd) cmds;
    ds_CPoolAlloc(env->mem_1, cmds, 16, NOT_GROWABLE);
    const ds_Transform identity = ds_TransformIdentity();
    const struct ds_SimCmd scene[] =
    {
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("static"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) }, .entity = 1 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("slab_shape"), .t_local = identity, .entity = 1 } },
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("dynamic"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 1.0, 0.0) }, .entity = 2 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("box_shape"), .t_local = identity, .entity = 2 } },
    };
    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_RECORD, "agent_test_grab.bin", "agent_test_grab_hash.bin", &external);
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;
    for (u32 i = 0; i < sizeof(scene) / sizeof(scene[0]); ++i)
    {
        ds_CPoolPushValue(cmds, scene[i]);
    }
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(&srv.frame, id, &cmds));
    ds_CPoolFlush(cmds);
    ds_ServerTick(&srv, 0);
    for (u32 frame = 0; frame < 30; ++frame)
    {
        ds_ServerTick(&srv, 1000 * period);
    }

    const struct ds_Body *box = ds_BodyLookup(&host->sim.dynamics, ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 2)).address;
    const struct ds_BodySim *box_sim = host->sim.dynamics.solver_set_pool.buf[box->set].body_sim_pool.buf + box->sim;
    const f64 y_rest = box_sim->world.position.y;
    TEST_TRUE(y_rest < 2.5 && y_rest > 0.5);

    /* the grab at the box's top; rejected: a static body, the joint entity again, an unknown joint entity */
    const struct ds_SimCmd grab[] =
    {
        { .type = SIM_CMD_MOUSE_JOINT_ADD, .mouse_joint_add = { .joint_entity = 77, .entity = 2, .target = V3F64(0.0, y_rest + 0.5, 0.0), .hertz = 3.0f, .damping_ratio = 1.0f, .force_scale = 10.0f, .torque_scale = 0.5f } },
        { .type = SIM_CMD_MOUSE_JOINT_ADD, .mouse_joint_add = { .joint_entity = 78, .entity = 1, .target = V3F64(0.0, 0.5, 0.0), .hertz = 3.0f, .damping_ratio = 1.0f, .force_scale = 10.0f, .torque_scale = 0.5f } },
        { .type = SIM_CMD_MOUSE_JOINT_ADD, .mouse_joint_add = { .joint_entity = 77, .entity = 2, .target = V3F64(0.0, y_rest + 0.5, 0.0), .hertz = 3.0f, .damping_ratio = 1.0f, .force_scale = 10.0f, .torque_scale = 0.5f } },
        { .type = SIM_CMD_MOUSE_JOINT_TARGET_SET, .mouse_joint_target_set = { .joint_entity = 78, .target = V3F64(0.0, 2.0, 0.0) } },
        { .type = SIM_CMD_JOINT_REMOVE, .joint_remove = { .joint_entity = 78 } },
    };
    for (u32 i = 0; i < sizeof(grab) / sizeof(grab[0]); ++i)
    {
        ds_CPoolPushValue(cmds, grab[i]);
    }
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(&srv.frame, id, &cmds));
    ds_CPoolFlush(cmds);
    ds_ServerTick(&srv, 0);
    TEST_EQUAL(1, host->sim.dynamics.joint_pool.count);
    TEST_EQUAL(0, ds_JointIdNullCheck(ds_GameJointByEntity(&host->sim.game, &host->sim.dynamics, 77)));
    TEST_EQUAL(1, ds_JointIdNullCheck(ds_GameJointByEntity(&host->sim.game, &host->sim.dynamics, 78)));

    /* lift: 2 cm per frame for 2 s */
    for (u32 frame = 0; frame < 120; ++frame)
    {
        const struct ds_SimCmd target_set = { .type = SIM_CMD_MOUSE_JOINT_TARGET_SET, .mouse_joint_target_set = { .joint_entity = 77, .target = V3F64(0.0, y_rest + 0.5 + 0.02 * (frame + 1), 0.0) } };
        ds_CPoolPushValue(cmds, target_set);
        ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(&srv.frame, id, &cmds));
        ds_CPoolFlush(cmds);
        ds_ServerTick(&srv, 1000 * period);
    }
    box = ds_BodyLookup(&host->sim.dynamics, ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 2)).address;
    box_sim = host->sim.dynamics.solver_set_pool.buf[box->set].body_sim_pool.buf + box->sim;
    const f64 y_lifted = box_sim->world.position.y;
    TEST_TRUE(y_lifted > y_rest + 1.0);

    /* release: the box falls back */
    const struct ds_SimCmd joint_remove = { .type = SIM_CMD_JOINT_REMOVE, .joint_remove = { .joint_entity = 77 } };
    ds_CPoolPushValue(cmds, joint_remove);
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(&srv.frame, id, &cmds));
    ds_CPoolFlush(cmds);
    ds_ServerTick(&srv, 0);
    TEST_EQUAL(0, host->sim.dynamics.joint_pool.count);
    TEST_EQUAL(1, ds_JointIdNullCheck(ds_GameJointByEntity(&host->sim.game, &host->sim.dynamics, 77)));
    for (u32 frame = 0; frame < 60; ++frame)
    {
        ds_ServerTick(&srv, 1000 * period);
    }
    box = ds_BodyLookup(&host->sim.dynamics, ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 2)).address;
    box_sim = host->sim.dynamics.solver_set_pool.buf[box->set].body_sim_pool.buf + box->sim;
    TEST_TRUE(box_sim->world.position.y < y_lifted - 0.5);

    const u64 us_end = host->sim.us_time;
    const u64 hash_end = ds_SimHash(&host->sim);
    const u64 hash_count = host->hash_count;
    ds_SimHostRemove(&srv, id);

    const ds_SimId id_replay = ds_SimHostAdd(&srv, NULL, SIM_MODE_REPLAY, "agent_test_grab.bin", "agent_test_grab_hash.bin", &external);
    struct ds_SimHost *replay = ds_SimHostLookup(&srv, id_replay).address;
    while (replay->sim.us_time < us_end)
    {
        ds_ServerTick(&srv, 1000 * U64Min(3 * period / 2, us_end - replay->sim.us_time));
    }
    TEST_EQUAL(hash_end, ds_SimHash(&replay->sim));
    TEST_EQUAL(hash_count, replay->hash_count);
    TEST_EQUAL(1, replay->hash_success);
    TEST_EQUAL(0, replay->sim.dynamics.joint_pool.count);

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * Decoder fuzz (fixed seed): a serialized payload of three ConfigLoads, mutated per case (bit flips, truncation, a
 * random or boundary word written over a random place, a byte inserted, random bytes, or left intact), through
 * ds_SimCmdPayloadTryDeserializeAndAlias, its commands through ds_SimCmdTryDeserializeBitPacked + ds_SimCmdFormVerify, the
 * command reader at random bit offsets of the raw bytes, and every 32nd case through the server's door. Contracts:
 * no assert; a failed read leaves the position as it was; a successful payload read advanced by its serialized size
 * and views bytes inside the buffer with zero pad bits; the intact case decodes whole; the door's simulation keeps
 * its alloc-time values (a mutated config that still checks is a valid load and may apply).
 */
static struct test_Output SimCmdFuzzTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u32 iterations = config.dynamics.solver.pgs_iteration_count;
    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_NONE, NULL, NULL, &external);
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;

    /* the base: three ConfigLoads with distinct iteration counts, serialized as a payload for the hosted simulation */
    struct ds_SimConfig load[3] = { config, config, config };
    ds_CPool(ds_SimCmd) pool;
    ds_CPoolAlloc(env->mem_1, pool, 3, NOT_GROWABLE);
    for (u32 i = 0; i < 3; ++i)
    {
        load[i].dynamics.solver.pgs_iteration_count = iterations + 10 + i;
        const struct ds_SimCmd cmd = { .type = SIM_CMD_CONFIG_LOAD, .load_config.config = &load[i] };
        ds_CPoolPushValue(pool, cmd);
    }
    const struct ds_SimCmdPayload payload = ds_SimCmdPayloadPushAll(env->mem_1, id, &pool);
    const u64 base_size = ds_SimCmdPayloadSerializeSize(&payload);
    TEST_TRUE(base_size + 1 <= 1024);
    u8 base[1024];
    struct SS base_ss = SSBuffered(base, 1024);
    ds_SimCmdPayloadSerialize(&base_ss, &payload);

    struct rng rng;
    RngLocalInit(&rng, 0xf00dfeed);
    u8 buf[1024];
    for (u32 n = 0; n < 20000; ++n)
    {
        for (u32 i = 0; i < 1024; ++i) { buf[i] = base[i]; }
        u64 len = base_size;
        const u64 kind = RngLocalU64Range(&rng, 0, 5);
        switch (kind)
        {
            case 0:
            {
                const u64 flips = RngLocalU64Range(&rng, 1, 8);
                for (u64 f = 0; f < flips; ++f)
                {
                    const u64 bit = RngLocalU64Range(&rng, 0, 7);
                    const u64 index = RngLocalU64Range(&rng, 0, len - 1);
                    buf[index] ^= (u8) (1u << bit);
                }
            } break;
            case 1: { len = RngLocalU64Range(&rng, 0, len); } break;
            case 2:
            {
                const u64 boundary[4] = { 0, U32_MAX, base_size, RngLocalU64(&rng) };
                const u32 word = (u32) boundary[RngLocalU64Range(&rng, 0, 3)];
                const u64 at = RngLocalU64Range(&rng, 0, len - 4);
                buf[at] = (u8) word; buf[at + 1] = (u8) (word >> 8); buf[at + 2] = (u8) (word >> 16); buf[at + 3] = (u8) (word >> 24);
            } break;
            case 3:
            {
                const u64 at = RngLocalU64Range(&rng, 0, len);
                for (u64 i = len; i > at; --i) { buf[i] = buf[i - 1]; }
                buf[at] = (u8) RngLocalU64Range(&rng, 0, 255);
                len += 1;
            } break;
            case 4: { for (u64 i = 0; i < len; ++i) { buf[i] = (u8) RngLocalU64Range(&rng, 0, 255); } } break;
            default: break;    /* intact */
        }

        /* the payload reader */
        struct SS ss = SSBuffered(buf, len);
        struct ds_SimCmdPayload read;
        const u32 ok = ds_SimCmdPayloadTryDeserializeAndAlias(&ss, &read);
        if (kind == 5) { TEST_EQUAL(1, ok); }
        if (!ok)
        {
            TEST_EQUAL(0, ss.bit_index);
            TEST_TRUE(ds_SimIdNullCheck(read.dst) && read.stream.buf == NULL && read.cmd_count == 0);
        }
        else
        {
            TEST_EQUAL(ss.bit_index, 8 * (16 + (read.stream.bit_index + 7) / 8));
            TEST_TRUE(ss.bit_index <= 8 * len);
            TEST_TRUE(read.stream.buf >= buf && read.stream.buf + (read.stream.bit_index + 7) / 8 <= buf + len);
            TEST_EQUAL(read.stream.bit_index, read.stream.bit_count);
            if (read.stream.bit_index % 8) { TEST_EQUAL(0, read.stream.buf[read.stream.bit_index / 8] >> (read.stream.bit_index % 8)); }

            /* its commands */
            ArenaPushRecord(env->mem_2);
            struct SSView view;
            SSTryView(&view, &read.stream, 0, read.stream.bit_index);
            struct SS cmds = SSSubstreamFromView(&view);
            u32 decoded = 0;
            for (u32 c = 0; c < read.cmd_count; ++c)
            {
                const u64 before = cmds.bit_index;
                struct ds_SimCmd cmd;
                if (!ds_SimCmdTryDeserializeBitPacked(env->mem_2, &cmds, &cmd))
                {
                    TEST_EQUAL(before, cmds.bit_index);
                    break;
                }
                TEST_TRUE(cmds.bit_index > before && cmds.bit_index <= read.stream.bit_index);
                ds_SimCmdFormVerify(&cmd);      /* a mutated command may be ill-formed; it must not assert */
                decoded += 1;
            }
            if (kind == 5) { TEST_EQUAL(3, decoded); TEST_EQUAL(0, SSBitsLeft(&cmds)); }
            ArenaPopRecord(env->mem_2);
        }

        /* the command reader at a random bit offset of the raw bytes */
        {
            ArenaPushRecord(env->mem_2);
            struct SS raw = SSBuffered(buf, len);
            raw.bit_index = (len) ? RngLocalU64Range(&rng, 0, 8 * len - 1) : 0;
            const u64 before = raw.bit_index;
            struct ds_SimCmd cmd;
            if (!ds_SimCmdTryDeserializeBitPacked(env->mem_2, &raw, &cmd)) { TEST_EQUAL(before, raw.bit_index); }
            else { TEST_TRUE(raw.bit_index > before && raw.bit_index <= 8 * len); }
            ArenaPopRecord(env->mem_2);
        }

        /* the door */
        if (ok && n % 32 == 0)
        {
            ds_CPoolPushValue(srv.payload_pool, read);
            ds_ServerTick(&srv, 0);
            TEST_EQUAL(0, host->cmd_pool.count);
            TEST_EQUAL(config.us_system_tick[SIM_SYSTEM_DYNAMICS], host->sim.us_system_tick[SIM_SYSTEM_DYNAMICS]);
            TEST_EQUAL(config.dynamics.initial_size, host->sim.dynamics.config.initial_size);
        }
    }

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * Corrupt records (fixed seed): a valid record of three frames, then copies corrupted after the seed entry with a bit
 * flipped, a truncated tail, a zeroed tail and random bytes, each added as a REPLAY and ticked past the record: it
 * replays until it logs and runs on live, time advancing as asked. Never an assert.
 */
static struct test_Output ServerReplayCorruptTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u32 iterations = config.dynamics.solver.pgs_iteration_count;
    const u64 period = config.us_system_tick[SIM_SYSTEM_DYNAMICS];
    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);

    /* the record: a ConfigLoad per frame, three frames */
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_RECORD, "agent_test_corrupt.bin", NULL, &external);
    struct ds_SimConfig load = config;
    ds_CPool(ds_SimCmd) pool;
    ds_CPoolAlloc(env->mem_1, pool, 1, NOT_GROWABLE);
    const struct ds_SimCmd cmd = { .type = SIM_CMD_CONFIG_LOAD, .load_config.config = &load };
    ds_CPoolPushValue(pool, cmd);
    for (u32 frame = 0; frame < 3; ++frame)
    {
        load.dynamics.solver.pgs_iteration_count = iterations + 1 + frame;
        ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(env->mem_1, id, &pool));
        ds_ServerTick(&srv, 1000 * period);
    }
    ds_SimHostRemove(&srv, id);
    const struct dsBuffer record = FileDumpAtCwd(env->mem_1, "agent_test_corrupt.bin");
    TEST_TRUE(record.size > 0);
    /* the seed entry's end: corruption starts after it (a corrupt seed config with huge alloc-time values is fatal in ds_SimAlloc) */
    struct SS seed_ss = SSBuffered(record.data, record.size);
    u64 seed_delta, seed_count, seed_bits;
    TEST_TRUE(ds_CompactSizeTryDeserialize(&seed_ss, &seed_delta) && ds_CompactSizeTryDeserialize(&seed_ss, &seed_count) && ds_CompactSizeTryDeserialize(&seed_ss, &seed_bits));
    const u64 seed_end = seed_ss.bit_index / 8 + (seed_bits + 7) / 8;
    TEST_TRUE(seed_end < record.size);

    struct rng rng;
    RngLocalInit(&rng, 0xbadc0de);
    for (u32 variant = 0; variant < 12; ++variant)
    {
        ArenaPushRecord(env->mem_2);
        u8 *bytes = ArenaPush(env->mem_2, record.size);
        u64 size = record.size;
        for (u64 i = 0; i < size; ++i) { bytes[i] = record.data[i]; }
        switch (variant % 4)
        {
            case 0:
            {
                const u64 bit = RngLocalU64Range(&rng, 0, 7);
                const u64 index = RngLocalU64Range(&rng, seed_end, size - 1);
                bytes[index] ^= (u8) (1u << bit);
            } break;
            case 1: { size = RngLocalU64Range(&rng, seed_end + 1, size - 1); } break;
            case 2: { for (u64 i = RngLocalU64Range(&rng, seed_end, size - 1); i < size; ++i) { bytes[i] = 0; } } break;
            default: { for (u64 i = seed_end; i < size; ++i) { bytes[i] = (u8) RngLocalU64Range(&rng, 0, 255); } } break;
        }

        struct file file = FileNull();
        TEST_EQUAL(FS_SUCCESS, FileTryCreateAtCwd(env->mem_2, &file, "agent_test_corrupt_variant.bin", 1));
        TEST_EQUAL(size, FileWriteAppend(&file, bytes, size));
        FileClose(&file);

        const ds_SimId id_replay = ds_SimHostAdd(&srv, NULL, SIM_MODE_REPLAY, "agent_test_corrupt_variant.bin", NULL, &external);
        if (!ds_SimIdNullCheck(id_replay))
        {
            struct ds_SimHost *replay = ds_SimHostLookup(&srv, id_replay).address;
            for (u32 frame = 0; frame < 6; ++frame)
            {
                ds_ServerTick(&srv, 1000 * period);
            }
            TEST_EQUAL(1, replay->replay_ended);
            TEST_EQUAL(6 * period, replay->sim.us_time);
            ds_SimHostRemove(&srv, id_replay);
        }
        ArenaPopRecord(env->mem_2);
    }

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * BodyAdd with velocities: executed, a dynamic box has them as its velocities before any physics tick; a static
 * slab's are ignored.
 */
static struct test_Output ServerBodyVelocityTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct c_Shape slab_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, V3(10.0f, 0.5f, 10.0f)) };
    const struct c_Shape box_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, V3(0.5f, 0.5f, 0.5f)) };
    const struct slot slab_shape = c_ShapeDBAdd(&cshape_db, Utf8Inline("slab"), &slab_hull);
    const struct slot box_shape = c_ShapeDBAdd(&cshape_db, Utf8Inline("box"), &box_hull);

    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    struct ds_ShapePrefab *slab_prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, Utf8Inline("slab_shape")).address;
    struct ds_ShapePrefab *box_prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, Utf8Inline("box_shape")).address;
    slab_prefab->cshape = slab_shape.index; slab_prefab->density = 1.0f; slab_prefab->friction = 0.5f; slab_prefab->restitution = 0.0f; slab_prefab->pool_flags = 0;
    box_prefab->cshape = box_shape.index; box_prefab->density = 1.0f; box_prefab->friction = 0.5f; box_prefab->restitution = 0.0f; box_prefab->pool_flags = 0;

    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };
    struct ds_BodyPrefab *static_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("static")).address;
    static_prefab->motion = DS_MOTION_STATIC;
    static_prefab->gravity_scale = 1.0f;
    struct ds_BodyPrefab *dynamic_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("dynamic")).address;
    dynamic_prefab->motion = DS_MOTION_DYNAMIC;
    dynamic_prefab->gravity_scale = 1.0f;

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;

    ds_CPool(ds_SimCmd) cmds;
    ds_CPoolAlloc(env->mem_1, cmds, 4, NOT_GROWABLE);
    const ds_Transform identity = ds_TransformIdentity();
    const v3 linear_velocity = V3(1.0f, -2.0f, 3.0f);
    const v3 angular_velocity = V3(0.5f, 0.0f, -0.25f);
    const struct ds_SimCmd scene[] =
    {
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("static"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) }, .linear_velocity = linear_velocity, .angular_velocity = angular_velocity, .entity = 1 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("slab_shape"), .t_local = identity, .entity = 1 } },
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("dynamic"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 3.0, 0.0) }, .linear_velocity = linear_velocity, .angular_velocity = angular_velocity, .entity = 2 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("box_shape"), .t_local = identity, .entity = 2 } },
    };
    for (u32 i = 0; i < sizeof(scene) / sizeof(scene[0]); ++i)
    {
        ds_CPoolPushValue(cmds, scene[i]);
    }

    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_NONE, NULL, NULL, &external);
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(&srv.frame, id, &cmds));
    ds_ServerTick(&srv, 0);
    TEST_EQUAL(0, host->sim.dynamics.frames_completed);

    const ds_BodyId slab = ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 1);
    const ds_BodyId box = ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 2);
    TEST_EQUAL(0, ds_BodyIdNullCheck(slab));
    TEST_EQUAL(0, ds_BodyIdNullCheck(box));
    const struct ds_Body *b = ds_BodyLookup(&host->sim.dynamics, box).address;
    TEST_EQUAL(SOLVER_SET_ACTIVE, b->set);
    const struct ds_BodyCompute *compute = host->sim.dynamics.solver_set_pool.buf[b->set].body_compute_pool.buf + b->sim;
    TEST_TRUE(compute->linear_velocity.x == 1.0f && compute->linear_velocity.y == -2.0f && compute->linear_velocity.z == 3.0f);
    TEST_TRUE(compute->angular_velocity.x == 0.5f && compute->angular_velocity.y == 0.0f && compute->angular_velocity.z == -0.25f);

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

/*
 * A kinematic slab through the commands, recorded and replayed: BodyAdd gives it its velocity (1 m/s along x) with
 * a box riding on it, BodyVelocitySet reverses it after 30 ticks; it is half a metre out, then back at its start.
 * BodyVelocitySet on a static body is accepted and changes nothing; for an unknown entity, or with a NaN, it is
 * rejected. The replay ends on the same hash with every tick hash matched.
 */
static struct test_Output ServerKinematicVelocityTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct c_Shape slab_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, V3(2.0f, 0.25f, 2.0f)) };
    const struct c_Shape box_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, V3(0.5f, 0.5f, 0.5f)) };
    const struct slot slab_shape = c_ShapeDBAdd(&cshape_db, Utf8Inline("slab"), &slab_hull);
    const struct slot box_shape = c_ShapeDBAdd(&cshape_db, Utf8Inline("box"), &box_hull);

    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    struct ds_ShapePrefab *slab_prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, Utf8Inline("slab_shape")).address;
    struct ds_ShapePrefab *box_prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, Utf8Inline("box_shape")).address;
    slab_prefab->cshape = slab_shape.index; slab_prefab->density = 1.0f; slab_prefab->friction = 0.5f; slab_prefab->restitution = 0.0f; slab_prefab->pool_flags = 0;
    box_prefab->cshape = box_shape.index; box_prefab->density = 1.0f; box_prefab->friction = 0.5f; box_prefab->restitution = 0.0f; box_prefab->pool_flags = 0;

    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db, .body_prefab_db = &prefab_db, .shape_prefab_db = &shape_prefab_db };
    struct ds_BodyPrefab *static_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("static")).address;
    static_prefab->motion = DS_MOTION_STATIC;
    static_prefab->gravity_scale = 1.0f;
    struct ds_BodyPrefab *dynamic_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("dynamic")).address;
    dynamic_prefab->motion = DS_MOTION_DYNAMIC;
    dynamic_prefab->gravity_scale = 1.0f;
    struct ds_BodyPrefab *kinematic_prefab = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("kinematic")).address;
    kinematic_prefab->motion = DS_MOTION_KINEMATIC;
    kinematic_prefab->gravity_scale = 1.0f;

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;
    const u64 period = config.us_system_tick[SIM_SYSTEM_DYNAMICS];

    /* entity 1: the kinematic slab; 2: the box on it; 3: a static slab far below */
    ds_CPool(ds_SimCmd) cmds;
    ds_CPoolAlloc(env->mem_1, cmds, 8, NOT_GROWABLE);
    const ds_Transform identity = ds_TransformIdentity();
    const struct ds_SimCmd scene[] =
    {
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("kinematic"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) }, .linear_velocity = V3(1.0f, 0.0f, 0.0f), .entity = 1 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("slab_shape"), .t_local = identity, .entity = 1 } },
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("dynamic"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.76, 0.0) }, .entity = 2 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("box_shape"), .t_local = identity, .entity = 2 } },
        { .type = SIM_CMD_BODY_ADD, .body_add = { .prefab = Utf8Inline("static"), .t_world = { .rotation = QIdentity(), .position = V3F64(0.0, -20.0, 0.0) }, .entity = 3 } },
        { .type = SIM_CMD_SHAPE_ADD, .shape_add = { .prefab = Utf8Inline("slab_shape"), .t_local = identity, .entity = 3 } },
    };
    for (u32 i = 0; i < sizeof(scene) / sizeof(scene[0]); ++i)
    {
        ds_CPoolPushValue(cmds, scene[i]);
    }

    const struct ds_SimCmd reverse = { .type = SIM_CMD_BODY_VELOCITY_SET, .body_velocity_set = { .entity = 1, .linear_velocity = V3(-1.0f, 0.0f, 0.0f), .angular_velocity = V3Zero() } };
    const struct ds_SimCmd on_static = { .type = SIM_CMD_BODY_VELOCITY_SET, .body_velocity_set = { .entity = 3, .linear_velocity = V3(0.0f, 5.0f, 0.0f), .angular_velocity = V3Zero() } };
    const struct ds_SimCmd unknown = { .type = SIM_CMD_BODY_VELOCITY_SET, .body_velocity_set = { .entity = 9, .linear_velocity = V3(1.0f, 0.0f, 0.0f), .angular_velocity = V3Zero() } };
    struct ds_SimCmd bad = reverse;
    bad.body_velocity_set.angular_velocity.z = (b32) { .u = 0x7fc00000u }.f;
    TEST_EQUAL(1, ds_SimCmdFormVerify(&reverse));
    TEST_EQUAL(0, ds_SimCmdFormVerify(&bad));

    /* record */
    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_RECORD, "agent_test_kinematic.bin", "agent_test_kinematic_hash.bin", &external);
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(&srv.frame, id, &cmds));
    ds_ServerTick(&srv, 0);
    TEST_EQUAL(0, host->sim.dynamics.frames_completed);

    const struct ds_SolverSet *active = host->sim.dynamics.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    const struct ds_Body *slab = ds_BodyLookup(&host->sim.dynamics, ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 1)).address;
    TEST_TRUE(slab != NULL);
    TEST_EQUAL(SOLVER_SET_ACTIVE, slab->set);
    TEST_TRUE(active->body_compute_pool.buf[slab->sim].linear_velocity.x == 1.0f);

    for (u32 frame = 0; frame < 30; ++frame)
    {
        ds_ServerTick(&srv, 1000 * period);
    }
    TEST_EQUAL(30, host->sim.dynamics.frames_completed);
    slab = ds_BodyLookup(&host->sim.dynamics, ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 1)).address;
    TEST_EQUAL(SOLVER_SET_ACTIVE, slab->set);
    const f64 x_out = active->body_sim_pool.buf[slab->sim].world.position.x;
    TEST_TRUE(0.4999 < x_out && x_out < 0.5001);

    ds_CPoolFlush(cmds);
    ds_CPoolPushValue(cmds, reverse);
    ds_CPoolPushValue(cmds, on_static);
    ds_CPoolPushValue(cmds, unknown);
    ds_CPoolPushValue(srv.payload_pool, ds_SimCmdPayloadPushAll(&srv.frame, id, &cmds));
    for (u32 frame = 0; frame < 30; ++frame)
    {
        ds_ServerTick(&srv, 1000 * period);
    }
    TEST_EQUAL(60, host->sim.dynamics.frames_completed);
    slab = ds_BodyLookup(&host->sim.dynamics, ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 1)).address;
    TEST_EQUAL(SOLVER_SET_ACTIVE, slab->set);
    TEST_TRUE(active->body_compute_pool.buf[slab->sim].linear_velocity.x == -1.0f);
    const f64 x_back = active->body_sim_pool.buf[slab->sim].world.position.x;
    TEST_TRUE(-0.0001 < x_back && x_back < 0.0001);

    /* the box rode along; the static slab did not move */
    const struct ds_Body *box = ds_BodyLookup(&host->sim.dynamics, ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 2)).address;
    TEST_EQUAL(SOLVER_SET_ACTIVE, box->set);
    TEST_EQUAL(slab->island, box->island);
    const v3f64 box_position = active->body_sim_pool.buf[box->sim].world.position;
    TEST_TRUE(0.7 < box_position.y && box_position.y < 0.8 && -1.5 < box_position.x && box_position.x < 1.5);
    const struct ds_Body *ground = ds_BodyLookup(&host->sim.dynamics, ds_GameBodyByEntity(&host->sim.game, &host->sim.dynamics, 3)).address;
    TEST_EQUAL(SOLVER_SET_STATIC, ground->set);
    TEST_TRUE(host->sim.dynamics.solver_set_pool.buf[SOLVER_SET_STATIC].body_sim_pool.buf[ground->sim].world.position.y == -20.0);

    const u64 us_end = host->sim.us_time;
    const u64 hash_end = ds_SimHash(&host->sim);
    const u64 hash_count = host->hash_count;
    ds_SimHostRemove(&srv, id);

    /* replay */
    const ds_SimId id_replay = ds_SimHostAdd(&srv, NULL, SIM_MODE_REPLAY, "agent_test_kinematic.bin", "agent_test_kinematic_hash.bin", &external);
    struct ds_SimHost *replay = ds_SimHostLookup(&srv, id_replay).address;
    while (replay->sim.us_time < us_end)
    {
        ds_ServerTick(&srv, 1000 * U64Min(3 * period / 2, us_end - replay->sim.us_time));
    }
    TEST_EQUAL(hash_end, ds_SimHash(&replay->sim));
    TEST_EQUAL(hash_count, replay->hash_count);
    TEST_EQUAL(1, replay->hash_success);

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

#define SIM_LIFT_TEST_LOW       0.15    /* the lift's ends, m */
#define SIM_LIFT_TEST_HIGH      4.15
#define SIM_LIFT_TEST_FRAMES    900     /* the most a step of the test waits */

/* the lift's client: its end (0 low, 1 high), parked there or on its way; its pending commands */
struct sim_TestLift
{
    u32                 at_b;
    u32                 moving;
    u32                 trips;
    ds_CPool(ds_SimCmd) cmds;
};

/* the height of entity's body */
static f64 SimLiftTestHeight(const struct ds_SimHost *host, const u32 entity)
{
    const struct ds_Dynamics *dynamics = &host->sim.dynamics;
    const ds_BodyId id = ds_GameBodyByEntity(&host->sim.game, dynamics, entity);
    const struct ds_Body *body = ds_BodyLookup(dynamics, id).address;
    return dynamics->solver_set_pool.buf[body->set].body_sim_pool.buf[body->sim].world.position.y;
}

/*
 * One frame of the lift's client, as the editor runs it: send the pending commands, tick the server by one
 * period, then consume the physics events. A body begin event of the lift's sensor (entity 1) while it is
 * parked sends it to its other end; on its way, it is stopped once there. With client 0 (a replay) the events
 * are only consumed.
 */
static void SimLiftTestFrame(struct sim_TestLift *lift, struct ds_Server *srv, const ds_SimId id, const u32 client)
{
    struct ds_SimHost *host = ds_SimHostLookup(srv, id).address;
    struct ds_Dynamics *dynamics = &host->sim.dynamics;
    if (lift->cmds.count)
    {
        ds_CPoolPushValue(srv->payload_pool, ds_SimCmdPayloadPushAll(&srv->frame, id, &lift->cmds));
        ds_CPoolFlush(lift->cmds);
    }
    ds_ServerTick(srv, 1000 * host->sim.us_system_tick[SIM_SYSTEM_DYNAMICS]);

    u32 entered = 0;
    const struct ds_PhysicsEvent *event = NULL;
    for (i32 i = dynamics->event_list.first; i != DLL_SENTINEL; i = event->node.next)
    {
        event = dynamics->event_pool.buf + i;
        if (event->type == PHYSICS_EVENT_SENSOR_BODY_BEGIN)
        {
            const struct ds_Shape *sensor = ds_ShapeLookup(dynamics, event->sensor_shape).address;
            entered |= (sensor && dynamics->body_external_pool.buf[sensor->body].id == 1);
        }
    }
    ds_PoolFlush(dynamics->event_pool);
    DLLFlush(dynamics->event_list);
    if (!client)
    {
        return;
    }

    struct ds_SimCmd velocity_set = { .type = SIM_CMD_BODY_VELOCITY_SET };
    velocity_set.body_velocity_set.entity = 1;
    if (lift->moving)
    {
        const f64 height = SimLiftTestHeight(host, 1);
        const u32 arrived_high = lift->at_b && height >= SIM_LIFT_TEST_HIGH;
        const u32 arrived_low = !lift->at_b && height <= SIM_LIFT_TEST_LOW;
        if (arrived_high || arrived_low)
        {
            lift->moving = 0;
            ds_CPoolPushValue(lift->cmds, velocity_set);
        }
    }
    else if (entered)
    {
        lift->at_b = !lift->at_b;
        lift->moving = 1;
        lift->trips += 1;
        velocity_set.body_velocity_set.linear_velocity.y = (lift->at_b) ? 1.0f : -1.0f;
        ds_CPoolPushValue(lift->cmds, velocity_set);
    }
}

/* the lift's sensor: the bodies inside it, fetched on mem */
static ds_Array(ds_SensorData) SimLiftTestRiders(struct arena *mem, const struct ds_SimHost *host)
{
    const struct ds_Dynamics *dynamics = &host->sim.dynamics;
    const ds_BodyId id = ds_GameBodyByEntity(&host->sim.game, dynamics, 1);
    const struct ds_Body *body = ds_BodyLookup(dynamics, id).address;
    ds_ShapeId sensor = { 0 };
    const struct ds_Shape *shape = NULL;
    for (i32 i = body->shape_list.first; i != DLL_SENTINEL; i = shape->body_shape.next)
    {
        shape = dynamics->shape_pool.buf + i;
        if (ds_ShapeSensorCheck(shape))
        {
            sensor = shape->id;
        }
    }

    return ds_SensorFetchBodyData(mem, dynamics, sensor, dynamics->frames_completed * dynamics->ns_tick);
}

/*
 * The sensor lift through the commands, recorded and replayed. Entity 1 is a kinematic deck with a sensor
 * over it (DS_SENSOR_EMIT_BODY_OVERLAP), entity 2 a cube on the deck. The client (SimLiftTestFrame) reads
 * the sensor's events and answers with BodyVelocitySet, a frame later, as the editor does.
 *   1. the cube's begin event sends the lift up; it parks 4 m higher with the cube on its deck;
 *   2. everything sleeps; the sleeping sensor keeps the sleeping cube;
 *   3. a second cube (entity 3) is added in the sensor, 0.45 m over the deck: its begin event sends the
 *      sleeping lift down before the cube has touched anything; both cubes, the sleeping one too, ride
 *      down with it.
 * The replay runs without the client, in frames of other lengths: it ends on the same hash with every tick
 * hash matched, and the sensor holds the same bodies since the same times.
 */
static struct test_Output ServerSensorLiftTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const v3 deck_hw = V3(1.5f, 0.1f, 1.5f);
    const v3 zone_hw = V3(1.3f, 0.5f, 1.3f);
    const v3 cube_hw = V3(0.25f, 0.25f, 0.25f);
    const struct c_Shape deck_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, deck_hw) };
    const struct c_Shape zone_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, zone_hw) };
    const struct c_Shape cube_hull = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(env->mem_1, cube_hw) };
    u32 cshape[3];
    cshape[0] = c_ShapeDBAdd(&cshape_db, Utf8Inline("deck"), &deck_hull).index;
    cshape[1] = c_ShapeDBAdd(&cshape_db, Utf8Inline("zone"), &zone_hull).index;
    cshape[2] = c_ShapeDBAdd(&cshape_db, Utf8Inline("cube"), &cube_hull).index;

    /* the deck is undetectable (and the lift's own); the cubes are detectable */
    const char *shape_id[3] = { "deck_shape", "zone_shape", "cube_shape" };
    const u32 shape_flags[3] =
    {
        0,
        DS_SHAPE_SENSOR | DS_SENSOR_EMIT_BODY_OVERLAP,
        0,
    };
    ds_SDB(ds_ShapePrefab) shape_prefab_db = { 0 };
    ds_SDBAlloc(NULL, shape_prefab_db, 32, GROWABLE);
    for (u32 i = 0; i < 3; ++i)
    {
        const utf8 name = Utf8Cstr(env->mem_1, shape_id[i]);
        struct ds_ShapePrefab *prefab = ds_SDBAdd(env->mem_1, shape_prefab_db, name).address;
        prefab->cshape = cshape[i];
        prefab->density = 1.0f;
        prefab->friction = 0.5f;
        prefab->restitution = 0.0f;
        prefab->pool_flags = shape_flags[i];
    }

    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external =
    {
        .cshape_db = &cshape_db,
        .body_prefab_db = &prefab_db,
        .shape_prefab_db = &shape_prefab_db,
    };
    struct ds_BodyPrefab *dynamic = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("dynamic")).address;
    dynamic->motion = DS_MOTION_DYNAMIC;
    dynamic->gravity_scale = 1.0f;
    struct ds_BodyPrefab *kinematic = ds_SDBAdd(env->mem_1, prefab_db, Utf8Inline("kinematic")).address;
    kinematic->motion = DS_MOTION_KINEMATIC;
    kinematic->gravity_scale = 1.0f;

    struct ds_SimConfig config = ds_SimConfigDefault();
    config.dynamics.initial_size = 32;

    /* the scene: the lift at its low end, its sensor from the deck's top to 1 m over it; a cube on the deck */
    struct sim_TestLift lift = { 0 };
    ds_CPoolAlloc(env->mem_1, lift.cmds, 8, NOT_GROWABLE);
    struct ds_SimCmd body_add = { .type = SIM_CMD_BODY_ADD };
    body_add.body_add.t_world.rotation = QIdentity();
    struct ds_SimCmd shape_add = { .type = SIM_CMD_SHAPE_ADD };
    shape_add.shape_add.t_local = ds_TransformIdentity();

    body_add.body_add.prefab = Utf8Inline("kinematic");
    body_add.body_add.t_world.position = V3F64(0.0, SIM_LIFT_TEST_LOW, 0.0);
    body_add.body_add.entity = 1;
    ds_CPoolPushValue(lift.cmds, body_add);
    shape_add.shape_add.prefab = Utf8Inline("deck_shape");
    shape_add.shape_add.entity = 1;
    shape_add.shape_add.category = DS_CATEGORY_SENSOR_UNDETECTABLE;
    ds_CPoolPushValue(lift.cmds, shape_add);
    shape_add.shape_add.prefab = Utf8Inline("zone_shape");
    shape_add.shape_add.t_local.position = V3(0.0f, 0.6f, 0.0f);
    shape_add.shape_add.category = 0;
    ds_CPoolPushValue(lift.cmds, shape_add);

    body_add.body_add.prefab = Utf8Inline("dynamic");
    body_add.body_add.t_world.position = V3F64(0.0, SIM_LIFT_TEST_LOW + 0.36, 0.0);
    body_add.body_add.entity = 2;
    ds_CPoolPushValue(lift.cmds, body_add);
    shape_add.shape_add.prefab = Utf8Inline("cube_shape");
    shape_add.shape_add.t_local.position = V3Zero();
    shape_add.shape_add.entity = 2;
    ds_CPoolPushValue(lift.cmds, shape_add);

    /* record */
    struct ds_Server srv;
    ds_ServerAlloc(&srv, 16*1024*1024, 2);
    const char *record_path = "agent_test_lift.bin";
    const char *hash_path = "agent_test_lift_hash.bin";
    const ds_SimId id = ds_SimHostAdd(&srv, &config, SIM_MODE_RECORD, record_path, hash_path, &external);
    struct ds_SimHost *host = ds_SimHostLookup(&srv, id).address;
    const struct ds_Dynamics *dynamics = &host->sim.dynamics;
    const f64 step = 1.0 / 60.0;

    /* 1. up: parked within three ticks of travel past the high end, the cube 0.35 over the lift's origin */
    for (u32 f = 0; f < SIM_LIFT_TEST_FRAMES && (lift.trips < 1 || lift.moving || lift.cmds.count); ++f)
    {
        SimLiftTestFrame(&lift, &srv, id, 1);
    }
    SimLiftTestFrame(&lift, &srv, id, 1);
    f64 height = SimLiftTestHeight(host, 1);
    TEST_EQUAL(1u, lift.trips);
    TEST_TRUE(!lift.moving && lift.at_b);
    TEST_TRUE(SIM_LIFT_TEST_HIGH <= height && height <= SIM_LIFT_TEST_HIGH + 3.0*step);
    f64 over_2 = SimLiftTestHeight(host, 2) - height;
    TEST_TRUE(0.30 < over_2 && over_2 < 0.40);

    /* 2. everything sleeps, the parked lift too; its sensor still holds the cube */
    u32 awake = 1;
    for (u32 f = 0; f < SIM_LIFT_TEST_FRAMES && awake; ++f)
    {
        SimLiftTestFrame(&lift, &srv, id, 1);
        awake = dynamics->solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count;
    }
    TEST_EQUAL(0u, awake);
    TEST_EQUAL(1u, lift.trips);
    TEST_EQUAL(1u, SimLiftTestRiders(env->mem_1, host).length);

    /* 3. a second cube in the sensor: the lift is sent off within three frames, the cube still falling */
    body_add.body_add.t_world.position = V3F64(0.6, height + 0.8, 0.0);
    body_add.body_add.entity = 3;
    ds_CPoolPushValue(lift.cmds, body_add);
    shape_add.shape_add.entity = 3;
    ds_CPoolPushValue(lift.cmds, shape_add);
    for (u32 f = 0; f < 3; ++f)
    {
        SimLiftTestFrame(&lift, &srv, id, 1);
    }
    TEST_EQUAL(2u, lift.trips);

    /* down, both cubes on the deck */
    for (u32 f = 0; f < SIM_LIFT_TEST_FRAMES && (lift.trips < 2 || lift.moving || lift.cmds.count); ++f)
    {
        SimLiftTestFrame(&lift, &srv, id, 1);
    }
    SimLiftTestFrame(&lift, &srv, id, 1);
    height = SimLiftTestHeight(host, 1);
    TEST_EQUAL(2u, lift.trips);
    TEST_TRUE(!lift.moving && !lift.at_b);
    TEST_TRUE(SIM_LIFT_TEST_LOW - 3.0*step <= height && height <= SIM_LIFT_TEST_LOW);
    over_2 = SimLiftTestHeight(host, 2) - height;
    const f64 over_3 = SimLiftTestHeight(host, 3) - height;
    TEST_TRUE(0.30 < over_2 && over_2 < 0.40);
    TEST_TRUE(0.30 < over_3 && over_3 < 0.40);

    /* the sensor holds both cubes; kept for the replay */
    const ds_Array(ds_SensorData) riders = SimLiftTestRiders(env->mem_1, host);
    TEST_EQUAL(2u, riders.length);
    const u64 us_end = host->sim.us_time;
    const u64 hash_end = ds_SimHash(&host->sim);
    const u64 hash_count = host->hash_count;
    ds_SimHostRemove(&srv, id);

    /* replay, without the client */
    const ds_SimId id_replay = ds_SimHostAdd(&srv, NULL, SIM_MODE_REPLAY, record_path, hash_path, &external);
    struct ds_SimHost *replay = ds_SimHostLookup(&srv, id_replay).address;
    const u64 period = replay->sim.us_system_tick[SIM_SYSTEM_DYNAMICS];
    while (replay->sim.us_time < us_end)
    {
        ds_ServerTick(&srv, 1000 * U64Min(3 * period / 2, us_end - replay->sim.us_time));
        ds_PoolFlush(replay->sim.dynamics.event_pool);
        DLLFlush(replay->sim.dynamics.event_list);
    }
    TEST_EQUAL(hash_end, ds_SimHash(&replay->sim));
    TEST_EQUAL(hash_count, replay->hash_count);
    TEST_EQUAL(1, replay->hash_success);
    const ds_Array(ds_SensorData) riders_replay = SimLiftTestRiders(env->mem_1, replay);
    TEST_EQUAL(riders.length, riders_replay.length);
    for (u32 i = 0; i < riders.length && i < riders_replay.length; ++i)
    {
        TEST_EQUAL(riders.buf[i].body.val, riders_replay.buf[i].body.val);
        TEST_EQUAL(riders.buf[i].external_id, riders_replay.buf[i].external_id);
        TEST_EQUAL(riders.buf[i].ns_overlap_start, riders_replay.buf[i].ns_overlap_start);
    }

    ds_ServerDealloc(&srv);
    ds_SDBDealloc(prefab_db);
    ds_SDBDealloc(shape_prefab_db);
    c_ShapeDBDealloc(&cshape_db);
	return output;
}

static struct test_Output (*simulation_tests[])(struct test_Environment *) =
{
    SimConfigSerializeTest,
    DynamicsConfigSerializeTest,
    SimCmdPayloadSerializeTest,
    SimCmdSerializeTest,
    SimTickTest,
    SimConfigLoadTest,
    SimMoverCmdTest,
    SimMoverTickTest,
    ServerClockTest,
    ServerDoorTest,
    ServerRecordTest,
    ServerReplayTest,
    SimCmdFuzzTest,
    ServerReplayCorruptTest,
    ServerSceneTest,
    ServerBodyVelocityTest,
    ServerKinematicVelocityTest,
    ServerGrabTest,
    ServerSensorLiftTest,
};

struct suite_Correctness m_simulation_suite =
{
	.id = "simulation",
	.unit_test = simulation_tests,
	.unit_test_count = sizeof(simulation_tests) / sizeof(simulation_tests[0]),
};

struct suite_Correctness *simulation_correctness_suite = &m_simulation_suite;
