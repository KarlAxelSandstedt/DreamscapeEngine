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


#include <stdio.h>
#include <string.h>

#include "ds_test.h"
#include "ds_init.h"
#include "ds_geometry.h"
#include "ds_collision.h"
#include "ds_dynamics.h"
#include "ds_platform.h"

/*
DBVH stress worlds (agent_notes/bvh_wide_stress_worlds_2026-12-07.txt): 23 worlds, each built to take the
proxy tree's partial rebuilding to one of its weak places, run on the tree alone (no physics).

A world is a set of leaf slots, each with a motion program (enum WorldMotion) or a recorded motion, and an
optional step hook that adds and removes leaves. A leaf is inserted with its tight box +- WORLD_SPECULATIVE +- its
margin, as the pipeline inserts a dynamic shape. A tick is the pipeline's, on one thread:
    1. every mover whose box (tight +- WORLD_SPECULATIVE) left its leaf box gets a new leaf box (+- its margin)
       and BVHReinsertGreedy;
    2. the walk stands at the root, moving up: BVHTopRebuild, and the walk starts again; otherwise
       BVHSubtreesOnWalk and BVHSubtreeRebuild on each subtree, one after the other.
The tree starts from the inserts alone. A sampled tick compares it with a reference: a second tree that gets the
same inserts and removals in the same order (so both hold a leaf in the same pool slot), takes the tree's leaf
boxes and is rebuilt whole at its root (BVHSubtreeRebuild on BVH_ROOT) before it is used: the tree a
whole rebuild would have left. Three query sets run on both: the movers' own leaf boxes (the broadphase's pair
queries), the leaf boxes of a seeded sample of the leaves, and probes of 1, 4 and 16 m on that sample's centres.
Leaves a world marks WORLD_OFFENDER ask no queries. Visits are counted by WorldQueryCount; BVHQuery is what
is timed.

Output, one record a line, fields separated by '|' (the keys are in WorldSample and WorldRunExecute):
    H   the run: leaves, ticks, limits, tsc frequency
    S   a sampled tick: the tree's and the reference's shape, the leaves' ages, the three query sets
    T   a timer: its minimum over the repetitions (RT; a repetition is the whole run), regions, items
    X   a stage's worst tick, and the worst tick's stages together (each tick's minimum over the repetitions)
    Q   a sampled tick's query sets and whole rebuild: tsc ticks (each sample's minimum over the repetitions)
    K   a tick's stages: tsc ticks (each tick's minimum over the repetitions); runs of at most 64 ticks only
    C   a size class: its queries' visits summed over the samples
    R   a repetition's checksum over everything sampled: every repetition must print the same
    B   the split bins of the ticks' rebuilds (the word count, below): units, then the top

Performance builds: BVHWorldsRun runs the runs of world_run[] that bvh_worlds.txt in the working directory
selects (words, each the beginning of a run's id). Correctness: BVHWorldsSmokeTest runs every world small, with
BVHValidate after every tick; BVHWorldsLimitsTest runs a few of them under limits at the ends of their ranges.

With the word count in bvh_worlds.txt, every selected run runs once, without samples:
after each rebuild of a tick, the nodes it made are binned again as the builder bins
them, and each split bin is checked against its node's slots (B records,
agent_notes/bvh_rebuild_perf_reference.txt). BVHWorldsBinCountTest runs the smoke
worlds so.
*/

#define WORLD_SPECULATIVE       0.02f       /* the solver's speculative distance at its default */
#define WORLD_MARGIN_MIN        0.02f       /* numerics proxy_margin_min */
#define WORLD_MARGIN_SCALE      0.05f       /* numerics proxy_margin_scale */
#define WORLD_GRAVITY           (9.81f / 3600.0f)   /* m / tick^2 */
#define WORLD_QUERY_MAX         2048        /* queries of a set */
#define WORLD_PROBE_MAX         1024
#define WORLD_CLASS_MAX         8
#define WORLD_CLASS_MASK        0x7
#define WORLD_OFFENDER          0x80        /* class bit: the leaf asks no queries */
#define WORLD_RECORD_LEAVES     4096
#define WORLD_SEED              0x5eedb0a7d00dull

enum WorldMotion
{
    WORLD_REST,
    WORLD_GAS,          /* start + velocity * tick, reflected at the world's walls */
    WORLD_WRAP,         /* start + velocity * tick, x wrapped at the world's walls */
    WORLD_UNTIL,        /* start + velocity * min(max(tick - b, 0), a) */
    WORLD_FALL,         /* from tick a: velocity * t and WORLD_GRAVITY * t^2 / 2 down */
    WORLD_ROTATE,       /* about the world's center and y, a radians a tick */
    WORLD_SCALE,        /* center + (start - center) * (1 + scale_rate * triangle(tick, period)) */
    WORLD_JITTER,       /* for window ticks from tick a: start + velocity * triangle(tick + b, 16) */
    WORLD_ZIGZAG,       /* start + velocity * triangle(tick, period) */
    WORLD_RECORDED,     /* the recording's leaf a, b ticks ahead, moved by start; forth and back */
};

enum WorldTimer
{
    WORLD_TIMER_INSERT,
    WORLD_TIMER_REMOVE,
    WORLD_TIMER_REINSERT,
    WORLD_TIMER_WALK,
    WORLD_TIMER_UNITS,
    WORLD_TIMER_TOP,
    WORLD_TIMER_BUILD,                      /* a whole rebuild of the tree that a run or a world asks for */
    WORLD_TIMER_QUERY,                      /* + 3 * (0 the tree, 1 the reference) + the query set */
    WORLD_TIMER_WHOLE = WORLD_TIMER_QUERY + 6,
    WORLD_TIMER_COUNT,
    WORLD_TIMER_STAGES = WORLD_TIMER_QUERY, /* the timers before it are the tick's stages */
    WORLD_TIMER_SAMPLED = WORLD_TIMER_COUNT - WORLD_TIMER_STAGES,
};

static const char *world_timer_id[WORLD_TIMER_COUNT] =
{
    "insert", "remove", "reinsert", "walk", "units", "top", "build",
    "pairs", "leaves", "probes", "r_pairs", "r_leaves", "r_probes", "whole",
};

/* box[tick * WORLD_RECORD_LEAVES + leaf]: the tight box of a leaf before the tick's step */
struct WorldRecording
{
    struct aabb *   box;
    u32             tick_count;
};

struct World;

struct WorldRun
{
    const char *    id;
    void            (*init)(struct World *w);
    void            (*step)(struct World *w, const u32 tick);
    u32             capacity;       /* leaf slots */
    u32             count;          /* leaves; what it counts is the world's */
    u32             variant;
    u32             k;
    f32             speed;          /* m a tick */
    u32             ticks;
    u32             sample_every;
    u32             built;          /* 1: the tree is rebuilt whole after the inserts, before tick 0 */
};

struct WorldDirty
{
    struct aabb box;
    u32         slot;
};

struct WorldTreeStats
{
    u64 depth_sum;
    f64 cost;           /* sum over the nodes of area * leaves, over the root's area * the tree's leaves */
    u32 levels;
    u32 nodes;
    u32 leaves;
    u32 top_leaves;     /* leaves in no unit */
    u32 units;
    u32 largest;
    u32 forced;         /* units above the limit (the walk's depth cap) */
    u32 unit_depth;     /* the deepest unit's root */
    u32 entries;        /* the top rebuild's line */
};

/* split bins (nodes of over 4 items) of the ticks' rebuilds: [0] units, [1] top */
struct WorldBinCount
{
    u64 rebuilds[2];
    u64 items[2];           /* the units' leaves, the top's line entries */
    u64 bins[2][4];         /* split bins of 5-8, 9-16, 17-64, 65+ items */
    u64 binned[2][4];       /* their items */
    u64 groups[2][2][9];    /* bins of 5-8, 9-16 items by occupied sub-bins */
    u64 mismatches[2];      /* bins whose node's slots the binning does not explain */
};

/* the top rebuild's line: each leaf's and node's entry, U32_MAX if off the line */
struct WorldLine
{
    u32 *           leaf;
    u32 *           node;
    struct aabb *   box;
    u32             leaf_length;
    u32             node_length;
    u32             count;
};

struct WorldQuerySet
{
    u32 count;
    f64 visits[2];      /* mean: the tree, the reference */
    u32 p99[2];
    u32 worst[2];
    f64 hits;
};

struct World
{
    const struct WorldRun * run;
    u32                     capacity;
    u32                     count;          /* slots in use */
    u32                     present;        /* leaves in the tree */
    u32                     subtree_limit;
    u32                     leaf_budget;
    u32                     top_limit;
    u32                     validate;
    u32                     failures;

    v3 *                    start;
    v3 *                    velocity;
    v3 *                    hw;
    f32 *                   a;
    f32 *                   b;
    u8 *                    motion;
    u8 *                    class;
    u32 *                   leaf;           /* the slot's leaf in the tree, U32_MAX: none */
    u32 *                   reference_leaf;
    u32 *                   rebuilt;        /* the tick the slot's leaf was last in a rebuilt unit (or inserted) */
    u32 *                   order;          /* the slots inserted before tick 0, in order */
    u32                     order_count;
    u32 *                   mover;          /* the slots that may move this tick */
    u32                     mover_count;
    u32 *                   batch;          /* a step hook's slots */
    u32 *                   aux;            /* the world's own */
    u32 *                   scratch;
    u32 *                   stack;          /* 2 * (capacity + 64) */
    struct WorldDirty *     dirty;
    u32                     sample[WORLD_QUERY_MAX];

    v3                      lo;             /* the walls */
    v3                      hi;
    v3                      center;
    f32                     scale_rate;
    u32                     period;
    u32                     window;
    u32                     event[4];       /* the step hook's ticks and counts */
    const struct WorldRecording * recording;

    struct BVH         tree;
    struct BVH         reference;
    struct BVHWalk     walk;
    struct arena            mem;
    struct WorldBinCount *  bin_count;      /* not NULL: rebuilds counted */

    u64                     items[WORLD_TIMER_COUNT];
    u64                     checksum;
    u64                     reinserts;      /* since the last sample */
    u64                     class_queries[WORLD_CLASS_MAX];
    u64                     class_visits[WORLD_CLASS_MAX][2];
    struct aabb             query_box[2*WORLD_QUERY_MAX + WORLD_PROBE_MAX];
    u32                     query_visits[2][2*WORLD_QUERY_MAX + WORLD_PROBE_MAX];
    u32                     query_hits[2][2*WORLD_QUERY_MAX + WORLD_PROBE_MAX];
    u8                      query_class[2*WORLD_QUERY_MAX + WORLD_PROBE_MAX];

#ifdef DS_PERFORMANCE_MEASUREMENT_API
    struct RT               timer[WORLD_TIMER_COUNT];
    u64                     timer_before;
    u32                     repetition;
    u64 *                   tick_time[WORLD_TIMER_STAGES];      /* each tick's minimum over the repetitions */
    u64 *                   tick_total;                         /* the stages together */
    u64                     tick_now[WORLD_TIMER_STAGES];
    u64 *                   sample_time[WORLD_TIMER_SAMPLED];   /* each sample's minimum over the repetitions */
    u32 *                   sample_tick;
    u32                     sample_count;
    u64                     sample_now[WORLD_TIMER_SAMPLED];
#endif
};

#ifdef DS_PERFORMANCE_MEASUREMENT_API
static void WorldTimeBegin(struct World *w, const enum WorldTimer timer)
{
    w->timer_before = w->timer[timer].current.ticks;
    RTBeginTime(w->timer + timer);
}

static void WorldTimeEnd(struct World *w, const enum WorldTimer timer)
{
    RTEndTime(w->timer + timer);
    if (timer < WORLD_TIMER_STAGES)
    {
        w->tick_now[timer] += w->timer[timer].current.ticks - w->timer_before;
    }
    else
    {
        w->sample_now[timer - WORLD_TIMER_STAGES] += w->timer[timer].current.ticks - w->timer_before;
    }
}
#else
#define WorldTimeBegin(w, timer)
#define WorldTimeEnd(w, timer)
#endif

static u64 WorldHash(const u64 a, const u64 b)
{
    u64 x = a * 0x9e3779b97f4a7c15ull + b + 0x632be59bd9b4e019ull;
    x ^= x >> 30;
    x *= 0xbf58476d1ce4e5b9ull;
    x ^= x >> 27;
    x *= 0x94d049bb133111ebull;
    x ^= x >> 31;
    return x;
}

/* [0, 1) */
static f32 WorldUnit(const u64 hash)
{
    return (f32) (hash >> 40) * (1.0f / 16777216.0f);
}

/* a unit vector from hash; its y is scaled by y_scale before the length is taken */
static v3 WorldDirection(const u64 hash, const f32 y_scale)
{
    v3 d = V3(2.0f*WorldUnit(hash) - 1.0f, y_scale*(2.0f*WorldUnit(WorldHash(hash, 1)) - 1.0f), 2.0f*WorldUnit(WorldHash(hash, 2)) - 1.0f);
    const f32 length = F32Sqrt(d.x*d.x + d.y*d.y + d.z*d.z);
    if (length < 0.001f)
    {
        return V3(1.0f, 0.0f, 0.0f);
    }

    return V3Scale(d, 1.0f / length);
}

static void WorldChecksum(struct World *w, const u64 value)
{
    w->checksum = (w->checksum ^ value) * 0x100000001b3ull;
}

/* 0, 1, ..., period / 2, ..., 1, 0, ... */
static f32 WorldTriangle(const u32 tick, const u32 period)
{
    const u32 k = tick % period;
    return (f32) ((k < period / 2) ? k : period - k);
}

/* p reflected into [lo, hi] */
static f32 WorldReflect(const f32 p, const f32 lo, const f32 hi)
{
    const f32 length = hi - lo;
    if (!(length > 0.0f))
    {
        return lo;
    }

    const f32 u = p - lo;
    i32 q = (i32) (u / (2.0f*length));
    if (u < 0.0f)
    {
        q -= 1;
    }

    const f32 m = u - (f32) q * 2.0f*length;
    return (m > length) ? lo + 2.0f*length - m : lo + m;
}

/* p wrapped into [lo, hi) */
static f32 WorldWrap(const f32 p, const f32 lo, const f32 hi)
{
    const f32 length = hi - lo;
    const f32 u = p - lo;
    i32 q = (i32) (u / length);
    if (u < 0.0f)
    {
        q -= 1;
    }

    return lo + u - (f32) q * length;
}

/* the slot's tight box at tick */
static struct aabb WorldBox(const struct World *w, const u32 i, const u32 tick)
{
    const f32 t = (f32) tick;
    v3 c = w->start[i];
    switch (w->motion[i])
    {
        case WORLD_REST:
        {
            break;
        }

        case WORLD_GAS:
        {
            c = V3AddScaled(c, w->velocity[i], t);
            c.x = WorldReflect(c.x, w->lo.x, w->hi.x);
            c.y = WorldReflect(c.y, w->lo.y, w->hi.y);
            c.z = WorldReflect(c.z, w->lo.z, w->hi.z);
            break;
        }

        case WORLD_WRAP:
        {
            c = V3AddScaled(c, w->velocity[i], t);
            c.x = WorldWrap(c.x, w->lo.x, w->hi.x);
            break;
        }

        case WORLD_UNTIL:
        {
            const f32 since = F32Max(t - w->b[i], 0.0f);
            c = V3AddScaled(c, w->velocity[i], F32Min(since, w->a[i]));
            break;
        }

        case WORLD_FALL:
        {
            const f32 since = F32Max(t - w->a[i], 0.0f);
            c = V3AddScaled(c, w->velocity[i], since);
            c.y -= 0.5f*WORLD_GRAVITY*since*since;
            break;
        }

        case WORLD_ROTATE:
        {
            const f32 angle = w->a[i]*t;
            const f32 ca = F32Cos(angle);
            const f32 sa = F32Sin(angle);
            const f32 x = c.x - w->center.x;
            const f32 z = c.z - w->center.z;
            c.x = w->center.x + ca*x - sa*z;
            c.z = w->center.z + sa*x + ca*z;
            break;
        }

        case WORLD_SCALE:
        {
            const f32 scale = 1.0f + w->scale_rate*WorldTriangle(tick, w->period);
            c = V3AddScaled(w->center, V3Sub(c, w->center), scale);
            break;
        }

        case WORLD_JITTER:
        {
            if (w->a[i] <= t && t < w->a[i] + (f32) w->window)
            {
                c = V3AddScaled(c, w->velocity[i], WorldTriangle(tick + (u32) w->b[i], 16));
            }
            break;
        }

        case WORLD_ZIGZAG:
        {
            c = V3AddScaled(c, w->velocity[i], WorldTriangle(tick, w->period));
            break;
        }

        case WORLD_RECORDED:
        {
            const u32 span = 2*(w->recording->tick_count - 1);
            u32 k = (tick + (u32) w->b[i]) % span;
            if (k >= w->recording->tick_count)
            {
                k = span - k;
            }

            struct aabb box = w->recording->box[k*WORLD_RECORD_LEAVES + (u32) w->a[i]];
            box.min = V3Add(box.min, c);
            box.max = V3Add(box.max, c);
            return box;
        }
    }

    return (struct aabb) { .min = V3Sub(c, w->hw[i]), .max = V3Add(c, w->hw[i]) };
}

static f32 WorldMargin(const struct World *w, const u32 i)
{
    const f32 side = 2.0f*F32Max(w->hw[i].x, F32Max(w->hw[i].y, w->hw[i].z));
    return F32Max(WORLD_MARGIN_MIN, WORLD_MARGIN_SCALE*side);
}

/* the slots' leaves are inserted as the pipeline inserts a dynamic shape: the tight box +- WORLD_SPECULATIVE +- its margin */
static void WorldAddBatch(struct World *w, const u32 *slot, const u32 slot_count, const u32 tick)
{
    for (u32 j = 0; j < slot_count; ++j)
    {
        struct aabb box = WorldBox(w, slot[j], tick);
        const f32 grow = WORLD_SPECULATIVE + WorldMargin(w, slot[j]);
        box.min = V3AddConstant(box.min, -grow);
        box.max = V3AddConstant(box.max, grow);
        w->dirty[j] = (struct WorldDirty) { .box = box, .slot = slot[j] };
    }

    WorldTimeBegin(w, WORLD_TIMER_INSERT);
    for (u32 j = 0; j < slot_count; ++j)
    {
        w->leaf[w->dirty[j].slot] = BVHInsert(&w->tree, w->dirty[j].slot, w->dirty[j].slot, &w->dirty[j].box, 0, 0, 0);
    }
    WorldTimeEnd(w, WORLD_TIMER_INSERT);
    w->items[WORLD_TIMER_INSERT] += slot_count;

    for (u32 j = 0; j < slot_count; ++j)
    {
        const struct WorldDirty *d = w->dirty + j;
        w->reference_leaf[d->slot] = BVHInsert(&w->reference, d->slot, d->slot, &d->box, 0, 0, 0);
        w->failures += (w->reference_leaf[d->slot] != w->leaf[d->slot]);
        w->rebuilt[d->slot] = tick;
    }
    w->present += slot_count;
}

static void WorldRemoveBatch(struct World *w, const u32 *slot, const u32 slot_count)
{
    WorldTimeBegin(w, WORLD_TIMER_REMOVE);
    for (u32 j = 0; j < slot_count; ++j)
    {
        BVHRemove(&w->tree, w->leaf[slot[j]]);
    }
    WorldTimeEnd(w, WORLD_TIMER_REMOVE);
    w->items[WORLD_TIMER_REMOVE] += slot_count;

    for (u32 j = 0; j < slot_count; ++j)
    {
        BVHRemove(&w->reference, w->reference_leaf[slot[j]]);
        w->leaf[slot[j]] = U32_MAX;
        w->reference_leaf[slot[j]] = U32_MAX;
    }
    w->present -= slot_count;
}

/* every leaf below node was in a rebuilt unit at tick */
static void WorldMarkRebuilt(struct World *w, const u32 node, const u32 tick)
{
    const struct BVHNode *nodes = w->tree.node.buf;
    u32 sc = 0;
    w->stack[sc] = node;
    sc += 1;
    while (sc)
    {
        sc -= 1;
        const struct BVHNode *at = nodes + w->stack[sc];
        for (u32 slot = 0; slot < 4; ++slot)
        {
            if (!(at->flags & ((u32) 1 << slot)))
            {
                continue;
            }

            const u32 child = at->child[slot];
            if (child & BVH_LEAF)
            {
                w->rebuilt[w->tree.leaf.buf[child & ~BVH_LEAF].shape] = tick;
            }
            else
            {
                w->stack[sc] = child;
                sc += 1;
            }
        }
    }
}

/* the tree is rebuilt whole, as a user of the pipeline could ask after a mass insert or removal */
static void WorldBuild(struct World *w, const u32 tick)
{
    ArenaPushRecord(&w->mem);
    WorldTimeBegin(w, WORLD_TIMER_BUILD);
    BVHSubtreeRebuild(&w->mem, &w->tree, BVH_ROOT);
    WorldTimeEnd(w, WORLD_TIMER_BUILD);
    ArenaPopRecord(&w->mem);
    w->items[WORLD_TIMER_BUILD] += w->present;
    WorldMarkRebuilt(w, BVH_ROOT, tick);
}

/* 1 if child is an item of the rebuild, box its box; line NULL: items are leaves */
static u32 WorldBinItem(struct aabb *box, const struct World *w, const struct WorldLine *line, const u32 child)
{
    if (!line)
    {
        if (child & BVH_LEAF)
        {
            *box = w->tree.leaf.buf[child & ~BVH_LEAF].bbox;
            return 1;
        }

        return 0;
    }

    u32 entry = U32_MAX;
    if ((child & BVH_LEAF) && (child & ~BVH_LEAF) < line->leaf_length)
    {
        entry = line->leaf[child & ~BVH_LEAF];
    }
    else if (!(child & BVH_LEAF) && child < line->node_length)
    {
        entry = line->node[child];
    }

    if (entry == U32_MAX)
    {
        return 0;
    }

    *box = line->box[entry];
    return 1;
}

/* the line BVHTopRebuild takes (count 0: none) and the root's box before it */
static void WorldLineGet(struct WorldLine *line, struct aabb *root_box, struct World *w)
{
    const struct BVHNode *nodes = w->tree.node.buf;
    const u32 limit = U32Max(w->top_limit, 4);
    *line = (struct WorldLine) { 0 };
    if (nodes[BVH_ROOT].count <= limit)
    {
        return;
    }

    line->leaf_length = w->tree.leaf.count_max;
    line->node_length = w->tree.node.shared.a_count_max;
    line->leaf = ds_Alloc(line->leaf_length*sizeof(u32), DS_CACHE_LINE);
    line->node = ds_Alloc(line->node_length*sizeof(u32), DS_CACHE_LINE);
    line->box = ds_Alloc(line->leaf_length*sizeof(struct aabb), DS_CACHE_LINE);
    memset(line->leaf, 0xff, line->leaf_length*sizeof(u32));
    memset(line->node, 0xff, line->node_length*sizeof(u32));
    *root_box = AABBWideUnion(&nodes[BVH_ROOT].box);

    u32 sc = 0;
    w->stack[sc] = BVH_ROOT;
    sc += 1;
    while (sc)
    {
        sc -= 1;
        const struct BVHNode *at = nodes + w->stack[sc];
        for (u32 slot = 0; slot < 4; ++slot)
        {
            const u32 child = at->child[slot];
            if (child == U32_MAX)
            {
                continue;
            }

            u32 count = 1;
            if (!(child & BVH_LEAF))
            {
                count = nodes[child].count;
            }

            if (count > limit)
            {
                w->stack[sc] = child;
                sc += 1;
                continue;
            }

            line->box[line->count] = AABBWideGet(&at->box, slot);
            if (child & BVH_LEAF)
            {
                line->leaf[child & ~BVH_LEAF] = line->count;
            }
            else
            {
                line->node[child] = line->count;
            }
            line->count += 1;
        }
    }
}

/*
The split bins of the rebuild below root (source 0: a unit, line NULL; 1: the top) into
w->bin_count: every node of more than 4 items binned again as BVHRebuildFromLine bins it,
from root_box (the root's box before the rebuild) and its slot boxes, and checked against
its slots: one occupied sub-bin a slot in order, four runs of sub-bins (more than 4
occupied), or four quarters (one occupied).
*/
static void WorldBinCountRebuild(struct World *w, const u32 source, const u32 root, const struct aabb *root_box, const struct WorldLine *line)
{
    struct WorldBinCount *count = w->bin_count;
    const struct BVHNode *nodes = w->tree.node.buf;
    const u32 item_max = (line) ? line->count : nodes[root].count;
    count->rebuilds[source] += 1;
    count->items[source] += item_max;
    if (item_max <= 4)
    {
        return;
    }

    ArenaPushRecord(&w->mem);
    u32 *node_stack = ArenaPush(&w->mem, item_max*sizeof(u32));
    struct aabb *box_stack = ArenaPush(&w->mem, item_max*sizeof(struct aabb));
    u32 *below_stack = ArenaPush(&w->mem, 2*item_max*sizeof(u32));
    struct aabb *item_box = ArenaPush(&w->mem, item_max*sizeof(struct aabb));
    u32 *item_slot = ArenaPush(&w->mem, item_max*sizeof(u32));

    node_stack[0] = root;
    box_stack[0] = *root_box;
    u32 sc = 1;
    while (sc)
    {
        sc -= 1;
        const u32 at = node_stack[sc];
        const struct BVHNode *node = nodes + at;
        const struct aabb bin_box = box_stack[sc];

        /* the node's items, each with the slot it is below */
        u32 item_count = 0;
        for (u32 slot = 0; slot < 4; ++slot)
        {
            if (node->child[slot] == U32_MAX)
            {
                continue;
            }

            below_stack[0] = node->child[slot];
            u32 bc = 1;
            while (bc)
            {
                bc -= 1;
                const u32 child = below_stack[bc];
                if (WorldBinItem(item_box + item_count, w, line, child))
                {
                    item_slot[item_count] = slot;
                    item_count += 1;
                    continue;
                }

                for (u32 s = 0; s < 4; ++s)
                {
                    if (nodes[child].child[s] != U32_MAX)
                    {
                        below_stack[bc] = nodes[child].child[s];
                        bc += 1;
                    }
                }
            }
        }

        if (at == root && item_count != item_max)
        {
            count->mismatches[source] += 1;
        }

        if (item_count <= 4)
        {
            continue;
        }

        /* the builder's binning: the bin box's longest side, 8 sub-bins by centre */
        const f32 min[3] = { bin_box.min.x, bin_box.min.y, bin_box.min.z };
        const f32 max[3] = { bin_box.max.x, bin_box.max.y, bin_box.max.z };
        u32 axis = 0;
        for (u32 a = 1; a < 3; ++a)
        {
            if (max[axis] - min[axis] < max[a] - min[a])
            {
                axis = a;
            }
        }

        f32 scale = 0.0f;
        if (max[axis] - min[axis] > 0.0f)
        {
            scale = 8.0f / (max[axis] - min[axis]);
        }

        u32 occupied = 0;
        u32 low[4] = { 8, 8, 8, 8 };
        u32 high[4] = { 0 };
        u32 slot_items[4] = { 0 };
        for (u32 i = 0; i < item_count; ++i)
        {
            const f32 center = 0.5f*(item_box[i].min.buf[axis] + item_box[i].max.buf[axis]);
            const u32 b = U32Min((u32) ((center - min[axis])*scale), 7);
            occupied |= (u32) 1 << b;
            low[item_slot[i]] = U32Min(low[item_slot[i]], b);
            high[item_slot[i]] = U32Max(high[item_slot[i]], b);
            slot_items[item_slot[i]] += 1;
        }

        const u32 groups = C32(occupied);
        const u32 size = (item_count > 8) + (item_count > 16) + (item_count > 64);
        count->bins[source][size] += 1;
        count->binned[source][size] += item_count;
        if (size < 2)
        {
            count->groups[source][size][groups] += 1;
        }

        /* slots 0 .. used - 1: ascending sub-bin runs (one each below 5) or quarters */
        const u32 expected = (groups == 1 || groups > 4) ? 4 : groups;
        u32 used = 0;
        u32 explained = 1;
        for (u32 slot = 0; slot < 4; ++slot)
        {
            if (slot_items[slot] == 0)
            {
                continue;
            }

            explained &= (slot == used);
            if (groups == 1)
            {
                explained &= (slot_items[slot] == item_count/4 + (slot < item_count % 4));
            }
            else
            {
                explained &= (slot == 0 || high[slot - 1] < low[slot]);
                explained &= (groups > 4 || low[slot] == high[slot]);
            }
            used += 1;
        }
        explained &= (used == expected);
        count->mismatches[source] += !explained;

        for (u32 slot = 0; slot < 4; ++slot)
        {
            const u32 child = node->child[slot];
            struct aabb box;
            if (child == U32_MAX || WorldBinItem(&box, w, line, child))
            {
                continue;
            }

            node_stack[sc] = child;
            box_stack[sc] = AABBWideGet(&node->box, slot);
            sc += 1;
        }
    }

    ArenaPopRecord(&w->mem);
}

/* one tick of the pipeline's proxy tree stage, on this thread */
static void WorldTick(struct World *w, const u32 tick)
{
    if (w->run->step)
    {
        w->run->step(w, tick);
    }

    u32 dirty_count = 0;
    for (u32 m = 0; m < w->mover_count; ++m)
    {
        const u32 i = w->mover[m];
        if (w->leaf[i] == U32_MAX)
        {
            continue;
        }

        struct aabb box = WorldBox(w, i, tick);
        box.min = V3AddConstant(box.min, -WORLD_SPECULATIVE);
        box.max = V3AddConstant(box.max, WORLD_SPECULATIVE);
        if (AabbContains(&w->tree.leaf.buf[w->leaf[i]].bbox, &box))
        {
            continue;
        }

        const f32 margin = WorldMargin(w, i);
        box.min = V3AddConstant(box.min, -margin);
        box.max = V3AddConstant(box.max, margin);
        w->dirty[dirty_count] = (struct WorldDirty) { .box = box, .slot = i };
        dirty_count += 1;
    }

    WorldTimeBegin(w, WORLD_TIMER_REINSERT);
    for (u32 j = 0; j < dirty_count; ++j)
    {
        BVHReinsertGreedy(&w->tree, w->leaf[w->dirty[j].slot], &w->dirty[j].box);
    }
    WorldTimeEnd(w, WORLD_TIMER_REINSERT);
    w->items[WORLD_TIMER_REINSERT] += dirty_count;
    w->reinserts += dirty_count;

    ArenaPushRecord(&w->mem);
    if (w->walk.depth == 0 && w->walk.next == BVH_UP)
    {
        struct WorldLine line = { 0 };
        struct aabb root_box = { 0 };
        if (w->bin_count)
        {
            WorldLineGet(&line, &root_box, w);
        }

        WorldTimeBegin(w, WORLD_TIMER_TOP);
        const u64 entries = BVHTopRebuild(&w->mem, &w->tree, w->top_limit);
        WorldTimeEnd(w, WORLD_TIMER_TOP);
        w->items[WORLD_TIMER_TOP] += entries;
        w->walk = (struct BVHWalk) { 0 };

        if (line.count)
        {
            w->bin_count->mismatches[1] += (entries != line.count);
            WorldBinCountRebuild(w, 1, BVH_ROOT, &root_box, &line);
            ds_Free(line.leaf);
            ds_Free(line.node);
            ds_Free(line.box);
        }
    }
    else
    {
        WorldTimeBegin(w, WORLD_TIMER_WALK);
        const ds_Array(u32) subtrees = BVHSubtreesOnWalk(&w->mem, &w->walk, &w->tree, w->subtree_limit, w->leaf_budget);
        WorldTimeEnd(w, WORLD_TIMER_WALK);
        w->items[WORLD_TIMER_WALK] += subtrees.length;
        for (u32 s = 0; s < subtrees.length; ++s)
        {
            w->items[WORLD_TIMER_UNITS] += w->tree.node.buf[subtrees.buf[s]].count;
            WorldMarkRebuilt(w, subtrees.buf[s], tick);
        }

        if (w->bin_count)
        {
            for (u32 s = 0; s < subtrees.length; ++s)
            {
                const struct aabb box = AABBWideUnion(&w->tree.node.buf[subtrees.buf[s]].box);
                BVHSubtreeRebuild(&w->mem, &w->tree, subtrees.buf[s]);
                WorldBinCountRebuild(w, 0, subtrees.buf[s], &box, NULL);
            }
        }
        else
        {
            WorldTimeBegin(w, WORLD_TIMER_UNITS);
            for (u32 s = 0; s < subtrees.length; ++s)
            {
                BVHSubtreeRebuild(&w->mem, &w->tree, subtrees.buf[s]);
            }
            WorldTimeEnd(w, WORLD_TIMER_UNITS);
        }
    }
    ArenaPopRecord(&w->mem);

    if (w->validate)
    {
        BVHValidate(&w->tree);
    }
}

/* the nodes BVHQuery visits for box, and the leaves it finds */
static void WorldQueryCount(u32 *visits, u32 *hits, const struct BVH *bvh, const struct aabb *box, u32 *stack)
{
    const struct BVHNode *nodes = bvh->node.buf;
    u32 v = 0;
    u32 h = 0;
    u32 sc = 0;
    stack[sc] = BVH_ROOT;
    sc += 1;
    while (sc)
    {
        sc -= 1;
        const struct BVHNode *node = nodes + stack[sc];
        v += 1;
        for (u32 slot = 0; slot < 4; ++slot)
        {
            const u32 overlap = node->box.min_x[slot] <= box->max.x && box->min.x <= node->box.max_x[slot]
                && node->box.min_y[slot] <= box->max.y && box->min.y <= node->box.max_y[slot]
                && node->box.min_z[slot] <= box->max.z && box->min.z <= node->box.max_z[slot];
            if (!overlap)
            {
                continue;
            }

            if (node->child[slot] & BVH_LEAF)
            {
                h += 1;
            }
            else
            {
                stack[sc] = node->child[slot];
                sc += 1;
            }
        }
    }

    *visits = v;
    *hits = h;
}

#define WORLD_STACK_IN_UNIT     ((u32) 1 << 31)

/* the shape of bvh as the walk and the line see it under the world's limits */
static void WorldTreeStats(struct WorldTreeStats *s, const struct World *w, const struct BVH *bvh)
{
    const struct BVHNode *nodes = bvh->node.buf;
    *s = (struct WorldTreeStats) { 0 };
    f64 root_area = 1.0;
    u32 sc = 0;
    w->stack[0] = BVH_ROOT;
    w->stack[1] = 0;
    if (nodes[BVH_ROOT].count <= w->subtree_limit)
    {
        w->stack[1] = WORLD_STACK_IN_UNIT;
        s->units = 1;
        s->largest = nodes[BVH_ROOT].count;
    }
    sc += 2;

    while (sc)
    {
        sc -= 2;
        const u32 index = w->stack[sc];
        const u32 in_unit = w->stack[sc + 1] & WORLD_STACK_IN_UNIT;
        const u32 depth = w->stack[sc + 1] & ~WORLD_STACK_IN_UNIT;
        const struct BVHNode *node = nodes + index;
        s->nodes += 1;
        if (node->count)
        {
            const struct aabb box = AABBWideUnion(&node->box);
            const v3 side = V3Sub(box.max, box.min);
            const f64 area = 2.0*((f64) side.x*side.y + (f64) side.y*side.z + (f64) side.z*side.x);
            if (index == BVH_ROOT)
            {
                root_area = (area > 0.0) ? area : 1.0;
            }
            s->cost += area * (f64) node->count;
        }

        for (u32 slot = 0; slot < 4; ++slot)
        {
            if (!(node->flags & ((u32) 1 << slot)))
            {
                continue;
            }

            const u32 child = node->child[slot];
            if (child & BVH_LEAF)
            {
                s->leaves += 1;
                s->depth_sum += depth + 1;
                s->levels = U32Max(s->levels, depth + 1);
                s->top_leaves += (in_unit == 0);
                s->entries += (node->count > w->top_limit);
                continue;
            }

            const struct BVHNode *c = nodes + child;
            const u32 unit = !in_unit && (c->count <= w->subtree_limit || depth + 1 == 32);
            if (unit)
            {
                s->units += 1;
                s->largest = U32Max(s->largest, c->count);
                s->forced += (c->count > w->subtree_limit);
                s->unit_depth = U32Max(s->unit_depth, depth + 1);
            }

            s->entries += (node->count > w->top_limit && c->count <= w->top_limit);
            w->stack[sc] = child;
            w->stack[sc + 1] = (depth + 1) | ((in_unit || unit) ? WORLD_STACK_IN_UNIT : 0);
            sc += 2;
        }
    }

    if (s->leaves)
    {
        s->cost /= root_area * (f64) s->leaves;
    }
}

static void WorldSort(u32 *value, const u32 count)
{
    for (u32 gap = count / 2; gap > 0; gap /= 2)
    {
        for (u32 i = gap; i < count; ++i)
        {
            const u32 v = value[i];
            u32 j = i;
            for (; j >= gap && value[j - gap] > v; j -= gap)
            {
                value[j] = value[j - gap];
            }
            value[j] = v;
        }
    }
}

/* the mean, 99th percentile and worst of the set's visits in both trees; count queries from first */
static void WorldQuerySetStats(struct WorldQuerySet *set, struct World *w, const u32 first, const u32 count)
{
    *set = (struct WorldQuerySet) { .count = count };
    if (count == 0)
    {
        return;
    }

    for (u32 tree = 0; tree < 2; ++tree)
    {
        u64 sum = 0;
        for (u32 q = 0; q < count; ++q)
        {
            sum += w->query_visits[tree][first + q];
            w->scratch[q] = w->query_visits[tree][first + q];
        }

        WorldSort(w->scratch, count);
        set->visits[tree] = (f64) sum / (f64) count;
        set->p99[tree] = w->scratch[(u32) (((u64) count * 99) / 100)];
        set->worst[tree] = w->scratch[count - 1];
        WorldChecksum(w, sum);
    }

    u64 hits = 0;
    for (u32 q = 0; q < count; ++q)
    {
        hits += w->query_hits[0][first + q];
        if (w->query_hits[0][first + q] != w->query_hits[1][first + q])
        {
            w->failures += 1;
        }
    }
    set->hits = (f64) hits / (f64) count;
}

/*
A sampled tick: the reference takes the tree's leaf boxes and is rebuilt whole, both trees' shapes are read, the
three query sets run on both (counted, then timed through BVHQuery, a timer a set), and one S record is printed.
*/
static void WorldSample(struct World *w, const u32 tick, const u32 print)
{
    for (u32 i = 0; i < w->count; ++i)
    {
        if (w->leaf[i] == U32_MAX)
        {
            continue;
        }

        const struct aabb *box = &w->tree.leaf.buf[w->leaf[i]].bbox;
        const struct aabb *old = &w->reference.leaf.buf[w->reference_leaf[i]].bbox;
        const u32 equal = box->min.x == old->min.x && box->min.y == old->min.y && box->min.z == old->min.z
            && box->max.x == old->max.x && box->max.y == old->max.y && box->max.z == old->max.z;
        if (!equal)
        {
            BVHReinsertGreedy(&w->reference, w->reference_leaf[i], box);
        }
    }

    ArenaPushRecord(&w->mem);
    WorldTimeBegin(w, WORLD_TIMER_WHOLE);
    BVHSubtreeRebuild(&w->mem, &w->reference, BVH_ROOT);
    WorldTimeEnd(w, WORLD_TIMER_WHOLE);
    ArenaPopRecord(&w->mem);
    w->items[WORLD_TIMER_WHOLE] += w->present;
    if (w->validate)
    {
        BVHValidate(&w->reference);
    }

    /* the queries: movers, the leaf sample, probes */
    u32 set_count[3] = { 0, 0, 0 };
    u32 q = 0;
    const u32 stride = (w->mover_count > WORLD_QUERY_MAX) ? w->mover_count / WORLD_QUERY_MAX : 1;
    for (u32 m = 0; m < w->mover_count && set_count[0] < WORLD_QUERY_MAX; m += stride)
    {
        const u32 i = w->mover[m];
        if (w->leaf[i] == U32_MAX || (w->class[i] & WORLD_OFFENDER))
        {
            continue;
        }

        w->query_box[q] = w->tree.leaf.buf[w->leaf[i]].bbox;
        w->query_class[q] = w->class[i] & WORLD_CLASS_MASK;
        q += 1;
        set_count[0] += 1;
    }

    for (u32 j = 0; j < WORLD_QUERY_MAX; ++j)
    {
        const u32 i = w->sample[j];
        if (w->leaf[i] == U32_MAX || (w->class[i] & WORLD_OFFENDER))
        {
            continue;
        }

        w->query_box[q] = w->tree.leaf.buf[w->leaf[i]].bbox;
        w->query_class[q] = w->class[i] & WORLD_CLASS_MASK;
        q += 1;
        set_count[1] += 1;
    }

    for (u32 j = 0; j < WORLD_PROBE_MAX; ++j)
    {
        const u32 i = w->sample[j];
        if (w->leaf[i] == U32_MAX || (w->class[i] & WORLD_OFFENDER))
        {
            continue;
        }

        const struct aabb *box = &w->tree.leaf.buf[w->leaf[i]].bbox;
        const v3 c = V3Scale(V3Add(box->min, box->max), 0.5f);
        const f32 half = (j % 3 == 0) ? 0.5f : ((j % 3 == 1) ? 2.0f : 8.0f);
        w->query_box[q] = (struct aabb) { .min = V3AddConstant(c, -half), .max = V3AddConstant(c, half) };
        w->query_class[q] = 0;
        q += 1;
        set_count[2] += 1;
    }

    const struct BVH *tree[2] = { &w->tree, &w->reference };
    for (u32 t = 0; t < 2; ++t)
    {
        u64 counted = 0;
        for (u32 j = 0; j < q; ++j)
        {
            WorldQueryCount(w->query_visits[t] + j, w->query_hits[t] + j, tree[t], w->query_box + j, w->stack);
            counted += w->query_hits[t][j];
        }

        u64 found = 0;
        u32 first = 0;
        ArenaPushRecord(&w->mem);
        for (u32 set = 0; set < 3; ++set)
        {
            const enum WorldTimer timer = WORLD_TIMER_QUERY + 3*t + set;
            if (set_count[set])
            {
                WorldTimeBegin(w, timer);
                for (u32 j = first; j < first + set_count[set]; ++j)
                {
                    const ds_Array(u32) result = BVHQuery(&w->mem, tree[t], w->query_box + j, 0, 0, 0);
                    found += result.length;
                }
                WorldTimeEnd(w, timer);
                w->items[timer] += set_count[set];
            }
            first += set_count[set];
        }
        ArenaPopRecord(&w->mem);
        if (found != counted)
        {
            w->failures += 1;
        }
    }

    struct WorldQuerySet set[3];
    WorldQuerySetStats(set + 0, w, 0, set_count[0]);
    WorldQuerySetStats(set + 1, w, set_count[0], set_count[1]);
    WorldQuerySetStats(set + 2, w, set_count[0] + set_count[1], set_count[2]);
    for (u32 j = 0; j < set_count[0] + set_count[1]; ++j)
    {
        w->class_queries[w->query_class[j]] += 1;
        w->class_visits[w->query_class[j]][0] += w->query_visits[0][j];
        w->class_visits[w->query_class[j]][1] += w->query_visits[1][j];
    }

    struct WorldTreeStats stats;
    struct WorldTreeStats reference;
    WorldTreeStats(&stats, w, &w->tree);
    WorldTreeStats(&reference, w, &w->reference);
    if (stats.leaves != w->present || reference.leaves != w->present)
    {
        w->failures += 1;
    }

    u64 age_sum = 0;
    u32 age_max = 0;
    for (u32 i = 0; i < w->count; ++i)
    {
        if (w->leaf[i] != U32_MAX)
        {
            age_sum += tick - w->rebuilt[i];
            age_max = U32Max(age_max, tick - w->rebuilt[i]);
        }
    }

    WorldChecksum(w, stats.levels);
    WorldChecksum(w, stats.depth_sum);
    WorldChecksum(w, stats.nodes);
    WorldChecksum(w, stats.entries);
    WorldChecksum(w, reference.depth_sum);
    WorldChecksum(w, w->reinserts);
    WorldChecksum(w, age_sum);
    if (print)
    {
        const f64 leaves = (w->present) ? (f64) w->present : 1.0;
        fprintf(stdout, "S|%s|tick=%u|leaves=%u|reinserts=%llu|levels=%u|depth=%.3f|nodes=%u|top_leaves=%u", w->run->id, tick,
            w->present, (unsigned long long) w->reinserts, stats.levels, (f64) stats.depth_sum / leaves, stats.nodes, stats.top_leaves);
        fprintf(stdout, "|units=%u|largest=%u|forced=%u|unit_depth=%u|entries=%u|cost=%.4f",
            stats.units, stats.largest, stats.forced, stats.unit_depth, stats.entries, stats.cost);
        fprintf(stdout, "|r_levels=%u|r_depth=%.3f|r_nodes=%u|r_cost=%.4f|age_max=%u|age_mean=%.1f",
            reference.levels, (f64) reference.depth_sum / leaves, reference.nodes, reference.cost, age_max, (f64) age_sum / leaves);
        static const char *set_id[3] = { "pairs", "leaves", "probes" };
        for (u32 k = 0; k < 3; ++k)
        {
            fprintf(stdout, "|%s=%u,%.3f,%u,%u,%.3f,%u,%u,%.3f", set_id[k], set[k].count, set[k].visits[0], set[k].p99[0], set[k].worst[0],
                set[k].visits[1], set[k].p99[1], set[k].worst[1], set[k].hits);
        }
        fprintf(stdout, "\n");
    }
    w->reinserts = 0;

#ifdef DS_PERFORMANCE_MEASUREMENT_API
    for (u32 k = 0; k < WORLD_TIMER_SAMPLED; ++k)
    {
        if (w->repetition == 0 || w->sample_now[k] < w->sample_time[k][w->sample_count])
        {
            w->sample_time[k][w->sample_count] = w->sample_now[k];
        }
        w->sample_now[k] = 0;
    }
    w->sample_tick[w->sample_count] = tick;
    w->sample_count += 1;
#endif
}

/********************************** Layouts **********************************/

static void WorldSlotSet(struct World *w, const u32 i, const v3 start, const v3 hw, const enum WorldMotion motion)
{
    w->start[i] = start;
    w->hw[i] = hw;
    w->velocity[i] = V3Zero();
    w->a[i] = 0.0f;
    w->b[i] = 0.0f;
    w->motion[i] = (u8) motion;
    w->class[i] = 0;
}

static u32 WorldISqrt(const u32 n)
{
    u32 r = 0;
    while ((u64) (r + 1)*(r + 1) <= n)
    {
        r += 1;
    }

    return r;
}

/* the stacks a side of a square field of stacks of four that holds at most leaves */
static u32 WorldSide(const u32 leaves)
{
    return WorldISqrt(leaves / 4);
}

/*
side_x by side_z leaning stacks of four 1 m boxes on a 3 m grid (the editor's large scene), the field's corner at
corner, at rest, in slots first, first + 1, ... in the scene's loop order (row z, column x, level). Returns the
slot after the last.
*/
static u32 WorldField(struct World *w, const u32 first, const u32 side_x, const u32 side_z, const v3 corner)
{
    const v3 lean[4] = { V3(1.0f, 0.0f, 0.0f), V3(0.0f, 0.0f, 1.0f), V3(-1.0f, 0.0f, 0.0f), V3(0.0f, 0.0f, -1.0f) };
    u32 n = first;
    for (u32 z = 0; z < side_z; ++z)
    {
        for (u32 x = 0; x < side_x; ++x)
        {
            const v3 base = V3Add(corner, V3(3.0f*((f32) x + 0.5f), 0.5f, 3.0f*((f32) z + 0.5f)));
            for (u32 level = 0; level < 4; ++level)
            {
                v3 position = V3AddScaled(base, lean[(x + 2*z) % 4], 0.4f*(f32) level);
                position.y += (f32) level;
                WorldSlotSet(w, n, position, V3(0.5f, 0.5f, 0.5f), WORLD_REST);
                n += 1;
            }
        }
    }

    return n;
}

/* the square field of side stacks around the origin, and its walls */
static u32 WorldFieldCentered(struct World *w, const u32 side)
{
    const f32 half = 1.5f*(f32) side;
    w->lo = V3(-half, 0.5f, -half);
    w->hi = V3(half, 4.5f, half);
    w->center = V3Zero();
    return WorldField(w, 0, side, side, V3(-half, 0.0f, -half));
}

static void WorldOrderIdentity(struct World *w, const u32 count)
{
    for (u32 i = 0; i < count; ++i)
    {
        w->order[i] = i;
    }
    w->order_count = count;
}

static void WorldOrderShuffle(struct World *w)
{
    for (u32 j = w->order_count; j > 1; --j)
    {
        const u32 other = (u32) (WorldHash(WORLD_SEED + 77, j) % j);
        const u32 tmp = w->order[j - 1];
        w->order[j - 1] = w->order[other];
        w->order[other] = tmp;
    }
}

/* every slot that is not at rest is a mover */
static void WorldMoversFromMotion(struct World *w)
{
    w->mover_count = 0;
    for (u32 i = 0; i < w->count; ++i)
    {
        if (w->motion[i] != WORLD_REST)
        {
            w->mover[w->mover_count] = i;
            w->mover_count += 1;
        }
    }
}

/********************************** Recorded physics **********************************/

static struct WorldRecording world_recording[3];

/*
The tight boxes of WORLD_RECORD_LEAVES dynamic 1 m boxes over ticks ticks of the physics, recorded once a process:
    0   the collapse: the editor's large scene without its spheres, 32 x 32 leaning stacks of four on a floor;
    1   the pile: 16 x 16 columns of 16 boxes, 1.1 m apart and 0.3 m above each other, dropped on the floor;
    2   the wall smash: a wall of 128 x 32 bricks and a 3 m box of 40 times their density thrown at it at 80 m/s.
The scenes are centered on the origin.
*/
static const struct WorldRecording *WorldRecordingGet(const u32 scene, const u32 ticks)
{
    struct WorldRecording *rec = world_recording + scene;
    if (rec->box)
    {
        return rec;
    }

    rec->tick_count = ticks;
    rec->box = ds_Alloc((u64) ticks * WORLD_RECORD_LEAVES * sizeof(struct aabb), DS_CACHE_LINE);
    ds_ShapeId *shape = ds_Alloc(WORLD_RECORD_LEAVES * sizeof(ds_ShapeId), DS_CACHE_LINE);

    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct arena tick_mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);

    const struct c_Shape floor_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(200.0f, 0.5f, 200.0f)) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const struct c_Shape heavy_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(1.5f, 1.5f, 1.5f)) };
    const u32 floor_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("world_floor"), &floor_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("world_box"), &box_src).index;
    const u32 heavy_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("world_heavy"), &heavy_src).index;
    const struct ds_ShapePrefab floor_prefab = { .cshape = floor_cshape, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
    const struct ds_ShapePrefab box_prefab = { .cshape = box_cshape, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
    const struct ds_ShapePrefab heavy_prefab = { .cshape = heavy_cshape, .density = 40.0f, .restitution = 0.0f, .friction = 0.3f };
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const struct ds_BodyPrefab dynamic_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const ds_Transform t_local = ds_TransformIdentity();

    const ds_TransformWorld t_floor = { .rotation = QIdentity(), .position = V3Promote(V3(0.0f, -0.5f, 0.0f)) };
    const ds_BodyId floor = ds_BodyAdd(&pipeline, &static_prefab, &t_floor, DS_EXTERNAL_ID_NULL);
    ds_ShapeAdd(&pipeline, &floor_prefab, &t_local, floor, 0, 0, 0, DS_EXTERNAL_ID_NULL);

    const v3 lean[4] = { V3(1.0f, 0.0f, 0.0f), V3(0.0f, 0.0f, 1.0f), V3(-1.0f, 0.0f, 0.0f), V3(0.0f, 0.0f, -1.0f) };
    for (u32 i = 0; i < WORLD_RECORD_LEAVES; ++i)
    {
        v3 position = V3Zero();
        if (scene == 0)
        {
            const u32 level = i % 4;
            const u32 x = (i / 4) % 32;
            const u32 z = i / 128;
            const v3 base = V3(3.0f*((f32) x + 0.5f) - 48.0f, 0.5f + (f32) level, 3.0f*((f32) z + 0.5f) - 48.0f);
            position = V3AddScaled(base, lean[(x + 2*z) % 4], 0.4f*(f32) level);
        }
        else if (scene == 1)
        {
            const u32 level = i % 16;
            const u32 x = (i / 16) % 16;
            const u32 z = i / 256;
            const f32 dx = 0.3f*WorldUnit(WorldHash(WORLD_SEED + 5, i)) - 0.15f;
            const f32 dz = 0.3f*WorldUnit(WorldHash(WORLD_SEED + 6, i)) - 0.15f;
            position = V3(1.1f*((f32) x - 7.5f) + dx, 0.7f + 1.3f*(f32) level, 1.1f*((f32) z - 7.5f) + dz);
        }
        else
        {
            const u32 x = i % 128;
            const u32 row = i / 128;
            position = V3((f32) x - 63.5f + 0.5f*(f32) (row % 2), 0.5f + (f32) row, 0.0f);
        }

        const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3Promote(position) };
        const ds_BodyId body = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_world, DS_EXTERNAL_ID_NULL);
        shape[i] = ds_ShapeAdd(&pipeline, &box_prefab, &t_local, body, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    }

    if (scene == 2)
    {
        const ds_TransformWorld t_heavy = { .rotation = QIdentity(), .position = V3Promote(V3(0.0f, 8.0f, -40.0f)) };
        const ds_BodyId heavy = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_heavy, DS_EXTERNAL_ID_NULL);
        ds_ShapeAdd(&pipeline, &heavy_prefab, &t_local, heavy, 0, 0, 0, DS_EXTERNAL_ID_NULL);
        ds_BodyVelocitySet(&pipeline, heavy, V3(0.0f, 0.0f, 80.0f), V3Zero());
    }

    for (u32 t = 0; t < ticks; ++t)
    {
        for (u32 i = 0; i < WORLD_RECORD_LEAVES; ++i)
        {
            const struct ds_Shape *s = ds_ShapeLookup(&pipeline, shape[i]).address;
            rec->box[(u64) t*WORLD_RECORD_LEAVES + i] = ds_ShapeWorldBbox(&pipeline, s);
        }

        ds_DynamicsTick(&tick_mem, &pipeline, NSEC_PER_SEC / 60);
        ds_PoolFlush(pipeline.event_pool);
        DLLFlush(pipeline.event_list);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&tick_mem);
    ArenaFree(&mem);
    ds_Free(shape);
    return rec;
}

/* the ticks of a recording that are played, forth and back: its scene is at rest soon after */
static u32 WorldRecordingTicks(const struct World *w)
{
    return (w->validate) ? 24 : 192;
}

/********************************** A. Creation and the first tick **********************************/

/*
W1 Loop-built grid
  World: side x side leaning stacks of four boxes on a 3 m grid (the editor's large scene, scaled up); nothing
    moves. The same boxes inserted in four orders (variant): 0 the scene's nested loop (row, column, level),
    1 level by level, 2 along a Morton curve, 3 shuffled.
  Why: the insert takes the first free slot, else the slot that grows least, and at the bottom turns a leaf into a
    node of two. Leaves that arrive in spatial order extend the same slot again and again, so each row becomes a
    chain. A scene made by nested loops is how most scenes are made: this is the first tick of most worlds.
  Read off: the inserted tree (levels, leaves in no unit); the first tick (largest unit, entries, time of the first
    top rebuild); ticks until the query ratio is under 1.05.
  Control: the shuffled order.
*/
static void W01GridInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    w->count = WorldFieldCentered(w, side);
    WorldOrderIdentity(w, w->count);
    if (w->run->variant == 1)
    {
        u32 n = 0;
        for (u32 level = 0; level < 4; ++level)
        {
            for (u32 stack = 0; stack < side*side; ++stack)
            {
                w->order[n] = 4*stack + level;
                n += 1;
            }
        }
    }
    else if (w->run->variant == 2)
    {
        u32 n = 0;
        for (u32 code = 0; n < w->count; ++code)
        {
            u32 x = 0;
            u32 z = 0;
            for (u32 bit = 0; bit < 16; ++bit)
            {
                x |= ((code >> (2*bit)) & 1) << bit;
                z |= ((code >> (2*bit + 1)) & 1) << bit;
            }

            for (u32 level = 0; x < side && z < side && level < 4; ++level)
            {
                w->order[n] = 4*(z*side + x) + level;
                n += 1;
            }
        }
    }
    else if (w->run->variant == 3)
    {
        WorldOrderShuffle(w);
    }
}

/*
W2 Rope and wall
  World: one row of count boxes, 1.25 m apart, inserted (variant) 0 in order, 1 from both ends inward, 2 from the
    middle outward; 3 a wall 100 bricks wide, row by row.
  Why: the worst order the insert has: 1 + (n - 4)/3 levels, every insert walks the whole chain, and all leaves but
    about a hundred end up below one node. Ropes, bridges, chains, fences and roads are created exactly like this.
    It bounds from above what a creation order can do to the first tick.
  Read off: as W1, and the insert time itself.
*/
static void W02RopeInit(struct World *w)
{
    const u32 n = w->run->count;
    w->count = n;
    for (u32 i = 0; i < n; ++i)
    {
        v3 position = V3(1.25f*((f32) i - 0.5f*(f32) n), 0.5f, 0.0f);
        if (w->run->variant == 3)
        {
            position = V3((f32) (i % 100) - 50.0f, 0.5f + (f32) (i / 100), 0.0f);
        }

        WorldSlotSet(w, i, position, V3(0.5f, 0.5f, 0.5f), WORLD_REST);
    }

    WorldOrderIdentity(w, n);
    for (u32 j = 0; j < n; ++j)
    {
        if (w->run->variant == 1)
        {
            w->order[j] = (j % 2) ? n - 1 - j/2 : j/2;
        }
        else if (w->run->variant == 2)
        {
            w->order[j] = (j % 2) ? n/2 - (j + 1)/2 : U32Min(n/2 + j/2, n - 1);
        }
    }
}

/*
W3 Streaming
  World: chunks of count / 8 leaves (a square field of stacks each) appear one after the other along x, each in
    loop order, one every k ticks; eight are alive, the ninth's arrival removes the first.
  Why: a large world arrives in pieces while it runs. Each chunk is a sorted burst into a live tree (chains hanging
    inside a settled tree); each removal leaves holes, and an insert stops at the first free slot on its way down,
    wherever that is. Tests insert bursts, mass removal, the node pool's turnover, and whether the top rebuild's
    entries stay near 2 n / limit.
  Read off: entries and largest unit per tick, worst tick, nodes, the query ratio.
*/
static void W03StreamingInit(struct World *w)
{
    const u32 chunk = w->run->count / 8;
    const u32 side = WorldSide(chunk);
    w->count = 8*4*side*side;
    for (u32 c = 0; c < 8; ++c)
    {
        WorldField(w, c*4*side*side, side, side, V3Zero());
    }
    w->order_count = 0;
}

static void W03StreamingStep(struct World *w, const u32 tick)
{
    if (tick % w->run->k != 0)
    {
        return;
    }

    const u32 c = tick / w->run->k;
    const u32 side = WorldSide(w->run->count / 8);
    const u32 leaves = 4*side*side;
    const u32 first = (c % 8)*leaves;
    for (u32 j = 0; j < leaves; ++j)
    {
        w->batch[j] = first + j;
    }

    if (c >= 8)
    {
        WorldRemoveBatch(w, w->batch, leaves);
    }

    WorldField(w, first, side, side, V3(3.0f*(f32) side*(f32) c, 0.0f, 0.0f));
    WorldAddBatch(w, w->batch, leaves, tick);
}

/*
W4 Burst
  World: a field of count leaves that has settled; at two fifths of the run k leaves are created in one tick inside
    a small volume (loop order) and fly apart for 400 ticks; at seven tenths all of them are removed in one tick.
    Variant bit 0: the tree is rebuilt whole in the burst's tick, after the inserts; bit 1: in the removal's tick.
  Why: the owner's own case: "if the game at an instant would add 10000 boxes in the middle of running, we won't
    just run a full-rebuild, we built all of this incremental stuff to handle such cases over time". An explosion's
    debris: all of it lands in one unit's region, that unit grows far past the limit, its neighbours' boxes inflate
    as the debris spreads, and the removal leaves that many holes at once.
  Read off: ticks to recover (ratio under 1.05) after the creation and after the removal; worst tick; largest unit.
*/
static void W04BurstInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    const u32 field = WorldFieldCentered(w, side);
    const u32 debris = w->run->k;
    u32 m = 1;
    while (m*m*m < debris)
    {
        m += 1;
    }

    w->event[0] = 2*w->run->ticks / 5;
    w->event[1] = 400;
    w->event[2] = 7*w->run->ticks / 10;
    for (u32 j = 0; j < debris; ++j)
    {
        const u32 i = field + j;
        const v3 position = V3(1.1f*((f32) (j % m) - 0.5f*(f32) m), 2.0f + 1.1f*(f32) (j / (m*m)), 1.1f*((f32) ((j / m) % m) - 0.5f*(f32) m));
        WorldSlotSet(w, i, position, V3(0.5f, 0.5f, 0.5f), WORLD_UNTIL);
        v3 direction = WorldDirection(WorldHash(WORLD_SEED + 4, j), 0.5f);
        direction.y = F32Abs(direction.y);
        w->velocity[i] = V3Scale(direction, 0.2f + 0.8f*WorldUnit(WorldHash(WORLD_SEED + 40, j)));
        w->a[i] = (f32) w->event[1];
        w->b[i] = (f32) w->event[0];
    }

    w->count = field + debris;
    WorldOrderIdentity(w, field);
}

static void W04BurstStep(struct World *w, const u32 tick)
{
    const u32 debris = w->run->k;
    const u32 field = w->count - debris;
    if (tick == w->event[0] || tick == w->event[2])
    {
        for (u32 j = 0; j < debris; ++j)
        {
            w->batch[j] = field + j;
            w->mover[j] = field + j;
        }
    }

    if (tick == w->event[0])
    {
        WorldAddBatch(w, w->batch, debris, tick);
        w->mover_count = debris;
    }
    else if (tick == w->event[2])
    {
        WorldRemoveBatch(w, w->batch, debris);
    }

    if ((tick == w->event[0] && (w->run->variant & 1)) || (tick == w->event[2] && (w->run->variant & 2)))
    {
        WorldBuild(w, tick);
        w->walk = (struct BVHWalk) { 0 };
    }

    if (tick == w->event[0] + w->event[1] + 2)
    {
        w->mover_count = 0;
    }
}

/********************************** B. A large world that mostly sleeps **********************************/

/* the stacks of block x block towers at tower (ox, oz) of a centered field replay the collapse's towers from (0, 0) */
static void WorldRecordedBlock(struct World *w, const u32 side, const u32 ox, const u32 oz, const u32 block, const u32 phase)
{
    const v3 move = V3(3.0f*(f32) ox - 1.5f*(f32) side + 48.0f, 0.0f, 3.0f*(f32) oz - 1.5f*(f32) side + 48.0f);
    for (u32 z = 0; z < block; ++z)
    {
        for (u32 x = 0; x < block; ++x)
        {
            for (u32 level = 0; level < 4; ++level)
            {
                const u32 i = 4*((oz + z)*side + ox + x) + level;
                WorldSlotSet(w, i, move, V3(0.5f, 0.5f, 0.5f), WORLD_RECORDED);
                w->a[i] = (f32) (4*(z*32 + x) + level);
                w->b[i] = (f32) phase;
            }
        }
    }
}

/*
W5 Hot spot
  World: count leaves that never move; one region of 32 x 32 stacks (4,096 leaves) in the middle does the large
    scene's collapse, its first 192 ticks recorded once from the physics and replayed in place, forth and back.
    Variant 1: the region's leaves are the pile's bodies instead, variant 2 the wall smash's.
  Why: the realistic large world: nearly everything sleeps (a sleeping shape keeps its leaf), a small part is
    active. The walk is a round robin over all units, changed or not: the hot spot's units come round every
    n / budget ticks and have only the greedy re-insert in between. The top rebuild costs by n while 0.4 % moves.
    Shows what rebuilding only what changed would be worth, and what the budget should follow.
  Read off: the hot spot's query ratio (the pairs) against n; top rebuild time against n; the leaves' ages.
  Control: count = 4,096, every earlier measurement.
*/
static void W05HotSpotInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    const u32 block = U32Min(side, 32);
    const u32 origin = ((side - block) / 2) & ~(u32) 3;
    w->count = WorldFieldCentered(w, side);
    w->recording = WorldRecordingGet(w->run->variant, WorldRecordingTicks(w));
    WorldRecordedBlock(w, side, origin, origin, block, 0);
    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/*
W6 Many hot spots
  World: 8 x 8 regions of 16 x 16 stacks (1,024 moving leaves each) spread evenly over count leaves at rest, each
    replaying a part of the collapse at its own phase.
  Why: W5 with the activity spread out: the changed units are scattered through the walk's order, so no stretch of
    a round serves them together, and the top rebuild sees change in every branch. Separates "one active place"
    from "thin activity everywhere".
  Read off: as W5.
*/
static void W06HotSpotsInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    const u32 regions = U32Max(1, U32Min(side / 32, 8));
    const u32 block = U32Min(side, 16);
    w->count = WorldFieldCentered(w, side);
    w->recording = WorldRecordingGet(0, WorldRecordingTicks(w));
    for (u32 rz = 0; rz < regions; ++rz)
    {
        for (u32 rx = 0; rx < regions; ++rx)
        {
            const u32 ox = (rx*side/regions + (side/regions - block)/2) & ~(u32) 3;
            const u32 oz = (rz*side/regions + (side/regions - block)/2) & ~(u32) 3;
            WorldRecordedBlock(w, side, ox, oz, block, 37*(rz*regions + rx));
        }
    }

    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/*
W7 Front
  World: a band of activity crosses the field once, from a quarter to three quarters of the run: every leaf is
    active for 120 ticks as the band passes its row. Variants 0, 1: it jitters (0.05 m a tick, forth and back over
    16 ticks); 2, 3: it drifts 12 m (0.1 m a tick in a seeded horizontal direction) and stays there. Even
    variants: the band goes along +z, the scene's and the builder's order; odd: along -z.
  Why: the round robin has a direction (slot order). A front travelling with the walk is served every round right
    after it passes; one travelling against it waits a whole round each time. The worst phase between where things
    happen and where the walk is: a wave of explosions, a moving crowd, a simulation bubble around a camera.
  Read off: the query ratio in the band (the pairs) in both directions; their difference is the cost of the
    walk's order.
*/
static void W07FrontInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    w->count = WorldFieldCentered(w, side);
    w->window = 120;
    w->event[0] = w->run->ticks / 4;
    w->event[1] = w->run->ticks / 2;
    for (u32 i = 0; i < w->count; ++i)
    {
        const u32 z = i / (4*side);
        const u32 row = (w->run->variant % 2 == 0) ? z : side - 1 - z;
        const u32 begin = w->event[0] + (u32) (((u64) row * w->event[1]) / side);
        w->aux[z] = begin;
        if (w->run->variant < 2)
        {
            w->motion[i] = WORLD_JITTER;
            w->velocity[i] = V3Scale(WorldDirection(WorldHash(WORLD_SEED + 7, i), 0.3f), 0.05f);
            w->a[i] = (f32) begin;
            w->b[i] = (f32) (WorldHash(WORLD_SEED + 70, i) % 16);
        }
        else
        {
            w->motion[i] = WORLD_UNTIL;
            w->velocity[i] = V3Scale(WorldDirection(WorldHash(WORLD_SEED + 7, i), 0.0f), 0.1f);
            w->a[i] = (f32) w->window;
            w->b[i] = (f32) begin;
        }
    }

    WorldOrderIdentity(w, w->count);
}

static void W07FrontStep(struct World *w, const u32 tick)
{
    const u32 side = WorldSide(w->run->count);
    w->mover_count = 0;
    for (u32 z = 0; z < side; ++z)
    {
        if (w->aux[z] <= tick && tick < w->aux[z] + w->window + 2)
        {
            for (u32 j = 0; j < 4*side; ++j)
            {
                w->mover[w->mover_count] = 4*side*z + j;
                w->mover_count += 1;
            }
        }
    }
}

/********************************** C. Motion that never settles **********************************/

/*
W8 Gas (and W23 Everything awake: the same world run for its throughput)
  World: the field's leaves fly straight at speed m a tick and reflect at the world's walls, directions from a
    seed; variant in a thousand of them move, the rest stay. Speed ladder 0.01 / 0.1 / 1 / 10 leaf sizes a tick.
  Why: incoherent motion: every leaf changes neighbours at a steady rate and no bundle stays valid, the known worst
    case for a tree that is updated instead of rebuilt. The two upper speeds are the pad's "fast moving objects": a
    leaf box is not enlarged by velocity, so a fast leaf is re-inserted every tick, and at 10 sizes a tick every
    re-insert climbs far before a box holds both its old and new place.
  Read off: the steady query ratio against speed and against n; re-insert cost per leaf against speed.
  W23: throughput, not a game. The re-insert runs on one thread, one leaf after the other: cycles per re-insert and
    per query against the tree's size, and the most a tick can move.
*/
static void W08GasInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    w->count = WorldFieldCentered(w, side);
    for (u32 i = 0; i < w->count; ++i)
    {
        if (WorldHash(WORLD_SEED + 8, i) % 1000 < w->run->variant)
        {
            w->motion[i] = WORLD_GAS;
            w->velocity[i] = V3Scale(WorldDirection(WorldHash(WORLD_SEED + 80, i), 0.25f), w->run->speed);
        }
    }

    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/*
W9 Lanes
  World: rows along x, 3 m apart, 4 m between leaves; alternate rows move at +speed and -speed; the ends wrap (a
    wrap is a jump across the world).
  Why: shear. The builder splits on one axis, the longest. A bundle holding leaves of two neighbouring rows is torn
    apart at twice the speed, and a leaf in a bundle that its other members stretch never climbs out (the bundle's
    box always holds it), so the damage stays until the unit's turn; the next rebuild may build across the rows
    again. Traffic, conveyor belts, opposing crowds.
  Read off: the ratio against speed and n; the wrap's re-insert cost.
*/
static void W09LanesInit(struct World *w)
{
    const u32 rows = WorldISqrt(w->run->count);
    const u32 per_row = w->run->count / rows;
    w->count = rows*per_row;
    w->lo = V3(-2.0f*(f32) per_row, 0.5f, 0.0f);
    w->hi = V3(2.0f*(f32) per_row, 0.5f, 0.0f);
    for (u32 i = 0; i < w->count; ++i)
    {
        const u32 row = i / per_row;
        const v3 position = V3(4.0f*(f32) (i % per_row) - 2.0f*(f32) per_row, 0.5f, 3.0f*((f32) row - 0.5f*(f32) rows));
        WorldSlotSet(w, i, position, V3(0.5f, 0.5f, 0.5f), WORLD_WRAP);
        w->velocity[i] = V3((row % 2) ? -w->run->speed : w->run->speed, 0.0f, 0.0f);
    }

    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/*
W10 Counter-flow
  World: the field's even columns move along +x and its odd columns along -x, at speed, until the two grids have
    parted completely; then they rest.
  Why: at the start every bundle holds leaves of both grids, so every bundle becomes a dumbbell at the same time
    and no leaf leaves it by itself. The cleanest measure of how long the scheme needs to turn one tree of dumbbells
    into two clean halves: one number, the ticks until the ratio is back under 1.05.
  Read off: that number against n; the worst ratio on the way.
*/
static void W10CounterFlowInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    w->count = WorldFieldCentered(w, side);
    w->event[0] = (u32) ((3.0f*(f32) side + 6.0f) / (2.0f*w->run->speed)) + 1;
    for (u32 i = 0; i < w->count; ++i)
    {
        const u32 x = (i / 4) % side;
        w->motion[i] = WORLD_UNTIL;
        w->velocity[i] = V3((x % 2) ? -w->run->speed : w->run->speed, 0.0f, 0.0f);
        w->a[i] = (f32) w->event[0];
    }

    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

static void W10CounterFlowStep(struct World *w, const u32 tick)
{
    if (tick == w->event[0] + 2)
    {
        w->mover_count = 0;
    }
}

/*
W11 Rings
  World: concentric rings of leaves 3 m apart, 3 m between a ring's leaves. Variant 0: every ring turns at speed m
    a tick along its circle, so the angular speed falls with the radius; 1 (the control): the world turns rigidly,
    its rim at speed.
  Why: shear that never ends and has no wrap: neighbours on adjacent rings drift apart for ever (a vortex, a mixer,
    a rotating drum), and the axis that would separate two rings turns with the angle, so no fixed split follows it.
  Read off: the steady ratio.
  Control: no leaf changes neighbours; the greedy re-insert alone should hold the ratio at 1, and what is lost
    there is the scheme's cost of motion as such.
*/
static void W11RingsInit(struct World *w)
{
    u32 n = 0;
    f32 radius = 6.0f;
    for (; n < w->run->count; radius += 3.0f)
    {
        const u32 ring = U32Min((u32) (2.0f*F32_PI*radius / 3.0f), w->run->count - n);
        for (u32 q = 0; q < ring; ++q)
        {
            const f32 angle = 2.0f*F32_PI*(f32) q / (f32) ring;
            WorldSlotSet(w, n, V3(radius*F32Cos(angle), 0.5f, radius*F32Sin(angle)), V3(0.5f, 0.5f, 0.5f), WORLD_ROTATE);
            w->a[n] = w->run->speed / radius;
            n += 1;
        }
    }

    for (u32 i = 0; w->run->variant == 1 && i < n; ++i)
    {
        w->a[i] = w->run->speed / (radius - 3.0f);
    }

    w->count = n;
    w->center = V3Zero();
    WorldOrderIdentity(w, n);
    WorldMoversFromMotion(w);
}

/*
W12 Expansion
  World: every position of the field scaled about its center by 1 + 0.002 * tick, up to 1.512 and back.
  Why: a control: motion everywhere, every leaf re-inserted, but no leaf changes neighbours and the ideal tree
    keeps its shape. The ratio should stay at 1 and the re-insert cheap. Whatever it loses here is in every other
    world's figure too.
*/
static void W12ExpansionInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    w->count = WorldFieldCentered(w, side);
    w->scale_rate = 0.002f;
    w->period = 512;
    for (u32 i = 0; i < w->count; ++i)
    {
        w->motion[i] = WORLD_SCALE;
    }

    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/*
W13 Recorded physics
  World: the physics' own motion, its first 192 ticks recorded once and replayed forth and back: variant 0 the
    collapse, 1 the pile, 2 the wall smash (WorldRecordingGet), 4,096 leaves each. A count of 65,536 is 4 x 4 copies side by side, each
    61 ticks ahead of the one before (not a simulation of that size).
  Why: the anchor. Every scripted world exaggerates one mechanism; this one shows how much of each the engine's own
    scenes hold, and ties the new figures to every earlier measurement (the collapse at 4,104 leaves).
*/
static void W13RecordedInit(struct World *w)
{
    const f32 pitch[3] = { 110.0f, 45.0f, 150.0f };
    const u32 tiles = w->run->count / WORLD_RECORD_LEAVES;
    const u32 tiles_side = WorldISqrt(tiles);
    w->recording = WorldRecordingGet(w->run->variant, WorldRecordingTicks(w));
    w->count = tiles*WORLD_RECORD_LEAVES;
    for (u32 i = 0; i < w->count; ++i)
    {
        const u32 tile = i / WORLD_RECORD_LEAVES;
        const v3 move = V3(pitch[w->run->variant]*(f32) (tile % tiles_side), 0.0f, pitch[w->run->variant]*(f32) (tile / tiles_side));
        WorldSlotSet(w, i, move, V3(0.5f, 0.5f, 0.5f), WORLD_RECORDED);
        w->a[i] = (f32) (i % WORLD_RECORD_LEAVES);
        w->b[i] = (f32) (61*tile);
    }

    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/********************************** D. Extremes and strangers **********************************/

/* a seeded place on top of the centered field of side stacks, 6 m up */
static v3 WorldFieldPlace(const u32 side, const u64 hash, const f32 y)
{
    const f32 half = 1.5f*(f32) side - 1.0f;
    return V3(half*(2.0f*WorldUnit(hash) - 1.0f), y, half*(2.0f*WorldUnit(WorldHash(hash, 9)) - 1.0f));
}

/*
W14 Escapees
  World: the field at rest and k leaves that leave it from a quarter of the run on and never return. Variant 0:
    thrown at 1 m a tick; 1: falling, one after the other (the distance grows with the square of the time, so the
    distances spread out geometrically).
  Why: there is no kill volume, so a body that falls off the map keeps its leaf for ever: an everyday case. The
    builder bins on one axis, 8 bins over the box of the set: a leaf farther out than eight times the rest is split
    off alone and uses a whole level, for every query in the world. The whole rebuild builds the same tree, so only
    the second ratio (the same world with k = 0) shows it.
  Read off: both ratios and the levels against k and against time.
*/
static void W14EscapeesInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    const u32 field = WorldFieldCentered(w, side);
    const u32 begin = w->run->ticks / 4;
    for (u32 j = 0; j < w->run->k; ++j)
    {
        const u32 i = field + j;
        const u64 hash = WorldHash(WORLD_SEED + 14, j);
        WorldSlotSet(w, i, WorldFieldPlace(side, hash, 6.0f), V3(0.5f, 0.5f, 0.5f), WORLD_UNTIL);
        w->class[i] = WORLD_OFFENDER;
        if (w->run->variant == 0)
        {
            v3 direction = WorldDirection(WorldHash(hash, 3), 0.3f);
            direction.y = F32Abs(direction.y);
            w->velocity[i] = direction;
            w->a[i] = 1.0e9f;
            w->b[i] = (f32) begin;
        }
        else
        {
            w->motion[i] = WORLD_FALL;
            w->velocity[i] = V3Scale(WorldDirection(WorldHash(hash, 3), 0.0f), 0.05f);
            w->a[i] = (f32) (begin + (u32) (((u64) j * (w->run->ticks - begin) / 2) / w->run->k));
        }
    }

    w->count = field + w->run->k;
    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/*
W15 Crossers
  World: the field as a slow gas (speed m a tick, so its leaves are re-inserted in the same ticks) and k leaves
    that cross the whole world in 10 ticks and bounce between its walls.
  Why: the pad's "few fast extreme leaves". A crosser climbs to the root at every re-insert (nothing below holds its
    old and new place) and comes down by least growth; the boxes on its way are inflated while it passes, and an
    inflated box grows by zero for every leaf in its shadow, ties going to the lowest slot: slow leaves re-inserted
    in that tick are taken in by the wrong bundle. Bullets, vehicles, thrown objects, a fast character.
  Read off: the slow leaves' query ratio against k (both ratios); the re-insert cost.
*/
static void W15CrossersInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    const u32 field = WorldFieldCentered(w, side);
    w->hi.y = 6.5f;
    for (u32 i = 0; i < field; ++i)
    {
        w->motion[i] = WORLD_GAS;
        w->velocity[i] = V3Scale(WorldDirection(WorldHash(WORLD_SEED + 15, i), 0.25f), w->run->speed);
    }

    for (u32 j = 0; j < w->run->k; ++j)
    {
        const u32 i = field + j;
        const u64 hash = WorldHash(WORLD_SEED + 150, j);
        WorldSlotSet(w, i, WorldFieldPlace(side, hash, 6.0f), V3(0.5f, 0.5f, 0.5f), WORLD_GAS);
        w->velocity[i] = V3Scale(WorldDirection(WorldHash(hash, 3), 0.0f), 0.3f*(f32) side);
        w->class[i] = WORLD_OFFENDER;
    }

    w->count = field + w->run->k;
    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/*
W16 Tethers
  World: k clusters of about count leaves (a square of stacks each) on a circle; from a quarter of the run on, one
    leaf of each walks to the world's center in 128 ticks and stops there.
  Why: the pad's "one leaf makes the cluster bad, and shouldn't be there". A leaf that comes to rest while it still
    stretches its bundle is never re-inserted again: only a rebuild can move it. Every cluster's box now reaches the
    center and they all overlap there. The expectation under test: the unit rebuild splits the stranger off inside
    its unit, then the top rebuild moves it to the others at the center: cured within one round of the walk plus
    one top rebuild.
  Read off: ticks until cured and the query cost until then, against k.

W17 Archipelago (variant 1)
  World: as W16, but the clusters lie on a square grid a hundred cluster sizes apart, so the top keeps each alone;
    count is the cluster's size, to set around the top rebuild's limit.
  Why: the pad's question whether a bad cluster can be built that cannot be separated. The top rebuild moves
    entries, and an entry is a leaf or a node of at most the limit: a whole cluster under the limit is one entry and
    one unit, so its stranger never becomes an entry of its own and no partial rebuild takes it out. The damage is
    bounded by the number of such clusters. A whole rebuild cures it, so the usual ratio shows it.
  Read off: the ratio over time (it should not recover below the limit), against the cluster size.
*/
static void W16TethersInit(struct World *w)
{
    const u32 side = WorldISqrt(w->run->count / 4);
    const u32 cluster = 4*side*side;
    const u32 clusters = w->run->k;
    const u32 grid = WorldISqrt(clusters - 1) + 1;
    const f32 radius = F32Max(40.0f, (f32) clusters * (3.0f*(f32) side + 15.0f) / (2.0f*F32_PI));
    const u32 begin = w->run->ticks / 4;
    w->mover_count = 0;
    for (u32 j = 0; j < clusters; ++j)
    {
        const f32 angle = 2.0f*F32_PI*(f32) j / (f32) clusters;
        v3 middle = V3(radius*F32Cos(angle), 0.0f, radius*F32Sin(angle));
        if (w->run->variant == 1)
        {
            const f32 pitch = 100.0f*3.0f*(f32) side;
            middle = V3(pitch*((f32) (j % grid) - 0.5f*(f32) (grid - 1)), 0.0f, pitch*((f32) (j / grid) - 0.5f*(f32) (grid - 1)));
        }

        WorldField(w, j*cluster, side, side, V3Sub(middle, V3(1.5f*(f32) side, 0.0f, 1.5f*(f32) side)));
        const u32 stranger = j*cluster + 4*((side/2)*side + side/2) + 3;
        const v3 target = V3(1.5f*(f32) (j % 16) - 12.0f, 6.0f, 1.5f*(f32) (j / 16) - 12.0f);
        w->motion[stranger] = WORLD_UNTIL;
        w->velocity[stranger] = V3Scale(V3Sub(target, w->start[stranger]), 1.0f / 128.0f);
        w->a[stranger] = 128.0f;
        w->b[stranger] = (f32) begin;
        w->class[stranger] = WORLD_OFFENDER;
        w->mover[w->mover_count] = stranger;
        w->mover_count += 1;
    }

    w->count = clusters*cluster;
    WorldOrderIdentity(w, w->count);
}

/********************************** E. Sizes and shapes **********************************/

/*
W18 Bubbles
  World: the field at rest and k agents among it, each a 1 m leaf and a 30 m sensor leaf on the same center,
    walking at 0.05 m a tick.
  Why: the pad's "large vs. small objects" as it occurs: sensors on dynamic bodies are leaves of this tree. A big
    leaf sits at the bottom with its nearest small neighbours, so every node on its path is at least its size and
    every query inside its box walks that path: k big leaves over a region cost k paths. The whole rebuild builds
    the same: second ratio (the same world with k = 0).
  Read off: both ratios against k; hits per query (the part no tree can save) apart from visits.
*/
static void W18BubblesInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    const u32 field = WorldFieldCentered(w, side);
    for (u32 j = 0; j < w->run->k; ++j)
    {
        const u64 hash = WorldHash(WORLD_SEED + 18, j);
        const v3 place = WorldFieldPlace(side, hash, 0.5f);
        const v3 velocity = V3Scale(WorldDirection(WorldHash(hash, 3), 0.0f), 0.05f);
        WorldSlotSet(w, field + 2*j, place, V3(0.5f, 0.5f, 0.5f), WORLD_GAS);
        WorldSlotSet(w, field + 2*j + 1, place, V3(15.0f, 15.0f, 15.0f), WORLD_GAS);
        w->velocity[field + 2*j] = velocity;
        w->velocity[field + 2*j + 1] = velocity;
        w->class[field + 2*j] = 1;
        w->class[field + 2*j + 1] = WORLD_OFFENDER;
    }

    w->lo.y = 0.5f;
    w->hi.y = 0.5f;
    w->count = field + 2*w->run->k;
    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/*
W19 Carrier
  World: the field at rest; variant 1: one plate over the whole field, 20 m up; 2, 3, 4: also one beam 2, 10, 100
    field lengths long through it. Both go 32 m forth and back at 0.5 m a tick; a leaf is re-inserted when it has
    moved by its margin (5 % of its longest side), so the plate is, a few times, and the long beams never are.
    Variant 0: neither (the control).
  Why: the builder's bins span the box of the set while leaves are binned by center. One leaf much longer than the
    spread of the other centers leaves a single bin occupied, and the builder then cuts the array in four by its
    order, on every level of that leaf's branch. A ship's deck, a train, a long sensor beam, a trigger volume over
    the ground. Second ratio.
  Read off: both ratios.
*/
static void W19CarrierInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    const f32 half = 1.5f*(f32) side;
    const f32 beam[5] = { 0.0f, 0.0f, 2.0f, 10.0f, 100.0f };
    u32 n = WorldFieldCentered(w, side);
    w->period = 128;
    if (w->run->variant >= 1)
    {
        WorldSlotSet(w, n, V3(0.0f, 20.0f, 0.0f), V3(half, 0.5f, half), WORLD_ZIGZAG);
        w->velocity[n] = V3(0.5f, 0.0f, 0.0f);
        w->class[n] = WORLD_OFFENDER;
        n += 1;
    }

    if (w->run->variant >= 2)
    {
        WorldSlotSet(w, n, V3(0.0f, 22.0f, 0.0f), V3(beam[w->run->variant]*half, 0.5f, 0.5f), WORLD_ZIGZAG);
        w->velocity[n] = V3(0.0f, 0.0f, 0.5f);
        w->class[n] = WORLD_OFFENDER;
        n += 1;
    }

    w->count = n;
    WorldOrderIdentity(w, n);
    WorldMoversFromMotion(w);
}

/*
W20 Size spectrum
  World: the field's leaves as a gas at speed, their sizes 0.25 m * 2^c for the classes c = 0 .. 7, four times
    fewer leaves per step up (variant 0); the control (variant 1) has every leaf 0.25 m.
  Why: W18 without a gap between the sizes: many small, few large, as debris and props are. Shows whether the cost
    of big leaves at the bottom appears gradually over a continuous range, where no single offender can be named.
  Read off: the ratio to the control, per size class (the C records).
*/
static void W20SpectrumInit(struct World *w)
{
    const u32 side = WorldSide(w->run->count);
    w->count = WorldFieldCentered(w, side);
    for (u32 i = 0; i < w->count; ++i)
    {
        u64 hash = WorldHash(WORLD_SEED + 20, i);
        u32 class = 0;
        while (class < WORLD_CLASS_MAX - 1 && (hash & 3) == 0)
        {
            class += 1;
            hash >>= 2;
        }

        const f32 half = (w->run->variant == 0) ? 0.125f*(f32) ((u32) 1 << class) : 0.125f;
        w->hw[i] = V3(half, half, half);
        w->class[i] = (u8) class;
        w->motion[i] = WORLD_GAS;
        w->velocity[i] = V3Scale(WorldDirection(WorldHash(WORLD_SEED + 200, i), 0.25f), w->run->speed);
    }

    WorldOrderIdentity(w, w->count);
    WorldMoversFromMotion(w);
}

/*
W21 Line, plane, shell, volume; city in a desert
  World: count leaves 3 m apart (variant) 0 on a line, 1 on a plane, 2 on a sphere's surface, 3 in a full lattice;
    4 and 5: three towns of stacks in a field 100 and 10,000 times their size. Inserted shuffled. With a speed the
    leaves move inside their shape: straight and reflected on the line, the plane and in the volume, around the
    sphere's axis at different rates on the shell.
  Why: the builder splits on one axis in 8 bins, so its resolution per level is fixed and the world's shape decides
    the tree: a line has one useful axis, a plane two (most games), a shell is a plane no axis-aligned cut follows,
    a volume three. The towns put nearly all leaves in one bin of eight: about one top level lost per factor of 8
    of emptiness. Shows which of the other worlds' figures belong to the grid of stacks and which to the scheme.
  Read off: levels and visits of the reference per shape, then the moving ones.
*/
static void W21ShapesInit(struct World *w)
{
    const u32 count = w->run->count;
    const v3 half = V3(0.5f, 0.5f, 0.5f);
    u32 n = 0;
    w->center = V3Zero();
    if (w->run->variant == 0)
    {
        for (; n < count; ++n)
        {
            WorldSlotSet(w, n, V3(3.0f*(f32) n - 1.5f*(f32) count, 0.5f, 0.0f), half, WORLD_REST);
        }
        w->lo = V3(-1.5f*(f32) count, 0.5f, 0.0f);
        w->hi = V3(1.5f*(f32) count, 0.5f, 0.0f);
    }
    else if (w->run->variant == 1)
    {
        const u32 side = WorldISqrt(count);
        for (; n < side*side; ++n)
        {
            WorldSlotSet(w, n, V3(3.0f*(f32) (n % side) - 1.5f*(f32) side, 0.5f, 3.0f*(f32) (n / side) - 1.5f*(f32) side), half, WORLD_REST);
        }
        w->lo = V3(-1.5f*(f32) side, 0.5f, -1.5f*(f32) side);
        w->hi = V3(1.5f*(f32) side, 0.5f, 1.5f*(f32) side);
    }
    else if (w->run->variant == 2)
    {
        const u32 m = WorldISqrt(count / 6);
        const f32 radius = F32Sqrt(9.0f*6.0f*(f32) (m*m) / (4.0f*F32_PI));
        for (; n < 6*m*m; ++n)
        {
            const f32 u = 2.0f*((f32) (n % m) + 0.5f) / (f32) m - 1.0f;
            const f32 v = 2.0f*((f32) ((n / m) % m) + 0.5f) / (f32) m - 1.0f;
            const u32 face = n / (m*m);
            const f32 s = (face % 2) ? -1.0f : 1.0f;
            v3 p = V3(s, u, v);
            if (face / 2 == 1)
            {
                p = V3(u, s, v);
            }
            else if (face / 2 == 2)
            {
                p = V3(u, v, s);
            }

            WorldSlotSet(w, n, V3Scale(p, radius / F32Sqrt(1.0f + u*u + v*v)), half, WORLD_REST);
        }
    }
    else if (w->run->variant == 3)
    {
        u32 m = 1;
        while ((m + 1)*(m + 1)*(m + 1) <= count)
        {
            m += 1;
        }

        for (; n < m*m*m; ++n)
        {
            WorldSlotSet(w, n, V3(3.0f*(f32) (n % m), 3.0f*(f32) ((n / m) % m), 3.0f*(f32) (n / (m*m))), half, WORLD_REST);
        }
        w->lo = V3Zero();
        w->hi = V3(3.0f*(f32) m, 3.0f*(f32) m, 3.0f*(f32) m);
    }
    else
    {
        const u32 side = WorldSide(count / 3);
        const f32 field = 3.0f*(f32) side * ((w->run->variant == 4) ? 100.0f : 10000.0f);
        const v3 corner[3] = { V3Zero(), V3(0.8f*field, 0.0f, 0.3f*field), V3(0.35f*field, 0.0f, 0.9f*field) };
        for (u32 town = 0; town < 3; ++town)
        {
            n = WorldField(w, n, side, side, corner[town]);
        }
    }

    w->count = n;
    for (u32 i = 0; w->run->speed > 0.0f && i < n; ++i)
    {
        const u64 hash = WorldHash(WORLD_SEED + 21, i);
        if (w->run->variant == 2)
        {
            w->motion[i] = WORLD_ROTATE;
            w->a[i] = (0.5f + WorldUnit(hash)) * w->run->speed / F32Sqrt(w->start[i].x*w->start[i].x + w->start[i].z*w->start[i].z + 1.0f);
        }
        else if (w->run->variant < 4)
        {
            w->motion[i] = WORLD_GAS;
            w->velocity[i] = V3Scale(WorldDirection(hash, (w->run->variant == 3) ? 1.0f : 0.0f), w->run->speed);
            if (w->run->variant == 0)
            {
                w->velocity[i] = V3((hash & 1) ? w->run->speed : -w->run->speed, 0.0f, 0.0f);
            }
        }
    }

    WorldOrderIdentity(w, n);
    WorldOrderShuffle(w);
    WorldMoversFromMotion(w);
}

/********************************** F. Churn and throughput **********************************/

/* the rain's slot i becomes a new leaf born at tick born: it falls from 30 m onto the slot's own place in the field */
static void W22RainBirth(struct World *w, const u32 i, const f32 born)
{
    const u32 side = WorldSide(w->run->count);
    const u32 x = (i / 4) % side;
    const u32 z = (i / 4) / side;
    const f32 rest = 0.5f + (f32) (i % 4);
    const v3 place = V3(3.0f*((f32) x + 0.5f) - 1.5f*(f32) side, 30.0f, 3.0f*((f32) z + 0.5f) - 1.5f*(f32) side);
    WorldSlotSet(w, i, place, V3(0.5f, 0.5f, 0.5f), WORLD_UNTIL);
    w->velocity[i] = V3(0.0f, -0.25f, 0.0f);
    w->a[i] = (30.0f - rest) / 0.25f;
    w->b[i] = born;
}

/*
W22 Rain
  World: steady state: variant in a thousand of the count leaves are replaced every second, each on its own turn
    (a leaf lives 60,000 / variant ticks): the old leaf is removed and a new one falls in from 30 m onto the same
    place in the field (upright stacks of four) and rests there.
  Why: churn. Every removal leaves a hole, and an insert stops at the first node with a free slot on its way down,
    so leaves collect in holes high in the tree: directly under top nodes, where no unit rebuild reaches them and
    each is a top-rebuild entry of its own. Tests whether entries per leaf and the node pool stay bounded in a world
    that never stops spawning and despawning (projectiles, pickups, debris with a lifetime).
  Read off: entries per leaf, leaves in no unit and nodes over time; the ratio in the steady state.
*/
static void W22RainInit(struct World *w)
{
    const u32 life = 60000 / w->run->variant;
    w->count = WorldFieldCentered(w, WorldSide(w->run->count));
    w->event[0] = life;

    /* aux[p]: the first slot of order[] whose turn is at the ticks p mod life */
    memset(w->aux, 0, (life + 2)*sizeof(u32));
    for (u32 i = 0; i < w->count; ++i)
    {
        w->aux[WorldHash(WORLD_SEED + 220, i) % life + 2] += 1;
    }

    for (u32 p = 2; p < life + 2; ++p)
    {
        w->aux[p] += w->aux[p - 1];
    }

    for (u32 i = 0; i < w->count; ++i)
    {
        const u32 turn = (u32) (WorldHash(WORLD_SEED + 220, i) % life);
        w->order[w->aux[turn + 1]] = i;
        w->aux[turn + 1] += 1;
        W22RainBirth(w, i, (f32) turn - (f32) life);
    }
    w->order_count = w->count;
}

static void W22RainStep(struct World *w, const u32 tick)
{
    const u32 life = w->event[0];
    const u32 turn = tick % life;
    const u32 born = w->aux[turn + 1] - w->aux[turn];
    if (tick > 0 && born)
    {
        memcpy(w->batch, w->order + w->aux[turn], born*sizeof(u32));
        WorldRemoveBatch(w, w->batch, born);
        for (u32 j = 0; j < born; ++j)
        {
            W22RainBirth(w, w->batch[j], (f32) tick);
        }
        WorldAddBatch(w, w->batch, born, tick);
    }

    /* the movers: the leaves born in the last 120 ticks */
    w->mover_count = 0;
    for (u32 back = 0; back < U32Min(120, life); ++back)
    {
        const u32 p = (turn + life - back) % life;
        const u32 count = w->aux[p + 1] - w->aux[p];
        memcpy(w->mover + w->mover_count, w->order + w->aux[p], count*sizeof(u32));
        w->mover_count += count;
    }
}

/********************************** Runs **********************************/

#define WORLD_S     4096
#define WORLD_M     65536
#define WORLD_L     262144
#define WORLD_XL    1048576

/* a field of count leaves, k leaves beside it */
#define WORLD_FIELD_RUN(name, init_function, step_function, leaves, variant_value, k_value, speed_value, tick_count, sample)  \
    { .id = name, .init = init_function, .step = step_function, .capacity = (leaves) + 2*(k_value) + 8, .count = leaves,    \
      .variant = variant_value, .k = k_value, .speed = speed_value, .ticks = tick_count, .sample_every = sample }

/* k clusters of count leaves */
#define WORLD_CLUSTER_RUN(name, leaves, variant_value, k_value, tick_count, sample)                                         \
    { .id = name, .init = W16TethersInit, .step = NULL, .capacity = (leaves)*(k_value), .count = leaves,                     \
      .variant = variant_value, .k = k_value, .speed = 0.0f, .ticks = tick_count, .sample_every = sample }

/* a field of count leaves whose tree is rebuilt whole after the inserts */
#define WORLD_BUILT_RUN(name, init_function, leaves, variant_value, tick_count, sample)                                     \
    { .id = name, .init = init_function, .step = NULL, .capacity = (leaves) + 8, .count = leaves, .variant = variant_value, \
      .k = 0, .speed = 0.0f, .ticks = tick_count, .sample_every = sample, .built = 1 }

static const struct WorldRun world_run[] =
{
    WORLD_FIELD_RUN("W01.grid.S.loop",      W01GridInit, NULL, WORLD_S,  0, 0, 0.0f,   80,   4),
    WORLD_FIELD_RUN("W01.grid.S.level",     W01GridInit, NULL, WORLD_S,  1, 0, 0.0f,   80,   4),
    WORLD_FIELD_RUN("W01.grid.S.morton",    W01GridInit, NULL, WORLD_S,  2, 0, 0.0f,   80,   4),
    WORLD_FIELD_RUN("W01.grid.S.shuffled",  W01GridInit, NULL, WORLD_S,  3, 0, 0.0f,   80,   4),
    WORLD_FIELD_RUN("W01.grid.M.loop",      W01GridInit, NULL, WORLD_M,  0, 0, 0.0f,  520,  13),
    WORLD_FIELD_RUN("W01.grid.M.level",     W01GridInit, NULL, WORLD_M,  1, 0, 0.0f,  520,  13),
    WORLD_FIELD_RUN("W01.grid.M.morton",    W01GridInit, NULL, WORLD_M,  2, 0, 0.0f,  520,  13),
    WORLD_FIELD_RUN("W01.grid.M.shuffled",  W01GridInit, NULL, WORLD_M,  3, 0, 0.0f,  520,  13),
    WORLD_FIELD_RUN("W01.grid.M.level.long",    W01GridInit, NULL, WORLD_M, 1, 0, 0.0f, 4160, 65),
    WORLD_FIELD_RUN("W01.grid.M.shuffled.long", W01GridInit, NULL, WORLD_M, 3, 0, 0.0f, 4160, 65),
    WORLD_FIELD_RUN("W01.grid.L.loop",      W01GridInit, NULL, WORLD_L,  0, 0, 0.0f, 1542,  64),
    WORLD_FIELD_RUN("W01.grid.L.level",     W01GridInit, NULL, WORLD_L,  1, 0, 0.0f, 1542,  64),
    WORLD_FIELD_RUN("W01.grid.L.morton",    W01GridInit, NULL, WORLD_L,  2, 0, 0.0f, 1542,  64),
    WORLD_FIELD_RUN("W01.grid.L.shuffled",  W01GridInit, NULL, WORLD_L,  3, 0, 0.0f, 1542,  64),
    WORLD_FIELD_RUN("W01.grid.XL.loop",     W01GridInit, NULL, WORLD_XL, 0, 0, 0.0f, 4100, 205),
    WORLD_FIELD_RUN("W01.grid.XL.shuffled", W01GridInit, NULL, WORLD_XL, 3, 0, 0.0f, 4100, 205),

    WORLD_FIELD_RUN("W02.rope.610.order",       W02RopeInit, NULL,    610, 0, 0, 0.0f,  40,  2),
    WORLD_FIELD_RUN("W02.rope.5000.order",      W02RopeInit, NULL,   5000, 0, 0, 0.0f,  80,  4),
    WORLD_FIELD_RUN("W02.rope.5000.ends",       W02RopeInit, NULL,   5000, 1, 0, 0.0f,  80,  4),
    WORLD_FIELD_RUN("W02.rope.5000.middle",     W02RopeInit, NULL,   5000, 2, 0, 0.0f,  80,  4),
    WORLD_FIELD_RUN("W02.rope.5000.wall",       W02RopeInit, NULL,   5000, 3, 0, 0.0f,  80,  4),
    WORLD_FIELD_RUN("W02.rope.100000.order",    W02RopeInit, NULL, 100000, 0, 0, 0.0f, 600, 30),

    WORLD_FIELD_RUN("W03.streaming.131072.k32", W03StreamingInit, W03StreamingStep, 2*WORLD_M, 0, 32, 0.0f, 2048, 16),

    WORLD_FIELD_RUN("W04.burst.L.10000",    W04BurstInit, W04BurstStep, WORLD_L,  0, 10000, 0.0f, 2560,  32),
    WORLD_FIELD_RUN("W04.burst.XL.10000",   W04BurstInit, W04BurstStep, WORLD_XL, 0, 10000, 0.0f, 8192, 128),

    WORLD_FIELD_RUN("W05.hotspot.S",    W05HotSpotInit, NULL, WORLD_S,  0, 0, 0.0f, 1024,  16),
    WORLD_FIELD_RUN("W05.hotspot.M",    W05HotSpotInit, NULL, WORLD_M,  0, 0, 0.0f, 1024,  16),
    WORLD_FIELD_RUN("W05.hotspot.L",    W05HotSpotInit, NULL, WORLD_L,  0, 0, 0.0f, 1536,  32),
    WORLD_FIELD_RUN("W05.hotspot.XL",   W05HotSpotInit, NULL, WORLD_XL, 0, 0, 0.0f, 4100, 100),

    WORLD_FIELD_RUN("W06.hotspots.L",   W06HotSpotsInit, NULL, WORLD_L,  0, 0, 0.0f, 1536,  32),
    WORLD_FIELD_RUN("W06.hotspots.XL",  W06HotSpotsInit, NULL, WORLD_XL, 0, 0, 0.0f, 4100, 100),

    WORLD_FIELD_RUN("W07.front.L.along",    W07FrontInit, W07FrontStep, WORLD_L, 0, 0, 0.0f, 3328, 52),
    WORLD_FIELD_RUN("W07.front.L.against",  W07FrontInit, W07FrontStep, WORLD_L, 1, 0, 0.0f, 3328, 52),
    WORLD_FIELD_RUN("W07.front.L.drift.along",   W07FrontInit, W07FrontStep, WORLD_L, 2, 0, 0.0f, 3328, 52),
    WORLD_FIELD_RUN("W07.front.L.drift.against", W07FrontInit, W07FrontStep, WORLD_L, 3, 0, 0.0f, 3328, 52),

    WORLD_FIELD_RUN("W08.gas.S.v0.01",      W08GasInit, NULL, WORLD_S, 1000, 0,  0.01f, 256,  8),
    WORLD_FIELD_RUN("W08.gas.S.v0.1",       W08GasInit, NULL, WORLD_S, 1000, 0,  0.1f,  256,  8),
    WORLD_FIELD_RUN("W08.gas.S.v1",         W08GasInit, NULL, WORLD_S, 1000, 0,  1.0f,  256,  8),
    WORLD_FIELD_RUN("W08.gas.S.v10",        W08GasInit, NULL, WORLD_S, 1000, 0, 10.0f,  256,  8),
    WORLD_FIELD_RUN("W08.gas.M.v0.01",      W08GasInit, NULL, WORLD_M, 1000, 0,  0.01f, 520, 13),
    WORLD_FIELD_RUN("W08.gas.M.v0.1",       W08GasInit, NULL, WORLD_M, 1000, 0,  0.1f,  520, 13),
    WORLD_FIELD_RUN("W08.gas.M.v1",         W08GasInit, NULL, WORLD_M, 1000, 0,  1.0f,  520, 13),
    WORLD_FIELD_RUN("W08.gas.M.v10",        W08GasInit, NULL, WORLD_M, 1000, 0, 10.0f,  520, 13),
    WORLD_FIELD_RUN("W08.gas.M.v0.1.part100", W08GasInit, NULL, WORLD_M, 100, 0, 0.1f,  520, 13),
    WORLD_FIELD_RUN("W08.gas.M.v0.1.part10",  W08GasInit, NULL, WORLD_M,  10, 0, 0.1f,  520, 13),
    WORLD_FIELD_RUN("W08.gas.L.v0.1",       W08GasInit, NULL, WORLD_L, 1000, 0,  0.1f,  771, 64),
    WORLD_FIELD_RUN("W08.gas.L.v1",         W08GasInit, NULL, WORLD_L, 1000, 0,  1.0f,  771, 64),
    WORLD_FIELD_RUN("W08.gas.XL.v0.1",      W08GasInit, NULL, WORLD_XL, 1000, 0, 0.1f, 1250, 125),

    WORLD_FIELD_RUN("W09.lanes.S.v0.1",     W09LanesInit, NULL, WORLD_S, 0, 0, 0.1f, 256,  8),
    WORLD_FIELD_RUN("W09.lanes.M.v0.1",     W09LanesInit, NULL, WORLD_M, 0, 0, 0.1f, 520, 13),
    WORLD_FIELD_RUN("W09.lanes.M.v1",       W09LanesInit, NULL, WORLD_M, 0, 0, 1.0f, 520, 13),
    WORLD_FIELD_RUN("W09.lanes.L.v0.1",     W09LanesInit, NULL, WORLD_L, 0, 0, 0.1f, 771, 64),

    WORLD_FIELD_RUN("W10.counterflow.S",    W10CounterFlowInit, W10CounterFlowStep, WORLD_S, 0, 0, 0.5f,  200,  4),
    WORLD_FIELD_RUN("W10.counterflow.M",    W10CounterFlowInit, W10CounterFlowStep, WORLD_M, 0, 0, 0.5f,  800, 16),
    WORLD_FIELD_RUN("W10.counterflow.L",    W10CounterFlowInit, W10CounterFlowStep, WORLD_L, 0, 0, 0.5f, 2048, 64),

    WORLD_FIELD_RUN("W11.rings.S.shear",    W11RingsInit, NULL, WORLD_S, 0, 0, 0.1f, 256,  8),
    WORLD_FIELD_RUN("W11.rings.S.rigid",    W11RingsInit, NULL, WORLD_S, 1, 0, 0.1f, 256,  8),
    WORLD_FIELD_RUN("W11.rings.M.shear",    W11RingsInit, NULL, WORLD_M, 0, 0, 0.1f, 520, 13),
    WORLD_FIELD_RUN("W11.rings.M.rigid",    W11RingsInit, NULL, WORLD_M, 1, 0, 0.1f, 520, 13),

    WORLD_FIELD_RUN("W12.expansion.S",      W12ExpansionInit, NULL, WORLD_S, 0, 0, 0.0f,  512, 16),
    WORLD_FIELD_RUN("W12.expansion.M",      W12ExpansionInit, NULL, WORLD_M, 0, 0, 0.0f, 1024, 32),
    WORLD_FIELD_RUN("W12.expansion.L",      W12ExpansionInit, NULL, WORLD_L, 0, 0, 0.0f, 1028, 64),

    WORLD_FIELD_RUN("W13.recorded.S.collapse",  W13RecordedInit, NULL, WORLD_S, 0, 0, 0.0f, 1024, 16),
    WORLD_FIELD_RUN("W13.recorded.S.pile",      W13RecordedInit, NULL, WORLD_S, 1, 0, 0.0f, 1024, 16),
    WORLD_FIELD_RUN("W13.recorded.S.wall",      W13RecordedInit, NULL, WORLD_S, 2, 0, 0.0f, 1024, 16),
    WORLD_FIELD_RUN("W13.recorded.M.collapse",  W13RecordedInit, NULL, WORLD_M, 0, 0, 0.0f, 1536, 32),
    WORLD_FIELD_RUN("W13.recorded.M.pile",      W13RecordedInit, NULL, WORLD_M, 1, 0, 0.0f, 1536, 32),
    WORLD_FIELD_RUN("W13.recorded.M.wall",      W13RecordedInit, NULL, WORLD_M, 2, 0, 0.0f, 1536, 32),

    WORLD_FIELD_RUN("W14.escapees.M.k0",            W14EscapeesInit, NULL, WORLD_M, 0,   0, 0.0f, 2048, 64),
    WORLD_FIELD_RUN("W14.escapees.M.thrown.k1",     W14EscapeesInit, NULL, WORLD_M, 0,   1, 0.0f, 2048, 64),
    WORLD_FIELD_RUN("W14.escapees.M.thrown.k16",    W14EscapeesInit, NULL, WORLD_M, 0,  16, 0.0f, 2048, 64),
    WORLD_FIELD_RUN("W14.escapees.M.thrown.k256",   W14EscapeesInit, NULL, WORLD_M, 0, 256, 0.0f, 2048, 64),
    WORLD_FIELD_RUN("W14.escapees.M.falling.k1",    W14EscapeesInit, NULL, WORLD_M, 1,   1, 0.0f, 2048, 64),
    WORLD_FIELD_RUN("W14.escapees.M.falling.k16",   W14EscapeesInit, NULL, WORLD_M, 1,  16, 0.0f, 2048, 64),
    WORLD_FIELD_RUN("W14.escapees.M.falling.k256",  W14EscapeesInit, NULL, WORLD_M, 1, 256, 0.0f, 2048, 64),

    WORLD_FIELD_RUN("W15.crossers.M.k0",    W15CrossersInit, NULL, WORLD_M, 0,    0, 0.02f, 780, 26),
    WORLD_FIELD_RUN("W15.crossers.M.k1",    W15CrossersInit, NULL, WORLD_M, 0,    1, 0.02f, 780, 26),
    WORLD_FIELD_RUN("W15.crossers.M.k16",   W15CrossersInit, NULL, WORLD_M, 0,   16, 0.02f, 780, 26),
    WORLD_FIELD_RUN("W15.crossers.M.k256",  W15CrossersInit, NULL, WORLD_M, 0,  256, 0.02f, 780, 26),
    WORLD_FIELD_RUN("W15.crossers.M.k4096", W15CrossersInit, NULL, WORLD_M, 0, 4096, 0.02f, 780, 26),

    WORLD_CLUSTER_RUN("W16.tethers.k16",    400, 0,  16, 1024,  8),
    WORLD_CLUSTER_RUN("W16.tethers.k64",    400, 0,  64, 1024,  8),
    WORLD_CLUSTER_RUN("W16.tethers.k256",   400, 0, 256, 1024,  8),

    WORLD_CLUSTER_RUN("W17.archipelago.c100",   100, 1, 64, 1024, 16),
    WORLD_CLUSTER_RUN("W17.archipelago.c196",   196, 1, 64, 1024, 16),
    WORLD_CLUSTER_RUN("W17.archipelago.c576",   576, 1, 64, 1024, 16),

    WORLD_FIELD_RUN("W18.bubbles.M.k0",     W18BubblesInit, NULL, WORLD_M, 0,    0, 0.0f, 780, 26),
    WORLD_FIELD_RUN("W18.bubbles.M.k16",    W18BubblesInit, NULL, WORLD_M, 0,   16, 0.0f, 780, 26),
    WORLD_FIELD_RUN("W18.bubbles.M.k256",   W18BubblesInit, NULL, WORLD_M, 0,  256, 0.0f, 780, 26),
    WORLD_FIELD_RUN("W18.bubbles.M.k4096",  W18BubblesInit, NULL, WORLD_M, 0, 4096, 0.0f, 780, 26),

    WORLD_FIELD_RUN("W19.carrier.M.none",       W19CarrierInit, NULL, WORLD_M, 0, 0, 0.0f, 780, 26),
    WORLD_FIELD_RUN("W19.carrier.M.plate",      W19CarrierInit, NULL, WORLD_M, 1, 0, 0.0f, 780, 26),
    WORLD_FIELD_RUN("W19.carrier.M.beam2",      W19CarrierInit, NULL, WORLD_M, 2, 0, 0.0f, 780, 26),
    WORLD_FIELD_RUN("W19.carrier.M.beam10",     W19CarrierInit, NULL, WORLD_M, 3, 0, 0.0f, 780, 26),
    WORLD_FIELD_RUN("W19.carrier.M.beam100",    W19CarrierInit, NULL, WORLD_M, 4, 0, 0.0f, 780, 26),

    WORLD_FIELD_RUN("W20.spectrum.M.sizes",     W20SpectrumInit, NULL, WORLD_M, 0, 0, 0.1f, 520, 13),
    WORLD_FIELD_RUN("W20.spectrum.M.equal",     W20SpectrumInit, NULL, WORLD_M, 1, 0, 0.1f, 520, 13),

    WORLD_FIELD_RUN("W21.shapes.M.line",        W21ShapesInit, NULL, WORLD_M, 0, 0, 0.0f, 260, 13),
    WORLD_FIELD_RUN("W21.shapes.M.plane",       W21ShapesInit, NULL, WORLD_M, 1, 0, 0.0f, 260, 13),
    WORLD_FIELD_RUN("W21.shapes.M.shell",       W21ShapesInit, NULL, WORLD_M, 2, 0, 0.0f, 260, 13),
    WORLD_FIELD_RUN("W21.shapes.M.volume",      W21ShapesInit, NULL, WORLD_M, 3, 0, 0.0f, 260, 13),
    WORLD_FIELD_RUN("W21.shapes.M.towns100",    W21ShapesInit, NULL, WORLD_M, 4, 0, 0.0f, 260, 13),
    WORLD_FIELD_RUN("W21.shapes.S.towns10000",  W21ShapesInit, NULL, WORLD_S, 5, 0, 0.0f,  80,  4),
    WORLD_FIELD_RUN("W21.shapes.M.line.gas",    W21ShapesInit, NULL, WORLD_M, 0, 0, 0.1f, 520, 13),
    WORLD_FIELD_RUN("W21.shapes.M.line.gas.first", W21ShapesInit, NULL, WORLD_M, 0, 0, 0.1f, 6, 1),
    WORLD_FIELD_RUN("W21.shapes.M.plane.gas.first", W21ShapesInit, NULL, WORLD_M, 1, 0, 0.1f, 6, 1),
    WORLD_FIELD_RUN("W21.shapes.M.plane.gas",   W21ShapesInit, NULL, WORLD_M, 1, 0, 0.1f, 520, 13),
    WORLD_FIELD_RUN("W21.shapes.M.shell.gas",   W21ShapesInit, NULL, WORLD_M, 2, 0, 0.1f, 520, 13),
    WORLD_FIELD_RUN("W21.shapes.M.volume.gas",  W21ShapesInit, NULL, WORLD_M, 3, 0, 0.1f, 520, 13),

    WORLD_FIELD_RUN("W22.rain.M.r10",   W22RainInit, W22RainStep, WORLD_M,  10, 0, 0.0f, 1300, 26),
    WORLD_FIELD_RUN("W22.rain.M.r100",  W22RainInit, W22RainStep, WORLD_M, 100, 0, 0.0f, 1300, 26),
    WORLD_FIELD_RUN("W22.rain.M.r500",  W22RainInit, W22RainStep, WORLD_M, 500, 0, 0.0f, 1300, 26),

    WORLD_FIELD_RUN("W23.awake.M",  W08GasInit, NULL, WORLD_M,  1000, 0, 0.1f, 130, 13),
    WORLD_FIELD_RUN("W23.awake.L",  W08GasInit, NULL, WORLD_L,  1000, 0, 0.1f, 257, 32),
    WORLD_FIELD_RUN("W23.awake.XL", W08GasInit, NULL, WORLD_XL, 1000, 0, 0.1f,  96, 16),

    /* checks of the weak spots: a load in reach, a chunk every other round, creation by a whole rebuild */
    WORLD_FIELD_RUN("W20.spectrum.S.sizes",     W20SpectrumInit, NULL, WORLD_S, 0, 0, 0.1f, 256, 8),
    WORLD_FIELD_RUN("W20.spectrum.S.equal",     W20SpectrumInit, NULL, WORLD_S, 1, 0, 0.1f, 256, 8),
    WORLD_FIELD_RUN("W03.streaming.131072.k256", W03StreamingInit, W03StreamingStep, 2*WORLD_M, 0, 256, 0.0f, 4096, 16),
    WORLD_BUILT_RUN("W01.grid.L.shuffled.built",    W01GridInit, WORLD_L, 3, 1542, 64),
    WORLD_BUILT_RUN("W21.shapes.M.volume.built",    W21ShapesInit, WORLD_M, 3, 260, 13),
    WORLD_BUILT_RUN("W13.recorded.S.pile.built",    W13RecordedInit, WORLD_S, 1, 1024, 16),

    /* a rebuild asked for at an event, the field's nine rounds after one, the pile as a hot spot, built hot spots */
    WORLD_FIELD_RUN("W04.burst.L.build.in",     W04BurstInit, W04BurstStep, WORLD_L, 1, 10000, 0.0f, 2560, 32),
    WORLD_FIELD_RUN("W04.burst.L.build.out",    W04BurstInit, W04BurstStep, WORLD_L, 2, 10000, 0.0f, 2560, 32),
    WORLD_FIELD_RUN("W04.burst.L.build.both",   W04BurstInit, W04BurstStep, WORLD_L, 3, 10000, 0.0f, 2560, 32),
    WORLD_FIELD_RUN("W04.burst.L.long",         W04BurstInit, W04BurstStep, WORLD_L, 0, 10000, 0.0f, 7680, 64),
    WORLD_FIELD_RUN("W05.hotspot.M.pile",       W05HotSpotInit, NULL, WORLD_M, 1, 0, 0.0f, 1024, 16),
    WORLD_FIELD_RUN("W05.hotspot.L.pile",       W05HotSpotInit, NULL, WORLD_L, 1, 0, 0.0f, 1536, 32),
    WORLD_BUILT_RUN("W05.built.L",              W05HotSpotInit, WORLD_L, 0, 1536, 32),
    WORLD_BUILT_RUN("W05.built.L.pile",         W05HotSpotInit, WORLD_L, 1, 1536, 32),
    WORLD_BUILT_RUN("W01.grid.L.loop.built",    W01GridInit, WORLD_L, 0, 1542, 64),
};

/* every world once, small */
static const struct WorldRun world_smoke_run[] =
{
    WORLD_FIELD_RUN("W01.smoke.morton",     W01GridInit, NULL, 1024, 2, 0, 0.0f, 12, 4),
    WORLD_BUILT_RUN("W01.smoke.built",      W01GridInit, 1024, 3, 12, 4),
    WORLD_FIELD_RUN("W02.smoke.order",      W02RopeInit, NULL, 700, 0, 0, 0.0f, 12, 4),
    WORLD_FIELD_RUN("W02.smoke.middle",     W02RopeInit, NULL, 701, 2, 0, 0.0f, 12, 4),
    WORLD_FIELD_RUN("W03.smoke",            W03StreamingInit, W03StreamingStep, 2048, 0, 4, 0.0f, 48, 6),
    WORLD_FIELD_RUN("W04.smoke",            W04BurstInit, W04BurstStep, 1024, 0, 300, 0.0f, 40, 5),
    WORLD_FIELD_RUN("W04.smoke.build",      W04BurstInit, W04BurstStep, 1024, 3, 300, 0.0f, 40, 5),
    WORLD_FIELD_RUN("W05.smoke",            W05HotSpotInit, NULL, 16384, 0, 0, 0.0f, 40, 8),
    WORLD_FIELD_RUN("W05.smoke.pile",       W05HotSpotInit, NULL, 16384, 1, 0, 0.0f, 40, 8),
    WORLD_FIELD_RUN("W06.smoke",            W06HotSpotsInit, NULL, 16384, 0, 0, 0.0f, 40, 8),
    WORLD_FIELD_RUN("W07.smoke",            W07FrontInit, W07FrontStep, 1024, 1, 0, 0.0f, 320, 40),
    WORLD_FIELD_RUN("W07.smoke.drift",      W07FrontInit, W07FrontStep, 1024, 2, 0, 0.0f, 320, 40),
    WORLD_FIELD_RUN("W08.smoke",            W08GasInit, NULL, 1024, 1000, 0, 1.0f, 40, 8),
    WORLD_FIELD_RUN("W09.smoke",            W09LanesInit, NULL, 1024, 0, 0, 1.0f, 40, 8),
    WORLD_FIELD_RUN("W10.smoke",            W10CounterFlowInit, W10CounterFlowStep, 1024, 0, 0, 0.5f, 80, 8),
    WORLD_FIELD_RUN("W11.smoke",            W11RingsInit, NULL, 1024, 0, 0, 0.5f, 40, 8),
    WORLD_FIELD_RUN("W12.smoke",            W12ExpansionInit, NULL, 1024, 0, 0, 0.0f, 40, 8),
    WORLD_FIELD_RUN("W13.smoke.collapse",   W13RecordedInit, NULL, WORLD_S, 0, 0, 0.0f, 40, 8),
    WORLD_FIELD_RUN("W14.smoke.thrown",     W14EscapeesInit, NULL, 1024, 0, 16, 0.0f, 80, 8),
    WORLD_FIELD_RUN("W14.smoke.falling",    W14EscapeesInit, NULL, 1024, 1, 16, 0.0f, 80, 8),
    WORLD_FIELD_RUN("W15.smoke",            W15CrossersInit, NULL, 1024, 0, 16, 0.02f, 40, 8),
    WORLD_CLUSTER_RUN("W16.smoke",          400, 0, 4, 400, 20),
    WORLD_CLUSTER_RUN("W17.smoke",          100, 1, 9, 400, 20),
    WORLD_FIELD_RUN("W18.smoke",            W18BubblesInit, NULL, 1024, 0, 16, 0.0f, 80, 8),
    WORLD_FIELD_RUN("W19.smoke",            W19CarrierInit, NULL, 1024, 4, 0, 0.0f, 80, 8),
    WORLD_FIELD_RUN("W20.smoke",            W20SpectrumInit, NULL, 1024, 0, 0, 0.1f, 40, 8),
    WORLD_FIELD_RUN("W21.smoke.line",       W21ShapesInit, NULL, 1024, 0, 0, 0.1f, 40, 8),
    WORLD_FIELD_RUN("W21.smoke.plane",      W21ShapesInit, NULL, 1024, 1, 0, 0.1f, 40, 8),
    WORLD_FIELD_RUN("W21.smoke.shell",      W21ShapesInit, NULL, 1024, 2, 0, 0.1f, 40, 8),
    WORLD_FIELD_RUN("W21.smoke.volume",     W21ShapesInit, NULL, 1024, 3, 0, 0.1f, 40, 8),
    WORLD_FIELD_RUN("W21.smoke.towns",      W21ShapesInit, NULL, 1200, 5, 0, 0.0f, 12, 4),
    WORLD_FIELD_RUN("W22.smoke",            W22RainInit, W22RainStep, 1024, 500, 0, 0.0f, 260, 26),
};

static void WorldReset(struct World *w)
{
    BVHFlush(&w->tree);
    BVHFlush(&w->reference);
    w->walk = (struct BVHWalk) { .next = BVH_UP };
    memset(w->leaf, 0xff, w->capacity*sizeof(u32));
    memset(w->reference_leaf, 0xff, w->capacity*sizeof(u32));
    memset(w->rebuilt, 0, w->capacity*sizeof(u32));
    memset(w->items, 0, sizeof(w->items));
    memset(w->class_queries, 0, sizeof(w->class_queries));
    memset(w->class_visits, 0, sizeof(w->class_visits));
    memset(w->event, 0, sizeof(w->event));
    w->count = 0;
    w->present = 0;
    w->order_count = 0;
    w->mover_count = 0;
    w->reinserts = 0;
    w->checksum = 0xcbf29ce484222325ull;
    w->lo = V3Zero();
    w->hi = V3Zero();
    w->center = V3Zero();
    w->scale_rate = 0.0f;
    w->period = 2;
    w->window = 0;
    w->recording = NULL;
}

/*
Runs run: the world is built and ticked run->ticks times, sampled before the first tick, after it, and then every
run->sample_every ticks. limits: the subtree limit, the leaf budget and the top limit; NULL: the config's. With
the performance API the run is repeated under the repetition tester (every timer its own tester, a retry time of
1 s; at most 12 repetitions, 4 of a run longer than 2 s, 3 above 20 s, 2 above 60 s; none begun that would end
after ns_stop) and the T, X, Q, C records are printed. Returns the failed checks: a query whose hits differ
between the tree and the reference or between WorldQueryCount and BVHQuery, a tree that lost a leaf.
bin_count not NULL: the run runs once, without samples, its ticks' rebuilds counted into
it (WorldBinCountRebuild).
*/
static u32 WorldRunExecute(struct WorldBinCount *bin_count, const struct WorldRun *run, const u32 *limits, const u32 validate, const u32 print, const u64 ns_stop)
{
    struct World *w = ds_Alloc(sizeof(struct World), DS_CACHE_LINE);
    memset(w, 0, sizeof(struct World));
    const u64 n = run->capacity;
    w->run = run;
    w->bin_count = bin_count;
    w->capacity = run->capacity;
    w->subtree_limit = g_config->dynamics_subtree_limit;
    w->leaf_budget = g_config->dynamics_leaf_rebuild_budget;
    w->top_limit = g_config->dynamics_top_rebuild_limit;
    if (limits)
    {
        w->subtree_limit = limits[0];
        w->leaf_budget = limits[1];
        w->top_limit = limits[2];
    }

    w->validate = validate;
    w->start = ds_Alloc(n*sizeof(v3), DS_CACHE_LINE);
    w->velocity = ds_Alloc(n*sizeof(v3), DS_CACHE_LINE);
    w->hw = ds_Alloc(n*sizeof(v3), DS_CACHE_LINE);
    w->a = ds_Alloc(n*sizeof(f32), DS_CACHE_LINE);
    w->b = ds_Alloc(n*sizeof(f32), DS_CACHE_LINE);
    w->motion = ds_Alloc(n, DS_CACHE_LINE);
    w->class = ds_Alloc(n, DS_CACHE_LINE);
    w->leaf = ds_Alloc(n*sizeof(u32), DS_CACHE_LINE);
    w->reference_leaf = ds_Alloc(n*sizeof(u32), DS_CACHE_LINE);
    w->rebuilt = ds_Alloc(n*sizeof(u32), DS_CACHE_LINE);
    w->order = ds_Alloc(n*sizeof(u32), DS_CACHE_LINE);
    w->mover = ds_Alloc(n*sizeof(u32), DS_CACHE_LINE);
    w->batch = ds_Alloc(n*sizeof(u32), DS_CACHE_LINE);
    w->aux = ds_Alloc((n + 8192)*sizeof(u32), DS_CACHE_LINE);
    w->scratch = ds_Alloc((n + 2*WORLD_QUERY_MAX)*sizeof(u32), DS_CACHE_LINE);
    w->stack = ds_Alloc(2*(n + 64)*sizeof(u32), DS_CACHE_LINE);
    w->dirty = ds_Alloc(n*sizeof(struct WorldDirty), DS_CACHE_LINE);
    w->mem = ArenaAlloc(NULL, 200*n + 8*1024*1024);
    w->tree = BVHAlloc(NULL, run->capacity, run->capacity + 4096, g_config->thread_count, GROWABLE);
    w->reference = BVHAlloc(NULL, run->capacity, run->capacity + 4096, g_config->thread_count, GROWABLE);

#ifdef DS_PERFORMANCE_MEASUREMENT_API
    u32 timer_used[WORLD_TIMER_COUNT] = { 0 };
    for (u32 k = 0; k < WORLD_TIMER_COUNT; ++k)
    {
        RTWave(w->timer + k, 1, 1.0);
    }

    for (u32 k = 0; k < WORLD_TIMER_STAGES; ++k)
    {
        w->tick_time[k] = ds_Alloc(run->ticks*sizeof(u64), DS_CACHE_LINE);
    }

    const u32 sample_max = run->ticks / run->sample_every + 4;
    for (u32 k = 0; k < WORLD_TIMER_SAMPLED; ++k)
    {
        w->sample_time[k] = ds_Alloc(sample_max*sizeof(u64), DS_CACHE_LINE);
    }
    w->sample_tick = ds_Alloc(sample_max*sizeof(u32), DS_CACHE_LINE);
    w->tick_total = ds_Alloc(run->ticks*sizeof(u64), DS_CACHE_LINE);
#endif

    u64 checksum = 0;
    u32 repetitions = 0;
    u32 more = 1;
    while (more)
    {
        const u64 ns_begin = ds_TimeNs();
        const u32 print_now = print && repetitions == 0;
        WorldReset(w);
#ifdef DS_PERFORMANCE_MEASUREMENT_API
        w->repetition = repetitions;
        w->sample_count = 0;
        memset(w->sample_now, 0, sizeof(w->sample_now));
#endif
        run->init(w);
        for (u32 j = 0; j < WORLD_QUERY_MAX; ++j)
        {
            w->sample[j] = (u32) (WorldHash(WORLD_SEED + 1, j) % w->count);
        }

        if (print_now)
        {
            fprintf(stdout, "H|%s|slots=%u|ticks=%u|sample_every=%u|subtree_limit=%u|leaf_budget=%u|top_limit=%u|tsc_hz=%llu\n", run->id,
                w->count, run->ticks, run->sample_every, w->subtree_limit, w->leaf_budget, w->top_limit, (unsigned long long) TscFrequency());
        }

        WorldAddBatch(w, w->order, w->order_count, 0);
        if (run->built && w->present)
        {
            WorldBuild(w, 0);
        }

        if (w->present && !w->bin_count)
        {
            WorldSample(w, 0, print_now);
        }

        for (u32 tick = 0; tick < run->ticks; ++tick)
        {
#ifdef DS_PERFORMANCE_MEASUREMENT_API
            memset(w->tick_now, 0, sizeof(w->tick_now));
#endif
            WorldTick(w, tick);
#ifdef DS_PERFORMANCE_MEASUREMENT_API
            u64 total = 0;
            for (u32 k = 0; k < WORLD_TIMER_STAGES; ++k)
            {
                total += w->tick_now[k];
                if (repetitions == 0 || w->tick_now[k] < w->tick_time[k][tick])
                {
                    w->tick_time[k][tick] = w->tick_now[k];
                }
            }

            if (repetitions == 0 || total < w->tick_total[tick])
            {
                w->tick_total[tick] = total;
            }
#endif
            const u32 done = tick + 1;
            const u32 sampled = (done == 1 || done % run->sample_every == 0 || done == run->ticks);
            if (w->present && sampled && !w->bin_count)
            {
                WorldSample(w, done, print_now);
            }
        }

        if (repetitions && w->checksum != checksum)
        {
            w->failures += 1;
        }
        checksum = w->checksum;
        repetitions += 1;
        more = 0;
        const u64 ns_end = ds_TimeNs();
        if (print)
        {
            fprintf(stdout, "R|%s|repetition=%u|checksum=%016llx|seconds=%.3f|failures=%u\n",
                run->id, repetitions, (unsigned long long) checksum, (f64) (ns_end - ns_begin) / 1.0e9, w->failures);
        }

#ifdef DS_PERFORMANCE_MEASUREMENT_API
        for (u32 k = 0; k < WORLD_TIMER_COUNT; ++k)
        {
            if (repetitions == 1)
            {
                timer_used[k] = (w->timer[k].enter_count != 0);
            }

            if (timer_used[k] && RTTestingCheck(w->timer + k))
            {
                more = 1;
            }
        }

        u32 repetitions_max = 12;
        if (ns_end - ns_begin > (u64) 60 * NSEC_PER_SEC)
        {
            repetitions_max = 2;
        }
        else if (ns_end - ns_begin > (u64) 20 * NSEC_PER_SEC)
        {
            repetitions_max = 3;
        }
        else if (ns_end - ns_begin > (u64) 2 * NSEC_PER_SEC)
        {
            repetitions_max = 4;
        }

        if (w->bin_count || repetitions >= repetitions_max || ns_end + (ns_end - ns_begin) > ns_stop)
        {
            more = 0;
        }
#endif
    }

#ifdef DS_PERFORMANCE_MEASUREMENT_API
    for (u32 k = 0; print && k < WORLD_TIMER_COUNT; ++k)
    {
        if (!timer_used[k])
        {
            continue;
        }

        const struct RT *t = w->timer + k;
        const u64 overhead_ticks = t->regions * g_perf_overhead_ticks;
        const u64 overhead_cycles = t->regions * g_perf_overhead_cycles;
        const u64 ticks = (t->min.ticks > overhead_ticks) ? t->min.ticks - overhead_ticks : 0;
        const u64 cycles = (t->min.cycles > overhead_cycles) ? t->min.cycles - overhead_cycles : 0;
        fprintf(stdout, "T|%s|timer=%s|state=%u|counter=%u|repetitions=%llu|regions=%u", run->id, world_timer_id[k],
            (u32) t->state, t->cycles, (unsigned long long) t->count, t->regions);
        fprintf(stdout, "|ticks=%llu|cycles=%llu|items=%llu\n",
            (unsigned long long) ticks, (unsigned long long) cycles, (unsigned long long) w->items[k]);
        if (k < WORLD_TIMER_STAGES)
        {
            u64 worst = 0;
            u32 worst_tick = 0;
            for (u32 tick = 0; tick < run->ticks; ++tick)
            {
                if (w->tick_time[k][tick] > worst)
                {
                    worst = w->tick_time[k][tick];
                    worst_tick = tick;
                }
            }
            fprintf(stdout, "X|%s|timer=%s|worst_ticks=%llu|at_tick=%u\n", run->id, world_timer_id[k], (unsigned long long) worst, worst_tick);
        }
    }

    if (print)
    {
        u64 worst = 0;
        u64 sum = 0;
        u32 worst_tick = 0;
        for (u32 tick = 0; tick < run->ticks; ++tick)
        {
            sum += w->tick_total[tick];
            if (w->tick_total[tick] > worst)
            {
                worst = w->tick_total[tick];
                worst_tick = tick;
            }
        }
        fprintf(stdout, "X|%s|timer=tick|worst_ticks=%llu|at_tick=%u|sum_ticks=%llu|repetitions=%u\n", run->id,
            (unsigned long long) worst, worst_tick, (unsigned long long) sum, repetitions);
    }

    for (u32 tick = 0; print && run->ticks <= 64 && tick < run->ticks; ++tick)
    {
        fprintf(stdout, "K|%s|tick=%u", run->id, tick);
        for (u32 k = 0; k < WORLD_TIMER_STAGES; ++k)
        {
            fprintf(stdout, "|%s=%llu", world_timer_id[k], (unsigned long long) w->tick_time[k][tick]);
        }
        fprintf(stdout, "\n");
    }

    for (u32 s = 0; print && s < w->sample_count; ++s)
    {
        fprintf(stdout, "Q|%s|tick=%u", run->id, w->sample_tick[s]);
        for (u32 k = 0; k < WORLD_TIMER_SAMPLED; ++k)
        {
            fprintf(stdout, "|%s=%llu", world_timer_id[WORLD_TIMER_STAGES + k], (unsigned long long) w->sample_time[k][s]);
        }
        fprintf(stdout, "\n");
    }

    for (u32 k = 0; k < WORLD_TIMER_STAGES; ++k)
    {
        ds_Free(w->tick_time[k]);
    }

    for (u32 k = 0; k < WORLD_TIMER_SAMPLED; ++k)
    {
        ds_Free(w->sample_time[k]);
    }
    ds_Free(w->sample_tick);
    ds_Free(w->tick_total);
#endif

    for (u32 c = 0; print && c < WORLD_CLASS_MAX; ++c)
    {
        if (w->class_queries[c])
        {
            fprintf(stdout, "C|%s|class=%u|queries=%llu|visits=%llu|reference_visits=%llu\n", run->id, c, (unsigned long long) w->class_queries[c],
                (unsigned long long) w->class_visits[c][0], (unsigned long long) w->class_visits[c][1]);
        }
    }

    const u32 failures = w->failures;
    if (failures)
    {
        fprintf(stderr, "bvh worlds: %s: %u failed checks\n", run->id, failures);
    }

    BVHFree(&w->tree);
    BVHFree(&w->reference);
    ArenaFree(&w->mem);
    ds_Free(w->start);
    ds_Free(w->velocity);
    ds_Free(w->hw);
    ds_Free(w->a);
    ds_Free(w->b);
    ds_Free(w->motion);
    ds_Free(w->class);
    ds_Free(w->leaf);
    ds_Free(w->reference_leaf);
    ds_Free(w->rebuilt);
    ds_Free(w->order);
    ds_Free(w->mover);
    ds_Free(w->batch);
    ds_Free(w->aux);
    ds_Free(w->scratch);
    ds_Free(w->stack);
    ds_Free(w->dirty);
    ds_Free(w);
    return failures;
}

/********************************** Entry points **********************************/

#ifdef DS_PERFORMANCE_MEASUREMENT_API

#define WORLD_START_SECONDS     400     /* no run begins later */
#define WORLD_STOP_SECONDS      500     /* no repetition is expected to end later */

/* 1 if a word of file is the beginning of id */
static u32 WorldRunSelected(const struct dsBuffer *file, const char *id)
{
    u64 at = 0;
    while (at < file->size)
    {
        while (at < file->size && file->data[at] <= ' ')
        {
            at += 1;
        }

        u64 k = 0;
        u32 match = (at < file->size);
        while (at < file->size && file->data[at] > ' ')
        {
            if (match && (id[k] == '\0' || id[k] != (char) file->data[at]))
            {
                match = 0;
            }

            k += match;
            at += 1;
        }

        if (match)
        {
            return 1;
        }
    }

    return 0;
}

/* one B record a source: rebuilds, items, split bins and their items by size, groups */
static void WorldBinCountPrint(const struct WorldBinCount *count, const char *id, const f64 seconds)
{
    const char *source[2] = { "units", "top" };
    for (u32 k = 0; k < 2; ++k)
    {
        fprintf(stdout, "B|%s|source=%s|seconds=%.1f|rebuilds=%llu|items=%llu|mismatches=%llu", id, source[k],
            seconds, (unsigned long long) count->rebuilds[k], (unsigned long long) count->items[k],
            (unsigned long long) count->mismatches[k]);
        fprintf(stdout, "|bins=%llu,%llu,%llu,%llu", (unsigned long long) count->bins[k][0],
            (unsigned long long) count->bins[k][1], (unsigned long long) count->bins[k][2],
            (unsigned long long) count->bins[k][3]);
        fprintf(stdout, "|binned=%llu,%llu,%llu,%llu", (unsigned long long) count->binned[k][0],
            (unsigned long long) count->binned[k][1], (unsigned long long) count->binned[k][2],
            (unsigned long long) count->binned[k][3]);
        for (u32 c = 0; c < 2; ++c)
        {
            fprintf(stdout, "|groups_%s=", (c == 0) ? "5_8" : "9_16");
            for (u32 g = 1; g <= 8; ++g)
            {
                fprintf(stdout, "%s%llu", (g == 1) ? "" : ",", (unsigned long long) count->groups[k][c][g]);
            }
        }
        fprintf(stdout, "\n");
    }
    fflush(stdout);
}

/*
Runs the runs bvh_worlds.txt in the working directory selects; without the file: nothing.
With the word count in it, each run once with its bins counted (B records).
*/
void BVHWorldsRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 64*1024);
    const struct dsBuffer file = FileDumpAtCwd(&mem, "bvh_worlds.txt");
    if (file.size == 0)
    {
        fprintf(stdout, "bvh worlds: no bvh_worlds.txt in the working directory, nothing run\n");
        ArenaFree(&mem);
        return;
    }

    const u32 count_bins = WorldRunSelected(&file, "count");
    const u64 ns_start = ds_TimeNs();
    for (u32 r = 0; r < sizeof(world_run) / sizeof(world_run[0]); ++r)
    {
        if (!WorldRunSelected(&file, world_run[r].id))
        {
            continue;
        }

        if (count_bins)
        {
            struct WorldBinCount count = { 0 };
            const u64 ns_begin = ds_TimeNs();
            WorldRunExecute(&count, world_run + r, NULL, 0, 0, 0);
            WorldBinCountPrint(&count, world_run[r].id, (f64) (ds_TimeNs() - ns_begin) / 1.0e9);
            continue;
        }

        if (ds_TimeNs() - ns_start > (u64) WORLD_START_SECONDS * NSEC_PER_SEC)
        {
            fprintf(stdout, "SKIP|%s\n", world_run[r].id);
            continue;
        }

        WorldRunExecute(NULL, world_run + r, NULL, 0, 1, ns_start + (u64) WORLD_STOP_SECONDS * NSEC_PER_SEC);
    }
    ArenaFree(&mem);
}

#endif

/* every world, small, BVHValidate on the tree after every tick and on the reference at every sample */
static struct test_Output BVHWorldsSmokeTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    u32 failures = 0;
    for (u32 r = 0; r < sizeof(world_smoke_run) / sizeof(world_smoke_run[0]); ++r)
    {
        failures += WorldRunExecute(NULL, world_smoke_run + r, NULL, 1, 0, 0);
    }
    TEST_TRUE(failures == 0);

    return output;
}

/* the smoke worlds, rebuilds counted: every split bin explained by its node's slots */
static struct test_Output BVHWorldsBinCountTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct WorldBinCount count = { 0 };
    u32 failures = 0;
    for (u32 r = 0; r < sizeof(world_smoke_run) / sizeof(world_smoke_run[0]); ++r)
    {
        failures += WorldRunExecute(&count, world_smoke_run + r, NULL, 1, 0, 0);
    }
    TEST_TRUE(failures == 0);
    TEST_TRUE(count.mismatches[0] == 0);
    TEST_TRUE(count.mismatches[1] == 0);
    TEST_TRUE(count.bins[0][0] + count.bins[0][1] + count.bins[0][2] + count.bins[0][3] > 0);
    TEST_TRUE(count.bins[1][0] + count.bins[1][1] + count.bins[1][2] + count.bins[1][3] > 0);

    return output;
}

/* creation in order, a chain, inserts and removals, a burst with its rebuilds, a gas, mixed sizes */
static const struct WorldRun world_limits_run[] =
{
    WORLD_FIELD_RUN("W01.limits",   W01GridInit, NULL, 1024, 0, 0, 0.0f, 24, 8),
    WORLD_FIELD_RUN("W02.limits",   W02RopeInit, NULL, 700, 0, 0, 0.0f, 24, 8),
    WORLD_FIELD_RUN("W03.limits",   W03StreamingInit, W03StreamingStep, 2048, 0, 4, 0.0f, 48, 6),
    WORLD_FIELD_RUN("W04.limits",   W04BurstInit, W04BurstStep, 1024, 3, 300, 0.0f, 40, 5),
    WORLD_FIELD_RUN("W08.limits",   W08GasInit, NULL, 1024, 1000, 0, 1.0f, 40, 8),
    WORLD_FIELD_RUN("W20.limits",   W20SpectrumInit, NULL, 1024, 0, 0, 0.1f, 40, 8),
};

/* subtree limit, leaf budget, top limit */
static const u32 world_limits[][3] =
{
    { 4, 1, 4 },
    { 4, 1 << 20, 4 },
    { 512, 1, 512 },
    { 1 << 20, 1 << 20, 1 << 20 },
    { 8, 64, 128 },
    { 128, 256, 8 },
};

/* a few worlds, small, under limits at the ends of their ranges and beyond the tree's size; validated as the smoke test */
static struct test_Output BVHWorldsLimitsTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    u32 failures = 0;
    for (u32 l = 0; l < sizeof(world_limits) / sizeof(world_limits[0]); ++l)
    {
        for (u32 r = 0; r < sizeof(world_limits_run) / sizeof(world_limits_run[0]); ++r)
        {
            failures += WorldRunExecute(NULL, world_limits_run + r, world_limits[l], 1, 0, 0);
        }
    }
    TEST_TRUE(failures == 0);

    return output;
}

static struct test_Output (*bvh_worlds_tests[])(struct test_Environment *) =
{
    BVHWorldsSmokeTest,
    BVHWorldsLimitsTest,
    BVHWorldsBinCountTest,
};

struct suite_Correctness m_bvh_worlds_suite =
{
    .id = "bvh_worlds",
    .unit_test = bvh_worlds_tests,
    .unit_test_count = sizeof(bvh_worlds_tests) / sizeof(bvh_worlds_tests[0]),
};

struct suite_Correctness *bvh_worlds_correctness_suite = &m_bvh_worlds_suite;
