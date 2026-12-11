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

#include "ds_bvh.h"

/* a new node: no parent, no leaves below, every slot empty */
static u32 DBVHNodeAdd(struct BVH *bvh)
{
    const struct slot slot = ds_TPoolAdd(bvh->node);
    if (slot.index == DS_TSLAB_NULL)
    {
        LogString(T_PHYSICS, S_FATAL, "out-of-memory in the proxy tree's node slab");
        FatalCleanupAndExit();
    }

    struct BVHNode *node = bvh->node.buf + slot.index;
    for (u32 s = 0; s < 4; ++s)
    {
        AABBWideClear(&node->box, s);
        node->child[s] = U32_MAX;
    }
    node->parent = U32_MAX;
    node->count = 0;
    node->flags = 0;

    return slot.index;
}

struct BVH BVHAlloc(struct arena *mem, const u32 initial_length, const u32 node_length, const u32 thread_count, const u32 growable)
{
    ds_Assert(!mem || !growable);
    ds_Assert(initial_length > 0 || growable);
    struct BVH bvh = { 0 };
    ds_PoolAlloc(mem, bvh.leaf, initial_length, growable);
    if (!ds_TPoolAlloc(mem, bvh.node, node_length, thread_count))
    {
        LogString(T_PHYSICS, S_FATAL, "out-of-memory in the proxy tree's node slab");
        FatalCleanupAndExit();
    }

    DBVHNodeAdd(&bvh);

    return bvh;
}

u64 BVHAllocMemoryRequirement(const u32 initial_length, const u32 node_length, const u32 thread_count)
{
    const u64 leaf_size = ds_PoolAllocMemoryRequirement(initial_length, sizeof(struct BVHLeaf));
    const u64 node_size = ds_TPoolAllocMemoryRequirement(node_length, sizeof(struct BVHNode), thread_count);
    return leaf_size + node_size;
}

void BVHFree(struct BVH *bvh)
{
    ds_TPoolDealloc(bvh->node);
    ds_PoolDealloc(bvh->leaf);
}

void BVHFlush(struct BVH *bvh)
{
    ds_PoolFlush(bvh->leaf);
    ds_TPoolFlush(bvh->node);
    DBVHNodeAdd(bvh);
}

/* the node's lowest free slot, 4 or more if all four are used */
static ds_ForceInline u32 NodeNextUnallocatedSlot(const struct BVHNode *node)
{
    return Ctz32(~node->flags);
}

/* the slot of the node's parent that holds the node */
static ds_ForceInline u32 NodeSlotInParent(const struct BVHNode *node)
{
    return (node->flags & BVH_PARENT_SLOT_MASK) >> BVH_PARENT_SLOT_SHIFT;
}

/* the slot of the leaf's node that holds the leaf */
static ds_ForceInline u32 LeafSlotInParent(const struct BVHLeaf *leaf)
{
    return (leaf->pool_flags & BVH_PARENT_SLOT_MASK) >> BVH_PARENT_SLOT_SHIFT;
}

/*
The leaf, its box set, is placed below node start; returns leaf. Every box above start holds the leaf's box and
every count above start counts the leaf already.
*/
static ds_ForceInline u32 DBVHInsertAt(struct BVH *bvh, const u32 leaf, const u32 start)
{
    const struct aabb *bbox = &bvh->leaf.buf[leaf].bbox;
    struct BVHNode *nodes = bvh->node.buf;
    u32 path = start;
    u32 at = 0;
    u32 slot = 0;

    do
    {
        at = path;
        struct BVHNode *node = nodes + at;
        node->count += 1;

        if ((slot = NodeNextUnallocatedSlot(node)) < 4)
        {
            node->flags |= (u32) 1 << slot;
            node->child[slot] = BVH_LEAF | leaf;
            AABBWideSet(&node->box, slot, bbox);
            bvh->leaf.buf[leaf].parent = at;
            bvh->leaf.buf[leaf].pool_flags = slot << BVH_PARENT_SLOT_SHIFT;
            return leaf;
        }

        f32 growth[4];
        AABBWideGrowth(growth, &node->box, bbox);
        slot = 0;
        f32 growth_least = growth[0];
        for (u32 s = 1; s < 4; ++s)
        {
            if (growth[s] < growth_least)
            {
                growth_least = growth[s];
                slot = s;
                /* TODO(MSVC): verify branch enforcement in generated assembly */
                ds_ForceBranch();
            }
        }

        path = node->child[slot];

        const struct aabb grown = BboxUnion(AABBWideGet(&node->box, slot), *bbox);
        AABBWideSet(&node->box, slot, &grown);
    }
    while (!(path & BVH_LEAF));

    /* No open slot on path to bottom, expand leaf slot */
    const u32 parent = DBVHNodeAdd(bvh);
    nodes[at].child[slot] = parent;

    nodes[parent].parent = at;
    nodes[parent].count = 2;
    nodes[parent].flags = 0x3 | (slot << BVH_PARENT_SLOT_SHIFT);
    nodes[parent].child[0] = path;
    nodes[parent].child[1] = BVH_LEAF | leaf;
    AABBWideSet(&nodes[parent].box, 0, &bvh->leaf.buf[path & ~BVH_LEAF].bbox);
    AABBWideSet(&nodes[parent].box, 1, bbox);

    bvh->leaf.buf[path & ~BVH_LEAF].parent = parent;
    bvh->leaf.buf[path & ~BVH_LEAF].pool_flags = 0 << BVH_PARENT_SLOT_SHIFT;
    bvh->leaf.buf[leaf].parent = parent;
    bvh->leaf.buf[leaf].pool_flags = 1 << BVH_PARENT_SLOT_SHIFT;

    return leaf;
}

u32 BVHInsert(struct BVH *bvh, const u32 body, const u32 shape, const struct aabb *bbox, const u32 category, const u32 filter, const i32 group)
{
    const struct slot leaf = ds_PoolAdd(bvh->leaf);
    bvh->leaf.buf[leaf.index] = (struct BVHLeaf)
    {
        .bbox = *bbox,
        .parent = U32_MAX,
        .category = category,
        .filter = filter,
        .group = group,
        .shape = shape,
        .body = body,
    };

    /* Root is always allocated and never flagged as a leaf, first iteration safe. */
    return DBVHInsertAt(bvh, leaf.index, BVH_ROOT);
}

/*
Node at, not the root, holds a single child after losing a leaf: the child takes at's slot in at's parent, the
parent holds one leaf less, and at is freed. Returns the parent's index.
*/
static ds_ForceInline u32 DBVHNodeCollapseAndDecrement(struct BVH *bvh, const u32 at)
{
    struct BVHNode *nodes = bvh->node.buf;
    struct BVHNode *node = nodes + at;
    const u32 new_child_slot = NodeSlotInParent(node);
    const u32 old_child_slot = Ctz32(node->flags & BVH_SLOTS_ALLOCATED_MASK);
    const u32 child = node->child[old_child_slot];
    const struct aabb box = AABBWideGet(&node->box, old_child_slot);

    const u32 grandparent = node->parent;
    struct BVHNode *gnode = nodes + grandparent;
    gnode->child[new_child_slot] = child;
    gnode->count -= 1;
    AABBWideSet(&gnode->box, new_child_slot, &box);
    if (child & BVH_LEAF)
    {
        bvh->leaf.buf[child & ~BVH_LEAF].parent = grandparent;
        bvh->leaf.buf[child & ~BVH_LEAF].pool_flags = new_child_slot << BVH_PARENT_SLOT_SHIFT;
    }
    else
    {
        nodes[child].parent = grandparent;
        nodes[child].flags = (nodes[child].flags & ~BVH_PARENT_SLOT_MASK) | (new_child_slot << BVH_PARENT_SLOT_SHIFT);
    }

    ds_Assert(at != BVH_ROOT);
    ds_TPoolRemove(bvh->node, at);

    return grandparent;
}

/*
The box of node at, not the root, goes into its slot in its parent, and the parent holds one leaf less. *above is
the parent; *refit is 0 if the box holds safe. With safe holding the box of the leaf taken out below, the slot
then held that box already and no box above changes.

TODO: Only one caller, consider removing again when api/internals is finished
*/
static ds_ForceInline void DBVHNodeRefitAndDecrement(struct BVH *bvh, u32 *above, u32 *refit, const u32 at, const struct aabb *safe)
{
    struct BVHNode *nodes = bvh->node.buf;
    struct BVHNode *node = nodes + at;
    struct BVHNode *parent = nodes + node->parent;

    const u32 slot_in_parent = NodeSlotInParent(node);
    ds_Assert(parent->child[slot_in_parent] == at);

    const struct aabb box = AABBWideUnion(&node->box);
    AABBWideSet(&parent->box, slot_in_parent, &box);
    parent->count -= 1;

    *refit = !AabbContains(&box, safe);
    *above = node->parent;
}

void BVHRemove(struct BVH *bvh, const u32 leaf)
{
    struct BVHNode *nodes = bvh->node.buf;
    u32 at = bvh->leaf.buf[leaf].parent;
    struct BVHNode *node = nodes + at;

    const u32 slot = LeafSlotInParent(bvh->leaf.buf + leaf);
    ds_Assert(node->child[slot] == (BVH_LEAF | leaf));
    const struct aabb safe = bvh->leaf.buf[leaf].bbox;
    node->child[slot] = U32_MAX;
    node->flags &= ~((u32) 1 << slot);
    node->count -= 1;
    AABBWideClear(&node->box, slot);
    ds_PoolRemove(bvh->leaf, leaf);

    /* if parent is root, we are done. */
    if (at == BVH_ROOT)
    {
        return;
    }

    /* 
     * after removal, only a single slot is being used in parent,
     * so grandparent should inherit its child. 
     */
    ds_Assert(node->count >= 1);
    const u32 used = node->flags & BVH_SLOTS_ALLOCATED_MASK;
    if ((used & (used - 1)) == 0)
    {
        at = DBVHNodeCollapseAndDecrement(bvh, at);
    }

    u32 refit = 1;
    /* every node above holds one leaf less; the boxes are recomputed only until one holds the leaf's box */
    while (at != BVH_ROOT && refit)
    {
        DBVHNodeRefitAndDecrement(bvh, &at, &refit, at, &safe);
    }

    while (at != BVH_ROOT)
    {
        node = nodes + at;
        nodes[node->parent].count -= 1;
        at = node->parent;
    }
}

void BVHReinsertGreedy(struct BVH *bvh, const u32 leaf, const struct aabb *bbox)
{
    struct BVHNode *nodes = bvh->node.buf;
    u32 at = bvh->leaf.buf[leaf].parent;
    struct BVHNode *node = nodes + at;

    const u32 slot = LeafSlotInParent(bvh->leaf.buf + leaf);
    ds_Assert(node->child[slot] == (BVH_LEAF | leaf));
    const struct aabb sweep = BboxUnion(bvh->leaf.buf[leaf].bbox, *bbox);
    bvh->leaf.buf[leaf].bbox = *bbox;

    /* if parent is root, we are done. */
    if (at == BVH_ROOT)
    {
        AABBWideSet(&node->box, slot, bbox);
        return;
    }

    /* the leaf leaves its parent; a parent left with a single slot hands its child to the grandparent */
    node->child[slot] = U32_MAX;
    node->flags &= ~((u32) 1 << slot);
    node->count -= 1;
    AABBWideClear(&node->box, slot);

    ds_Assert(node->count >= 1);
    const u32 used = node->flags & BVH_SLOTS_ALLOCATED_MASK;
    if ((used & (used - 1)) == 0)
    {
        at = DBVHNodeCollapseAndDecrement(bvh, at);
    }

    /*
    up: a node's box is written above; the walk down starts at the first node whose box holds the leaf's old and
    its new box, else the node above holds one leaf less.
    */
    while (at != BVH_ROOT)
    {
        node = nodes + at;
        struct BVHNode *parent = nodes + node->parent;
        const struct aabb box = AABBWideUnion(&node->box);
        AABBWideSet(&parent->box, NodeSlotInParent(node), &box);
        if (AabbContains(&box, &sweep))
        {
            break;
        }

        parent->count -= 1;
        at = node->parent;
    }

    DBVHInsertAt(bvh, leaf, at);
}

static ds_ForceInline ds_Array(u32) BVHQueryInternal(struct arena *mem, const struct BVH *bvh, const struct aabb *bbox, const u32 category, const u32 filter, const i32 group, const u32 body, const struct ds_BitSet *dirty, const u32 filter_on_canonical_body_ordering)
{
    const struct BVHLeaf *leaves = bvh->leaf.buf;
    const struct BVHNode *nodes = bvh->node.buf;

    struct memArray mem_arr = ArenaPushAlignedAll(mem, sizeof(u32), sizeof(u32));
    ds_Array(u32) query =
    {
        .buf = mem_arr.addr,
        .length = 0,
        .base = U32_MAX,
    };

    struct arena *tmp = ArenaPushScratch();
    struct memArray stack_arr = ArenaPushAlignedAll(tmp, sizeof(u32), sizeof(u32));
    u32 *stack = stack_arr.addr;
    u32 sc = 0;

    /* Root is always allocated and never flagged as a leaf */
    u32 at = BVH_ROOT;

    const f32w128 min_x = F32W128Broadcast(bbox->min.x);
    const f32w128 min_y = F32W128Broadcast(bbox->min.y);
    const f32w128 min_z = F32W128Broadcast(bbox->min.z);
    const f32w128 max_x = F32W128Broadcast(bbox->max.x);
    const f32w128 max_y = F32W128Broadcast(bbox->max.y);
    const f32w128 max_z = F32W128Broadcast(bbox->max.z);

    for (;;)
    {
        const struct BVHNode *node = nodes + at;
        if (sc + 3 > stack_arr.len)
        {
            LogString(T_PHYSICS, S_FATAL, "out-of-memory in query stack, increase arena size!");
            FatalCleanupAndExit();
        }

        f32w128 test = F32W128LessEqual(F32W128Load(node->box.min_x), max_x);
        test = F32W128And(test, F32W128LessEqual(min_x, F32W128Load(node->box.max_x)));
        test = F32W128And(test, F32W128LessEqual(F32W128Load(node->box.min_y), max_y));
        test = F32W128And(test, F32W128LessEqual(min_y, F32W128Load(node->box.max_y)));
        test = F32W128And(test, F32W128LessEqual(F32W128Load(node->box.min_z), max_z));
        test = F32W128And(test, F32W128LessEqual(min_z, F32W128Load(node->box.max_z)));
        u32 hit = F32W128SignBitMask(test);

        u32 next = U32_MAX;
        while (hit)
        {
            const u32 slot = Ctz32(hit);
            hit &= hit - 1;

            const u32 child = node->child[slot];
            if (!(child & BVH_LEAF))
            {
                stack[sc] = next;
                sc += (next != U32_MAX);
                next = child;
                continue;
            }

            const struct BVHLeaf *l = leaves + (child & ~BVH_LEAF);
            const u32 accept_filter = (l->group == group && group != 0)
                ? group > 0
                : !(l->category & filter) && !(category & l->filter);
            if (!accept_filter)
            {
                continue;
            }

            const u32 accept_order = !filter_on_canonical_body_ordering
                || body < l->body
                || (body != l->body && !ds_BitSetGet(dirty, l->shape));
            if (!accept_order)
            {
                continue;
            }

            if (query.length == mem_arr.len)
            {
                LogString(T_PHYSICS, S_FATAL, "out-of-memory in query set, increase arena size!");
                FatalCleanupAndExit();
            }

            query.buf[query.length] = l->shape;
            query.length += 1;
        }

        if (next == U32_MAX)
        {
            if (sc == 0)
            {
                break;
            }

            sc -= 1;
            next = stack[sc];
        }

        at = next;
    }

    ArenaPopScratch();

    ArenaPopPacked(mem, (mem_arr.len - query.length)*sizeof(u32));

    return query;
}

ds_Array(u32) BVHQuery(struct arena *mem, const struct BVH *bvh, const struct aabb *bbox, const u32 category, const u32 filter, const i32 group)
{
    return BVHQueryInternal(mem, bvh, bbox, category, filter, group, 0, NULL, 0);
}

ds_Array(u32) DBVHQueryOnGreaterBody(struct arena *mem, const struct BVH *bvh, const struct BVHLeaf *leaf, const struct ds_BitSet *dirty)
{
    return BVHQueryInternal(mem, bvh, &leaf->bbox, leaf->category, leaf->filter, leaf->group, leaf->body, dirty, 1);
}

ds_Array(u32) BVHSubtreesOnWalk(struct arena *mem, struct BVHWalk *walk, const struct BVH *bvh, const u32 subtree_limit, const u32 leaf_rebuild_budget)
{
    ProfZone;

    if (subtree_limit < 4)
    {
        ProfZoneEnd;
        return (ds_Array(u32)) { .buf = NULL, .length = 0, .base = U32_MAX };
    }

    struct memArray mem_arr = ArenaPushAlignedAll(mem, sizeof(u32), sizeof(u32));
    ds_Array(u32) subtrees =
    {
        .buf = mem_arr.addr,
        .length = 0,
        .base = U32_MAX,
    };

    const struct BVHNode *nodes = bvh->node.buf;
    if (nodes[BVH_ROOT].count <= subtree_limit)
    {
        if (mem_arr.len == 0)
        {
            LogString(T_PHYSICS, S_FATAL, "out-of-memory in subtree set, increase arena size!");
            FatalCleanupAndExit();
        }

        subtrees.buf[0] = BVH_ROOT;
        subtrees.length = 1;
        ArenaPopPacked(mem, (mem_arr.len - subtrees.length)*sizeof(u32));

        ProfZoneEnd;
        return subtrees;
    }

    u32 at = BVH_ROOT;
    u32 depth = 0;
    enum BVHMove move = walk->next;
    while (depth < walk->depth)
    {
        const u32 slot = (walk->path >> 2*depth) & 3;
        const u32 child = nodes[at].child[slot];
        if ((child & BVH_LEAF) || nodes[child].count <= subtree_limit)
        {
            move = slot;
            break;
        }

        at = child;
        depth += 1;
    }

    u64 path = walk->path;
    u32 leaves_rebuilt = 0;
    while (1)
    {
        if (move == BVH_UP)
        {
            /* back at the root: the walk stays here, moving up, whatever is left of the budget */
            if (at == BVH_ROOT)
            {
                break;
            }

            move = NodeSlotInParent(nodes + at) + 1;
            at = nodes[at].parent;
            depth -= 1;
            continue;
        }

        const u32 child = nodes[at].child[move];
        if (child & BVH_LEAF)
        {
            move += 1;
            continue;
        }

        if (nodes[child].count <= subtree_limit || depth + 1 == 32)
        {
            /* the budget is met: the walk stays in front of this subtree */
            if (leaves_rebuilt >= leaf_rebuild_budget)
            {
                break;
            }

            if (subtrees.length == mem_arr.len)
            {
                LogString(T_PHYSICS, S_FATAL, "out-of-memory in subtree set, increase arena size!");
                FatalCleanupAndExit();
            }

            subtrees.buf[subtrees.length] = child;
            subtrees.length += 1;
            leaves_rebuilt += nodes[child].count;
            move += 1;
            continue;
        }

        path = (path & ~((u64) 3 << 2*depth)) | ((u64) move << 2*depth);
        at = child;
        depth += 1;
        move = BVH_DOWN_0;
    }

    walk->path = path;
    walk->depth = depth;
    walk->next = move;
    ArenaPopPacked(mem, (mem_arr.len - subtrees.length)*sizeof(u32));

    ProfZoneEnd;
    return subtrees;
}

#define DBVH_REBUILD_BINS  8

struct DBVHRebuildItem
{
    v3  min;
    u32 child;
    v3  max;
    u32 bin;
    u32 count;
};

struct DBVHBin
{
    f32 min[4];
    f32 max[4];
    u32 low;
    u32 high;
    u32 buffer;
    u32 count;
    u32 node;
};

/*
 * Map bin[8] to optimal subtree bins 0,1,2,3
 */
static void DBVHSplitBins(u32 split[8], const struct DBVHBin *bin)
{
    /* rank[b]: bins with leaves before bin b */
    u32 rank[DBVH_REBUILD_BINS];
    u32 item_count = 0;
    for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
    {
        rank[b] = item_count;
        split[b] = U32Min(item_count, 3);
        item_count += (bin[b].count != 0);
    }

    if (item_count <= 4)
    {
        return;
    }

    /* item: a bin with leaves; lane 3 of its box is 0 */
    const f32 lane_3[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    const f32w128 xyz = F32W128LessEqual(F32W128Load(lane_3), F32W128Broadcast(0.0f));
    f32w128 item_min[DBVH_REBUILD_BINS];
    f32w128 item_max[DBVH_REBUILD_BINS];
    f32 item_leaves[DBVH_REBUILD_BINS];
    for (u32 b = 0, i = 0; b < DBVH_REBUILD_BINS; ++b)
    {
        item_min[i] = F32W128And(F32W128Load(bin[b].min), xyz);
        item_max[i] = F32W128And(F32W128Load(bin[b].max), xyz);
        item_leaves[i] = (f32) bin[b].count;
        i += (bin[b].count != 0);
    }

    /* run_cost[i][j]: area x leaves of items i to j - 1 as one segment, of at most run_max items */
    const u32 run_max = item_count - 3;
    f32 run_cost[DBVH_REBUILD_BINS][DBVH_REBUILD_BINS + 1];
    for (u32 i = 0; i < item_count; ++i)
    {
        f32w128 min = F32W128Broadcast(F32_INFINITY);
        f32w128 max = F32W128Broadcast(-F32_INFINITY);
        f32 leaves = 0.0f;
        const u32 j_max = U32Min(i + run_max, item_count);
        for (u32 j = i + 1; j <= j_max; ++j)
        {
            min = F32W128Min(min, item_min[j - 1]);
            max = F32W128Max(max, item_max[j - 1]);
            leaves += item_leaves[j - 1];

            f32 size[4];
            F32W128Store(size, F32W128Sub(max, min));
            run_cost[i][j] = (size[0]*(size[1] + size[2]) + size[1]*size[2])*leaves;
        }
    }

    /* cost_2[j], cut_2[j]: items 0 to j - 1 as two segments at least cost, the second from item cut_2[j] */
    f32 cost_2[DBVH_REBUILD_BINS];
    u32 cut_2[DBVH_REBUILD_BINS];
    for (u32 j = 2; j < item_count - 1; ++j)
    {
        f32 cost_best = F32_INFINITY;
        u32 cut_best = 1;
        for (u32 i = 1; i < j; ++i)
        {
            const f32 cost = run_cost[0][i] + run_cost[i][j];
            if (cost < cost_best)
            {
                cost_best = cost;
                cut_best = i;
            }
        }
        cost_2[j] = cost_best;
        cut_2[j] = cut_best;
    }

    /* cost_3[j], cut_3[j]: items 0 to j - 1 as three segments at least cost, the third from item cut_3[j] */
    f32 cost_3[DBVH_REBUILD_BINS];
    u32 cut_3[DBVH_REBUILD_BINS];
    for (u32 j = 3; j < item_count; ++j)
    {
        f32 cost_best = F32_INFINITY;
        u32 cut_best = 2;
        for (u32 i = 2; i < j; ++i)
        {
            const f32 cost = cost_2[i] + run_cost[i][j];
            if (cost < cost_best)
            {
                cost_best = cost;
                cut_best = i;
            }
        }
        cost_3[j] = cost_best;
        cut_3[j] = cut_best;
    }

    f32 cost_best = F32_INFINITY;
    u32 b3_best = 3;
    for (u32 b3 = 3; b3 < item_count; ++b3)
    {
        const f32 cost = cost_3[b3] + run_cost[b3][item_count];
        if (cost < cost_best)
        {
            cost_best = cost;
            b3_best = b3;
        }
    }
    const u32 b2_best = cut_3[b3_best];
    const u32 b1_best = cut_2[b2_best];

    for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
    {
        split[b] = (u32) (rank[b] >= b1_best) + (u32) (rank[b] >= b2_best) + (u32) (rank[b] >= b3_best);
    }
}

/* node index's slot holds item's child, a leaf or a node; the slot's box is the caller's to set */
static void DBVHNodeSetItem(struct BVH *bvh, const u32 index, const u32 slot, const struct DBVHRebuildItem *item)
{
    struct BVHNode *nodes = bvh->node.buf;
    nodes[index].child[slot] = item->child;
    if (item->child & BVH_LEAF)
    {
        struct BVHLeaf *leaf = bvh->leaf.buf + (item->child & ~BVH_LEAF);
        leaf->parent = index;
        leaf->pool_flags = slot << BVH_PARENT_SLOT_SHIFT;
    }
    else
    {
        struct BVHNode *child = nodes + item->child;
        child->parent = index;
        child->flags = (child->flags & BVH_SLOTS_ALLOCATED_MASK) | (slot << BVH_PARENT_SLOT_SHIFT);
    }
}

/* node index's slots: item[0 .. count) in slots 0 .. count - 1, the others empty; count <= 4 */
static void DBVHNodeSetItems(struct BVH *bvh, const u32 index, const struct DBVHRebuildItem *item, const u32 count)
{
    struct BVHNode *node = bvh->node.buf + index;
    for (u32 s = 0; s < 4; ++s)
    {
        node->child[s] = U32_MAX;
        AABBWideClear(&node->box, s);
    }

    for (u32 s = 0; s < count; ++s)
    {
        const struct aabb box = { .min = item[s].min, .max = item[s].max };
        AABBWideSet(&node->box, s, &box);
        DBVHNodeSetItem(bvh, index, s, item + s);
    }

    node->flags = (node->flags & BVH_PARENT_SLOT_MASK) | (((u32) 1 << count) - 1);
}

/*
The nodes below root rebuilt over the items buffer[0][0 .. line_length); nodes[root].count and the union of its
slot boxes must be those of the items. buffer[1] (line_length items) and bin_stack (line_length + 1 bins) are
scratch. Nodes come from free, then from the pool; the rest of free is removed from the pool.
*/
static void DBVHRebuildFromLine(struct BVH *bvh, struct DBVHRebuildItem *buffer[2], struct DBVHBin *bin_stack, ds_Array(u32) free, const u32 root, const u32 line_length)
{
    struct BVHNode *nodes = bvh->node.buf;

    const struct aabb box = AABBWideUnion(&nodes[root].box);
    bin_stack[0] = (struct DBVHBin)
    {
        .min = { box.min.x, box.min.y, box.min.z, 0.0f },
        .max = { box.max.x, box.max.y, box.max.z, 0.0f },
        .low = 0,
        .high = line_length,
        .buffer = 0,
        .count = nodes[root].count,
        .node = root,
    };

    u32 bin_sc = 1;
    if (line_length <= 4)
    {
        DBVHNodeSetItems(bvh, root, buffer[0], line_length);
        bin_sc = 0;
    }

    while (bin_sc--)
    {
        const struct DBVHBin bin = bin_stack[bin_sc];
        struct DBVHRebuildItem *src = buffer[bin.buffer];
        struct DBVHRebuildItem *dst = buffer[bin.buffer ^ 1];

        u32 axis = 0;
        for (u32 a = 1; a < 3; ++a)
        {
            if (bin.max[axis] - bin.min[axis] < bin.max[a] - bin.min[a])
            {
                axis = a;
            }
        }

        f32 scale = 0.0f;
        if (bin.max[axis] - bin.min[axis] > 0.0f)
        {
            scale = (f32) DBVH_REBUILD_BINS / (bin.max[axis] - bin.min[axis]);
        }

        struct DBVHBin sub_bin[DBVH_REBUILD_BINS];
        u32 sub_items[DBVH_REBUILD_BINS];
        for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
        {
            F32W128Store(sub_bin[b].min, F32W128Broadcast(F32_INFINITY));
            F32W128Store(sub_bin[b].max, F32W128Broadcast(-F32_INFINITY));
            sub_bin[b].count = 0;
            sub_items[b] = 0;
        }

        for (u32 i = bin.low; i < bin.high; ++i)
        {
            const f32 center = 0.5f*(src[i].min.buf[axis] + src[i].max.buf[axis]);
            const f32 bf = ((center - bin.min[axis])*scale);
            const u32 b = U32Min((u32) bf, DBVH_REBUILD_BINS - 1);
            ds_Assert(bf >= 0.0f);

            sub_bin[b].count += src[i].count;
            sub_items[b] += 1;
            F32W128Store(sub_bin[b].min, F32W128Min(F32W128Load(sub_bin[b].min), F32W128Load(src[i].min.buf)));
            F32W128Store(sub_bin[b].max, F32W128Max(F32W128Load(sub_bin[b].max), F32W128Load(src[i].max.buf)));
            //Note: vector code above read .bin through vector op, so ordering here is important for performance
            src[i].bin = b;
        }

        const u32 item_count = bin.high - bin.low;
        u32 force_split = 0;
        for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
        {
            force_split |= (sub_items[b] == item_count);
        }

        if (force_split)
        {
            for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
            {
                F32W128Store(sub_bin[b].min, F32W128Broadcast(F32_INFINITY));
                F32W128Store(sub_bin[b].max, F32W128Broadcast(-F32_INFINITY));
                sub_bin[b].count = 0;
                sub_items[b] = 0;
            }

            u32 at = bin.low;
            for (u32 b = 0; b < 4; ++b)
            {
                const u32 part = item_count/4 + (b < item_count % 4);
                for (u32 i = at; i < at + part; ++i)
                {
                    F32W128Store(sub_bin[b].min, F32W128Min(F32W128Load(sub_bin[b].min), F32W128Load(src[i].min.buf)));
                    F32W128Store(sub_bin[b].max, F32W128Max(F32W128Load(sub_bin[b].max), F32W128Load(src[i].max.buf)));
                    sub_bin[b].count += src[i].count;
                    src[i].bin = b;
                }

                sub_items[b] = part;
                at += part;
            }
        }

        /* i -> { 0, 1, 2, 3 } */
        u32 split[8];
        DBVHSplitBins(split, sub_bin);

        u32 low[4] = { bin.low, bin.low, bin.low, bin.low };
        for (u32 b = 0; b < 8; ++b)
        {
            low[1] += sub_items[b] & ((u32) 0 - (u32) (split[b] < 1));
            low[2] += sub_items[b] & ((u32) 0 - (u32) (split[b] < 2));
            low[3] += sub_items[b] & ((u32) 0 - (u32) (split[b] < 3));
        }
        u32 high[4] = { low[1], low[2], low[3], bin.high };

        struct DBVHBin child[4];
        for (u32 n = 0; n < 4; ++n)
        {
            F32W128Store(child[n].min, F32W128Broadcast(F32_INFINITY));
            F32W128Store(child[n].max, F32W128Broadcast(-F32_INFINITY));
            child[n].count = 0;
        }

        for (u32 b = 0; b < 8; ++b)
        {
            const u32 n = split[b];
            F32W128Store(child[n].min, F32W128Min(F32W128Load(child[n].min), F32W128Load(sub_bin[b].min)));
            F32W128Store(child[n].max, F32W128Max(F32W128Load(child[n].max), F32W128Load(sub_bin[b].max)));
            child[n].count += sub_bin[b].count;
        }

        u32 start[4] = { low[0], low[1], low[2], low[3] };
        for (u32 i = bin.low; i < bin.high; ++i)
        {
            const u32 n = split[src[i].bin];
            dst[ start[n]++ ] = src[i];
        }

        struct BVHNode *node = nodes + bin.node;
        u32 used = 0;
        for (u32 n = 0; n < 4; ++n)
        {
            const u32 part = high[n] - low[n];
            const struct aabb box =
            {
                .min = V3(child[n].min[0], child[n].min[1], child[n].min[2]),
                .max = V3(child[n].max[0], child[n].max[1], child[n].max[2]),
            };
            AABBWideSet(&node->box, n, &box);
            node->child[n] = U32_MAX;

            if (part == 1)
            {
                DBVHNodeSetItem(bvh, bin.node, n, dst + low[n]);
                used |= (u32) 1 << n;
            }
            else if (part > 1)
            {
                u32 index;
                if (free.length)
                {
                    free.length -= 1;
                    index = free.buf[free.length];
                }
                else
                {
                    index = ds_TPoolAdd(bvh->node).index;
                    if (index == DS_TSLAB_NULL)
                    {
                        LogString(T_PHYSICS, S_FATAL, "out-of-memory in the proxy tree's node slab");
                        FatalCleanupAndExit();
                    }
                }

                node->child[n] = index;
                nodes[index].parent = bin.node;
                nodes[index].count = child[n].count;
                nodes[index].flags = n << BVH_PARENT_SLOT_SHIFT;
                used |= (u32) 1 << n;

                if (part > 4)
                {
                    child[n].low = low[n];
                    child[n].high = high[n];
                    child[n].buffer = bin.buffer ^ 1;
                    child[n].node = index;
                    bin_stack[bin_sc] = child[n];
                    bin_sc += 1;
                }
                else
                {
                    DBVHNodeSetItems(bvh, index, dst + low[n], part);
                }
            }
        }
        node->flags = (node->flags & BVH_PARENT_SLOT_MASK) | used;
    }

    while (free.length--)
    {
        ds_TPoolRemove(bvh->node, free.buf[free.length]);
    }
}

void BVHSubtreeRebuild(struct arena *tmp, struct BVH *bvh, const u32 subtree)
{
    const struct BVHLeaf *leaves = bvh->leaf.buf;
    struct BVHNode *nodes = bvh->node.buf;
    const u32 count = nodes[subtree].count;
    if (count == 0)
    {
        return;
    }

    ProfZone;

    ArenaPushRecord(tmp);
    struct DBVHRebuildItem *buffer[2];
    buffer[0] = ArenaPush(tmp, count*sizeof(struct DBVHRebuildItem));
    buffer[1] = ArenaPush(tmp, count*sizeof(struct DBVHRebuildItem));

    u32 *stack = ArenaPush(tmp, count*sizeof(u32));
    u32 *reuse = ArenaPush(tmp, count*sizeof(u32));
    struct DBVHBin *bin_stack = ArenaPush(tmp, (count + 1)*sizeof(struct DBVHBin));
    if (!buffer[0] || !buffer[1] || !stack || !reuse || !bin_stack)
    {
        LogString(T_PHYSICS, S_FATAL, "out-of-memory in subtree rebuild, increase arena size!");
        FatalCleanupAndExit();
    }

    u32 leaf_count = 0;
    u32 reuse_count = 0;
    u32 sc = 0;
    u32 at = subtree;
    while (1)
    {
        u32 allocated = nodes[at].flags & BVH_SLOTS_ALLOCATED_MASK;
        while (allocated)
        {
            const u32 child = nodes[at].child[Ctz32(allocated)];
            allocated &= allocated - 1;
            if (!(child & BVH_LEAF))
            {
                stack[sc] = child;
                sc += 1;
                reuse[reuse_count] = child;
                reuse_count += 1;
                continue;
            }

            const u32 index = child & ~BVH_LEAF;
            buffer[0][leaf_count] = (struct DBVHRebuildItem)
            {
                .min = leaves[index].bbox.min,
                .child = child,
                .max = leaves[index].bbox.max,
                .bin = 0,
                .count = 1,
            };
            leaf_count += 1;
        }

        if (sc == 0)
        {
            break;
        }

        sc -= 1;
        at = stack[sc];
    }
    ds_Assert(leaf_count == count);

    const ds_Array(u32) free = { .buf = reuse, .length = reuse_count, .base = U32_MAX };
    DBVHRebuildFromLine(bvh, buffer, bin_stack, free, subtree, count);

    ArenaPopRecord(tmp);

    ProfZoneEnd;
}

u32 BVHTopRebuild(struct arena *tmp, struct BVH *bvh, const u32 subtree_limit)
{
    const u32 limit = U32Max(subtree_limit, 4);

    const struct BVHNode *nodes = bvh->node.buf;
    if (nodes[BVH_ROOT].count <= limit)
    {
        return 0;
    }

    ProfZone;

    ArenaPushRecord(tmp);
    struct memArray item_arr = ArenaPushAlignedAll(tmp, sizeof(struct DBVHRebuildItem), DEFAULT_MEMORY_ALIGNMENT);
    struct DBVHRebuildItem *buffer[2];
    buffer[0] = item_arr.addr;
    u32 line_length = 0;

    struct arena *scratch = ArenaPushScratch();
    struct memArray free_arr = ArenaPushAlignedAll(scratch, sizeof(u32), sizeof(u32));
    ds_Array(u32) free = { .buf = free_arr.addr, .length = 0, .base = U32_MAX };

    /* the line: every child of at most limit leaves in a node that holds more; such a node is free, but the root */
    u32 at = BVH_ROOT;
    enum BVHMove move = BVH_DOWN_0;
    while (1)
    {
        if (move == BVH_UP)
        {
            if (at == BVH_ROOT)
            {
                break;
            }

            if (free.length == free_arr.len)
            {
                LogString(T_PHYSICS, S_FATAL, "out-of-memory in top rebuild's free nodes, increase thread_scratchsize!");
                FatalCleanupAndExit();
            }

            free.buf[free.length] = at;
            free.length += 1;
            move = NodeSlotInParent(nodes + at) + 1;
            at = nodes[at].parent;
            continue;
        }

        const u32 child = nodes[at].child[move];
        if (child == U32_MAX)
        {
            move += 1;
            continue;
        }

        u32 count = 1;
        if (!(child & BVH_LEAF))
        {
            count = nodes[child].count;
        }

        if (count > limit)
        {
            at = child;
            move = BVH_DOWN_0;
            continue;
        }

        if (line_length == item_arr.len)
        {
            LogString(T_PHYSICS, S_FATAL, "out-of-memory in top rebuild, increase arena size!");
            FatalCleanupAndExit();
        }

        const struct aabb box = AABBWideGet(&nodes[at].box, move);
        buffer[0][line_length] = (struct DBVHRebuildItem)
        {
            .min = box.min,
            .child = child,
            .max = box.max,
            .bin = 0,
            .count = count,
        };
        line_length += 1;
        move += 1;
    }

    ArenaPopPacked(tmp, (item_arr.len - line_length)*sizeof(struct DBVHRebuildItem));
    buffer[1] = ArenaPush(tmp, line_length*sizeof(struct DBVHRebuildItem));
    struct DBVHBin *bin_stack = ArenaPush(tmp, (line_length + 1)*sizeof(struct DBVHBin));
    if (!buffer[1] || !bin_stack)
    {
        LogString(T_PHYSICS, S_FATAL, "out-of-memory in top rebuild, increase arena size!");
        FatalCleanupAndExit();
    }

    DBVHRebuildFromLine(bvh, buffer, bin_stack, free, BVH_ROOT, line_length);

    ArenaPopScratch();
    ArenaPopRecord(tmp);

    ProfZoneEnd;
    return line_length;
}

/*
The tree below BVH_ROOT built over the items buffer[0][0 .. item_count). nodes[BVH_ROOT].count and the union of its
slot boxes must be those of the items; buffer[1] (item_count items) and bin_stack (item_count + 1 bins) are scratch.
Nodes come from the pool.

A node's items are sub-binned by box centre on all three axes. Every axis that separates them (not all in one
sub-bin) is cut into up to four runs by DBVHSplitBins, and the axis whose runs sum to the least area x leaves is
kept. Items no axis separates are cut in four by count, in buffer order.
*/
static void SBVHBuildFromItems(struct BVH *bvh, struct DBVHRebuildItem *buffer[2], struct DBVHBin *bin_stack, const u32 item_count)
{
    struct BVHNode *nodes = bvh->node.buf;

    const struct aabb box = AABBWideUnion(&nodes[BVH_ROOT].box);
    bin_stack[0] = (struct DBVHBin)
    {
        .min = { box.min.x, box.min.y, box.min.z, 0.0f },
        .max = { box.max.x, box.max.y, box.max.z, 0.0f },
        .low = 0,
        .high = item_count,
        .buffer = 0,
        .count = nodes[BVH_ROOT].count,
        .node = BVH_ROOT,
    };

    u32 bin_sc = 1;
    if (item_count <= 4)
    {
        DBVHNodeSetItems(bvh, BVH_ROOT, buffer[0], item_count);
        bin_sc = 0;
    }

    while (bin_sc--)
    {
        const struct DBVHBin bin = bin_stack[bin_sc];
        struct DBVHRebuildItem *src = buffer[bin.buffer];
        struct DBVHRebuildItem *dst = buffer[bin.buffer ^ 1];
        const u32 bin_items = bin.high - bin.low;

        f32 scale[3];
        struct DBVHBin sub_bin[3][DBVH_REBUILD_BINS];
        u32 sub_items[3][DBVH_REBUILD_BINS];
        for (u32 a = 0; a < 3; ++a)
        {
            scale[a] = 0.0f;
            if (bin.max[a] - bin.min[a] > 0.0f)
            {
                scale[a] = (f32) DBVH_REBUILD_BINS / (bin.max[a] - bin.min[a]);
            }

            for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
            {
                F32W128Store(sub_bin[a][b].min, F32W128Broadcast(F32_INFINITY));
                F32W128Store(sub_bin[a][b].max, F32W128Broadcast(-F32_INFINITY));
                sub_bin[a][b].count = 0;
                sub_items[a][b] = 0;
            }
        }

        /* item.bin: the item's sub-bin on axis a in byte a */
        for (u32 i = bin.low; i < bin.high; ++i)
        {
            const f32w128 item_min = F32W128Load(src[i].min.buf);
            const f32w128 item_max = F32W128Load(src[i].max.buf);
            u32 item_bin = 0;
            for (u32 a = 0; a < 3; ++a)
            {
                const f32 center = 0.5f*(src[i].min.buf[a] + src[i].max.buf[a]);
                const f32 bf = ((center - bin.min[a])*scale[a]);
                const u32 b = U32Min((u32) bf, DBVH_REBUILD_BINS - 1);
                ds_Assert(bf >= 0.0f);

                sub_bin[a][b].count += src[i].count;
                sub_items[a][b] += 1;
                F32W128Store(sub_bin[a][b].min, F32W128Min(F32W128Load(sub_bin[a][b].min), item_min));
                F32W128Store(sub_bin[a][b].max, F32W128Max(F32W128Load(sub_bin[a][b].max), item_max));
                item_bin |= b << (8*a);
            }
            src[i].bin = item_bin;
        }

        /* axis 3: no axis separates the items */
        u32 axis = 3;
        u32 split[DBVH_REBUILD_BINS];
        f32 cost_best = F32_INFINITY;
        for (u32 a = 0; a < 3; ++a)
        {
            u32 separated = 1;
            for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
            {
                separated &= (u32) (sub_items[a][b] != bin_items);
            }

            if (!separated)
            {
                continue;
            }

            u32 axis_split[DBVH_REBUILD_BINS];
            DBVHSplitBins(axis_split, sub_bin[a]);

            f32w128 run_min[4];
            f32w128 run_max[4];
            f32 run_leaves[4];
            for (u32 n = 0; n < 4; ++n)
            {
                run_min[n] = F32W128Broadcast(F32_INFINITY);
                run_max[n] = F32W128Broadcast(-F32_INFINITY);
                run_leaves[n] = 0.0f;
            }

            for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
            {
                const u32 n = axis_split[b];
                run_min[n] = F32W128Min(run_min[n], F32W128Load(sub_bin[a][b].min));
                run_max[n] = F32W128Max(run_max[n], F32W128Load(sub_bin[a][b].max));
                run_leaves[n] += (f32) sub_bin[a][b].count;
            }

            /* a cost of Inf or NaN (boxes beyond f32's range) is never the cheapest */
            f32 cost = 0.0f;
            for (u32 n = 0; n < 4; ++n)
            {
                if (run_leaves[n] > 0.0f)
                {
                    f32 size[4];
                    F32W128Store(size, F32W128Sub(run_max[n], run_min[n]));
                    cost += (size[0]*(size[1] + size[2]) + size[1]*size[2])*run_leaves[n];
                }
            }

            if (cost < cost_best)
            {
                cost_best = cost;
                axis = a;
                for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
                {
                    split[b] = axis_split[b];
                }
            }
        }

        if (axis == 3)
        {
            /* four parts by count, as sub-bins 0 to 3 of axis 0 */
            axis = 0;
            for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
            {
                F32W128Store(sub_bin[0][b].min, F32W128Broadcast(F32_INFINITY));
                F32W128Store(sub_bin[0][b].max, F32W128Broadcast(-F32_INFINITY));
                sub_bin[0][b].count = 0;
                sub_items[0][b] = 0;
            }

            u32 at = bin.low;
            for (u32 b = 0; b < 4; ++b)
            {
                const u32 part = bin_items/4 + (b < bin_items % 4);
                struct DBVHBin *quarter = sub_bin[0] + b;
                for (u32 i = at; i < at + part; ++i)
                {
                    const f32w128 item_min = F32W128Load(src[i].min.buf);
                    const f32w128 item_max = F32W128Load(src[i].max.buf);
                    F32W128Store(quarter->min, F32W128Min(F32W128Load(quarter->min), item_min));
                    F32W128Store(quarter->max, F32W128Max(F32W128Load(quarter->max), item_max));
                    quarter->count += src[i].count;
                    src[i].bin = b;
                }

                sub_items[0][b] = part;
                at += part;
            }

            DBVHSplitBins(split, sub_bin[0]);
        }

        u32 low[4] = { bin.low, bin.low, bin.low, bin.low };
        for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
        {
            low[1] += sub_items[axis][b] & ((u32) 0 - (u32) (split[b] < 1));
            low[2] += sub_items[axis][b] & ((u32) 0 - (u32) (split[b] < 2));
            low[3] += sub_items[axis][b] & ((u32) 0 - (u32) (split[b] < 3));
        }
        u32 high[4] = { low[1], low[2], low[3], bin.high };

        struct DBVHBin child[4];
        for (u32 n = 0; n < 4; ++n)
        {
            F32W128Store(child[n].min, F32W128Broadcast(F32_INFINITY));
            F32W128Store(child[n].max, F32W128Broadcast(-F32_INFINITY));
            child[n].count = 0;
        }

        for (u32 b = 0; b < DBVH_REBUILD_BINS; ++b)
        {
            const u32 n = split[b];
            const struct DBVHBin *from = sub_bin[axis] + b;
            F32W128Store(child[n].min, F32W128Min(F32W128Load(child[n].min), F32W128Load(from->min)));
            F32W128Store(child[n].max, F32W128Max(F32W128Load(child[n].max), F32W128Load(from->max)));
            child[n].count += from->count;
        }

        const u32 shift = 8*axis;
        u32 start[4] = { low[0], low[1], low[2], low[3] };
        for (u32 i = bin.low; i < bin.high; ++i)
        {
            const u32 n = split[(src[i].bin >> shift) & 0xff];
            dst[ start[n] ] = src[i];
            start[n] += 1;
        }

        struct BVHNode *node = nodes + bin.node;
        u32 used = 0;
        for (u32 n = 0; n < 4; ++n)
        {
            const u32 part = high[n] - low[n];
            const struct aabb run_box =
            {
                .min = V3(child[n].min[0], child[n].min[1], child[n].min[2]),
                .max = V3(child[n].max[0], child[n].max[1], child[n].max[2]),
            };
            AABBWideSet(&node->box, n, &run_box);
            node->child[n] = U32_MAX;

            if (part == 1)
            {
                DBVHNodeSetItem(bvh, bin.node, n, dst + low[n]);
                used |= (u32) 1 << n;
            }
            else if (part > 1)
            {
                const u32 index = DBVHNodeAdd(bvh);
                node->child[n] = index;
                nodes[index].parent = bin.node;
                nodes[index].count = child[n].count;
                nodes[index].flags = n << BVH_PARENT_SLOT_SHIFT;
                used |= (u32) 1 << n;

                if (part > 4)
                {
                    child[n].low = low[n];
                    child[n].high = high[n];
                    child[n].buffer = bin.buffer ^ 1;
                    child[n].node = index;
                    bin_stack[bin_sc] = child[n];
                    bin_sc += 1;
                }
                else
                {
                    DBVHNodeSetItems(bvh, index, dst + low[n], part);
                }
            }
        }
        node->flags = (node->flags & BVH_PARENT_SLOT_MASK) | used;
    }
}

void MeshConstruct(struct arena *mem, struct mesh *mesh)
{
    ProfZone;

    const u32 count = mesh->tri_count;
    const u32 leaf_length = U32Max(count, 1);
    /* a node other than the root holds two children or more: at most count - 1 nodes */
    const u32 node_length = U32Max(count, 2) - 1;
    const u64 item_size = (u64) count*sizeof(struct DBVHRebuildItem);
    const u64 bin_size = ((u64) count + 1)*sizeof(struct DBVHBin);

    /* built on the heap: the slab of mesh->bvh takes the built tree's node count */
    const u64 built_size = BVHAllocMemoryRequirement(leaf_length, node_length, 1);
    struct arena heap = ArenaAlloc(NULL, built_size + 2*item_size + bin_size + 4*DS_CACHE_LINE);
    if (!heap.stack_ptr)
    {
        LogString(T_SYSTEM, S_FATAL, "out-of-memory in mesh construct");
        FatalCleanupAndExit();
    }

    struct BVH built = BVHAlloc(&heap, leaf_length, node_length, 1, NOT_GROWABLE);
    if (count)
    {
        struct DBVHRebuildItem *buffer[2];
        buffer[0] = ArenaPush(&heap, item_size);
        buffer[1] = ArenaPush(&heap, item_size);
        struct DBVHBin *bin_stack = ArenaPush(&heap, bin_size);

        const u32 *first = mesh->tri[0].buf;
        struct aabb box = BboxTriangle(mesh->v[first[0]], mesh->v[first[1]], mesh->v[first[2]]);
        for (u32 i = 0; i < count; ++i)
        {
            const u32 *v = mesh->tri[i].buf;
            const struct aabb tri_box = BboxTriangle(mesh->v[v[0]], mesh->v[v[1]], mesh->v[v[2]]);
            box = BboxUnion(box, tri_box);

            /* a new pool's adds return 0, 1, 2, ... */
            const struct slot leaf = ds_PoolAdd(built.leaf);
            ds_Assert(leaf.index == i);
            built.leaf.buf[i] = (struct BVHLeaf)
            {
                .bbox = tri_box,
                .parent = U32_MAX,
                .category = 0,
                .filter = 0,
                .group = 0,
                .shape = i,
                .body = U32_MAX,
            };

            buffer[0][i] = (struct DBVHRebuildItem)
            {
                .min = tri_box.min,
                .child = BVH_LEAF | i,
                .max = tri_box.max,
                .bin = 0,
                .count = 1,
            };
        }

        struct BVHNode *root = built.node.buf + BVH_ROOT;
        root->count = count;
        AABBWideSet(&root->box, 0, &box);
        SBVHBuildFromItems(&built, buffer, bin_stack, count);
    }

    struct SS ss = SSAlloc(NULL, BVHSerializeSize(&built));
    if (!ss.buf)
    {
        LogString(T_SYSTEM, S_FATAL, "out-of-memory in mesh construct");
        FatalCleanupAndExit();
    }

    BVHSerialize(&ss, &built);
    SSFlush(&ss);
    const u32 node_count = BVHNodeCount(&built);
    if (BVHTryDeserialize(mem, &ss, &mesh->bvh, node_count, 1, NOT_GROWABLE))
    {
        BVHValidate(&mesh->bvh);
    }
    else
    {
        const u64 size_required = BVHAllocMemoryRequirement(leaf_length, node_count, 1);
        Log(T_SYSTEM, S_ERROR, "Failed to allocate bvh from triangle mesh, minimum size required: %lu", size_required);
    }

    SSDealloc(&ss);
    ArenaFree(&heap);

    ProfZoneEnd;
}

struct aabb MeshBbox(const struct mesh *mesh)
{
	return BboxVertexSet(mesh->v, mesh->v_count);
}

void BVHValidate(const struct BVH *bvh)
{
    const struct BVHLeaf *leaves = bvh->leaf.buf;
    const struct BVHNode *nodes = bvh->node.buf;
    const u32 node_count_max = bvh->node.shared.a_count_max;
    ds_Assert(node_count_max >= 1 && nodes[BVH_ROOT].parent == U32_MAX);

    /* depth first through the links: prev is at's parent on the way down, the child just left on the way up */
    u32 leaf_count = 0;
    u32 node_count = 0;
    u32 prev = U32_MAX;
    u32 at = BVH_ROOT;
    for (u32 step = 0; at != U32_MAX && step < 3*(bvh->leaf.count + node_count_max); ++step)
    {
        if (at & BVH_LEAF)
        {
            const u32 index = at & ~BVH_LEAF;
            ds_Assert(index < bvh->leaf.count_max && ds_PoolSlotAllocated(leaves + index));
            ds_Assert(leaves[index].parent == prev);
            ds_Assert(nodes[prev].child[LeafSlotInParent(leaves + index)] == at);
            leaf_count += 1;
            prev = at;
            at = leaves[index].parent;
            continue;
        }

        ds_Assert(at < node_count_max);
        const struct BVHNode *node = nodes + at;

        /* the slot to look at next: slot 0 on the way down, the one after prev's on the way up */
        u32 slot = 0;
        if (prev == node->parent)
        {
            u32 used = 0;
            u32 count = 0;
            for (u32 s = 0; s < 4; ++s)
            {
                const u32 child = node->child[s];
                const struct aabb box = AABBWideGet(&node->box, s);
                if (child == U32_MAX)
                {
                    ds_Assert(box.min.x == F32_INFINITY && box.min.y == F32_INFINITY && box.min.z == F32_INFINITY);
                    ds_Assert(box.max.x == -F32_INFINITY && box.max.y == -F32_INFINITY && box.max.z == -F32_INFINITY);
                    continue;
                }

                used |= (u32) 1 << s;
                if (child & BVH_LEAF)
                {
                    ds_Assert((child & ~BVH_LEAF) < bvh->leaf.count_max);
                    const struct aabb *leaf_box = &leaves[child & ~BVH_LEAF].bbox;
                    ds_Assert(AabbContains(leaf_box, &box) && AabbContains(&box, leaf_box));
                    count += 1;
                }
                else
                {
                    ds_Assert(child < node_count_max);
                    const struct aabb child_box = AABBWideUnion(&nodes[child].box);
                    ds_Assert(AabbContains(&child_box, &box) && AabbContains(&box, &child_box));
                    count += nodes[child].count;
                }
            }

            /* a node other than the root holds at least two children, and its flags name its slot in its parent */
            ds_Assert((node->flags & BVH_SLOTS_ALLOCATED_MASK) == used && node->count == count);
            ds_Assert(at == BVH_ROOT || (used & (used - 1)) != 0);
            ds_Assert(at == BVH_ROOT || nodes[node->parent].child[NodeSlotInParent(node)] == at);
            node_count += 1;
        }
        else
        {
            while (slot < 4 && node->child[slot] != prev)
            {
                slot += 1;
            }

            ds_Assert(slot < 4);
            slot += 1;
        }

        while (slot < 4 && node->child[slot] == U32_MAX)
        {
            slot += 1;
        }

        prev = at;
        at = node->parent;
        if (slot < 4)
        {
            at = node->child[slot];
        }
    }

    ds_Assert(at == U32_MAX && leaf_count == bvh->leaf.count && node_count <= node_count_max);
}

f32 BVHCost(const struct BVH *bvh)
{
    const struct BVHNode *nodes = bvh->node.buf;
    if (nodes[BVH_ROOT].count == 0)
    {
        return 0.0f;
    }

    const struct aabb root_box = AABBWideUnion(&nodes[BVH_ROOT].box);
    const v3 size = V3Sub(root_box.max, root_box.min);
    f64 cost = 2.0f*(size.x*(size.y + size.z) + size.y*size.z);

    /* depth first through the links in slot order: the sum's order is the tree's, not the node indices' */
    u32 at = BVH_ROOT;
    u32 slot = 0;
    while (1)
    {
        const struct BVHNode *node = nodes + at;

        /* the next child node from slot on; an empty slot holds U32_MAX, which carries BVH_LEAF */
        while (slot < 4 && (node->child[slot] & BVH_LEAF))
        {
            slot += 1;
        }

        if (slot < 4)
        {
            f32 area[4];
            AABBWideArea(area, &node->box);
            cost += area[slot];
            at = node->child[slot];
            slot = 0;
        }
        else if (at != BVH_ROOT)
        {
            slot = NodeSlotInParent(node) + 1;
            at = node->parent;
        }
        else
        {
            break;
        }
    }

    return (f32) cost;
}

f32 BVHCostRelativeBaseline(struct arena *tmp, const struct BVH *bvh)
{
    const u32 count = bvh->leaf.count;
    if (count == 0)
    {
        return 1.0f;
    }

    ProfZone;

    /* a tree of count leaves holds at most count nodes */
    ArenaPushRecord(tmp);
    struct BVH rebuilt = BVHAlloc(tmp, count, count, bvh->node.shared.magazine.thread_count, NOT_GROWABLE);
    for (u32 i = 0; i < bvh->leaf.count_max; ++i)
    {
        const struct BVHLeaf *leaf = bvh->leaf.buf + i;
        if (ds_PoolSlotAllocated(leaf))
        {
            BVHInsert(&rebuilt, leaf->body, leaf->shape, &leaf->bbox, leaf->category, leaf->filter, leaf->group);
        }
    }
    BVHSubtreeRebuild(tmp, &rebuilt, BVH_ROOT);
    const f32 baseline = BVHCost(&rebuilt);
    BVHFree(&rebuilt);
    ArenaPopRecord(tmp);

    f32 relative = 1.0f;
    if (baseline > 0.0f)
    {
        relative = BVHCost(bvh) / baseline;
    }

    ProfZoneEnd;

    return relative;
}

/* the box's queue key: the entry t into its volume (0 if the origin is inside), F32_INFINITY on a miss */
static f32 BVHNodeRayCastParameter(const struct rayAabb *ray, const struct aabb *bbox)
{
    const intv t = AabbRayCastInterval(ray, bbox);
    const f32 t_entry = F32Max(t.low, 0.0f);
    return (t_entry <= t.high)
        ? t_entry
        : F32_INFINITY;
}

struct BVHCastInfo BVHRayCastInit(struct arena *mem, const struct BVH *bvh, const struct ray *ray)
{
    struct BVHCastInfo info =
    {
        .hit = u32f32_inline(U32_MAX, F32_INFINITY),
        .ray = RayAabb(ray),
        .bvh = bvh,
    };

    if (bvh->leaf.count)
    {
        const struct aabb root_box = AABBWideUnion(&bvh->node.buf[BVH_ROOT].box);
        const f32 root_hit_param = BVHNodeRayCastParameter(&info.ray, &root_box);
        if (root_hit_param < F32_INFINITY)
        {
            info.hit_queue = MQAllocAll(mem);
            MQPush(&info.hit_queue, BVH_ROOT, root_hit_param);
        }
    }

    return info;
}

struct BVHCastInfo BVHAabbCastInit(struct arena *mem, const struct BVH *bvh, const struct aabb *box, const v3 translation)
{
    const struct ray ray = { .origin = V3Zero(), .dir = translation };
    struct BVHCastInfo info =
    {
        .hit = u32f32_inline(U32_MAX, F32_INFINITY),
        .ray = RayAabb(&ray),
        .bvh = bvh,
    };

    info.ray.origin = *box;

    if (bvh->leaf.count)
    {
        const struct aabb root_box = AABBWideUnion(&bvh->node.buf[BVH_ROOT].box);
        const f32 root_hit_param = BVHNodeRayCastParameter(&info.ray, &root_box);
        if (root_hit_param < F32_INFINITY)
        {
            info.hit_queue = MQAllocAll(mem);
            MQPush(&info.hit_queue, BVH_ROOT, root_hit_param);
        }
    }

    return info;
}

void BVHCastTestAndPushChildren(struct BVHCastInfo *info, const u32f32 popped_tuple)
{
    const struct BVHNode *node = info->bvh->node.buf + popped_tuple.u;

    f32 low[4];
    f32 high[4];
    AABBWideRayCastInterval(low, high, &info->ray, &node->box);

    /* BVHNodeRayCastParameter of the four slots */
    f32 distance[4];
    const f32w128 t_entry = F32W128Max(F32W128Load(low), F32W128Broadcast(0.0f));
    F32W128Store(distance, t_entry);
    const u32 entered = F32W128SignBitMask(F32W128LessEqual(t_entry, F32W128Load(high)));
    u32 hit = entered & node->flags & BVH_SLOTS_ALLOCATED_MASK;
    while (hit)
    {
        const u32 slot = Ctz32(hit);
        hit &= hit - 1;

        if (distance[slot] < F32_INFINITY)
        {
            MQPush(&info->hit_queue, node->child[slot], distance[slot]);
        }
    }
}

/* a leaf in the stream: bbox, category, filter, group, shape, body; its parent and its slot are set when its node is read */
#define BVH_STREAM_LEAF_SIZE (6*sizeof(f32) + 5*sizeof(u32))

static u64 BVHLeafSerializeSize(const struct BVHLeaf *leaf)
{
    return BVH_STREAM_LEAF_SIZE;
}

static void BVHLeafSerialize(struct SS *ss, const struct BVHLeaf *leaf)
{
    V3Serialize(ss, leaf->bbox.min);
    V3Serialize(ss, leaf->bbox.max);
    SSWriteU32Le(ss, leaf->category);
    SSWriteU32Le(ss, leaf->filter);
    SSWriteI32Le(ss, leaf->group);
    SSWriteU32Le(ss, leaf->shape);
    SSWriteU32Le(ss, leaf->body);
}

static u32 BVHLeafTryDeserialize(struct SS *ss, struct BVHLeaf *leaf)
{
    if (SSBytesLeft(ss) < BVH_STREAM_LEAF_SIZE)
    {
        return 0;
    }

    V3Deserialize(ss, &leaf->bbox.min);
    V3Deserialize(ss, &leaf->bbox.max);
    leaf->category = SSReadU32Le(ss);
    leaf->filter = SSReadU32Le(ss);
    leaf->group = SSReadI32Le(ss);
    leaf->shape = SSReadU32Le(ss);
    leaf->body = SSReadU32Le(ss);
    leaf->parent = U32_MAX;
    return 1;
}

DEFINE_POOL_SERIALIZE(BVHLeaf, BVHLeaf)

/*
A node in the stream: its four boxes, then its four children. A leaf child and an empty slot are written as they
are, a child node as BVH_STREAM_CHILD_NODE: the nodes come depth first (BVHSerializeNodes), which tells the read
which node it is. Parent, count and flags are set by the read.
*/
#define BVH_STREAM_NODE_SIZE     (24*sizeof(f32) + 4*sizeof(u32))
#define BVH_STREAM_CHILD_NODE    ((u32) 0)

static void BVHNodeSerialize(struct SS *ss, const struct BVHNode *node)
{
    SSWriteF32LeN(ss, node->box.min_x, 4);
    SSWriteF32LeN(ss, node->box.min_y, 4);
    SSWriteF32LeN(ss, node->box.min_z, 4);
    SSWriteF32LeN(ss, node->box.max_x, 4);
    SSWriteF32LeN(ss, node->box.max_y, 4);
    SSWriteF32LeN(ss, node->box.max_z, 4);
    for (u32 slot = 0; slot < 4; ++slot)
    {
        u32 child = BVH_STREAM_CHILD_NODE;
        if (node->child[slot] & BVH_LEAF)
        {
            child = node->child[slot];
        }

        SSWriteU32Le(ss, child);
    }
}

/* ss holds BVH_STREAM_NODE_SIZE bytes */
static void BVHNodeDeserialize(struct SS *ss, struct BVHNode *node)
{
    SSReadF32LeN(ss, node->box.min_x, 4);
    SSReadF32LeN(ss, node->box.min_y, 4);
    SSReadF32LeN(ss, node->box.min_z, 4);
    SSReadF32LeN(ss, node->box.max_x, 4);
    SSReadF32LeN(ss, node->box.max_y, 4);
    SSReadF32LeN(ss, node->box.max_z, 4);
    SSReadU32LeN(ss, node->child, 4);
}

/*
The nodes depth first from the root, a node before its children, slots in order: the order is the tree's, not the
node indices'. Returns their count; ss == NULL: nothing is written.
*/
static u32 BVHSerializeNodes(struct SS *ss, const struct BVH *bvh)
{
    const struct BVHNode *nodes = bvh->node.buf;
    u32 node_count = 0;
    u32 at = BVH_ROOT;
    u32 slot = 0;
    while (1)
    {
        const struct BVHNode *node = nodes + at;

        /* slot 0: the node is entered from its parent */
        if (slot == 0)
        {
            node_count += 1;
        }

        if (slot == 0 && ss)
        {
            BVHNodeSerialize(ss, node);
        }

        /* the next child node from slot on; an empty slot holds U32_MAX, which carries BVH_LEAF */
        while (slot < 4 && (node->child[slot] & BVH_LEAF))
        {
            slot += 1;
        }

        if (slot < 4)
        {
            at = node->child[slot];
            slot = 0;
        }
        else if (at != BVH_ROOT)
        {
            slot = NodeSlotInParent(node) + 1;
            at = node->parent;
        }
        else
        {
            break;
        }
    }

    return node_count;
}

u32 BVHNodeCount(const struct BVH *bvh)
{
    return BVHSerializeNodes(NULL, bvh);
}

u64 BVHSerializeSize(const struct BVH *bvh)
{
    const u64 node_count = BVHSerializeNodes(NULL, bvh);
    return BVHLeafPoolSerializeSize(&bvh->leaf) + sizeof(u32) + node_count*BVH_STREAM_NODE_SIZE;
}

void BVHSerialize(struct SS *ss, const struct BVH *bvh)
{
    ds_Assert(BVHSerializeSize(bvh) <= SSBytesLeft(ss));

    BVHLeafPoolSerialize(ss, &bvh->leaf);
    SSWriteU32Le(ss, BVHSerializeNodes(NULL, bvh));
    BVHSerializeNodes(ss, bvh);
}

u32 BVHTryDeserialize(struct arena *mem, struct SS *ss, struct BVH *bvh, const u32 node_length, const u32 thread_count, const u32 growable)
{
    ds_Assert(!mem || !growable);
    const u64 bit_index = ss->bit_index;
    const u64 mem_left = (mem) ? mem->mem_left : 0;
    *bvh = (struct BVH) { 0 };
    if (!BVHLeafPoolTryDeserialize(mem, ss, &bvh->leaf, growable))
    {
        goto failure;
    }

    u32 node_count = 0;
    if (SSBytesLeft(ss) >= sizeof(u32))
    {
        node_count = SSReadU32Le(ss);
    }

    if (node_count == 0
        || node_count > node_length
        || SSBytesLeft(ss) < (u64) node_count*BVH_STREAM_NODE_SIZE
        || !ds_TPoolAlloc(mem, bvh->node, node_length, thread_count))
    {
        goto failure;
    }

    /* depth first as written: at is the node whose slots are linked from slot on */
    struct BVHLeaf *leaves = bvh->leaf.buf;
    u32 leaves_linked = 0;
    u32 nodes_read = 1;
    u32 slot = 0;
    u32 at = DBVHNodeAdd(bvh);
    ds_Assert(at == BVH_ROOT);
    struct BVHNode *nodes = bvh->node.buf;
    BVHNodeDeserialize(ss, nodes + at);
    while (1)
    {
        struct BVHNode *node = nodes + at;
        if (slot == 4)
        {
            if (at == BVH_ROOT)
            {
                break;
            }

            /* a node other than the root holds at least two children */
            const u32 used = node->flags & BVH_SLOTS_ALLOCATED_MASK;
            if ((used & (used - 1)) == 0)
            {
                goto failure;
            }

            nodes[node->parent].count += node->count;
            slot = NodeSlotInParent(node) + 1;
            at = node->parent;
            continue;
        }

        const u32 child = node->child[slot];
        if (child == U32_MAX)
        {
            AABBWideClear(&node->box, slot);
            slot += 1;
            continue;
        }

        node->flags |= (u32) 1 << slot;
        if (child & BVH_LEAF)
        {
            /* an allocated leaf that no slot before this one holds */
            const u32 index = child & ~BVH_LEAF;
            const u32 allocated = (index < bvh->leaf.count_max && ds_PoolSlotAllocated(leaves + index));
            if (!allocated || leaves[index].parent != U32_MAX)
            {
                goto failure;
            }

            leaves[index].parent = at;
            leaves[index].pool_flags = slot << BVH_PARENT_SLOT_SHIFT;
            leaves_linked += 1;
            node->count += 1;
            slot += 1;
            continue;
        }

        if (child != BVH_STREAM_CHILD_NODE || nodes_read == node_count)
        {
            goto failure;
        }

        const u32 added = DBVHNodeAdd(bvh);
        BVHNodeDeserialize(ss, nodes + added);
        nodes_read += 1;
        nodes[added].parent = at;
        nodes[added].flags = slot << BVH_PARENT_SLOT_SHIFT;
        node->child[slot] = added;
        at = added;
        slot = 0;
    }

    if (nodes_read != node_count || leaves_linked != bvh->leaf.count)
    {
        goto failure;
    }

    return 1;

failure:
    if (mem)
    {
        ArenaPopPacked(mem, mem_left - mem->mem_left);
    }
    else
    {
        ds_TPoolDealloc(bvh->node);
        ds_PoolDealloc(bvh->leaf);
    }
    *bvh = (struct BVH) { 0 };
    ss->bit_index = bit_index;
    return 0;
}
