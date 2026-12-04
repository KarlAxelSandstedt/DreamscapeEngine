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

#include "ds_collision.h"

/* a new node: no parent, no leaves below, every slot empty */
static u32 DBVHWideNodeAdd(struct DBVHWide *bvh)
{
    const struct slot slot = ds_CPoolPush(bvh->node);
    struct DBVHWideNode *node = bvh->node.buf + slot.index;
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

struct DBVHWide DBVHWideAlloc(struct arena *mem, const u32 initial_length, const u32 subtree_limit, const u32 growable)
{
    ds_Assert(!mem || !growable);
    ds_Assert(subtree_limit > 0);
    ds_Assert(initial_length > 0 || growable);
    struct DBVHWide bvh =
    {
        .subtree_limit = subtree_limit,
    };
    ds_PoolAlloc(mem, bvh.leaf, initial_length, growable);
    ds_CPoolAlloc(mem, bvh.node, initial_length, growable);
    DBVHWideNodeAdd(&bvh);

    return bvh;
}

void DBVHWideFree(struct DBVHWide *bvh)
{
    ds_CPoolDealloc(bvh->node);
    ds_PoolDealloc(bvh->leaf);
}

void DBVHWideFlush(struct DBVHWide *bvh)
{
    ds_PoolFlush(bvh->leaf);
    ds_CPoolFlush(bvh->node);
    DBVHWideNodeAdd(bvh);
}

/* the node's lowest free slot, 4 or more if all four are used */
static ds_ForceInline u32 NodeNextUnallocatedSlot(const struct DBVHWideNode *node)
{
    return Ctz32(~node->flags);
}

/* the slot of the node's parent that holds the node */
static ds_ForceInline u32 NodeSlotInParent(const struct DBVHWideNode *node)
{
    return (node->flags & DBVH_WIDE_PARENT_SLOT_MASK) >> DBVH_WIDE_PARENT_SLOT_SHIFT;
}

/* the slot of the leaf's node that holds the leaf */
static ds_ForceInline u32 LeafSlotInParent(const struct DBVHWideLeaf *leaf)
{
    return (leaf->flags & DBVH_WIDE_PARENT_SLOT_MASK) >> DBVH_WIDE_PARENT_SLOT_SHIFT;
}

/*
The leaf, its box set, is placed below node start; returns leaf. Every box above start holds the leaf's box and
every count above start counts the leaf already.
*/
static ds_ForceInline u32 DBVHWideInsertAt(struct DBVHWide *bvh, const u32 leaf, const u32 start)
{
    const struct aabb *bbox = &bvh->leaf.buf[leaf].bbox;
    struct DBVHWideNode *nodes = bvh->node.buf;
    u32 path = start;
    u32 at = 0;
    u32 slot = 0;

    do
    {
        at = path;
        struct DBVHWideNode *node = nodes + at;
        node->count += 1;

        if ((slot = NodeNextUnallocatedSlot(node)) < 4)
        {
            node->flags |= (u32) 1 << slot;
            node->child[slot] = DBVH_WIDE_LEAF | leaf;
            AABBWideSet(&node->box, slot, bbox);
            bvh->leaf.buf[leaf].parent = at;
            bvh->leaf.buf[leaf].flags = slot << DBVH_WIDE_PARENT_SLOT_SHIFT;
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
    while (!(path & DBVH_WIDE_LEAF));

    /* No open slot on path to bottom, expand leaf slot */
    const u32 parent = DBVHWideNodeAdd(bvh);
    nodes = bvh->node.buf;
    nodes[at].child[slot] = parent;

    nodes[parent].parent = at;
    nodes[parent].count = 2;
    nodes[parent].flags = 0x3 | (slot << DBVH_WIDE_PARENT_SLOT_SHIFT);
    nodes[parent].child[0] = path;
    nodes[parent].child[1] = DBVH_WIDE_LEAF | leaf;
    AABBWideSet(&nodes[parent].box, 0, &bvh->leaf.buf[path & ~DBVH_WIDE_LEAF].bbox);
    AABBWideSet(&nodes[parent].box, 1, bbox);

    bvh->leaf.buf[path & ~DBVH_WIDE_LEAF].parent = parent;
    bvh->leaf.buf[path & ~DBVH_WIDE_LEAF].flags = 0 << DBVH_WIDE_PARENT_SLOT_SHIFT;
    bvh->leaf.buf[leaf].parent = parent;
    bvh->leaf.buf[leaf].flags = 1 << DBVH_WIDE_PARENT_SLOT_SHIFT;

    return leaf;
}

u32 DBVHWideInsert(struct DBVHWide *bvh, const u32 body, const u32 shape, const u32 category, const i32 group, const struct aabb *bbox)
{
    const struct slot leaf = ds_PoolAdd(bvh->leaf);
    bvh->leaf.buf[leaf.index] = (struct DBVHWideLeaf)
    {
        .pool_flags = body,
        .bbox = *bbox,
        .parent = U32_MAX,
        .category = category,
        .group = group,
        .shape = shape,
    };

    /* Root is always allocated and never flagged as a leaf, first iteration safe. */
    return DBVHWideInsertAt(bvh, leaf.index, DBVH_WIDE_ROOT);
}

/* free node index, which nothing links to any more: the pool's last node moves into its place, its links follow it */
static void DBVHWideNodeRemove(struct DBVHWide *bvh, const u32 index)
{
    ds_Assert(index != DBVH_WIDE_ROOT);
    const u32 last = bvh->node.count - 1;
    ds_CPoolRemoveAndSwap(bvh->node, index);
    if (index == last)
    {
        return;
    }

    struct DBVHWideNode *nodes = bvh->node.buf;
    struct DBVHWideNode *moved = nodes + index;
    struct DBVHWideNode *parent = nodes + moved->parent;
    const u32 slot = NodeSlotInParent(moved);
    ds_Assert(parent->child[slot] == last);
    parent->child[slot] = index;

    for (u32 s = 0; s < 4; ++s)
    {
        const u32 child = moved->child[s];
        if (child == U32_MAX)
        {
            continue;
        }

        if (child & DBVH_WIDE_LEAF)
        {
            bvh->leaf.buf[child & ~DBVH_WIDE_LEAF].parent = index;
        }
        else
        {
            nodes[child].parent = index;
        }
    }
}

/*
Node at, not the root, holds a single child after losing a leaf: the child takes at's slot in at's parent, the
parent holds one leaf less, and at is freed. Returns the parent's index, which the free may have changed.
*/
static ds_ForceInline u32 DBVHWideNodeCollapseAndDecrement(struct DBVHWide *bvh, const u32 at)
{
    struct DBVHWideNode *nodes = bvh->node.buf;
    struct DBVHWideNode *node = nodes + at;
    const u32 new_child_slot = NodeSlotInParent(node);
    const u32 old_child_slot = Ctz32(node->flags & DBVH_WIDE_SLOTS_ALLOCATED);
    const u32 child = node->child[old_child_slot];
    const struct aabb box = AABBWideGet(&node->box, old_child_slot);

    const u32 grandparent = node->parent;
    struct DBVHWideNode *gnode = nodes + grandparent;
    gnode->child[new_child_slot] = child;
    gnode->count -= 1;
    AABBWideSet(&gnode->box, new_child_slot, &box);
    if (child & DBVH_WIDE_LEAF)
    {
        bvh->leaf.buf[child & ~DBVH_WIDE_LEAF].parent = grandparent;
        bvh->leaf.buf[child & ~DBVH_WIDE_LEAF].flags = new_child_slot << DBVH_WIDE_PARENT_SLOT_SHIFT;
    }
    else
    {
        nodes[child].parent = grandparent;
        nodes[child].flags = (nodes[child].flags & ~DBVH_WIDE_PARENT_SLOT_MASK) | (new_child_slot << DBVH_WIDE_PARENT_SLOT_SHIFT);
    }

    /* freeing at moves the pool's last node into its index: if that is the grandparent, it is at now */
    const u32 moved = bvh->node.count - 1;
    DBVHWideNodeRemove(bvh, at);
    if (grandparent == moved)
    {
        return at;
    }

    return grandparent;
}

/*
The box of node at, not the root, goes into its slot in its parent, and the parent holds one leaf less. *above is
the parent; *refit is 0 if the box holds safe. With safe holding the box of the leaf taken out below, the slot
then held that box already and no box above changes.

TODO: Only one caller, consider removing again when api/internals is finished
*/
static ds_ForceInline void DBVHWideNodeRefitAndDecrement(struct DBVHWide *bvh, u32 *above, u32 *refit, const u32 at, const struct aabb *safe)
{
    struct DBVHWideNode *nodes = bvh->node.buf;
    struct DBVHWideNode *node = nodes + at;
    struct DBVHWideNode *parent = nodes + node->parent;

    const u32 slot_in_parent = NodeSlotInParent(node);
    ds_Assert(parent->child[slot_in_parent] == at);

    const struct aabb box = AABBWideUnion(&node->box);
    AABBWideSet(&parent->box, slot_in_parent, &box);
    parent->count -= 1;

    *refit = !AabbContains(&box, safe);
    *above = node->parent;
}

void DBVHWideRemove(struct DBVHWide *bvh, const u32 leaf)
{
    struct DBVHWideNode *nodes = bvh->node.buf;
    u32 at = bvh->leaf.buf[leaf].parent;
    struct DBVHWideNode *node = nodes + at;

    const u32 slot = LeafSlotInParent(bvh->leaf.buf + leaf);
    ds_Assert(node->child[slot] == (DBVH_WIDE_LEAF | leaf));
    const struct aabb safe = bvh->leaf.buf[leaf].bbox;
    node->child[slot] = U32_MAX;
    node->flags &= ~((u32) 1 << slot);
    node->count -= 1;
    AABBWideClear(&node->box, slot);
    ds_PoolRemove(bvh->leaf, leaf);

    /* if parent is root, we are done. */
    if (at == DBVH_WIDE_ROOT)
    {
        return;
    }

    /* 
     * after removal, only a single slot is being used in parent,
     * so grandparent should inherit its child. 
     */
    ds_Assert(node->count >= 1);
    const u32 used = node->flags & DBVH_WIDE_SLOTS_ALLOCATED;
    if ((used & (used - 1)) == 0)
    {
        at = DBVHWideNodeCollapseAndDecrement(bvh, at);
    }

    u32 refit = 1;
    /* every node above holds one leaf less; the boxes are recomputed only until one holds the leaf's box */
    while (at != DBVH_WIDE_ROOT && refit)
    {
        DBVHWideNodeRefitAndDecrement(bvh, &at, &refit, at, &safe);
    }

    while (at != DBVH_WIDE_ROOT)
    {
        node = nodes + at;
        nodes[node->parent].count -= 1;
        at = node->parent;
    }
}

void DBVHWideReinsertGreedy(struct DBVHWide *bvh, const u32 leaf, const struct aabb *bbox)
{
    struct DBVHWideNode *nodes = bvh->node.buf;
    u32 at = bvh->leaf.buf[leaf].parent;
    struct DBVHWideNode *node = nodes + at;

    const u32 slot = LeafSlotInParent(bvh->leaf.buf + leaf);
    ds_Assert(node->child[slot] == (DBVH_WIDE_LEAF | leaf));
    const struct aabb sweep = BboxUnion(bvh->leaf.buf[leaf].bbox, *bbox);
    bvh->leaf.buf[leaf].bbox = *bbox;

    /* if parent is root, we are done. */
    if (at == DBVH_WIDE_ROOT)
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
    const u32 used = node->flags & DBVH_WIDE_SLOTS_ALLOCATED;
    if ((used & (used - 1)) == 0)
    {
        at = DBVHWideNodeCollapseAndDecrement(bvh, at);
    }

    /*
    up: a node's box is written above; the walk down starts at the first node whose box holds the leaf's old and
    its new box, else the node above holds one leaf less.
    */
    while (at != DBVH_WIDE_ROOT)
    {
        node = nodes + at;
        struct DBVHWideNode *parent = nodes + node->parent;
        const struct aabb box = AABBWideUnion(&node->box);
        AABBWideSet(&parent->box, NodeSlotInParent(node), &box);
        if (AabbContains(&box, &sweep))
        {
            break;
        }

        parent->count -= 1;
        at = node->parent;
    }

    DBVHWideInsertAt(bvh, leaf, at);
}

ds_Array(u32) DBVHWideQuery(struct arena *mem, const struct DBVHWide *bvh, const struct aabb *bbox, const u32 filter, const i32 group)
{
    const struct DBVHWideLeaf *leaves = bvh->leaf.buf;
    const struct DBVHWideNode *nodes = bvh->node.buf;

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
    u32 at = DBVH_WIDE_ROOT;

    const f32w128 min_x = F32W128Broadcast(bbox->min.x);
    const f32w128 min_y = F32W128Broadcast(bbox->min.y);
    const f32w128 min_z = F32W128Broadcast(bbox->min.z);
    const f32w128 max_x = F32W128Broadcast(bbox->max.x);
    const f32w128 max_y = F32W128Broadcast(bbox->max.y);
    const f32w128 max_z = F32W128Broadcast(bbox->max.z);

    for (;;)
    {
        const struct DBVHWideNode *node = nodes + at;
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
            if (!(child & DBVH_WIDE_LEAF))
            {
                stack[sc] = next;
                sc += (next != U32_MAX);
                next = child;
                continue;
            }

            const struct DBVHWideLeaf *l = leaves + (child & ~DBVH_WIDE_LEAF);
            const u32 accept = (l->group == group && group != 0)
                ? group > 0
                : !(l->category & filter);
            if (!accept)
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

ds_Array(u32) DBVHWideQueryOnGreaterBody(struct arena *mem, const struct DBVHWide *bvh, const struct DBVHWideLeaf *leaf, const struct ds_BitSet *dirty, const u32 filter)
{
    const struct DBVHWideLeaf *leaves = bvh->leaf.buf;
    const struct DBVHWideNode *nodes = bvh->node.buf;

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
    u32 at = DBVH_WIDE_ROOT;

    const f32w128 min_x = F32W128Broadcast(leaf->bbox.min.x);
    const f32w128 min_y = F32W128Broadcast(leaf->bbox.min.y);
    const f32w128 min_z = F32W128Broadcast(leaf->bbox.min.z);
    const f32w128 max_x = F32W128Broadcast(leaf->bbox.max.x);
    const f32w128 max_y = F32W128Broadcast(leaf->bbox.max.y);
    const f32w128 max_z = F32W128Broadcast(leaf->bbox.max.z);

    const u32 body = leaf->pool_flags;
    const i32 group = leaf->group;
    for (;;)
    {
        const struct DBVHWideNode *node = nodes + at;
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
            if (!(child & DBVH_WIDE_LEAF))
            {
                stack[sc] = next;
                sc += (next != U32_MAX);
                next = child;
                continue;
            }

            const struct DBVHWideLeaf *l = leaves + (child & ~DBVH_WIDE_LEAF);
            const u32 accept = (l->group == group && group != 0)
                ? group > 0
                : !(l->category & filter);
            if (!accept)
            {
                continue;
            }

            const u32 reported = body < l->pool_flags || (body != l->pool_flags && !ds_BitSetGet(dirty, l->shape));
            if (!reported)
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

void DBVHWideValidate(const struct DBVHWide *bvh)
{
    const struct DBVHWideLeaf *leaves = bvh->leaf.buf;
    const struct DBVHWideNode *nodes = bvh->node.buf;
    ds_Assert(bvh->node.count >= 1 && nodes[DBVH_WIDE_ROOT].parent == U32_MAX);

    /* depth first through the links: prev is at's parent on the way down, the child just left on the way up */
    u32 leaf_count = 0;
    u32 node_count = 0;
    u32 prev = U32_MAX;
    u32 at = DBVH_WIDE_ROOT;
    for (u32 step = 0; at != U32_MAX && step < 3*(bvh->leaf.count + bvh->node.count); ++step)
    {
        if (at & DBVH_WIDE_LEAF)
        {
            const u32 index = at & ~DBVH_WIDE_LEAF;
            ds_Assert(index < bvh->leaf.count_max && ds_PoolSlotAllocated(leaves + index));
            ds_Assert(leaves[index].parent == prev);
            ds_Assert(nodes[prev].child[LeafSlotInParent(leaves + index)] == at);
            leaf_count += 1;
            prev = at;
            at = leaves[index].parent;
            continue;
        }

        ds_Assert(at < bvh->node.count);
        const struct DBVHWideNode *node = nodes + at;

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
                if (child & DBVH_WIDE_LEAF)
                {
                    ds_Assert((child & ~DBVH_WIDE_LEAF) < bvh->leaf.count_max);
                    const struct aabb *leaf_box = &leaves[child & ~DBVH_WIDE_LEAF].bbox;
                    ds_Assert(AabbContains(leaf_box, &box) && AabbContains(&box, leaf_box));
                    count += 1;
                }
                else
                {
                    ds_Assert(child < bvh->node.count);
                    const struct aabb child_box = AABBWideUnion(&nodes[child].box);
                    ds_Assert(AabbContains(&child_box, &box) && AabbContains(&box, &child_box));
                    count += nodes[child].count;
                }
            }

            /* a node other than the root holds at least two children, and its flags name its slot in its parent */
            ds_Assert((node->flags & DBVH_WIDE_SLOTS_ALLOCATED) == used && node->count == count);
            ds_Assert(at == DBVH_WIDE_ROOT || (used & (used - 1)) != 0);
            ds_Assert(at == DBVH_WIDE_ROOT || nodes[node->parent].child[NodeSlotInParent(node)] == at);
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

    ds_Assert(at == U32_MAX && leaf_count == bvh->leaf.count && node_count == bvh->node.count);
}
