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
    bvh.root = DBVHWideNodeAdd(&bvh);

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
    bvh->root = DBVHWideNodeAdd(bvh);
}

void DBVHWideValidate(const struct DBVHWide *bvh)
{
    const struct DBVHWideLeaf *leaves = bvh->leaf.buf;
    const struct DBVHWideNode *nodes = bvh->node.buf;
    ds_Assert(bvh->root < bvh->node.count && nodes[bvh->root].parent == U32_MAX);

    /* depth first through the links: prev is at's parent on the way down, the child just left on the way up */
    u32 leaf_count = 0;
    u32 node_count = 0;
    u32 prev = U32_MAX;
    u32 at = bvh->root;
    for (u32 step = 0; at != U32_MAX && step < 3*(bvh->leaf.count + bvh->node.count); ++step)
    {
        if (at & DBVH_WIDE_LEAF)
        {
            const u32 index = at & ~DBVH_WIDE_LEAF;
            ds_Assert(index < bvh->leaf.count_max && ds_PoolSlotAllocated(leaves + index));
            ds_Assert(leaves[index].parent == prev);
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

            /* a node other than the root holds at least two children */
            ds_Assert(node->flags == used && node->count == count);
            ds_Assert(at == bvh->root || (used & (used - 1)) != 0);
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

/* the lowest free slot of a node's flags, 4 if all four are used */
static ds_ForceInline u32 GetUnallocatedSlot(const u32 flags)
{
    return Ctz32(~flags);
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

    
    struct DBVHWideNode *nodes = bvh->node.buf;
    u32 path = bvh->root;
    u32 at = 0;
    u32 slot = 0;

    /* Root is always allocated is never flagged as a leaf, first iteration safe. */
    do
    {
        at = path;
        struct DBVHWideNode *node = nodes + at;
        node->count += 1;

        if ((slot = GetUnallocatedSlot(node->flags)) < 4)
        {
            node->flags |= (u32) 1 << slot;
            node->child[slot] = DBVH_WIDE_LEAF | leaf.index;
            AABBWideSet(&node->box, slot, bbox);
            bvh->leaf.buf[leaf.index].parent = at;
            return leaf.index;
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
    nodes[parent].flags = 0x3;
    nodes[parent].child[0] = path;
    nodes[parent].child[1] = DBVH_WIDE_LEAF | leaf.index;
    AABBWideSet(&nodes[parent].box, 0, &bvh->leaf.buf[path & ~DBVH_WIDE_LEAF].bbox);
    AABBWideSet(&nodes[parent].box, 1, bbox);

    bvh->leaf.buf[path & ~DBVH_WIDE_LEAF].parent = parent;
    bvh->leaf.buf[leaf.index].parent = parent;

    return leaf.index;
}
