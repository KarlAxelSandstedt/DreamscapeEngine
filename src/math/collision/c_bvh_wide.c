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
