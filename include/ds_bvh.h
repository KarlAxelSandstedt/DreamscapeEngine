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

/*
ds_bvh.h
========
DBVHWide. Included by ds_collision.h. Source: src/math/collision/ds_bvh.c.
*/

#ifndef __DS_BVH_H__
#define __DS_BVH_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "ds_base.h"
#include "ds_math.h"
#include "ds_bitset.h"

struct DBVHWideLeaf
{
    u32         pool_flags;
    struct aabb bbox;
    u32         parent;
    u32         category;
    i32         group;
    u32         shape;
    u32         flags;
};
DEFINE_POOL(DBVHWideLeaf);

#define DBVH_WIDE_ROOT              0
#define DBVH_WIDE_LEAF_MAX_COUNT    ((u32) 1 << 31)
#define DBVH_WIDE_SLOTS_ALLOCATED   ((u32) 0xf)
#define DBVH_WIDE_PARENT_SLOT_MASK  ((u32) 0x30)
#define DBVH_WIDE_PARENT_SLOT_SHIFT 4

struct ds_Align(DS_CACHE_LINE) DBVHWideNode
{
    struct AABBWide box;
    u32             child[4];
    u32             parent;
    u32             count;
    u32             flags;
};
DEFINE_ARRAY_STRUCT(DBVHWideNode);
DEFINE_TPOOL(DBVHWideNode);

struct DBVHWide
{
    ds_Pool(DBVHWideLeaf)   leaf;
    ds_TPool(DBVHWideNode)  node;
};

enum DBVHWideMove
{
    DBVH_WIDE_DOWN_0 = 0,
    DBVH_WIDE_DOWN_1 = 1,
    DBVH_WIDE_DOWN_2 = 2,
    DBVH_WIDE_DOWN_3 = 3,
    DBVH_WIDE_UP = 4,
};

struct DBVHWideWalk
{
    u64                 path;
    u32                 depth;
    enum DBVHWideMove   next;
};

struct DBVHWide     DBVHWideAlloc(struct arena *mem, const u32 initial_length, const u32 node_length, const u32 thread_count, const u32 growable);
void                DBVHWideFree(struct DBVHWide *bvh);
void                DBVHWideFlush(struct DBVHWide *bvh);
void                DBVHWideValidate(const struct DBVHWide *bvh);
u32                 DBVHWideInsert(struct DBVHWide *bvh, const u32 body, const u32 shape, const u32 category, const i32 group, const struct aabb *bbox);
void                DBVHWideRemove(struct DBVHWide *bvh, const u32 leaf);
void                DBVHWideReinsertGreedy(struct DBVHWide *bvh, const u32 leaf, const struct aabb *bbox);
ds_Array(u32)       DBVHWideQuery(struct arena *mem, const struct DBVHWide *bvh, const struct aabb *bbox, const u32 filter, const i32 group, const u32 body, const struct ds_BitSet *dirty, const u32 filter_on_canonical_body_ordering);
ds_Array(u32)       DBVHWideSubtreesOnWalk(struct arena *mem, struct DBVHWideWalk *walk, const struct DBVHWide *bvh, const u32 subtree_limit, const u32 leaf_rebuild_budget);
void                DBVHWideSubtreeRebuild(struct arena *tmp, struct DBVHWide *bvh, const u32 subtree);
ds_Array(u32)       DBVHWideSubtreeLine(struct arena *mem, const struct DBVHWide *bvh, const u32 subtree_limit);
void                DBVHWideTopRebuild(struct arena *tmp, struct DBVHWide *bvh, const ds_Array(u32) line);

#ifdef __cplusplus
}
#endif

#endif
