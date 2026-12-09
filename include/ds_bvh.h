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
DBVH. Included by ds_collision.h. Source: src/math/collision/ds_bvh.c.
*/

#ifndef __DS_BVH_H__
#define __DS_BVH_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "ds_base.h"
#include "ds_math.h"
#include "ds_bitset.h"

/*
BVHLeaf
=======
Leaf with stable index.
*/

#define BVH_ROOT              0               
#define BVH_LEAF              ((u32) 1 << 31) /* node->child[i] uppermost bit if leaf */
#define BVH_SLOTS_ALLOCATED   ((u32) 0xf)     /* node->child[] allocation mask        */
#define BVH_PARENT_SLOT_MASK  ((u32) 0x30)    /* node's index in parent->child[] mask */
#define BVH_PARENT_SLOT_SHIFT 4

struct BVHLeaf
{
    /*
     * 4-5: index of leaf in parent->child[]
     */
    u32         pool_flags;
    struct aabb bbox;
    u32         parent;     /* Internal dbvh node parent    */
    u32         category;   /* See BVHQuery                 */
    u32         filter;     /* See BVHQuery                 */

    /* Group leaf is part of.   
     *   0 => ignored
     * < 0 => skip queries between others of same group, regardless of category and filter 
     * > 0 => accept queries between others of same group, regardless of category and filter 
     */
    i32         group;      

    u32         shape;      
    u32         body;
};
DEFINE_POOL(BVHLeaf);

struct ds_Align(DS_CACHE_LINE) BVHNode
{
    struct AABBWide box;

    /* Dbvh node or leaf child indices, which one is determined by TODO
     *
     */
    u32             child[4];   
    u32             parent;     /* Internal dbvh node parent    */
    u32             count;      /* Subtree leaf ount            */

    /*
     * TODO: do we want leaf bits in flags or stay in child as uppermost bit?
     * 0-3: i is set if child[i] is allocated and used 
     * 4-5: index of node or leaf in parent->child[]
     */
    u32             flags;
};
DEFINE_ARRAY_STRUCT(BVHNode);
DEFINE_TPOOL(BVHNode);

struct BVH
{
    ds_Pool(BVHLeaf)   leaf;
    ds_TPool(BVHNode)  node;
};

enum BVHMove
{
    BVH_DOWN_0 = 0,
    BVH_DOWN_1 = 1,
    BVH_DOWN_2 = 2,
    BVH_DOWN_3 = 3,
    BVH_UP = 4,
};

struct BVHWalk
{
    u64                 path;   /* TODO Limited to depth 32 for now (why not just use an array?) */
    u32                 depth;
    enum BVHMove        next;
};

/* Free allocated resources */
void                BVHFree(struct BVH *bvh);
/* Assert internal coherence of bvh */
void                BVHValidate(const struct BVH *bvh);
//TODO
u32                 BVHNodeCount(const struct BVH *bvh);

/* Return the required size when serializing the bvh. */
u64                 BVHSerializeSize(const struct BVH *bvh);
/* Serialize the bvh (aligned). WARNING: Assumes bvh fits in the stream. */
void                BVHSerialize(struct SS *ss, const struct BVH *bvh);
/* Returns 1 on success and 0 on failure. WARNING: Must free with BVHFree. */
u32                 BVHTryDeserialize(struct arena *mem, struct SS *ss, struct BVH *bvh, const u32 node_length, const u32 thread_count, const u32 growable);


/* Return the tree's quality measure (lower is better) */
f32 		        BVHCost(const struct BVH *bvh);
/* Return BVHCost(bvh) / BVHCost(bvh_rebuilt_from_root) */
f32                 BVHCostRelativeBaseline(struct arena *tmp, const struct BVH *bvh);

/*
 * Return filtered shapes overlapping the provided bounding box.
 *
 * category: Leaf with (leaf.filter & category) != 0 is not reported.
 *   filter: Leaf with (leaf.category & filter) != 0 is not reported.
 *    group: Override category and filter where leaf.group == group and group != 0:
 *            > 0 leaf is reported, no matter its category and filter
 *            < 0 leaf is NOT reported, no matter its category and filter
 */  
ds_Array(u32)       BVHQuery(struct arena *mem, const struct BVH *bvh, const struct aabb *bbox, const u32 category, const u32 filter, const i32 group);


/* Allocate empty DBVH */
struct BVH          DBVHAlloc(struct arena *mem, const u32 initial_length, const u32 node_length, const u32 thread_count, const u32 growable);
//TODO
u64                 DBVHAllocMemoryRequirement(const u32 initial_length, const u32 node_length, const u32 thread_count);
/* Flush/Reset the hierarchy  */
void                DBVHFlush(struct BVH *bvh);
/* Insert a leaf for (body, shape) with given bounding box, category, filter and group.  */
u32                 DBVHInsert(struct BVH *bvh, const u32 body, const u32 shape, const struct aabb *bbox, const u32 category, const u32 filter, const i32 group);
/* Remove the provided leaf. */
void                DBVHRemove(struct BVH *bvh, const u32 leaf);
/* Reinsert the provided leaf. */
void                DBVHReinsertGreedy(struct BVH *bvh, const u32 leaf, const struct aabb *bbox);
/*
 * Broadphase BVHQuery except for additional filtering on body index: If an overlapping pair's
 * two shapes are both dirty, we only wish to report such pairs once, and we do so by only
 * reporting overlap if other.body > leaf.body.
 */
ds_Array(u32)       DBVHQueryOnGreaterBody(struct arena *mem, const struct BVH *bvh, const struct BVHLeaf *leaf, const struct ds_BitSet *dirty);
/* Rebuild provided subtree from its leaves */
void                DBVHSubtreeRebuild(struct arena *tmp, struct BVH *bvh, const u32 subtree);
/* 
 * Rebuild provided bvh from the line of largest subtrees of count <= subtree_limit.
 *
 * Returns: The count of subtrees on the line.
 */
u32                 DBVHTopRebuild(struct arena *tmp, struct BVH *bvh, const u32 subtree_limit);

//TODO
ds_Array(u32)       DBVHSubtreesOnWalk(struct arena *mem, struct BVHWalk *walk, const struct BVH *bvh, const u32 subtree_limit, const u32 leaf_rebuild_budget);

#ifdef __cplusplus
}
#endif

#endif
