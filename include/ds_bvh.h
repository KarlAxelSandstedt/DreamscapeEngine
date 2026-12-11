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
Bounding volume hierarchy of boxes: 4-wide nodes, leaves with stable indices, updated by
insert, remove and reinsert, and rebuilt in parts. The pipeline keeps its proxy trees in
it, a mesh its triangles. Casts against it: ds_collision.h.

    Leaves      a leaf's index is its handle until BVHRemove (shape->proxy; a mesh's
                triangle index).
    Nodes       node indices depend on the threads (rebuild jobs): never an order, a hash
                input or a saved value.

Sections: structs, tree edits, rebuilds, cost, queries, serialization. Included by
ds_collision.h. Source: src/math/collision/ds_bvh.c.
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
Leaf with stable index, filterable by its category and group.
*/

#define BVH_ROOT                    0
#define BVH_LEAF                    ((u32) 1 << 31) /* node->child[i] uppermost bit if leaf */
#define BVH_SLOTS_ALLOCATED_MASK    ((u32) 0xf)     /* node->child[] allocation mask        */
#define BVH_PARENT_SLOT_MASK        ((u32) 0x30)    /* index in parent->child[] mask        */
#define BVH_PARENT_SLOT_SHIFT       4

struct BVHLeaf
{
    /*
     * 4-5: index of leaf in parent->child[]
     *  31: DS_FREE, pool internal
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
    u32         body;  /* Broadphase specific: handles queries of a pair of dirty shapes */
};
DEFINE_POOL(BVHLeaf);

struct ds_Align(DS_CACHE_LINE) BVHNode
{
    struct AABBWide box;      /* bboxes of child[i]. Unused lanes: min +inf, max -inf */
    u32             child[4]; /* Node or leaf child, leaves have uppermost bit set, BVH_LEAF
                                 and unused = U32_MAX */
    u32             parent;   /* Internal dbvh node parent, root.parent = U32_MAX */
    u32             count;    /* Subtree leaf count */

    /*
     * 0-3: i is set if child[i] is allocated and used
     * 4-5: index of node in parent->child[]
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
    u64                 path;   /* slot per level from the root, 2 bits each: 32 levels */
    u32                 depth;
    enum BVHMove        next;
};

/* Allocate empty BVH. growable covers the leaves only, the node slab never grows */
struct BVH          BVHAlloc(struct arena *mem, const u32 initial_length, const u32 node_length, const u32 thread_count, const u32 growable);
/* Free allocated resources */
void                BVHFree(struct BVH *bvh);
/* Flush/Reset the hierarchy */
void                BVHFlush(struct BVH *bvh);
/* Assert internal coherence of bvh */
void                BVHValidate(const struct BVH *bvh);
/*
 * Insert a leaf for (body, shape) with given bounding box, category, filter and group.
 *
 * Returns: the stable leaf index.
 */
u32                 BVHInsert(struct BVH *bvh, const u32 body, const u32 shape, const struct aabb *bbox, const u32 category, const u32 filter, const i32 group);
/* Remove the provided leaf. */
void                BVHRemove(struct BVH *bvh, const u32 leaf);
/* Reinsert the provided leaf with a new bounding box. */
void                BVHReinsertGreedy(struct BVH *bvh, const u32 leaf, const struct aabb *bbox);

/*
 * Increment the walk and return all subtrees of count <= subtree_limit, or at depth 32,
 * it passes. The walk stops once the returned subtrees hold leaf_rebuild_budget leaves,
 * or once it is back at the root.
 */
ds_Array(u32)       BVHSubtreesOnWalk(struct arena *mem, struct BVHWalk *walk, const struct BVH *bvh, const u32 subtree_limit, const u32 leaf_rebuild_budget);
/* Rebuild provided subtree from its leaves */
void                BVHSubtreeRebuild(struct arena *tmp, struct BVH *bvh, const u32 subtree);
/*
 * Rebuild provided bvh from the line of largest subtrees of count <= subtree_limit.
 *
 * Returns: The count of subtrees on the line.
 */
u32                 BVHTopRebuild(struct arena *tmp, struct BVH *bvh, const u32 subtree_limit);

/* Return the summed surface area of the root and inner node boxes (lower is better) */
f32                 BVHCost(const struct BVH *bvh);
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
/*
 * Broadphase BVHQuery except for additional filtering on body index: We never report
 * overlap between shapes of the same body. If an overlapping pair's two shapes are both
 * dirty, we only wish to report such pairs once, and we do so by only reporting overlap
 * if other.body > leaf.body.
 */
ds_Array(u32)       DBVHQueryOnGreaterBody(struct arena *mem, const struct BVH *bvh, const struct BVHLeaf *leaf, const struct ds_BitSet *dirty);

/* Return the required size when serializing the bvh. */
u64                 BVHSerializeSize(const struct BVH *bvh);
/* Serialize the bvh (aligned). WARNING: Assumes bvh fits in the stream. */
void                BVHSerialize(struct SS *ss, const struct BVH *bvh);
/*
 * Returns 1 on success and 0 on failure: an invalid stream, more nodes than
 * node_length or no memory (stream and mem restored). WARNING: Must free with BVHFree.
 */
u32                 BVHTryDeserialize(struct arena *mem, struct SS *ss, struct BVH *bvh, const u32 node_length, const u32 thread_count, const u32 growable);
/* Internal: costly, derives node count by traversal, for serialization purposes only. */
u32                 BVHNodeCount(const struct BVH *bvh);
/* Return the arena bytes BVHAlloc needs for these arguments */
u64                 BVHAllocMemoryRequirement(const u32 initial_length, const u32 node_length, const u32 thread_count);

#ifdef __cplusplus
}
#endif

#endif
