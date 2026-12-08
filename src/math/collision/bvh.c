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


//TODO can play around with these
#define COST_TRAVERSAL  1.0f	/* Overhead of internal node traversal (AABB testing of children) */
#define COST_INTERNAL 	1.5f	/* Overhead of triangle intersection tests */
#define COST_QUEUE_INITIAL_COUNT 	64


struct BVHOld DBVHOldAlloc(struct arena *mem, const u32 initial_length, const u32 growable)
{
	ds_Assert(!mem || !growable);
	struct BVHOld bvh = { .heap_allocated = !mem };
	bvh.leaf_set = ds_BitSetAlloc(mem, initial_length, 0, growable);
	bvh.internal_set = ds_BitSetAlloc(mem, initial_length, 0, growable);
	bvh.cost_queue = MQAAlloc(NULL, COST_QUEUE_INITIAL_COUNT, growable);
	ds_PoolAlloc(mem, bvh.pool, initial_length, growable);

    BTFlush(bvh.bt);

	return bvh;
}

void BVHOldFree(struct BVHOld *bvh)
{
    ds_BitSetDealloc(&bvh->internal_set);
    ds_BitSetDealloc(&bvh->leaf_set);
    ds_PoolDealloc(bvh->pool);
	MQADealloc(&bvh->cost_queue);
}

/* a node: bt_child[2], bt_parent and bbox, little-endian */
#define BVH_NODE_SERIALIZE_SIZE (4*sizeof(u32) + 6*sizeof(f32))

static u64 BVHOldNodeSerializeSize(const struct BVHOldNode *node)
{
	return BVH_NODE_SERIALIZE_SIZE;
}

static void BVHOldNodeSerialize(struct SS *ss, const struct BVHOldNode *node)
{
	SSWriteU32LeN(ss, node->bt_child, 2);
	SSWriteU32Le(ss, node->bt_parent);
	SSWriteU32Le(ss, node->pool_flags);
	V3Serialize(ss, node->bbox.min);
	V3Serialize(ss, node->bbox.max);
}

static u32 BVHOldNodeTryDeserialize(struct SS *ss, struct BVHOldNode *node)
{
	if (SSBytesLeft(ss) < BVH_NODE_SERIALIZE_SIZE)
	{
		return 0;
	}

	SSReadU32LeN(ss, node->bt_child, 2);
	node->bt_parent = SSReadU32Le(ss);
	node->pool_flags = SSReadU32Le(ss);
	V3Deserialize(ss, &node->bbox.min);
	V3Deserialize(ss, &node->bbox.max);
	return 1;
}

DEFINE_POOL_SERIALIZE(BVHOldNode, BVHOldNode)

u64 BVHOldSerializeSize(const struct BVHOld *bvh)
{
	return 2*sizeof(u32) 
		+ ds_BitSetSerializeSize(&bvh->leaf_set) 
		+ ds_BitSetSerializeSize(&bvh->internal_set) 
		+ BVHOldNodePoolSerializeSize(&bvh->pool);
}

void BVHOldSerialize(struct SS *ss, const struct BVHOld *bvh)
{
	ds_Assert(BVHOldSerializeSize(bvh) <= SSBytesLeft(ss));

	SSWriteU32Le(ss, bvh->bt.root);
	SSWriteU32Le(ss, bvh->bt.count);
	ds_BitSetSerialize(ss, &bvh->leaf_set);
	ds_BitSetSerialize(ss, &bvh->internal_set);
	BVHOldNodePoolSerialize(ss, &bvh->pool);
}

u32 BVHOldTryDeserialize(struct arena *mem, struct SS *ss, struct BVHOld *bvh, const u32 growable)
{
	const u64 bit_index = ss->bit_index;
	const u64 mem_left = (mem) ? mem->mem_left : 0;
	*bvh = (struct BVHOld) { .heap_allocated = !mem };
	BTFlush(bvh->bt);
	if (SSBytesLeft(ss) < 2*sizeof(u32))
	{
		return 0;
	}

	bvh->bt.root = SSReadU32Le(ss);
	bvh->bt.count = SSReadU32Le(ss);
	if (!ds_BitSetTryDeserialize(mem, ss, &bvh->leaf_set, growable)
		|| !ds_BitSetTryDeserialize(mem, ss, &bvh->internal_set, growable)
		|| !BVHOldNodePoolTryDeserialize(mem, ss, &bvh->pool, growable))
	{
		if (mem)
		{
			ArenaPopPacked(mem, mem_left - mem->mem_left);
		}
		else
		{
			ds_BitSetDealloc(&bvh->leaf_set);
			ds_BitSetDealloc(&bvh->internal_set);
			ds_PoolDealloc(bvh->pool);
		}
		*bvh = (struct BVHOld) { .heap_allocated = !mem };
		BTFlush(bvh->bt);
		ss->bit_index = bit_index;
		return 0;
	}

	bvh->cost_queue = MQAAlloc(NULL, COST_QUEUE_INITIAL_COUNT, growable);
	return 1;
}

static f32 BodySah(const struct aabb *box)
{
	const v3 hw = V3Scale(V3Sub(box->max, box->min), 0.5f);
	return hw.x*(hw.y + hw.z) + hw.y*hw.z;
}

static f32 BVHCostRecursive(const struct BVHOld *bvh, const u32 index)
{
	f32 cost;
	
	const struct BVHOldNode *node = bvh->pool.buf;
	if (BTLeafCheck(node + index))
	{
		cost = node[index].bt_child[1] * COST_INTERNAL;
	}
	else
	{
		const f32 cost_left = BVHCostRecursive(bvh, node[index].bt_child[0]);
		const f32 cost_right = BVHCostRecursive(bvh, node[index].bt_child[1]);

		const f32 probability_left = BodySah(&node[node[index].bt_child[0]].bbox) /  BodySah(&node[index].bbox);
		const f32 probability_right = BodySah(&node[node[index].bt_child[1]].bbox) / BodySah(&node[index].bbox);

		cost = COST_TRAVERSAL + probability_left*cost_left + probability_right*cost_right; 
	}

	return cost;
}

f32 BVHOldCost(const struct BVHOld *bvh)
{
	return BVHCostRecursive(bvh, bvh->bt.root);
}

void DBVHOldFlush(struct BVHOld *bvh)
{
    ds_BitSetClear(&bvh->internal_set, 0);
    ds_BitSetClear(&bvh->leaf_set, 0);
	BTFlush(bvh->bt);
    ds_PoolFlush(bvh->pool);
	MQAFlush(&bvh->cost_queue);
}

static void DBVHInternalBalanceNode(struct BVHOld *bvh, const u32 node)
{
	struct BVHOldNode *nodes = bvh->pool.buf;
	/* (1) find best rotation */
	u32 left = nodes[node].bt_child[0];
	u32 right = nodes[node].bt_child[1];
	struct aabb box_union;
	f32 cost_rotation, cost_original, cost_best = F32_INFINITY;
			
	u32 upper_rotation = BT_INDEX_NULL; /* child to rotate */
	u32 best_rotation = BT_INDEX_NULL; /* best grandchild to rotate */
	if (!BTLeafCheck(nodes + left))
	{
		box_union = BboxUnion(nodes[nodes[left].bt_child[0]].bbox, nodes[right].bbox);
		cost_original = BodySah(&nodes[left].bbox);	
		cost_rotation = BodySah(&box_union);
		if (cost_rotation < cost_original)
		{
			upper_rotation = right;
			best_rotation = nodes[left].bt_child[1];
			cost_best = cost_rotation;
		}

		box_union = BboxUnion(nodes[nodes[left].bt_child[1]].bbox, nodes[right].bbox);
		cost_rotation = BodySah(&box_union);
		if (cost_rotation < cost_original && cost_rotation < cost_best)
		{
			upper_rotation = right;
			best_rotation = nodes[left].bt_child[0];
			cost_best = cost_rotation;
		}
	}

	if (!BTLeafCheck(nodes + right))
	{
		box_union = BboxUnion(nodes[nodes[right].bt_child[0]].bbox, nodes[left].bbox);
		cost_original = BodySah(&nodes[right].bbox);
		cost_rotation = BodySah(&box_union);
		if (cost_rotation < cost_best && cost_rotation < cost_original)
		{
			upper_rotation = left;
			best_rotation = nodes[right].bt_child[1];
			cost_best = cost_rotation;
		}

		box_union = BboxUnion(nodes[nodes[right].bt_child[1]].bbox, nodes[left].bbox);
		cost_rotation = BodySah(&box_union);
		if (cost_rotation < cost_best && cost_rotation < cost_original)
		{
			upper_rotation = left;
			best_rotation = nodes[right].bt_child[0];
			cost_best = cost_rotation;
		}
	}

	/* (2) apply rotation */
	if (best_rotation != BT_INDEX_NULL)
	{
		nodes[best_rotation].bt_parent = (nodes[best_rotation].bt_parent & BT_LEAF_MASK) | node;
		if (upper_rotation == left)
		{
			nodes[upper_rotation].bt_parent = (nodes[upper_rotation].bt_parent & BT_LEAF_MASK) | right;
			nodes[node].bt_child[0] = best_rotation;
			if (best_rotation == nodes[right].bt_child[0])
			{
				nodes[right].bbox = BboxUnion(nodes[nodes[right].bt_child[1]].bbox, nodes[upper_rotation].bbox);
				nodes[right].bt_child[0] = upper_rotation;
			}
			else
			{
				nodes[right].bbox = BboxUnion(nodes[nodes[right].bt_child[0]].bbox, nodes[upper_rotation].bbox);
				nodes[right].bt_child[1] = upper_rotation;
			}
			left = best_rotation;
		}
		else
		{
			nodes[upper_rotation].bt_parent = (nodes[upper_rotation].bt_parent & BT_LEAF_MASK) | left;
			nodes[node].bt_child[1] = best_rotation;
			if (best_rotation == nodes[left].bt_child[0])
			{
				nodes[left].bbox = BboxUnion(nodes[nodes[left].bt_child[1]].bbox, nodes[upper_rotation].bbox);
				nodes[left].bt_child[0] = upper_rotation;
			}
			else
			{
				nodes[left].bbox = BboxUnion(nodes[nodes[left].bt_child[0]].bbox, nodes[upper_rotation].bbox);
				nodes[left].bt_child[1] = upper_rotation;
			}
			right = best_rotation;
		}
	}

	/* (3) refit node's box */
	nodes[node].bbox = BboxUnion(nodes[left].bbox, nodes[right].bbox);
}

u32 DBVHOldInsert(struct BVHOld *bvh, const u32 body, const u32 shape, const u32 filtered_by, const struct aabb *bbox)
{
    ds_Assert(!(filtered_by & DS_FREE));
    struct slot leaf = ds_PoolAdd(bvh->pool);
    struct slot internal = { .address = NULL, .index = U32_MAX };
	if (bvh->bt.root == BT_INDEX_NULL)
	{
	    struct BVHOldNode *nodes = bvh->pool.buf;
        BTAddRoot(bvh->bt, nodes, leaf.index);

		/* Store external id's in bt_child[0] of leaves */
		nodes[leaf.index].bt_child[0] = shape;
		nodes[leaf.index].bt_child[1] = body;
		nodes[leaf.index].pool_flags = filtered_by;
		nodes[leaf.index].bbox = *bbox;
	}
	else
	{
		internal = ds_PoolAdd(bvh->pool);
	    struct BVHOldNode *nodes = bvh->pool.buf;
		nodes[leaf.index].bbox = *bbox;
		nodes[leaf.index].bt_parent = BT_LEAF_MASK | internal.index;
		nodes[leaf.index].bt_child[0] = shape;
		nodes[leaf.index].bt_child[1] = body;
		nodes[leaf.index].pool_flags = filtered_by;
        bvh->bt.count += 2;

		/**
		 * (1) Find best sibling using the minimum surface area hueristic + branch and bound algorithm.
		 * The idea is that every node in the hierarchy is a potential sibling to the new node, and we find
		 * the best suitable one by continuously delve deeper into the hierarchy as long as the some 
		 * new potential node gives a better cost than previous ones. We keep track of the best score and 
		 * the node achieving it. When no node achieves a better score, we are done and set the best scoring
		 * one as the sibling.
		 */
		u32 best_index = bvh->bt.root;
		f32 best_cost = F32_INFINITY;
		f32 node_cost = 0.0f; 
	
		MQAPush(&bvh->cost_queue, node_cost, bvh->bt.root);

		u32 node;
		f32 inherited_cost, cost;
	
		while (bvh->cost_queue.object_pool.count > 0)
		{
			/* (i) Get cost of node */
			inherited_cost = bvh->cost_queue.elements[0].priority; 
			node = MQAPop(&bvh->cost_queue);
			const struct aabb box_union = BboxUnion(nodes[leaf.index].bbox, nodes[node].bbox);
			/* Inherited area cost + expanded node area cost */
			cost = inherited_cost + BodySah(&box_union);

			if (cost < best_cost)
			{
				best_cost = cost;
				best_index = node;
			}

			/**
			 * The current difference in area produced by the node's path + the new box's area
			 * is a lower bound on the node's descendants' cost. If the lower bound is not less
			 * than the best cost, we can prune the children's trees. Otherwise, we must still
			 * consider them as viable siblings. Their priorities become the increase in cost 
			 * to node's path when adding the new box (the inherited cost).
			 */
			cost -= BodySah(&nodes[node].bbox);

			if (!BTLeafCheck(nodes + node) && cost + BodySah(&nodes[leaf.index].bbox) < best_cost)
			{
				MQAPush(&bvh->cost_queue, cost, nodes[node].bt_child[0]);
				MQAPush(&bvh->cost_queue, cost, nodes[node].bt_child[1]);
			}
		}

		/* (2) Setup a new parent node for the new node and its sibling */
		const u32 best_parent = nodes[best_index].bt_parent & BT_INDEX_MASK;
		if (BTRootCheck(nodes + best_index))
		{
			bvh->bt.root = internal.index;
		}
		else
		{
			if (nodes[best_parent].bt_child[0] == best_index)
			{
				nodes[best_parent].bt_child[0] = internal.index;
			}
			else
			{
				nodes[best_parent].bt_child[1] = internal.index;
			}
		}

		nodes[internal.index].bt_parent = best_parent;
		nodes[internal.index].bt_child[0] = best_index;
		nodes[internal.index].bt_child[1] = leaf.index;
		nodes[internal.index].bbox = BboxUnion(nodes[leaf.index].bbox, nodes[best_index].bbox);
		nodes[best_index].bt_parent = (nodes[best_index].bt_parent & BT_LEAF_MASK) | internal.index;

		node = nodes[internal.index].bt_parent;
		/* (3) Traverse from grandparent of leaf, refitting and rotating node up to the root */
		while (node != BT_INDEX_NULL)
		{
			DBVHInternalBalanceNode(bvh, node);
			node = nodes[node].bt_parent;
		}
	}

	//struct arena *tmp = ArenaPushScratch();
	//BVHOldValidate(bvh);
	//ArenaPopScratch();

    if (bvh->leaf_set.bit_count < bvh->pool.length)
    {
        ds_BitSetIncreaseSize(&bvh->leaf_set, bvh->pool.length, 0);
        ds_BitSetIncreaseSize(&bvh->internal_set, bvh->pool.length, 0);
    }

    if (internal.address)
    {
        ds_BitSetSet(&bvh->internal_set, internal.index, 1);
    }
    ds_BitSetSet(&bvh->leaf_set, leaf.index, 1);

	return leaf.index;
}

void DBVHOldRemove(struct BVHOld *bvh, const u32 index)
{
	struct BVHOldNode *nodes = bvh->pool.buf;
	ds_Assert(BTLeafCheck(nodes + index));
    ds_BitSetSet(&bvh->leaf_set, index, 0);

	u32 parent = nodes[index].bt_parent & BT_INDEX_MASK;
	if (parent == BT_INDEX_NULL)
	{
		bvh->bt.root = BT_INDEX_NULL;
        bvh->bt.count -= 1;
        ds_PoolRemove(bvh->pool, index);
	}
	else
	{
        ds_BitSetSet(&bvh->internal_set, parent, 0);
		const u32 sibling = (nodes[parent].bt_child[0] == index)
			? nodes[parent].bt_child[1]
			: nodes[parent].bt_child[0];

		const u32 grand_parent = nodes[parent].bt_parent;
		nodes[sibling].bt_parent = (nodes[sibling].bt_parent & BT_LEAF_MASK) | grand_parent;

        ds_PoolRemove(bvh->pool, parent);
        ds_PoolRemove(bvh->pool, index);
        bvh->bt.count -= 2;

		/* set new root */
		if (grand_parent == BT_INDEX_NULL)
		{
			bvh->bt.root = sibling;
		}
		else
		{
			if (nodes[grand_parent].bt_child[0] == parent)
			{
				nodes[grand_parent].bt_child[0] = sibling;
			}
			else
			{
				nodes[grand_parent].bt_child[1] = sibling;
			}

			nodes[grand_parent].bbox = BboxUnion(nodes[nodes[grand_parent].bt_child[0]].bbox, nodes[nodes[grand_parent].bt_child[1]].bbox);
			parent = nodes[grand_parent].bt_parent;
			while (parent != BT_INDEX_NULL)
			{
				DBVHInternalBalanceNode(bvh, parent);
				parent = nodes[parent].bt_parent;
			}
		}
	}
}

ds_Array(u32) BVHOldQuery(struct arena *mem, const struct BVHOld *bvh, const struct aabb *bbox, const u32 filter)
{
    if (BTLeafCount(bvh->bt) < 1) { return (ds_Array(u32)) { .buf = NULL, .length = 0, .base = U32_MAX }; }
	const struct BVHOldNode *nodes = bvh->pool.buf;

    struct memArray mem_arr = ArenaPushAlignedAll(mem, sizeof(u32), sizeof(u32));
    ds_Array(u32) query = 
    { 
        .buf = mem_arr.addr,
        .length = 0,
        .base = U32_MAX,
    };

    struct arena *tmp = ArenaPushScratch();
    struct memArray stack_arr = ArenaPushAlignedAll(tmp, sizeof(void *), sizeof(void *));
    u32 *node_stack = stack_arr.addr;
    u32 sc = 0;

    if (AabbTest(bbox, &nodes[bvh->bt.root].bbox))
    {
       node_stack[ sc++ ] = bvh->bt.root;
    }

    while (sc--)
    {
        const struct BVHOldNode *n = nodes + node_stack[ sc ];
        if (BTLeafCheck(n))
        {
            if (n->pool_flags & filter)
            {
                continue;
            }

            if (query.length == mem_arr.len)
            {
				LogString(T_PHYSICS, S_FATAL, "out-of-memory in query set, increase arena size!");		
				FatalCleanupAndExit();
            }
            query.buf[ query.length++ ] = n->bt_child[0];
        }
        else
        {
            /* room for both children before either is pushed */
            if (sc + 2 > stack_arr.len)
            {
				LogString(T_PHYSICS, S_FATAL, "out-of-memory in query stack, increase arena size!");		
				FatalCleanupAndExit();
            }
        	const struct BVHOldNode *left = nodes + n->bt_child[0];
        	const struct BVHOldNode *right = nodes + n->bt_child[1];
        	if (AabbTest(bbox, &right->bbox))
        	{
        		node_stack[ sc++ ] = n->bt_child[1];
        	}
        	if (AabbTest(bbox, &left->bbox))
            {
        		node_stack[ sc++ ] = n->bt_child[0];
            }
        }
    }

    ArenaPopScratch();

    ArenaPopPacked(mem, (mem_arr.len - query.length)*sizeof(u32));

    return query;
}

ds_Array(u32) DBVHOldQueryOnGreaterBody(struct arena *mem, const struct BVHOld *bvh, const struct BVHOldNode *node, const struct ds_BitSet *dirty, const u32 filter)
{
	if (BTLeafCount(bvh->bt) < 1) { return (ds_Array(u32)) { .buf = NULL, .length = 0, .base = U32_MAX }; }
	const struct BVHOldNode *nodes = bvh->pool.buf;

    struct memArray mem_arr = ArenaPushAlignedAll(mem, sizeof(u32), sizeof(u32));
    ds_Array(u32) query = 
    { 
        .buf = mem_arr.addr,
        .length = 0,
        .base = U32_MAX,
    };

    struct arena *tmp = ArenaPushScratch();
    struct memArray stack_arr = ArenaPushAlignedAll(tmp, sizeof(void *), sizeof(void *));
    u32 *node_stack = stack_arr.addr;
    u32 sc = 0;

    if (AabbTest(&node->bbox, &nodes[bvh->bt.root].bbox))
    {
       node_stack[ sc++ ] = bvh->bt.root;
    }

    while (sc--)
    {
        const struct BVHOldNode *n = nodes + node_stack[ sc ];
        /* bt_child[1] == ds_Body index */
        if (BTLeafCheck(n))
        {
            if (n->pool_flags & filter)
            {
                continue;
            }

            if (node->bt_child[1] < n->bt_child[1] || (node->bt_child[1] != n->bt_child[1] && !ds_BitSetGet(dirty, n->bt_child[0])))
            {
                if (query.length == mem_arr.len)
                {
			    	LogString(T_PHYSICS, S_FATAL, "out-of-memory in query set, increase arena size!");		
			    	FatalCleanupAndExit();
                }
                query.buf[ query.length++ ] = n->bt_child[0];
            }
        }
        else
        {
            /* room for both children before either is pushed */
            if (sc + 2 > stack_arr.len)
            {
				LogString(T_PHYSICS, S_FATAL, "out-of-memory in query stack, increase arena size!");		
				FatalCleanupAndExit();
            }
        	const struct BVHOldNode *left = nodes + n->bt_child[0];
        	const struct BVHOldNode *right = nodes + n->bt_child[1];
        	if (AabbTest(&node->bbox, &right->bbox))
        	{
        		node_stack[ sc++ ] = n->bt_child[1];
        	}
        	if (AabbTest(&node->bbox, &left->bbox))
            {
        		node_stack[ sc++ ] = n->bt_child[0];
            }
        }
    }

    ArenaPopScratch();

    ArenaPopPacked(mem, (mem_arr.len - query.length)*sizeof(u32));

    return query;
}

void BVHPropagateBoundingBoxesFromLeaves(struct BVHOld *bvh)
{
    ProfZone;

    struct BVHOldNode *n = bvh->pool.buf;
    BTI it;
    BTLRInit(it, bvh->pool.buf, bvh->bt.root);
    while (it.at != BT_INDEX_NULL)
    {
        struct BVHOldNode *p = n + it.at;
        if (!BTLeafCheck(p))
        {
            const struct BVHOldNode *c[2] =
            {
                n + p->bt_child[0],
                n + p->bt_child[1],
            };
            p->bbox = BboxUnion(c[0]->bbox, c[1]->bbox);
        }
        BTLRAdvance(it, bvh->pool.buf);
    }

    ProfZoneEnd;
}

void BVHOldValidate(const struct BVHOld *bvh)
{
	BTValidate(bvh->bt, bvh->pool.buf);
	if (bvh->bt.root == BT_INDEX_NULL) { return; }

	const struct BVHOldNode *node = bvh->pool.buf;
    BTI it;
    BTDFInit(it, bvh->pool.buf, bvh->bt.root);
    do
    {
        const u32 i = it.at;
        if (!BTRootCheck(node + i))
        {
			const u32 parent = node[i].bt_parent & BT_INDEX_MASK;
			ds_Assert(AabbContainsMargin(&node[parent].bbox, &node[i].bbox, 0.001f));
        }

        BTDFAdvance(it, bvh->pool.buf);
    }
    while (it.at != it.root);
}

#define DBVH3_LEAF  ((u32) 1 << 31)

struct DBVH3 DBVH3Alloc(struct arena *mem, const u32 initial_length, const u32 rebuild_window_size, const u32 rebuild_window_advance, const u32 growable)
{
    ds_Assert(!mem || !growable);
    ds_Assert(rebuild_window_size > 0 && rebuild_window_advance > 0);
    struct DBVH3 bvh =
    {
        .root = U32_MAX,
        .rebuild_window_size = rebuild_window_size,
        .rebuild_window_advance = rebuild_window_advance,
    };
    ds_PoolAlloc(mem, bvh.leaf, initial_length, growable);
    ds_CPoolAlloc(mem, bvh.node, initial_length, growable);
    bvh.cost_queue = MQAlloc(NULL, COST_QUEUE_INITIAL_COUNT, growable);

    return bvh;
}

void DBVH3Free(struct DBVH3 *bvh)
{
    MQDealloc(&bvh->cost_queue);
    ds_CPoolDealloc(bvh->node);
    ds_PoolDealloc(bvh->leaf);
}

void DBVH3Flush(struct DBVH3 *bvh)
{
    ds_PoolFlush(bvh->leaf);
    ds_CPoolFlush(bvh->node);
    MQFlush(&bvh->cost_queue);
    bvh->root = U32_MAX;
    bvh->rebuild_path = 0;
    bvh->rebuild_depth = 0;
    bvh->rebuild_next = DBVH3_LEFT;
    bvh->rebuild_cursor = 0;
    bvh->rebuild_order = 0;
    bvh->rebuild_step = 0;
    bvh->rebuild_sweep = 0;
}

void DBVH3Validate(const struct DBVH3 *bvh)
{
    const struct DBVH3Leaf *leaves = bvh->leaf.buf;
    const struct DBVH3Node *nodes = bvh->node.buf;
    if (bvh->root == U32_MAX)
    {
        ds_Assert(bvh->leaf.count == 0 && bvh->node.count == 0);
        return;
    }

    /* depth first through the links: prev is at's parent on the way down, the child just left on the way up */
    u32 leaf_count = 0;
    u32 node_count = 0;
    u32 prev = U32_MAX;
    u32 at = bvh->root;
    for (u32 step = 0; at != U32_MAX && step < 3*(bvh->leaf.count + bvh->node.count); ++step)
    {
        if (at & DBVH3_LEAF)
        {
            const struct DBVH3Leaf *leaf = leaves + (at & ~DBVH3_LEAF);
            ds_Assert((at & ~DBVH3_LEAF) < bvh->leaf.count_max && ds_PoolSlotAllocated(leaf));
            ds_Assert(leaf->parent == prev);
            leaf_count += 1;
            prev = at;
            at = leaf->parent;
            continue;
        }

        ds_Assert(at < bvh->node.count);
        const struct DBVH3Node *node = nodes + at;
        if (prev == node->child[0])
        {
            prev = at;
            at = node->child[1];
        }
        else if (prev == node->child[1])
        {
            prev = at;
            at = node->parent;
        }
        else
        {
            ds_Assert(node->parent == prev);
            const struct aabb *box[2];
            u32 count = 0;
            for (u32 s = 0; s < 2; ++s)
            {
                const u32 child = node->child[s];
                box[s] = (child & DBVH3_LEAF)
                    ? &leaves[child & ~DBVH3_LEAF].bbox
                    : &nodes[child].bbox;
                count += (child & DBVH3_LEAF)
                    ? 1
                    : nodes[child].count;
            }

            const struct aabb box_union = BboxUnion(*box[0], *box[1]);
            ds_Assert(AabbContains(&node->bbox, &box_union) && AabbContains(&box_union, &node->bbox));
            ds_Assert(node->count == count);

            node_count += 1;
            prev = at;
            at = node->child[0];
        }
    }

    ds_Assert(at == U32_MAX && leaf_count == bvh->leaf.count && node_count == bvh->node.count);
}

static void DBVH3BalanceNode(struct DBVH3 *bvh, const u32 index)
{
    struct DBVH3Leaf *leaves = bvh->leaf.buf;
    struct DBVH3Node *nodes = bvh->node.buf;
    struct DBVH3Node *node = nodes + index;
    const struct aabb *box[2];
    for (u32 s = 0; s < 2; ++s)
    {
        const u32 child = node->child[s];
        box[s] = (child & DBVH3_LEAF)
            ? &leaves[child & ~DBVH3_LEAF].bbox
            : &nodes[child].bbox;
    }

    /* (1) find best rotation: child[1 - side] trades places with child[side]'s child[1 - stay] */
    u32 side = U32_MAX;
    u32 stay = U32_MAX;
    f32 cost_best = F32_INFINITY;
    struct aabb box_best = { 0 };
    for (u32 s = 0; s < 2; ++s)
    {
        const u32 child = node->child[s];
        if (child & DBVH3_LEAF)
        {
            continue;
        }

        const f32 cost_original = BodySah(&nodes[child].bbox);
        for (u32 k = 0; k < 2; ++k)
        {
            const u32 grandchild = nodes[child].child[k];
            const struct aabb *box_grandchild = (grandchild & DBVH3_LEAF)
                ? &leaves[grandchild & ~DBVH3_LEAF].bbox
                : &nodes[grandchild].bbox;
            const struct aabb box_union = BboxUnion(*box_grandchild, *box[1 - s]);
            const f32 cost_rotation = BodySah(&box_union);
            if (cost_rotation < cost_original && cost_rotation < cost_best)
            {
                side = s;
                stay = k;
                cost_best = cost_rotation;
                box_best = box_union;
            }
        }
    }

    /* (2) apply rotation */
    if (side != U32_MAX)
    {
        const u32 child = node->child[side];
        const u32 up = nodes[child].child[1 - stay];
        const u32 down = node->child[1 - side];
        if (up & DBVH3_LEAF)
        {
            leaves[up & ~DBVH3_LEAF].parent = index;
            box[1 - side] = &leaves[up & ~DBVH3_LEAF].bbox;
        }
        else
        {
            nodes[up].parent = index;
            box[1 - side] = &nodes[up].bbox;
        }

        if (down & DBVH3_LEAF)
        {
            leaves[down & ~DBVH3_LEAF].parent = child;
        }
        else
        {
            nodes[down].parent = child;
        }

        const u32 up_count = (up & DBVH3_LEAF)
            ? 1
            : nodes[up].count;
        const u32 down_count = (down & DBVH3_LEAF)
            ? 1
            : nodes[down].count;
        node->child[1 - side] = up;
        nodes[child].child[1 - stay] = down;
        nodes[child].bbox = box_best;
        nodes[child].count = nodes[child].count - up_count + down_count;
        nodes[child].dirty = 1;
        node->dirty = 1;
    }

    /* (3) refit node's box */
    node->bbox = BboxUnion(*box[0], *box[1]);
}

/*
 * The node (or leaf) to merge a box with so that the tree's area grows least: branch and bound from the root over
 * the minimum surface area heuristic, the queue ordered by the area the box adds to the nodes above a candidate.
 * Algorithm 1 of Bittner, Hapala, Havran, Fast Insertion-Based Optimization of Bounding Volume Hierarchies (2013).
 * A node with fewer than leaf_limit leaves is not looked into (0: every node is): it stands for a place somewhere
 * inside it, at the area the node grows by plus the box's own area, the least such a place can cost.
 */
static u32 DBVH3FindNodeForReinsertion(struct DBVH3 *bvh, const struct aabb *bbox, const u32 leaf_limit)
{
    const struct DBVH3Leaf *leaves = bvh->leaf.buf;
    const struct DBVH3Node *nodes = bvh->node.buf;
    const f32 bbox_cost = BodySah(bbox);
    u32 best = bvh->root;
    f32 best_cost = F32_INFINITY;
    MQPush(&bvh->cost_queue, bvh->root, 0.0f);
    while (bvh->cost_queue.count > 0)
    {
        const f32 inherited_cost = MQPeek(&bvh->cost_queue).f;
        if (inherited_cost + bbox_cost >= best_cost)
        {
            break;
        }

        const u32 at = MQPop(&bvh->cost_queue).u;
        const struct aabb *box = (at & DBVH3_LEAF)
            ? &leaves[at & ~DBVH3_LEAF].bbox
            : &nodes[at].bbox;
        const struct aabb box_union = BboxUnion(*bbox, *box);
        const u32 inside = !(at & DBVH3_LEAF) && nodes[at].count < leaf_limit;
        f32 cost = inherited_cost + BodySah(&box_union);
        f32 place_cost = cost;
        if (inside)
        {
            place_cost = cost - BodySah(box) + bbox_cost;
        }

        if (place_cost < best_cost)
        {
            best_cost = place_cost;
            best = at;
        }

        cost -= BodySah(box);
        if (!(at & DBVH3_LEAF) && !inside && cost + bbox_cost < best_cost)
        {
            MQPush(&bvh->cost_queue, nodes[at].child[0], cost);
            MQPush(&bvh->cost_queue, nodes[at].child[1], cost);
        }
    }
    MQFlush(&bvh->cost_queue);

    return best;
}

u32 DBVH3Insert(struct DBVH3 *bvh, const u32 body, const u32 shape, const u32 category, const i32 group, const struct aabb *bbox)
{
    ds_Assert(!(body & DS_FREE));
    const struct slot leaf = ds_PoolAdd(bvh->leaf);
    struct DBVH3Leaf *leaves = bvh->leaf.buf;
    leaves[leaf.index] = (struct DBVH3Leaf)
    {
        .pool_flags = body,
        .bbox = *bbox,
        .category = category,
        .group = group,
        .shape = shape,
        .parent = U32_MAX,
    };

    if (bvh->root == U32_MAX)
    {
        bvh->root = DBVH3_LEAF | leaf.index;
        return leaf.index;
    }

    const struct slot internal = ds_CPoolPush(bvh->node);
    struct DBVH3Node *nodes = bvh->node.buf;

    /* (1) find best sibling */
    const u32 best = DBVH3FindNodeForReinsertion(bvh, bbox, 0);
    const struct aabb *best_box = (best & DBVH3_LEAF)
        ? &leaves[best & ~DBVH3_LEAF].bbox
        : &nodes[best].bbox;
    const u32 best_count = (best & DBVH3_LEAF)
        ? 1
        : nodes[best].count;

    /* (2) setup a new parent node for the new leaf and its sibling */
    u32 parent;
    if (best & DBVH3_LEAF)
    {
        parent = leaves[best & ~DBVH3_LEAF].parent;
        leaves[best & ~DBVH3_LEAF].parent = internal.index;
    }
    else
    {
        parent = nodes[best].parent;
        nodes[best].parent = internal.index;
    }

    if (parent == U32_MAX)
    {
        bvh->root = internal.index;
    }
    else if (nodes[parent].child[0] == best)
    {
        nodes[parent].child[0] = internal.index;
    }
    else
    {
        nodes[parent].child[1] = internal.index;
    }

    nodes[internal.index] = (struct DBVH3Node)
    {
        .bbox = BboxUnion(*bbox, *best_box),
        .child = { best, DBVH3_LEAF | leaf.index },
        .parent = parent,
        .count = best_count + 1,
        .dirty = 1,
    };
    leaves[leaf.index].parent = internal.index;

    /* (3) from the new node's parent up to the root: one leaf more, refit and rotate */
    for (u32 at = parent; at != U32_MAX; at = nodes[at].parent)
    {
        nodes[at].count += 1;
        nodes[at].dirty = 1;
        DBVH3BalanceNode(bvh, at);
    }

    return leaf.index;
}

void DBVH3Remove(struct DBVH3 *bvh, const u32 leaf)
{
    struct DBVH3Leaf *leaves = bvh->leaf.buf;
    struct DBVH3Node *nodes = bvh->node.buf;
    const u32 internal = leaves[leaf].parent;
    ds_PoolRemove(bvh->leaf, leaf);
    if (internal == U32_MAX)
    {
        bvh->root = U32_MAX;
        return;
    }

    /* (1) unlink: the sibling takes the parent node's place; every node above loses a leaf and is refitted */
    u32 sibling = nodes[internal].child[0];
    if (sibling == (DBVH3_LEAF | leaf))
    {
        sibling = nodes[internal].child[1];
    }

    const u32 grandparent = nodes[internal].parent;
    if (sibling & DBVH3_LEAF)
    {
        leaves[sibling & ~DBVH3_LEAF].parent = grandparent;
    }
    else
    {
        nodes[sibling].parent = grandparent;
    }

    if (grandparent == U32_MAX)
    {
        bvh->root = sibling;
    }
    else if (nodes[grandparent].child[0] == internal)
    {
        nodes[grandparent].child[0] = sibling;
    }
    else
    {
        nodes[grandparent].child[1] = sibling;
    }

    for (u32 at = grandparent; at != U32_MAX; at = nodes[at].parent)
    {
        const struct aabb *box[2];
        for (u32 s = 0; s < 2; ++s)
        {
            const u32 child = nodes[at].child[s];
            box[s] = (child & DBVH3_LEAF)
                ? &leaves[child & ~DBVH3_LEAF].bbox
                : &nodes[child].bbox;
        }

        nodes[at].bbox = BboxUnion(*box[0], *box[1]);
        nodes[at].count -= 1;
        nodes[at].dirty = 1;
    }

    /* (2) free the parent node: the last node moves into its slot, and its links follow it */
    const u32 last = bvh->node.count - 1;
    ds_CPoolRemoveAndSwap(bvh->node, internal);
    if (internal != last)
    {
        const struct DBVH3Node *moved = nodes + internal;
        if (moved->parent == U32_MAX)
        {
            bvh->root = internal;
        }
        else if (nodes[moved->parent].child[0] == last)
        {
            nodes[moved->parent].child[0] = internal;
        }
        else
        {
            nodes[moved->parent].child[1] = internal;
        }

        for (u32 s = 0; s < 2; ++s)
        {
            const u32 child = moved->child[s];
            if (child & DBVH3_LEAF)
            {
                leaves[child & ~DBVH3_LEAF].parent = internal;
            }
            else
            {
                nodes[child].parent = internal;
            }
        }
    }
}

void DBVH3Reinsert(struct DBVH3 *bvh, const u32 leaf, const struct aabb *bbox)
{
    struct DBVH3Leaf *leaves = bvh->leaf.buf;
    struct DBVH3Node *nodes = bvh->node.buf;
    leaves[leaf].bbox = *bbox;
    const u32 internal = leaves[leaf].parent;
    if (internal == U32_MAX)
    {
        return;
    }

    /* (1) unlink: the sibling takes the parent node's place; every node above loses a leaf and is refitted */
    u32 sibling = nodes[internal].child[0];
    if (sibling == (DBVH3_LEAF | leaf))
    {
        sibling = nodes[internal].child[1];
    }

    const u32 grandparent = nodes[internal].parent;
    if (sibling & DBVH3_LEAF)
    {
        leaves[sibling & ~DBVH3_LEAF].parent = grandparent;
    }
    else
    {
        nodes[sibling].parent = grandparent;
    }

    if (grandparent == U32_MAX)
    {
        bvh->root = sibling;
    }
    else if (nodes[grandparent].child[0] == internal)
    {
        nodes[grandparent].child[0] = sibling;
    }
    else
    {
        nodes[grandparent].child[1] = sibling;
    }

    for (u32 at = grandparent; at != U32_MAX; at = nodes[at].parent)
    {
        const struct aabb *box[2];
        for (u32 s = 0; s < 2; ++s)
        {
            const u32 child = nodes[at].child[s];
            box[s] = (child & DBVH3_LEAF)
                ? &leaves[child & ~DBVH3_LEAF].bbox
                : &nodes[child].bbox;
        }

        nodes[at].bbox = BboxUnion(*box[0], *box[1]);
        nodes[at].count -= 1;
        nodes[at].dirty = 1;
    }

    /*
     * (2) the place: the search's best node; a subtree of fewer than rebuild_window_size leaves is not searched
     * but walked down to a leaf, through the child that grows least (child 0 on a tie)
     */
    u32 place = DBVH3FindNodeForReinsertion(bvh, bbox, bvh->rebuild_window_size);
    if (!(place & DBVH3_LEAF) && nodes[place].count < bvh->rebuild_window_size)
    {
        while (!(place & DBVH3_LEAF))
        {
            f32 growth[2];
            for (u32 s = 0; s < 2; ++s)
            {
                const u32 child = nodes[place].child[s];
                const struct aabb *box = (child & DBVH3_LEAF)
                    ? &leaves[child & ~DBVH3_LEAF].bbox
                    : &nodes[child].bbox;
                const struct aabb box_union = BboxUnion(*box, *bbox);
                growth[s] = BodySah(&box_union) - BodySah(box);
            }

            u32 side = 0;
            if (growth[1] < growth[0])
            {
                side = 1;
            }

            place = nodes[place].child[side];
        }
    }

    /* (3) the leaf's old parent node takes that place and holds both; every node above gains a leaf and is refitted */
    u32 parent;
    u32 place_count = 1;
    const struct aabb *place_box;
    if (place & DBVH3_LEAF)
    {
        parent = leaves[place & ~DBVH3_LEAF].parent;
        place_box = &leaves[place & ~DBVH3_LEAF].bbox;
        leaves[place & ~DBVH3_LEAF].parent = internal;
    }
    else
    {
        parent = nodes[place].parent;
        place_box = &nodes[place].bbox;
        place_count = nodes[place].count;
        nodes[place].parent = internal;
    }

    if (parent == U32_MAX)
    {
        bvh->root = internal;
    }
    else if (nodes[parent].child[0] == place)
    {
        nodes[parent].child[0] = internal;
    }
    else
    {
        nodes[parent].child[1] = internal;
    }

    nodes[internal] = (struct DBVH3Node)
    {
        .bbox = BboxUnion(*place_box, *bbox),
        .child = { place, DBVH3_LEAF | leaf },
        .parent = parent,
        .count = place_count + 1,
        .dirty = 1,
    };
    leaves[leaf].parent = internal;
    for (u32 at = parent; at != U32_MAX; at = nodes[at].parent)
    {
        const struct aabb *box[2];
        for (u32 s = 0; s < 2; ++s)
        {
            const u32 child = nodes[at].child[s];
            box[s] = (child & DBVH3_LEAF)
                ? &leaves[child & ~DBVH3_LEAF].bbox
                : &nodes[child].bbox;
        }

        nodes[at].bbox = BboxUnion(*box[0], *box[1]);
        nodes[at].count += 1;
        nodes[at].dirty = 1;
    }
}

void DBVH3RebuildPartial1(struct DBVH3 *bvh, const u32 rotations)
{
    if (bvh->root == U32_MAX || (bvh->root & DBVH3_LEAF))
    {
        return;
    }

    const struct DBVH3Leaf *leaves = bvh->leaf.buf;
    const struct DBVH3Node *nodes = bvh->node.buf;

    /* (1) find the old point: follow the path from the root as far as it still exists */
    u64 path = bvh->rebuild_path;
    enum DBVH3Move next = bvh->rebuild_next;
    u32 at = bvh->root;
    u32 depth = 0;
    while (depth < bvh->rebuild_depth && !(at & DBVH3_LEAF))
    {
        at = nodes[at].child[(path >> depth) & 1];
        depth += 1;
    }

    if (depth < bvh->rebuild_depth)
    {
        next = DBVH3_LEFT;
    }

    /* (2) sweep on; a point deeper than the path can hold is walked out of, past the count */
    u32 attempts = 0;
    while (attempts < rotations || depth > 64)
    {
        switch (next)
        {
            case DBVH3_LEFT:
            {
                if (at & DBVH3_LEAF)
                {
                    const u32 parent = leaves[at & ~DBVH3_LEAF].parent;
                    next = (nodes[parent].child[0] == at)
                        ? DBVH3_RIGHT
                        : DBVH3_UP;
                }
                else
                {
                    if (depth < 64)
                    {
                        path &= ~((u64) 1 << depth);
                    }

                    at = nodes[at].child[0];
                    depth += 1;
                }
            } break;

            case DBVH3_RIGHT:
            {
                const u32 parent = (at & DBVH3_LEAF)
                    ? leaves[at & ~DBVH3_LEAF].parent
                    : nodes[at].parent;
                if (depth <= 64)
                {
                    path |= (u64) 1 << (depth - 1);
                }

                at = nodes[parent].child[1];
                next = DBVH3_LEFT;
            } break;

            case DBVH3_UP:
            {
                at = (at & DBVH3_LEAF)
                    ? leaves[at & ~DBVH3_LEAF].parent
                    : nodes[at].parent;
                depth -= 1;
                DBVH3BalanceNode(bvh, at);
                attempts += 1;
                next = DBVH3_LEFT;
                if (depth > 0)
                {
                    next = (nodes[nodes[at].parent].child[0] == at)
                        ? DBVH3_RIGHT
                        : DBVH3_UP;
                }
            } break;
        }
    }

    bvh->rebuild_path = path;
    bvh->rebuild_depth = depth;
    bvh->rebuild_next = next;
}

/*
 * After Bittner, Hapala, Havran (2013). Selection: three steps of four go to the worst nodes of a scan (3.4): the
 * next DBVH3_SCAN_FACTOR nodes of the node pool per such step are measured by the paper's inefficiency (the
 * node's area, times its area over its children's mean area, times its area over its smaller child's area; a
 * child without area: the node's area alone), the worst get a step, the worst first, and their smaller child
 * moves. Every fourth step goes to the next node in pool order, its first child on one pass over the pool and
 * its second on the next, so that every node is reached (the paper switches to random selection, 3.5). A step
 * (3.3, in the variant of 3.5 that takes out one child, which never raises the tree's area): the child leaves
 * the tree with everything under it, the node's other child takes the node's place, and the child is put back
 * merged with the node DBVH3FindNodeForReinsertion returns, under the same inner node.
 */
#define DBVH3_SCAN_FACTOR   8

void DBVH3RebuildPartial2(struct DBVH3 *bvh, const u32 count)
{
    struct DBVH3Leaf *leaves = bvh->leaf.buf;
    struct DBVH3Node *nodes = bvh->node.buf;
    if (bvh->node.count == 0 || count == 0)
    {
        return;
    }

    struct arena *tmp = ArenaPushScratch();
    const u32 order_count = (bvh->rebuild_step + count)/4 - bvh->rebuild_step/4;
    bvh->rebuild_step += count;

    /* step_side: the child to move, 0 or 1; 2: the smaller one */
    u32 *step_node = ArenaPush(tmp, count*sizeof(u32));
    u32 *step_side = ArenaPush(tmp, count*sizeof(u32));
    u32 step_count = 0;

    const u32 selected_max = U32Min(count - order_count, bvh->node.count);
    u32 scan_count = bvh->node.count;
    if (selected_max <= bvh->node.count / DBVH3_SCAN_FACTOR)
    {
        scan_count = DBVH3_SCAN_FACTOR*selected_max;
    }

    struct MQ worst = MQAlloc(tmp, selected_max, NOT_GROWABLE);
    for (u32 i = 0; i < scan_count; ++i)
    {
        const u32 index = bvh->rebuild_cursor % bvh->node.count;
        bvh->rebuild_cursor = index + 1;
        f32 child_area[2];
        for (u32 s = 0; s < 2; ++s)
        {
            const u32 child = nodes[index].child[s];
            child_area[s] = (child & DBVH3_LEAF)
                ? BodySah(&leaves[child & ~DBVH3_LEAF].bbox)
                : BodySah(&nodes[child].bbox);
        }

        const f32 area = BodySah(&nodes[index].bbox);
        const f32 smaller = (child_area[1] < child_area[0])
            ? child_area[1]
            : child_area[0];
        const f32 denominator = 0.5f*(child_area[0] + child_area[1])*smaller;
        f32 measure = area;
        if (denominator > 0.0f)
        {
            measure = area*area*area / denominator;
        }

        if (worst.count < selected_max)
        {
            MQPush(&worst, index, measure);
        }
        else if (measure > MQPeek(&worst).f)
        {
            MQPop(&worst);
            MQPush(&worst, index, measure);
        }
    }

    step_count = worst.count;
    for (u32 i = step_count; i > 0; --i)
    {
        step_node[i - 1] = MQPop(&worst).u;
        step_side[i - 1] = 2;
    }

    for (u32 i = 0; i < order_count; ++i)
    {
        const u32 order = bvh->rebuild_order % (2*bvh->node.count);
        bvh->rebuild_order = order + 1;
        step_node[step_count] = order % bvh->node.count;
        step_side[step_count] = order / bvh->node.count;
        step_count += 1;
    }

    for (u32 step = 0; step < step_count; ++step)
    {
        const u32 internal = step_node[step];
        u32 side = step_side[step];
        if (side == 2)
        {
            f32 child_area[2];
            for (u32 s = 0; s < 2; ++s)
            {
                const u32 child = nodes[internal].child[s];
                child_area[s] = (child & DBVH3_LEAF)
                    ? BodySah(&leaves[child & ~DBVH3_LEAF].bbox)
                    : BodySah(&nodes[child].bbox);
            }

            side = 0;
            if (child_area[1] < child_area[0])
            {
                side = 1;
            }
        }

        const u32 moved = nodes[internal].child[side];
        const u32 sibling = nodes[internal].child[1 - side];
        const struct aabb *moved_box = (moved & DBVH3_LEAF)
            ? &leaves[moved & ~DBVH3_LEAF].bbox
            : &nodes[moved].bbox;

        /* (1) remove: the sibling takes the inner node's place, the boxes above are refitted */
        const u32 grandparent = nodes[internal].parent;
        if (sibling & DBVH3_LEAF)
        {
            leaves[sibling & ~DBVH3_LEAF].parent = grandparent;
        }
        else
        {
            nodes[sibling].parent = grandparent;
        }

        if (grandparent == U32_MAX)
        {
            bvh->root = sibling;
        }
        else if (nodes[grandparent].child[0] == internal)
        {
            nodes[grandparent].child[0] = sibling;
        }
        else
        {
            nodes[grandparent].child[1] = sibling;
        }

        const u32 moved_count = (moved & DBVH3_LEAF)
            ? 1
            : nodes[moved].count;
        for (u32 at = grandparent; at != U32_MAX; at = nodes[at].parent)
        {
            const struct aabb *box[2];
            for (u32 s = 0; s < 2; ++s)
            {
                const u32 child = nodes[at].child[s];
                box[s] = (child & DBVH3_LEAF)
                    ? &leaves[child & ~DBVH3_LEAF].bbox
                    : &nodes[child].bbox;
            }

            nodes[at].bbox = BboxUnion(*box[0], *box[1]);
            nodes[at].count -= moved_count;
            nodes[at].dirty = 1;
        }

        /* (2) reinsert: merged with the best node, the inner node their parent again; the boxes above are refitted */
        const u32 best = DBVH3FindNodeForReinsertion(bvh, moved_box, 0);
        const struct aabb *best_box = (best & DBVH3_LEAF)
            ? &leaves[best & ~DBVH3_LEAF].bbox
            : &nodes[best].bbox;
        const u32 best_count = (best & DBVH3_LEAF)
            ? 1
            : nodes[best].count;
        u32 parent;
        if (best & DBVH3_LEAF)
        {
            parent = leaves[best & ~DBVH3_LEAF].parent;
            leaves[best & ~DBVH3_LEAF].parent = internal;
        }
        else
        {
            parent = nodes[best].parent;
            nodes[best].parent = internal;
        }

        if (parent == U32_MAX)
        {
            bvh->root = internal;
        }
        else if (nodes[parent].child[0] == best)
        {
            nodes[parent].child[0] = internal;
        }
        else
        {
            nodes[parent].child[1] = internal;
        }

        nodes[internal] = (struct DBVH3Node)
        {
            .bbox = BboxUnion(*moved_box, *best_box),
            .child = { best, moved },
            .parent = parent,
            .count = best_count + moved_count,
            .dirty = 1,
        };
        for (u32 at = parent; at != U32_MAX; at = nodes[at].parent)
        {
            const struct aabb *box[2];
            for (u32 s = 0; s < 2; ++s)
            {
                const u32 child = nodes[at].child[s];
                box[s] = (child & DBVH3_LEAF)
                    ? &leaves[child & ~DBVH3_LEAF].bbox
                    : &nodes[child].bbox;
            }

            nodes[at].bbox = BboxUnion(*box[0], *box[1]);
            nodes[at].count += moved_count;
            nodes[at].dirty = 1;
        }
    }

    ArenaPopScratch();
}

struct DBVH3UnitLeaf
{
    v3  center;
    u32 leaf;
};

struct DBVH3UnitRange
{
    u32 low;
    u32 high;
    u32 slot;
    u32 axis;
    f32 pivot;
};

#define DBVH3_UNIT_BINS 8

/*
 * The cut of a range of leaves by the binned surface area heuristic: on every axis the centres' bounds are split
 * into DBVH3_UNIT_BINS bins, and of the planes between two bins the one with the least
 * (area of the boxes left)*(leaves left) + (area right)*(leaves right) is taken. Without such a plane (all centres
 * in one bin on every axis) the cut is the middle of the longest axis (the lowest on a tie) of the centres' bounds.
 */
static void DBVH3UnitCut(u32 *axis, f32 *pivot, const struct DBVH3Leaf *leaves, const struct DBVH3UnitLeaf *unit_leaf, const u32 count, const v3 min, const v3 max)
{
    const v3 diff = V3Sub(max, min);
    *axis = 0;
    for (u32 a = 1; a < 3; ++a)
    {
        if (diff.buf[*axis] < diff.buf[a])
        {
            *axis = a;
        }
    }

    *pivot = min.buf[*axis] + diff.buf[*axis] / 2.0f;
    f32 cost_best = F32_INFINITY;
    for (u32 a = 0; a < 3; ++a)
    {
        if (!(diff.buf[a] > 0.0f))
        {
            continue;
        }

        struct aabb bin_box[DBVH3_UNIT_BINS];
        u32 bin_count[DBVH3_UNIT_BINS] = { 0 };
        for (u32 b = 0; b < DBVH3_UNIT_BINS; ++b)
        {
            bin_box[b].min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
            bin_box[b].max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
        }

        const f32 scale = (f32) DBVH3_UNIT_BINS / diff.buf[a];
        for (u32 i = 0; i < count; ++i)
        {
            u32 b = (u32) ((unit_leaf[i].center.buf[a] - min.buf[a])*scale);
            if (b >= DBVH3_UNIT_BINS)
            {
                b = DBVH3_UNIT_BINS - 1;
            }

            bin_box[b] = BboxUnion(bin_box[b], leaves[unit_leaf[i].leaf].bbox);
            bin_count[b] += 1;
        }

        /* right_cost[b]: the bins b and above */
        f32 right_cost[DBVH3_UNIT_BINS] = { 0 };
        struct aabb box = { .min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY), .max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY) };
        u32 box_count = 0;
        for (u32 b = DBVH3_UNIT_BINS - 1; b > 0; --b)
        {
            if (bin_count[b])
            {
                box = BboxUnion(box, bin_box[b]);
                box_count += bin_count[b];
            }

            if (box_count)
            {
                right_cost[b] = BodySah(&box)*(f32) box_count;
            }
        }

        box.min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
        box.max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
        box_count = 0;
        for (u32 b = 1; b < DBVH3_UNIT_BINS; ++b)
        {
            if (bin_count[b - 1])
            {
                box = BboxUnion(box, bin_box[b - 1]);
                box_count += bin_count[b - 1];
            }

            if (box_count == 0 || box_count == count)
            {
                continue;
            }

            const f32 cost = BodySah(&box)*(f32) box_count + right_cost[b];
            if (cost < cost_best)
            {
                cost_best = cost;
                *axis = a;
                *pivot = min.buf[a] + diff.buf[a]*((f32) b / (f32) DBVH3_UNIT_BINS);
            }
        }
    }
}

/*
 * Rebuild the subtree whose leaf_count >= 3 leaves are unit_leaf and whose leaf_count - 1 nodes are unit_node
 * (unit_node[0] its root). A range of leaves is cut (DBVH3UnitCut) and partitioned in place, both halves' centre
 * bounds taken on the way, as the dynamics rebuild phase does (ds_RebuildJobRange); a cut that leaves a side
 * empty splits the range by count. The new subtree is laid out in mem first and written into the unit's own nodes
 * only if its nodes' summed area is below area_before; the unit's root keeps its node, so nothing above it
 * changes. Returns 1 if the subtree was written.
 */
static u32 DBVH3UnitRebuild(struct arena *mem, struct DBVH3 *bvh, struct DBVH3UnitLeaf *unit_leaf, const u32 *unit_node, const u32 leaf_count, const v3 center_min, const v3 center_max, const f32 area_before)
{
    struct DBVH3Leaf *leaves = bvh->leaf.buf;
    struct DBVH3Node *nodes = bvh->node.buf;
    const u32 node_count = leaf_count - 1;

    ArenaPushRecord(mem);
    struct DBVH3UnitRange *range = ArenaPush(mem, leaf_count*sizeof(struct DBVH3UnitRange));
    struct aabb *slot_box = ArenaPush(mem, node_count*sizeof(struct aabb));
    u32 *slot_count = ArenaPush(mem, node_count*sizeof(u32));
    /* slot_child[2*slot + s]: a leaf (DBVH3_LEAF | index) or the slot of a node laid out later */
    u32 *slot_child = ArenaPush(mem, 2*node_count*sizeof(u32));

    u32 slot_next = 1;
    u32 range_count = 1;
    range[0] = (struct DBVH3UnitRange) { .low = 0, .high = leaf_count, .slot = 0 };
    DBVH3UnitCut(&range[0].axis, &range[0].pivot, leaves, unit_leaf, leaf_count, center_min, center_max);
    while (range_count)
    {
        range_count -= 1;
        const struct DBVH3UnitRange r = range[range_count];
        v3 min[2] = { V3(F32_INFINITY, F32_INFINITY, F32_INFINITY), V3(F32_INFINITY, F32_INFINITY, F32_INFINITY) };
        v3 max[2] = { V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY), V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY) };
        u32 low = r.low;
        u32 high = r.high;
        while (low < high)
        {
            while (low < high)
            {
                if (unit_leaf[low].center.buf[r.axis] >= r.pivot)
                {
                    break;
                }

                min[0] = V3Min(min[0], unit_leaf[low].center);
                max[0] = V3Max(max[0], unit_leaf[low].center);
                low += 1;
            }

            while (low < high)
            {
                if (unit_leaf[high - 1].center.buf[r.axis] < r.pivot)
                {
                    const struct DBVH3UnitLeaf tmp = unit_leaf[low];
                    unit_leaf[low] = unit_leaf[high - 1];
                    unit_leaf[high - 1] = tmp;
                    min[0] = V3Min(min[0], unit_leaf[low].center);
                    max[0] = V3Max(max[0], unit_leaf[low].center);
                    min[1] = V3Min(min[1], unit_leaf[high - 1].center);
                    max[1] = V3Max(max[1], unit_leaf[high - 1].center);
                    low += 1;
                    high -= 1;
                    break;
                }

                min[1] = V3Min(min[1], unit_leaf[high - 1].center);
                max[1] = V3Max(max[1], unit_leaf[high - 1].center);
                high -= 1;
            }
        }

        u32 count[2] = { low - r.low, r.high - low };
        if (count[0] == 0 || count[1] == 0)
        {
            count[0] = (r.high - r.low) / 2;
            count[1] = r.high - r.low - count[0];
            for (u32 s = 0; s < 2; ++s)
            {
                min[s] = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
                max[s] = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
            }

            for (u32 i = r.low; i < r.high; ++i)
            {
                const u32 s = i - r.low >= count[0];
                min[s] = V3Min(min[s], unit_leaf[i].center);
                max[s] = V3Max(max[s], unit_leaf[i].center);
            }
        }

        const u32 base[2] = { r.low, r.low + count[0] };
        for (u32 s = 0; s < 2; ++s)
        {
            if (count[s] == 1)
            {
                slot_child[2*r.slot + s] = DBVH3_LEAF | unit_leaf[base[s]].leaf;
            }
            else
            {
                slot_child[2*r.slot + s] = slot_next;
                range[range_count] = (struct DBVH3UnitRange) { .low = base[s], .high = base[s] + count[s], .slot = slot_next };
                DBVH3UnitCut(&range[range_count].axis, &range[range_count].pivot, leaves, unit_leaf + base[s], count[s], min[s], max[s]);
                range_count += 1;
                slot_next += 1;
            }
        }
    }

    /* a slot's children were laid out after it: boxes and counts from the last slot back */
    f32 area_after = 0.0f;
    for (u32 i = node_count; i > 0; --i)
    {
        const struct aabb *box[2];
        slot_count[i - 1] = 0;
        for (u32 s = 0; s < 2; ++s)
        {
            const u32 child = slot_child[2*(i - 1) + s];
            box[s] = (child & DBVH3_LEAF)
                ? &leaves[child & ~DBVH3_LEAF].bbox
                : &slot_box[child];
            slot_count[i - 1] += (child & DBVH3_LEAF)
                ? 1
                : slot_count[child];
        }

        slot_box[i - 1] = BboxUnion(*box[0], *box[1]);
        area_after += BodySah(&slot_box[i - 1]);
    }

    const u32 lower = area_after < area_before;
    if (lower)
    {
        for (u32 slot = 0; slot < node_count; ++slot)
        {
            const u32 index = unit_node[slot];
            for (u32 s = 0; s < 2; ++s)
            {
                u32 child = slot_child[2*slot + s];
                if (child & DBVH3_LEAF)
                {
                    leaves[child & ~DBVH3_LEAF].parent = index;
                }
                else
                {
                    child = unit_node[child];
                    nodes[child].parent = index;
                }

                nodes[index].child[s] = child;
            }

            nodes[index].bbox = slot_box[slot];
            nodes[index].count = slot_count[slot];
        }
    }
    ArenaPopRecord(mem);

    return lower;
}

/*
 * The sweep of DBVH3RebuildPartial1, same position and moves, with subtrees rebuilt on the way down: a node the
 * sweep enters with fewer than limit leaves counts as done and the sweep does not go into it; if a walk has
 * passed through it since its last rebuild (the dirty mark) it is rebuilt first (DBVH3UnitRebuild; one or two
 * leaves: left alone). limit is leaf_limit on one sweep over the tree and 2*leaf_limit on the next, so that two
 * neighbouring subtrees of one sweep are rebuilt as one on the other and leaves cross between them. The nodes
 * above, which the sweep arrives at on the way up, are refitted and rotated (DBVH3BalanceNode). The call ends
 * once the nodes of the rebuilt subtrees, counted twice (gathered, rebuilt), and the nodes and leaves arrived at
 * add up to node_budget.
 */
void DBVH3RebuildPartial3(struct DBVH3 *bvh, const u32 leaf_limit, const u32 node_budget)
{
    if (bvh->root == U32_MAX || (bvh->root & DBVH3_LEAF))
    {
        return;
    }

    ds_Assert(leaf_limit <= U32_MAX / 2);
    const struct DBVH3Leaf *leaves = bvh->leaf.buf;
    struct DBVH3Node *nodes = bvh->node.buf;
    struct arena *tmp = ArenaPushScratch();
    struct DBVH3UnitLeaf *unit_leaf = ArenaPush(tmp, 2*leaf_limit*sizeof(struct DBVH3UnitLeaf));
    u32 *unit_node = ArenaPush(tmp, 2*leaf_limit*sizeof(u32));
    u32 *stack = ArenaPush(tmp, (2*leaf_limit + 1)*sizeof(u32));

    /* (1) find the old point: follow the path from the root as far as it still exists */
    u64 path = bvh->rebuild_path;
    enum DBVH3Move next = bvh->rebuild_next;
    u32 at = bvh->root;
    u32 depth = 0;
    while (depth < bvh->rebuild_depth && !(at & DBVH3_LEAF))
    {
        at = nodes[at].child[(path >> depth) & 1];
        depth += 1;
    }

    if (depth < bvh->rebuild_depth)
    {
        next = DBVH3_LEFT;
    }

    /* (2) sweep on; a point deeper than the path can hold is walked out of, past the budget */
    u32 work = 0;
    while (work < node_budget || depth > 64)
    {
        switch (next)
        {
            case DBVH3_LEFT:
            {
                const u32 limit = leaf_limit << (bvh->rebuild_sweep & 1);
                if (!(at & DBVH3_LEAF) && nodes[at].count >= limit)
                {
                    if (depth < 64)
                    {
                        path &= ~((u64) 1 << depth);
                    }

                    at = nodes[at].child[0];
                    depth += 1;
                    break;
                }

                /* a leaf, or a subtree under the limit */
                work += 1;
                if (!(at & DBVH3_LEAF) && nodes[at].count >= 3 && nodes[at].dirty)
                {
                    v3 center_min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
                    v3 center_max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
                    f32 area = 0.0f;
                    u32 leaf_count = 0;
                    u32 node_count = 0;
                    u32 sc = 1;
                    stack[0] = at;
                    while (sc)
                    {
                        sc -= 1;
                        const u32 index = stack[sc];
                        if (index & DBVH3_LEAF)
                        {
                            const struct aabb *box = &leaves[index & ~DBVH3_LEAF].bbox;
                            unit_leaf[leaf_count] = (struct DBVH3UnitLeaf)
                            {
                                .center = V3Scale(V3Add(box->min, box->max), 0.5f),
                                .leaf = index & ~DBVH3_LEAF,
                            };
                            center_min = V3Min(center_min, unit_leaf[leaf_count].center);
                            center_max = V3Max(center_max, unit_leaf[leaf_count].center);
                            leaf_count += 1;
                        }
                        else
                        {
                            nodes[index].dirty = 0;
                            unit_node[node_count] = index;
                            node_count += 1;
                            area += BodySah(&nodes[index].bbox);
                            stack[sc] = nodes[index].child[1];
                            stack[sc + 1] = nodes[index].child[0];
                            sc += 2;
                        }
                    }

                    DBVH3UnitRebuild(tmp, bvh, unit_leaf, unit_node, leaf_count, center_min, center_max, area);
                    work += 2*(leaf_count + node_count);
                }

                /* at is done; the root: the sweep is complete */
                if (depth == 0)
                {
                    bvh->rebuild_sweep += 1;
                    next = DBVH3_LEFT;
                }
                else
                {
                    const u32 parent = (at & DBVH3_LEAF)
                        ? leaves[at & ~DBVH3_LEAF].parent
                        : nodes[at].parent;
                    next = (nodes[parent].child[0] == at)
                        ? DBVH3_RIGHT
                        : DBVH3_UP;
                }
            } break;

            case DBVH3_RIGHT:
            {
                const u32 parent = (at & DBVH3_LEAF)
                    ? leaves[at & ~DBVH3_LEAF].parent
                    : nodes[at].parent;
                if (depth <= 64)
                {
                    path |= (u64) 1 << (depth - 1);
                }

                at = nodes[parent].child[1];
                next = DBVH3_LEFT;
            } break;

            case DBVH3_UP:
            {
                at = (at & DBVH3_LEAF)
                    ? leaves[at & ~DBVH3_LEAF].parent
                    : nodes[at].parent;
                depth -= 1;
                DBVH3BalanceNode(bvh, at);
                work += 1;
                if (depth == 0)
                {
                    bvh->rebuild_sweep += 1;
                    next = DBVH3_LEFT;
                }
                else
                {
                    next = (nodes[nodes[at].parent].child[0] == at)
                        ? DBVH3_RIGHT
                        : DBVH3_UP;
                }
            } break;
        }
    }

    bvh->rebuild_path = path;
    bvh->rebuild_depth = depth;
    bvh->rebuild_next = next;
    ArenaPopScratch();
}

ds_Array(u32) DBVH3Query(struct arena *mem, const struct DBVH3 *bvh, const struct aabb *bbox, const u32 filter, const i32 group)
{
    if (bvh->root == U32_MAX) { return (ds_Array(u32)) { .buf = NULL, .length = 0, .base = U32_MAX }; }
    const struct DBVH3Leaf *leaves = bvh->leaf.buf;
    const struct DBVH3Node *nodes = bvh->node.buf;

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

    const struct aabb *root_box = (bvh->root & DBVH3_LEAF)
        ? &leaves[bvh->root & ~DBVH3_LEAF].bbox
        : &nodes[bvh->root].bbox;
    if (AabbTest(bbox, root_box))
    {
        stack[sc] = bvh->root;
        sc += 1;
    }

    while (sc--)
    {
        const u32 at = stack[sc];
        if (at & DBVH3_LEAF)
        {
            const struct DBVH3Leaf *l = leaves + (at & ~DBVH3_LEAF);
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
        else
        {
            /* room for both children before either is pushed */
            if (sc + 2 > stack_arr.len)
            {
                LogString(T_PHYSICS, S_FATAL, "out-of-memory in query stack, increase arena size!");
                FatalCleanupAndExit();
            }

            /* the right child first: the left one is visited first */
            for (u32 k = 0; k < 2; ++k)
            {
                const u32 child = nodes[at].child[1 - k];
                const struct aabb *box = (child & DBVH3_LEAF)
                    ? &leaves[child & ~DBVH3_LEAF].bbox
                    : &nodes[child].bbox;
                if (AabbTest(bbox, box))
                {
                    stack[sc] = child;
                    sc += 1;
                }
            }
        }
    }

    ArenaPopScratch();

    ArenaPopPacked(mem, (mem_arr.len - query.length)*sizeof(u32));

    return query;
}

ds_Array(u32) DBVH3QueryOnGreaterBody(struct arena *mem, const struct DBVH3 *bvh, const struct DBVH3Leaf *leaf, const struct ds_BitSet *dirty, const u32 filter)
{
    if (bvh->root == U32_MAX) { return (ds_Array(u32)) { .buf = NULL, .length = 0, .base = U32_MAX }; }
    const struct DBVH3Leaf *leaves = bvh->leaf.buf;
    const struct DBVH3Node *nodes = bvh->node.buf;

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

    const struct aabb *root_box = (bvh->root & DBVH3_LEAF)
        ? &leaves[bvh->root & ~DBVH3_LEAF].bbox
        : &nodes[bvh->root].bbox;
    if (AabbTest(&leaf->bbox, root_box))
    {
        stack[sc] = bvh->root;
        sc += 1;
    }

    const u32 body = leaf->pool_flags;
    while (sc--)
    {
        const u32 at = stack[sc];
        if (at & DBVH3_LEAF)
        {
            const struct DBVH3Leaf *l = leaves + (at & ~DBVH3_LEAF);
            const u32 accept = (l->group == leaf->group && leaf->group != 0)
                ? leaf->group > 0
                : !(l->category & filter);
            if (accept && (body < l->pool_flags || (body != l->pool_flags && !ds_BitSetGet(dirty, l->shape))))
            {
                if (query.length == mem_arr.len)
                {
                    LogString(T_PHYSICS, S_FATAL, "out-of-memory in query set, increase arena size!");
                    FatalCleanupAndExit();
                }

                query.buf[query.length] = l->shape;
                query.length += 1;
            }
        }
        else
        {
            /* room for both children before either is pushed */
            if (sc + 2 > stack_arr.len)
            {
                LogString(T_PHYSICS, S_FATAL, "out-of-memory in query stack, increase arena size!");
                FatalCleanupAndExit();
            }

            /* the right child first: the left one is visited first */
            for (u32 k = 0; k < 2; ++k)
            {
                const u32 child = nodes[at].child[1 - k];
                const struct aabb *box = (child & DBVH3_LEAF)
                    ? &leaves[child & ~DBVH3_LEAF].bbox
                    : &nodes[child].bbox;
                if (AabbTest(&leaf->bbox, box))
                {
                    stack[sc] = child;
                    sc += 1;
                }
            }
        }
    }

    ArenaPopScratch();

    ArenaPopPacked(mem, (mem_arr.len - query.length)*sizeof(u32));

    return query;
}

void MeshConstruct(struct arena *mem, struct mesh *mesh, const u32 bin_count)
{
	ds_Assert(bin_count && bin_count <= 255);	/* bin indices are bytes */
	mesh->bvh = (struct BVHOld) { 0 };
	BTFlush(mesh->bvh.bt);
	mesh->leaf_tri = NULL;
	mesh->depth = 0;
	if (!mesh->tri_count)
	{
		return;
	}

	ProfZone;

	ArenaPushRecord(mem);
	const u32 max_node_count_required = 2*mesh->tri_count - 1;

	mesh->leaf_tri = ArenaPush(mem, mesh->tri_count*sizeof(u32));
	ds_PoolAlloc(mem, mesh->bvh.pool, max_node_count_required, NOT_GROWABLE);
    BTFlush(mesh->bvh.bt);

    struct arena *tmp1 = ArenaPushScratch();
    struct arena *tmp2 = ArenaPushScratch();
	struct aabb *axis_bin_bbox[3];
	u32 *axis_bin_tri_count[3];
	u8 *centroid_bin_map[3];
	centroid_bin_map[0] = ArenaPush(tmp1, mesh->tri_count*sizeof(u8));
	centroid_bin_map[1] = ArenaPush(tmp1, mesh->tri_count*sizeof(u8));
	centroid_bin_map[2] = ArenaPush(tmp1, mesh->tri_count*sizeof(u8));
	axis_bin_bbox[0] = ArenaPush(tmp1, bin_count*sizeof(struct aabb));
	axis_bin_bbox[1] = ArenaPush(tmp1, bin_count*sizeof(struct aabb));
	axis_bin_bbox[2] = ArenaPush(tmp1, bin_count*sizeof(struct aabb));
	axis_bin_tri_count[0] = ArenaPush(tmp1, bin_count*sizeof(u32));
	axis_bin_tri_count[1] = ArenaPush(tmp1, bin_count*sizeof(u32));
	axis_bin_tri_count[2] = ArenaPush(tmp1, bin_count*sizeof(u32));
	struct aabb *bbox_tri = ArenaPush(tmp1, mesh->tri_count*sizeof(struct aabb));
	struct memArray arr = ArenaPushAlignedAll(tmp1, sizeof(u32), 4);
    struct memArray depth_arr = ArenaPushAlignedAll(tmp2, sizeof(u32), 4);

	u32 success = 1;
	if (!mesh->bvh.pool.length 
			|| !mesh->leaf_tri 
			|| !centroid_bin_map[2] 
			|| !axis_bin_tri_count[2] 
			|| !axis_bin_bbox[2] 
			|| !arr.len 
			|| !bbox_tri)
	{
		success = 0;
		goto end;
	}

	u32 *node_stack = arr.addr;	
    u32 *depth_stack = depth_arr.addr;
	u32 node_stack_size = (u32) arr.len;
	u32 sc = 1;
    struct slot root = ds_PoolAdd(mesh->bvh.pool);
	BTAddRoot(mesh->bvh.bt, mesh->bvh.pool.buf, root.index);
	struct BVHOldNode *node = root.address;
	/* bt_child[0] = tri_first,
	 * bt_child[1] = tri_count */
	node->bt_child[0] = 0;
	node->bt_child[1] = mesh->tri_count;
	node->bbox = BboxTriangle(
				mesh->v[mesh->tri[0].buf[0]],
				mesh->v[mesh->tri[0].buf[1]],
				mesh->v[mesh->tri[0].buf[2]]);
	node_stack[0] = root.index;
    depth_stack[0] = 0;

	for (u32 i = 0; i < mesh->tri_count; ++i)
	{
		mesh->leaf_tri[i] = i;
		bbox_tri[i] = BboxTriangle(
				mesh->v[mesh->tri[i].buf[0]],
				mesh->v[mesh->tri[i].buf[1]],
				mesh->v[mesh->tri[i].buf[2]]);
		node->bbox = BboxUnion(node->bbox, bbox_tri[i]);
	}

	/* Process triangles from left to right, depth-first. */
	while (sc--)
	{
        if (mesh->depth < depth_stack[sc])
        {
            mesh->depth = depth_stack[sc];
        }
		node = mesh->bvh.pool.buf + node_stack[sc];
		const u32 tri_first = node->bt_child[0];
		const u32 tri_count = node->bt_child[1];
		if (tri_count == 1)
		{
			continue;
		}

		ProfZoneNamed("mesh->bvh construction iteration");
		const v3 bbox_max = node->bbox.max;
		const v3 bbox_min = node->bbox.min;

		u32 best_axis = U32_MAX;
		u32 best_split = U32_MAX;
		u32 best_left_count = 0;
		u32 best_right_count = 0;
		struct aabb best_bbox_left = { 0 };
		struct aabb best_bbox_right = { 0 };
		const f32 parent_sah = BodySah(&node->bbox);
		f32 best_score = F32_INFINITY;
		for (u32 axis = 0; axis < 3; axis++)
		{
			/* flat along this axis: no split possible, and the binning below would be 0/0 */
			const f32 extent = bbox_max.buf[axis] - bbox_min.buf[axis];
			ds_Assert(extent == extent);
			if (!(extent > 0.0f))
			{
				continue;
			}

			for (u32 bi = 0; bi < bin_count; ++bi)
			{
				axis_bin_tri_count[axis][bi] = 0;
			}

			for (u32 i = tri_first; i < tri_first + tri_count; ++i)
			{
				const u32 tri = mesh->leaf_tri[i];
				const f32 val = bin_count * (0.5f*(bbox_tri[tri].min.buf[axis] + bbox_tri[tri].max.buf[axis]) - bbox_min.buf[axis]) / (bbox_max.buf[axis] - bbox_min.buf[axis]);
				const u8 bi = (u8) F32Clamp(val, 0.0f, bin_count - 0.01f);
				centroid_bin_map[axis][tri] = bi;
				axis_bin_bbox[axis][bi] = (axis_bin_tri_count[axis][bi] > 0)
					? BboxUnion(axis_bin_bbox[axis][bi], bbox_tri[tri])
					: bbox_tri[tri];
				axis_bin_tri_count[axis][bi] += 1;
			}

			//TODO simplify bbox constructing by creating bbox array before loop so we can easily just bbox_left = [], bbox_right = [] 
			struct aabb bbox_left = { 0 };
			u32 left_count = 0;
			for (u32 split = 0; split < bin_count-1; ++split)
			{
				if (axis_bin_tri_count[axis][split] == 0)
				{
					continue;
				}

				bbox_left = (left_count == 0)
					? axis_bin_bbox[axis][split]
					: BboxUnion(bbox_left, axis_bin_bbox[axis][split]);
				left_count += axis_bin_tri_count[axis][split];

				const u32 right_count = node->bt_child[1] - left_count;
				if (right_count == 0)
				{
					break;
				}

				u32 bi = split + 1;
				for (; axis_bin_tri_count[axis][bi] == 0; ++bi);

				struct aabb bbox_right = axis_bin_bbox[axis][bi++];
				for (; bi < bin_count; bi++)
				{
					if (axis_bin_tri_count[axis][bi])
					{
						bbox_right = BboxUnion(bbox_right, axis_bin_bbox[axis][bi]);
					}
				}

				const f32 cost_traversal = COST_TRAVERSAL;
				const f32 cost_internal = COST_INTERNAL;
				const f32 left_cost = left_count*BodySah(&bbox_left)/parent_sah;
				const f32 right_cost = right_count*BodySah(&bbox_right)/parent_sah;
				const f32 score = cost_traversal + cost_internal*(left_cost + right_cost);
				if (score < best_score)
				{
					best_score = score;
					best_axis = axis;
					best_split = split;
					best_bbox_left = bbox_left;
					best_bbox_right = bbox_right;
					best_left_count = left_count;
					best_right_count = right_count;
				}
			}
		}

		if (best_left_count && best_right_count)
		{
			if (sc + 2 <= node_stack_size)
			{
				u32 left = tri_first;
				u32 right = tri_first + tri_count - 1;
				while (left < right)
				{
					const u32 tri = mesh->leaf_tri[left];
					if (centroid_bin_map[best_axis][tri] <= best_split)
					{
						left += 1;
					}
					else
					{
						mesh->leaf_tri[left] = mesh->leaf_tri[right];
						mesh->leaf_tri[right] = tri;
						right -= 1;
					}
				}


				const struct slot slot_left = ds_PoolAdd(mesh->bvh.pool);
                const struct slot slot_right = ds_PoolAdd(mesh->bvh.pool);

				BTAddChildren(mesh->bvh.bt, mesh->bvh.pool.buf, node_stack[sc], slot_left.index, slot_right.index);
				ds_Assert(slot_left.address && slot_right.address);

				struct BVHOldNode *child_left = slot_left.address;
				struct BVHOldNode *child_right = slot_right.address;

				child_left->bbox = best_bbox_left;
				child_left->bt_child[0] = tri_first;
				child_left->bt_child[1] = best_left_count;

				child_right->bbox = best_bbox_right;
				child_right->bt_child[0] = tri_first + best_left_count;
				child_right->bt_child[1] = best_right_count;

				node_stack[sc] = slot_right.index;
				node_stack[sc+1] = slot_left.index;

                const u32 new_depth = depth_stack[sc] + 1;
                depth_stack[sc] = new_depth;
                depth_stack[sc+1] = new_depth;
				sc += 2;
			}
			else
			{
				sc = 0;
				success = 0;	
			}
		}
		
		ProfZoneEnd;
	}
	
end:
	if (success)
	{
		ArenaRemoveRecord(mem);
	}
	else
	{
		ArenaPopRecord(mem);
		const u64 size_required = ds_PoolAllocMemoryRequirement(max_node_count_required, sizeof(struct BVHOldNode))
			+ mesh->tri_count*sizeof(u32) 
			+ mesh->tri_count*sizeof(struct aabb)
			+ 3*mesh->tri_count*sizeof(u8) 
			+ 3*bin_count*(sizeof(struct aabb) + sizeof(u32));
		Log(T_SYSTEM, S_ERROR, "Failed to allocate bvh from triangle mesh, minimum size required: %lu", size_required);
		mesh->bvh = (struct BVHOld) { 0 };
		BTFlush(mesh->bvh.bt);
		mesh->leaf_tri = NULL;
		mesh->depth = 0;
	}

    ArenaPopScratch();
    ArenaPopScratch();

	BVHOldValidate(&mesh->bvh);

	ProfZoneEnd;
}

struct aabb MeshBbox(const struct mesh *mesh)
{
	return BboxVertexSet(mesh->v, mesh->v_count);
}

ds_Array(u32) MeshQuery(struct arena *mem, const struct mesh *mesh, const struct aabb *bbox)
{
    ds_Array(u32) tri = { .buf = NULL, .length = 0, .base = U32_MAX };
    if (BTLeafCount(mesh->bvh.bt) < 1)
    {
        return tri;
    }

    struct memArray mem_arr = ArenaPushAlignedAll(mem, sizeof(u32), sizeof(u32));
    tri.buf = mem_arr.addr;

    struct arena *tmp = ArenaPushScratch();
    const struct BVHOldNode *node = mesh->bvh.pool.buf;
    const struct BVHOldNode **stack = ArenaPush(tmp, (mesh->depth + 1)*sizeof(struct BVHOldNode *));
    u32 stack_count = 0;
    const struct BVHOldNode *root = node + mesh->bvh.bt.root;
    if (AabbTest(bbox, &root->bbox))
    {
        stack[stack_count++] = root;
    }

    while (stack_count)
    {
        const struct BVHOldNode *n = stack[--stack_count];
        if (BTLeafCheck(n))
        {
            const u32 first = n->bt_child[0];
            const u32 count = n->bt_child[1];
            if (tri.length + count > mem_arr.len)
            {
                Log(T_PHYSICS, S_FATAL, "Out of memory in %s", __func__);
                FatalCleanupAndExit();
            }

            for (u32 i = first; i < first + count; ++i)
            {
                tri.buf[tri.length++] = mesh->leaf_tri[i];
            }
        }
        else
        {
            const struct BVHOldNode *left = node + n->bt_child[0];
            const struct BVHOldNode *right = node + n->bt_child[1];
            if (AabbTest(bbox, &right->bbox))
            {
                ds_Assert(stack_count < mesh->depth + 1);
                stack[stack_count++] = right;
            }

            if (AabbTest(bbox, &left->bbox))
            {
                ds_Assert(stack_count < mesh->depth + 1);
                stack[stack_count++] = left;
            }
        }
    }

    ArenaPopScratch();

    ArenaPopPacked(mem, (mem_arr.len - tri.length)*sizeof(u32));

    return tri;
}

/* the box's queue key: the entry t into its volume (0 if the origin is inside), F32_INFINITY on a miss */
static f32 BVHOldNodeRayCastParameter(const struct rayAabb *ray, const struct aabb *bbox)
{
	const intv t = AabbRayCastInterval(ray, bbox);
	const f32 t_entry = F32Max(t.low, 0.0f);
	return (t_entry <= t.high)
		? t_entry
		: F32_INFINITY;
}

struct BVHOldCastInfo BVHOldRayCastInit(struct arena *mem, const struct BVHOld *bvh, const struct ray *ray)
{
	struct BVHOldCastInfo info =
	{
		.hit = u32f32_inline(U32_MAX, F32_INFINITY),
		.node = (struct BVHOldNode *) bvh->pool.buf,
		.ray = RayAabb(ray),
		.bvh = bvh,
	};

	if (bvh->bt.count) 
	{
		const f32 root_hit_param = BVHOldNodeRayCastParameter(&info.ray, &info.node[info.bvh->bt.root].bbox);
		if (root_hit_param < F32_INFINITY) 
		{
			info.hit_queue = MQAllocAll(mem);
			MQPush(&info.hit_queue, bvh->bt.root, root_hit_param);
		}
	}

	return info;
}

struct BVHOldCastInfo BVHOldAabbCastInit(struct arena *mem, const struct BVHOld *bvh, const struct aabb *box, const v3 translation)
{
	const struct ray ray = { .origin = V3Zero(), .dir = translation };
	struct BVHOldCastInfo info =
	{
		.hit = u32f32_inline(U32_MAX, F32_INFINITY),
		.node = (struct BVHOldNode *) bvh->pool.buf,
		.ray = RayAabb(&ray),
		.bvh = bvh,
	};

	info.ray.origin = *box;

	if (bvh->bt.count)
	{
		const f32 root_hit_param = BVHOldNodeRayCastParameter(&info.ray, &info.node[info.bvh->bt.root].bbox);
		if (root_hit_param < F32_INFINITY)
		{
			info.hit_queue = MQAllocAll(mem);
			MQPush(&info.hit_queue, bvh->bt.root, root_hit_param);
		}
	}

	return info;
}

void BVHOldCastTestAndPushChildren(struct BVHOldCastInfo *info, const u32f32 popped_tuple)
{
	const struct BVHOldNode *node = info->node;
	const f32 distance_left = BVHOldNodeRayCastParameter(&info->ray, &node[node[popped_tuple.u].bt_child[0]].bbox);
	const f32 distance_right = BVHOldNodeRayCastParameter(&info->ray, &node[node[popped_tuple.u].bt_child[1]].bbox);

	if (distance_left < F32_INFINITY)
	{
		MQPush(&info->hit_queue, info->node[popped_tuple.u].bt_child[0], distance_left);
	}

	if (distance_right < F32_INFINITY)
	{
		if (info->hit_queue.count == info->hit_queue.length)
		{
			LogString(T_SYSTEM, S_FATAL, "distance queue in bvh_raycast OOM, aborting");
			FatalCleanupAndExit();
		}
		MQPush(&info->hit_queue, info->node[popped_tuple.u].bt_child[1], distance_right);
	}
}
