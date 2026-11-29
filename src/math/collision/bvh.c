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


struct BVH DBVHAlloc(struct arena *mem, const u32 initial_length, const u32 growable)
{
	ds_Assert(!mem || !growable);
	struct BVH bvh = { .heap_allocated = !mem };
	bvh.leaf_set = ds_BitSetAlloc(mem, initial_length, 0, growable);
	bvh.internal_set = ds_BitSetAlloc(mem, initial_length, 0, growable);
	bvh.cost_queue = MQAAlloc(NULL, COST_QUEUE_INITIAL_COUNT, growable);
	ds_PoolAlloc(mem, bvh.pool, initial_length, growable);

    BTFlush(bvh.bt);

	return bvh;
}

void BVHFree(struct BVH *bvh)
{
    ds_BitSetDealloc(&bvh->internal_set);
    ds_BitSetDealloc(&bvh->leaf_set);
    ds_PoolDealloc(bvh->pool);
	MQADealloc(&bvh->cost_queue);
}

/* a node: bt_child[2], bt_parent and bbox, little-endian */
#define BVH_NODE_SERIALIZE_SIZE (4*sizeof(u32) + 6*sizeof(f32))

static u64 BVHNodeSerializeSize(const struct BVHNode *node)
{
	return BVH_NODE_SERIALIZE_SIZE;
}

static void BVHNodeSerialize(struct SS *ss, const struct BVHNode *node)
{
	SSWriteU32LeN(ss, node->bt_child, 2);
	SSWriteU32Le(ss, node->bt_parent);
	SSWriteU32Le(ss, node->pool_flags);
	V3Serialize(ss, node->bbox.min);
	V3Serialize(ss, node->bbox.max);
}

static u32 BVHNodeTryDeserialize(struct SS *ss, struct BVHNode *node)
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

DEFINE_POOL_SERIALIZE(BVHNode, BVHNode)

u64 BVHSerializeSize(const struct BVH *bvh)
{
	return 2*sizeof(u32) 
		+ ds_BitSetSerializeSize(&bvh->leaf_set) 
		+ ds_BitSetSerializeSize(&bvh->internal_set) 
		+ BVHNodePoolSerializeSize(&bvh->pool);
}

void BVHSerialize(struct SS *ss, const struct BVH *bvh)
{
	ds_Assert(BVHSerializeSize(bvh) <= SSBytesLeft(ss));

	SSWriteU32Le(ss, bvh->bt.root);
	SSWriteU32Le(ss, bvh->bt.count);
	ds_BitSetSerialize(ss, &bvh->leaf_set);
	ds_BitSetSerialize(ss, &bvh->internal_set);
	BVHNodePoolSerialize(ss, &bvh->pool);
}

u32 BVHTryDeserialize(struct arena *mem, struct SS *ss, struct BVH *bvh, const u32 growable)
{
	const u64 bit_index = ss->bit_index;
	const u64 mem_left = (mem) ? mem->mem_left : 0;
	*bvh = (struct BVH) { .heap_allocated = !mem };
	BTFlush(bvh->bt);
	if (SSBytesLeft(ss) < 2*sizeof(u32))
	{
		return 0;
	}

	bvh->bt.root = SSReadU32Le(ss);
	bvh->bt.count = SSReadU32Le(ss);
	if (!ds_BitSetTryDeserialize(mem, ss, &bvh->leaf_set, growable)
		|| !ds_BitSetTryDeserialize(mem, ss, &bvh->internal_set, growable)
		|| !BVHNodePoolTryDeserialize(mem, ss, &bvh->pool, growable))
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
		*bvh = (struct BVH) { .heap_allocated = !mem };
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

static f32 BVHCostRecursive(const struct BVH *bvh, const u32 index)
{
	f32 cost;
	
	const struct BVHNode *node = bvh->pool.buf;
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

f32 BVHCost(const struct BVH *bvh)
{
	return BVHCostRecursive(bvh, bvh->bt.root);
}

void DBVHFlush(struct BVH *bvh)
{
    ds_BitSetClear(&bvh->internal_set, 0);
    ds_BitSetClear(&bvh->leaf_set, 0);
	BTFlush(bvh->bt);
    ds_PoolFlush(bvh->pool);
	MQAFlush(&bvh->cost_queue);
}

static void DBVHInternalBalanceNode(struct BVH *bvh, const u32 node)
{
	struct BVHNode *nodes = bvh->pool.buf;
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

u32 DBVHInsert(struct BVH *bvh, const u32 body, const u32 shape, const u32 filtered_by, const struct aabb *bbox)
{
    ds_Assert(!(filtered_by & DS_FREE));
    struct slot leaf = ds_PoolAdd(bvh->pool);
    struct slot internal = { .address = NULL, .index = U32_MAX };
	if (bvh->bt.root == BT_INDEX_NULL)
	{
	    struct BVHNode *nodes = bvh->pool.buf;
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
	    struct BVHNode *nodes = bvh->pool.buf;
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
	//BVHValidate(bvh);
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

void DBVHRemove(struct BVH *bvh, const u32 index)
{
	struct BVHNode *nodes = bvh->pool.buf;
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

ds_Array(u32) BVHQuery(struct arena *mem, const struct BVH *bvh, const struct aabb *bbox, const u32 filter)
{
    if (BTLeafCount(bvh->bt) < 1) { return (ds_Array(u32)) { .buf = NULL, .length = 0, .base = U32_MAX }; }
	const struct BVHNode *nodes = bvh->pool.buf;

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
        const struct BVHNode *n = nodes + node_stack[ sc ];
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
        	const struct BVHNode *left = nodes + n->bt_child[0];
        	const struct BVHNode *right = nodes + n->bt_child[1];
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

ds_Array(u32) DBVHQueryOnGreaterBody(struct arena *mem, const struct BVH *bvh, const struct BVHNode *node, const struct ds_BitSet *dirty, const u32 filter)
{
	if (BTLeafCount(bvh->bt) < 1) { return (ds_Array(u32)) { .buf = NULL, .length = 0, .base = U32_MAX }; }
	const struct BVHNode *nodes = bvh->pool.buf;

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
        const struct BVHNode *n = nodes + node_stack[ sc ];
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
        	const struct BVHNode *left = nodes + n->bt_child[0];
        	const struct BVHNode *right = nodes + n->bt_child[1];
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

void BVHPropagateBoundingBoxesFromLeaves(struct BVH *bvh)
{
    ProfZone;

    struct BVHNode *n = bvh->pool.buf;
    BTI it;
    BTLRInit(it, bvh->pool.buf, bvh->bt.root);
    while (it.at != BT_INDEX_NULL)
    {
        struct BVHNode *p = n + it.at;
        if (!BTLeafCheck(p))
        {
            const struct BVHNode *c[2] =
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

void BVHValidate(const struct BVH *bvh)
{
	BTValidate(bvh->bt, bvh->pool.buf);
	if (bvh->bt.root == BT_INDEX_NULL) { return; }

	const struct BVHNode *node = bvh->pool.buf;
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

/********************************** DBVHWide **********************************/

#define DBVH_WIDE_ITEM  ((u32) 1 << 31)     /* a layout node's child: an item, not a layout node */
#define DBVH_WIDE_BINS  8

static void DBVHWideSlotSet(struct DBVHWideNode *node, const u32 slot, const u32 child, const struct aabb *box)
{
    node->min_x[slot] = box->min.x;
    node->min_y[slot] = box->min.y;
    node->min_z[slot] = box->min.z;
    node->max_x[slot] = box->max.x;
    node->max_y[slot] = box->max.y;
    node->max_z[slot] = box->max.z;
    node->child[slot] = child;
}

static struct aabb DBVHWideSlotBox(const struct DBVHWideNode *node, const u32 slot)
{
    return (struct aabb)
    {
        .min = V3(node->min_x[slot], node->min_y[slot], node->min_z[slot]),
        .max = V3(node->max_x[slot], node->max_y[slot], node->max_z[slot]),
    };
}

/* the union of the node's four slots; an empty slot's box, (+inf, -inf), adds nothing */
static struct aabb DBVHWideNodeBox(const struct DBVHWideNode *node)
{
    struct aabb box = DBVHWideSlotBox(node, 0);
    for (u32 s = 1; s < 4; ++s)
    {
        box = BboxUnion(box, DBVHWideSlotBox(node, s));
    }

    return box;
}

static u32 DBVHWideNodeAdd(struct DBVHWide *bvh)
{
    const struct aabb empty =
    {
        .min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY),
        .max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY),
    };
    const struct slot slot = ds_CPoolPush(bvh->node);
    struct DBVHWideNode *node = bvh->node.buf + slot.index;
    for (u32 s = 0; s < 4; ++s)
    {
        DBVHWideSlotSet(node, s, U32_MAX, &empty);
    }

    node->parent = U32_MAX;
    node->count = 0;
    node->dirty = 1;
    node->pad = 0;

    return slot.index;
}

/* free a node nothing links to any more: the last node moves into its slot, and its links follow it */
static void DBVHWideNodeRemove(struct DBVHWide *bvh, const u32 index)
{
    const u32 last = bvh->node.count - 1;
    ds_CPoolRemoveAndSwap(bvh->node, index);
    if (index != last)
    {
        struct DBVH3Leaf *leaves = bvh->leaf.buf;
        struct DBVHWideNode *nodes = bvh->node.buf;
        const struct DBVHWideNode *moved = nodes + index;
        if (moved->parent == U32_MAX)
        {
            bvh->root = index;
        }

        for (u32 s = 0; s < 4; ++s)
        {
            if (moved->parent != U32_MAX && nodes[moved->parent].child[s] == last)
            {
                nodes[moved->parent].child[s] = index;
            }

            const u32 child = moved->child[s];
            if (child == U32_MAX)
            {
                continue;
            }

            if (child & DBVH3_LEAF)
            {
                leaves[child & ~DBVH3_LEAF].parent = index;
            }
            else
            {
                nodes[child].parent = index;
            }
        }
    }
}

/*
 * From node index up to the root: delta leaves more and the dirty mark; the node's box into its slot in its
 * parent, up to the first slot that holds its node's box already (the boxes above it are unchanged then).
 */
static void DBVHWideRefit(struct DBVHWide *bvh, const u32 index, const u32 delta)
{
    struct DBVHWideNode *nodes = bvh->node.buf;
    u32 refit = 1;
    for (u32 at = index; at != U32_MAX; at = nodes[at].parent)
    {
        nodes[at].count += delta;
        nodes[at].dirty = 1;
        const u32 parent = nodes[at].parent;
        if (parent == U32_MAX || !refit)
        {
            continue;
        }

        u32 slot = 0;
        while (nodes[parent].child[slot] != at)
        {
            slot += 1;
        }

        const struct aabb box = DBVHWideNodeBox(nodes + at);
        const struct aabb old = DBVHWideSlotBox(nodes + parent, slot);
        if (AabbContains(&old, &box) && AabbContains(&box, &old))
        {
            refit = 0;
            continue;
        }

        DBVHWideSlotSet(nodes + parent, slot, at, &box);
    }
}

/*
 * For the node's four slots: the area (BodySah) of the slot's box, and of the slot's box united with bbox. An
 * empty slot's area is +inf and its union's is bbox's.
 */
static void DBVHWideSlotAreas(f32 area[4], f32 union_area[4], const struct DBVHWideNode *node, const struct aabb *bbox)
{
    const __m128 half = _mm_set1_ps(0.5f);
    const __m128 min_x = _mm_loadu_ps(node->min_x);
    const __m128 min_y = _mm_loadu_ps(node->min_y);
    const __m128 min_z = _mm_loadu_ps(node->min_z);
    const __m128 max_x = _mm_loadu_ps(node->max_x);
    const __m128 max_y = _mm_loadu_ps(node->max_y);
    const __m128 max_z = _mm_loadu_ps(node->max_z);
    __m128 hw_x = _mm_mul_ps(_mm_sub_ps(max_x, min_x), half);
    __m128 hw_y = _mm_mul_ps(_mm_sub_ps(max_y, min_y), half);
    __m128 hw_z = _mm_mul_ps(_mm_sub_ps(max_z, min_z), half);
    _mm_storeu_ps(area, _mm_add_ps(_mm_mul_ps(hw_x, _mm_add_ps(hw_y, hw_z)), _mm_mul_ps(hw_y, hw_z)));

    hw_x = _mm_mul_ps(_mm_sub_ps(_mm_max_ps(max_x, _mm_set1_ps(bbox->max.x)), _mm_min_ps(min_x, _mm_set1_ps(bbox->min.x))), half);
    hw_y = _mm_mul_ps(_mm_sub_ps(_mm_max_ps(max_y, _mm_set1_ps(bbox->max.y)), _mm_min_ps(min_y, _mm_set1_ps(bbox->min.y))), half);
    hw_z = _mm_mul_ps(_mm_sub_ps(_mm_max_ps(max_z, _mm_set1_ps(bbox->max.z)), _mm_min_ps(min_z, _mm_set1_ps(bbox->min.z))), half);
    _mm_storeu_ps(union_area, _mm_add_ps(_mm_mul_ps(hw_x, _mm_add_ps(hw_y, hw_z)), _mm_mul_ps(hw_y, hw_z)));
}

struct DBVHWide DBVHWideAlloc(struct arena *mem, const u32 initial_length, const u32 rebuild_window_size, const u32 growable)
{
    ds_Assert(!mem || !growable);
    ds_Assert(rebuild_window_size > 0);
    struct DBVHWide bvh =
    {
        .root = U32_MAX,
        .rebuild_window_size = rebuild_window_size,
    };
    ds_PoolAlloc(mem, bvh.leaf, initial_length, growable);
    ds_CPoolAlloc(mem, bvh.node, initial_length, growable);
    bvh.cost_queue = MQAlloc(NULL, COST_QUEUE_INITIAL_COUNT, growable);

    return bvh;
}

void DBVHWideFree(struct DBVHWide *bvh)
{
    MQDealloc(&bvh->cost_queue);
    ds_CPoolDealloc(bvh->node);
    ds_PoolDealloc(bvh->leaf);
}

void DBVHWideFlush(struct DBVHWide *bvh)
{
    ds_PoolFlush(bvh->leaf);
    ds_CPoolFlush(bvh->node);
    MQFlush(&bvh->cost_queue);
    bvh->root = U32_MAX;
    bvh->rebuild_cursor = 0;
    bvh->rebuild_sweep = 0;
}

void DBVHWideValidate(const struct DBVHWide *bvh)
{
    const struct DBVH3Leaf *leaves = bvh->leaf.buf;
    const struct DBVHWideNode *nodes = bvh->node.buf;
    if (bvh->root == U32_MAX)
    {
        ds_Assert(bvh->leaf.count == 0 && bvh->node.count == 0);
        return;
    }

    struct arena *tmp = ArenaPushScratch();
    u32 *stack = ArenaPush(tmp, (bvh->node.count + 1)*sizeof(u32));
    u32 leaf_count = 0;
    u32 node_count = 0;
    u32 sc = 1;
    stack[0] = bvh->root;
    ds_Assert(nodes[bvh->root].parent == U32_MAX);
    while (sc && node_count < bvh->node.count)
    {
        sc -= 1;
        const u32 at = stack[sc];
        const struct DBVHWideNode *node = nodes + at;
        u32 count = 0;
        u32 used = 0;
        node_count += 1;
        for (u32 s = 0; s < 4; ++s)
        {
            const u32 child = node->child[s];
            if (child == U32_MAX)
            {
                continue;
            }

            const struct aabb box = DBVHWideSlotBox(node, s);
            used += 1;
            if (child & DBVH3_LEAF)
            {
                const struct DBVH3Leaf *leaf = leaves + (child & ~DBVH3_LEAF);
                ds_Assert((child & ~DBVH3_LEAF) < bvh->leaf.count_max && ds_PoolSlotAllocated(leaf));
                ds_Assert(leaf->parent == at);
                ds_Assert(AabbContains(&box, &leaf->bbox) && AabbContains(&leaf->bbox, &box));
                leaf_count += 1;
                count += 1;
            }
            else
            {
                ds_Assert(child < bvh->node.count && nodes[child].parent == at);
                const struct aabb child_box = DBVHWideNodeBox(nodes + child);
                ds_Assert(AabbContains(&box, &child_box) && AabbContains(&child_box, &box));
                count += nodes[child].count;
                stack[sc] = child;
                sc += 1;
            }
        }

        ds_Assert(node->count == count);
        ds_Assert(used >= 2 || at == bvh->root);
    }

    ds_Assert(sc == 0 && leaf_count == bvh->leaf.count && node_count == bvh->node.count);
    ArenaPopScratch();
}

/*
 * Link leaf, whose bbox is set, into the tree at the place that adds the least area to its nodes. A best-first
 * search from the root prices, for every slot of a node it looks into:
 *      a free slot                         what the nodes above grow by
 *      a leaf, a node of limit leaves+     that, plus the area of a new node holding the slot's child and the leaf
 *      a node of fewer than limit leaves   that, plus what the node grows by, plus the leaf's own area: a place
 *                                          inside it, taken as a new node somewhere below
 * and looks into the nodes of limit leaves or more whose growth alone stays under the best price. Inside a node
 * of fewer than limit leaves (the whole tree, if the root is one) the place is the first free slot met on the way
 * down through the slot that grows least (the lowest on a tie), or a new node shared with the leaf that way ends at.
 */
static void DBVHWidePlace(struct DBVHWide *bvh, const u32 leaf, const u32 limit)
{
    struct DBVH3Leaf *leaves = bvh->leaf.buf;
    struct DBVHWideNode *nodes = bvh->node.buf;
    const struct aabb *bbox = &leaves[leaf].bbox;
    if (bvh->root == U32_MAX)
    {
        bvh->root = DBVHWideNodeAdd(bvh);
        nodes = bvh->node.buf;
        DBVHWideSlotSet(nodes + bvh->root, 0, DBVH3_LEAF | leaf, bbox);
        leaves[leaf].parent = bvh->root;
        DBVHWideRefit(bvh, bvh->root, 1);
        return;
    }

    /* (1) the search: slot `slot` of node at; no search under the limit: all of the root */
    const f32 bbox_cost = BodySah(bbox);
    u32 at = bvh->root;
    u32 slot = U32_MAX;
    if (nodes[bvh->root].count >= limit)
    {
        f32 best_cost = F32_INFINITY;
        MQPush(&bvh->cost_queue, bvh->root, 0.0f);
        while (bvh->cost_queue.count > 0)
        {
            const f32 inherited_cost = MQPeek(&bvh->cost_queue).f;
            if (inherited_cost >= best_cost)
            {
                break;
            }

            const u32 index = MQPop(&bvh->cost_queue).u;
            const struct DBVHWideNode *node = nodes + index;
            f32 area[4];
            f32 union_area[4];
            DBVHWideSlotAreas(area, union_area, node, bbox);
            for (u32 s = 0; s < 4; ++s)
            {
                const u32 child = node->child[s];
                if (child == U32_MAX)
                {
                    if (inherited_cost < best_cost)
                    {
                        best_cost = inherited_cost;
                        at = index;
                        slot = s;
                    }
                    continue;
                }

                const f32 pair_cost = inherited_cost + union_area[s];
                const f32 child_cost = pair_cost - area[s];
                if (!(child & DBVH3_LEAF) && nodes[child].count < limit)
                {
                    if (child_cost + bbox_cost < best_cost)
                    {
                        best_cost = child_cost + bbox_cost;
                        at = index;
                        slot = s;
                    }
                    continue;
                }

                if (pair_cost < best_cost)
                {
                    best_cost = pair_cost;
                    at = index;
                    slot = s;
                }

                if (!(child & DBVH3_LEAF) && child_cost < best_cost)
                {
                    MQPush(&bvh->cost_queue, child, child_cost);
                }
            }
        }
        MQFlush(&bvh->cost_queue);
    }

    /* (2) a free slot; a node under the limit: the way down inside it */
    u32 inside = U32_MAX;
    if (slot == U32_MAX)
    {
        inside = at;
    }
    else if (nodes[at].child[slot] == U32_MAX)
    {
        DBVHWideSlotSet(nodes + at, slot, DBVH3_LEAF | leaf, bbox);
        leaves[leaf].parent = at;
        DBVHWideRefit(bvh, at, 1);
        return;
    }
    else if (!(nodes[at].child[slot] & DBVH3_LEAF) && nodes[nodes[at].child[slot]].count < limit)
    {
        inside = nodes[at].child[slot];
    }

    while (inside != U32_MAX)
    {
        at = inside;
        f32 growth_least = F32_INFINITY;
        f32 area[4];
        f32 union_area[4];
        DBVHWideSlotAreas(area, union_area, nodes + at, bbox);
        for (u32 s = 0; s < 4; ++s)
        {
            if (nodes[at].child[s] == U32_MAX)
            {
                DBVHWideSlotSet(nodes + at, s, DBVH3_LEAF | leaf, bbox);
                leaves[leaf].parent = at;
                DBVHWideRefit(bvh, at, 1);
                return;
            }

            const f32 growth = union_area[s] - area[s];
            if (growth < growth_least)
            {
                growth_least = growth;
                slot = s;
            }
        }

        inside = U32_MAX;
        if (!(nodes[at].child[slot] & DBVH3_LEAF))
        {
            inside = nodes[at].child[slot];
        }
    }

    /* (3) a new node takes the slot: it holds what was there and the leaf */
    const u32 old = nodes[at].child[slot];
    const struct aabb old_box = DBVHWideSlotBox(nodes + at, slot);
    const u32 fresh = DBVHWideNodeAdd(bvh);
    nodes = bvh->node.buf;
    DBVHWideSlotSet(nodes + fresh, 0, old, &old_box);
    DBVHWideSlotSet(nodes + fresh, 1, DBVH3_LEAF | leaf, bbox);
    nodes[fresh].parent = at;
    nodes[at].child[slot] = fresh;
    leaves[leaf].parent = fresh;
    if (old & DBVH3_LEAF)
    {
        leaves[old & ~DBVH3_LEAF].parent = fresh;
        nodes[fresh].count = 1;
    }
    else
    {
        nodes[old].parent = fresh;
        nodes[fresh].count = nodes[old].count;
    }
    DBVHWideRefit(bvh, fresh, 1);
}

/* take leaf out of the tree: a node left with one child gives it to its parent, an emptied root goes */
static void DBVHWideUnlink(struct DBVHWide *bvh, const u32 leaf)
{
    const struct aabb empty =
    {
        .min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY),
        .max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY),
    };
    struct DBVH3Leaf *leaves = bvh->leaf.buf;
    struct DBVHWideNode *nodes = bvh->node.buf;
    const u32 at = leaves[leaf].parent;
    for (u32 s = 0; s < 4; ++s)
    {
        if (nodes[at].child[s] == (DBVH3_LEAF | leaf))
        {
            DBVHWideSlotSet(nodes + at, s, U32_MAX, &empty);
        }
    }
    DBVHWideRefit(bvh, at, (u32) -1);

    u32 used = 0;
    u32 only = 0;
    for (u32 s = 0; s < 4; ++s)
    {
        if (nodes[at].child[s] != U32_MAX)
        {
            used += 1;
            only = s;
        }
    }

    if (used > 1)
    {
        return;
    }

    if (used == 0)
    {
        DBVHWideNodeRemove(bvh, at);
        bvh->root = U32_MAX;
        return;
    }

    const u32 parent = nodes[at].parent;
    const u32 child = nodes[at].child[only];
    if (parent == U32_MAX)
    {
        /* the root keeps a lone leaf; a lone node becomes the root */
        if (!(child & DBVH3_LEAF))
        {
            nodes[child].parent = U32_MAX;
            bvh->root = child;
            DBVHWideNodeRemove(bvh, at);
        }

        return;
    }

    const struct aabb box = DBVHWideSlotBox(nodes + at, only);
    for (u32 s = 0; s < 4; ++s)
    {
        if (nodes[parent].child[s] == at)
        {
            DBVHWideSlotSet(nodes + parent, s, child, &box);
        }
    }

    if (child & DBVH3_LEAF)
    {
        leaves[child & ~DBVH3_LEAF].parent = parent;
    }
    else
    {
        nodes[child].parent = parent;
    }
    DBVHWideNodeRemove(bvh, at);
}

u32 DBVHWideInsert(struct DBVHWide *bvh, const u32 body, const u32 shape, const u32 category, const i32 group, const struct aabb *bbox)
{
    ds_Assert(!(body & DS_FREE));
    const struct slot leaf = ds_PoolAdd(bvh->leaf);
    bvh->leaf.buf[leaf.index] = (struct DBVH3Leaf)
    {
        .pool_flags = body,
        .bbox = *bbox,
        .category = category,
        .group = group,
        .shape = shape,
        .parent = U32_MAX,
    };
    DBVHWidePlace(bvh, leaf.index, 0);

    return leaf.index;
}

void DBVHWideRemove(struct DBVHWide *bvh, const u32 leaf)
{
    DBVHWideUnlink(bvh, leaf);
    ds_PoolRemove(bvh->leaf, leaf);
}

void DBVHWideReinsert(struct DBVHWide *bvh, const u32 leaf, const struct aabb *bbox)
{
    DBVHWideUnlink(bvh, leaf);
    bvh->leaf.buf[leaf].bbox = *bbox;
    DBVHWidePlace(bvh, leaf, bvh->rebuild_window_size);
}

struct DBVHWideItem
{
    struct aabb box;
    v3          center;
    u32         child;      /* DBVH3_LEAF | leaf, or a node */
    u32         count;      /* the leaves below */
};

struct DBVHWideLayout
{
    struct aabb box;
    u32         child[4];   /* DBVH_WIDE_ITEM | item, the index of a later layout node, or U32_MAX */
    u32         parent;
    u32         count;
};

struct DBVHWideWork
{
    u32 low;
    u32 high;
    u32 layout;
    v3  min;
    v3  max;
};

/*
 * Where to cut count items in two, whose centres lie in [min, max]: the binned surface area heuristic, as
 * DBVH3UnitCut, with an item counted as the leaves below it. The centres with centre[axis] < pivot make the one
 * side. The best of DBVH_WIDE_BINS - 1 planes on each axis by area x leaves, summed over both sides; if no plane
 * has items on both sides (all centres equal), the middle of the longest axis.
 */
static void DBVHWideCut(u32 *axis, f32 *pivot, const struct DBVHWideItem *item, const u32 count, const v3 min, const v3 max)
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

    struct aabb bin_box[3][DBVH_WIDE_BINS];
    u32 bin_count[3][DBVH_WIDE_BINS] = { 0 };
    f32 scale[3] = { 0 };
    for (u32 a = 0; a < 3; ++a)
    {
        if (diff.buf[a] > 0.0f)
        {
            scale[a] = (f32) DBVH_WIDE_BINS / diff.buf[a];
        }

        for (u32 b = 0; b < DBVH_WIDE_BINS; ++b)
        {
            bin_box[a][b].min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
            bin_box[a][b].max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
        }
    }

    u32 total = 0;
    for (u32 i = 0; i < count; ++i)
    {
        total += item[i].count;
        for (u32 a = 0; a < 3; ++a)
        {
            u32 b = (u32) ((item[i].center.buf[a] - min.buf[a])*scale[a]);
            if (b >= DBVH_WIDE_BINS)
            {
                b = DBVH_WIDE_BINS - 1;
            }

            bin_box[a][b] = BboxUnion(bin_box[a][b], item[i].box);
            bin_count[a][b] += item[i].count;
        }
    }

    f32 cost_best = F32_INFINITY;
    for (u32 a = 0; a < 3; ++a)
    {
        /* right_cost[b]: the bins b and above */
        f32 right_cost[DBVH_WIDE_BINS] = { 0 };
        struct aabb box =
        {
            .min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY),
            .max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY),
        };
        u32 box_count = 0;
        for (u32 b = DBVH_WIDE_BINS - 1; b > 0; --b)
        {
            if (bin_count[a][b])
            {
                box = BboxUnion(box, bin_box[a][b]);
                box_count += bin_count[a][b];
            }

            if (box_count)
            {
                right_cost[b] = BodySah(&box)*(f32) box_count;
            }
        }

        box.min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
        box.max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
        box_count = 0;
        for (u32 b = 1; b < DBVH_WIDE_BINS; ++b)
        {
            if (bin_count[a][b - 1])
            {
                box = BboxUnion(box, bin_box[a][b - 1]);
                box_count += bin_count[a][b - 1];
            }

            if (box_count == 0 || box_count == total)
            {
                continue;
            }

            const f32 cost = BodySah(&box)*(f32) box_count + right_cost[b];
            if (cost < cost_best)
            {
                cost_best = cost;
                *axis = a;
                *pivot = min.buf[a] + diff.buf[a]*((f32) b / (f32) DBVH_WIDE_BINS);
            }
        }
    }
}

/*
 * Partition item[range_low, range_high) in place about pivot on axis, as the dynamics rebuild phase does
 * (ds_RebuildJobRange). Returns the first side's count; min and max get both sides' centre bounds. A cut that
 * leaves a side empty splits the range by count.
 */
static u32 DBVHWidePartition(struct DBVHWideItem *item, v3 min[2], v3 max[2], const u32 range_low, const u32 range_high, const u32 axis, const f32 pivot)
{
    for (u32 s = 0; s < 2; ++s)
    {
        min[s] = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
        max[s] = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
    }

    u32 low = range_low;
    u32 high = range_high;
    while (low < high)
    {
        while (low < high)
        {
            if (item[low].center.buf[axis] >= pivot)
            {
                break;
            }

            min[0] = V3Min(min[0], item[low].center);
            max[0] = V3Max(max[0], item[low].center);
            low += 1;
        }

        while (low < high)
        {
            if (item[high - 1].center.buf[axis] < pivot)
            {
                const struct DBVHWideItem tmp = item[low];
                item[low] = item[high - 1];
                item[high - 1] = tmp;
                min[0] = V3Min(min[0], item[low].center);
                max[0] = V3Max(max[0], item[low].center);
                min[1] = V3Min(min[1], item[high - 1].center);
                max[1] = V3Max(max[1], item[high - 1].center);
                low += 1;
                high -= 1;
                break;
            }

            min[1] = V3Min(min[1], item[high - 1].center);
            max[1] = V3Max(max[1], item[high - 1].center);
            high -= 1;
        }
    }

    u32 first = low - range_low;
    if (first == 0 || first == range_high - range_low)
    {
        first = (range_high - range_low) / 2;
        for (u32 s = 0; s < 2; ++s)
        {
            min[s] = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
            max[s] = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
        }

        for (u32 i = range_low; i < range_high; ++i)
        {
            const u32 s = i - range_low >= first;
            min[s] = V3Min(min[s], item[i].center);
            max[s] = V3Max(max[s], item[i].center);
        }
    }

    return first;
}

/*
 * Rebuild the part of the tree under node root that lies above its items: the leaves, and the nodes of fewer than
 * item_limit leaves (none with item_limit 0: the whole subtree is rebuilt over its leaves). A range of items is
 * cut (DBVHWideCut) into up to four parts, a node's children: a part of one item is the item, a larger part a
 * node over its range; four items or fewer make one node. The new part is laid out in mem first and written only if its
 * nodes' summed area is lower: into the old nodes, the root keeping its node, with new nodes added if it needs
 * more; old nodes left over are put on free (free_count counted up) for the caller to free once it holds no node
 * index any more. Every old node is marked clean; a node written with fewer than item_limit leaves is marked
 * dirty, as it is a subtree of the level below now. item_max: an upper bound on the items. Returns the items
 * gathered.
 */
static u32 DBVHWideRebuild(struct arena *mem, struct DBVHWide *bvh, u32 *free, u32 *free_count, const u32 root, const u64 item_limit, const u32 item_max)
{
    const struct aabb empty =
    {
        .min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY),
        .max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY),
    };
    struct DBVH3Leaf *leaves = bvh->leaf.buf;
    struct DBVHWideNode *nodes = bvh->node.buf;

    ArenaPushRecord(mem);
    struct DBVHWideItem *item = ArenaPush(mem, item_max*sizeof(struct DBVHWideItem));
    u32 *old = ArenaPush(mem, item_max*sizeof(u32));
    u32 *stack = ArenaPush(mem, (3*item_max + 4)*sizeof(u32));
    struct DBVHWideLayout *layout = ArenaPush(mem, item_max*sizeof(struct DBVHWideLayout));
    struct DBVHWideWork *work = ArenaPush(mem, (item_max + 4)*sizeof(struct DBVHWideWork));

    /* (1) gather: an item's box is read from its slot */
    v3 center_min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
    v3 center_max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
    f32 area_before = 0.0f;
    u32 item_count = 0;
    u32 old_count = 0;
    u32 sc = 1;
    stack[0] = root;
    while (sc)
    {
        sc -= 1;
        struct DBVHWideNode *node = nodes + stack[sc];
        const struct aabb node_box = DBVHWideNodeBox(node);
        node->dirty = 0;
        old[old_count] = stack[sc];
        old_count += 1;
        area_before += BodySah(&node_box);
        for (u32 s = 0; s < 4; ++s)
        {
            const u32 child = node->child[s];
            if (child == U32_MAX)
            {
                continue;
            }

            u32 count = 1;
            if (!(child & DBVH3_LEAF))
            {
                count = nodes[child].count;
                if (count >= item_limit)
                {
                    stack[sc] = child;
                    sc += 1;
                    continue;
                }
            }

            struct DBVHWideItem *it = item + item_count;
            it->box = DBVHWideSlotBox(node, s);
            it->center = V3Scale(V3Add(it->box.min, it->box.max), 0.5f);
            it->child = child;
            it->count = count;
            center_min = V3Min(center_min, it->center);
            center_max = V3Max(center_max, it->center);
            item_count += 1;
        }
    }
    ds_Assert(item_count <= item_max && old_count <= item_max);

    if (item_count < 3)
    {
        ArenaPopRecord(mem);
        return item_count;
    }

    /* (2) lay the new part out */
    u32 layout_count = 1;
    u32 wc = 1;
    layout[0].parent = U32_MAX;
    work[0] = (struct DBVHWideWork) { .low = 0, .high = item_count, .layout = 0, .min = center_min, .max = center_max };
    while (wc)
    {
        wc -= 1;
        const struct DBVHWideWork w = work[wc];
        const u32 count = w.high - w.low;
        for (u32 s = 0; s < 4; ++s)
        {
            layout[w.layout].child[s] = U32_MAX;
        }

        if (count <= 4)
        {
            for (u32 i = 0; i < count; ++i)
            {
                layout[w.layout].child[i] = DBVH_WIDE_ITEM | (w.low + i);
            }
            continue;
        }

        u32 part_low[4];
        u32 part_count[4];
        v3 part_min[4];
        v3 part_max[4];
        u32 parts = 1;
        part_low[0] = w.low;
        part_count[0] = count;
        part_min[0] = w.min;
        part_max[0] = w.max;
        /*
         * up to three cuts: the largest part of more than four items is cut; with none left, the smallest part of
         * two or three, whose items move up a level; a part of four stays whole, a full node
         */
        for (u32 cut = 0; cut < 3; ++cut)
        {
            u32 target = U32_MAX;
            for (u32 i = 0; i < parts; ++i)
            {
                if (part_count[i] > 4 && (target == U32_MAX || part_count[i] > part_count[target]))
                {
                    target = i;
                }
            }

            if (target == U32_MAX)
            {
                for (u32 i = 0; i < parts; ++i)
                {
                    if ((part_count[i] == 2 || part_count[i] == 3) && (target == U32_MAX || part_count[i] < part_count[target]))
                    {
                        target = i;
                    }
                }
            }

            if (target == U32_MAX)
            {
                break;
            }

            u32 axis;
            f32 pivot;
            v3 min[2];
            v3 max[2];
            DBVHWideCut(&axis, &pivot, item + part_low[target], part_count[target], part_min[target], part_max[target]);
            const u32 first = DBVHWidePartition(item, min, max, part_low[target], part_low[target] + part_count[target], axis, pivot);
            part_low[parts] = part_low[target] + first;
            part_count[parts] = part_count[target] - first;
            part_min[parts] = min[1];
            part_max[parts] = max[1];
            part_count[target] = first;
            part_min[target] = min[0];
            part_max[target] = max[0];
            parts += 1;
        }

        for (u32 i = 0; i < parts; ++i)
        {
            if (part_count[i] == 1)
            {
                layout[w.layout].child[i] = DBVH_WIDE_ITEM | part_low[i];
                continue;
            }

            layout[w.layout].child[i] = layout_count;
            layout[layout_count].parent = w.layout;
            work[wc] = (struct DBVHWideWork)
            {
                .low = part_low[i],
                .high = part_low[i] + part_count[i],
                .layout = layout_count,
                .min = part_min[i],
                .max = part_max[i],
            };
            wc += 1;
            layout_count += 1;
        }
    }

    /* a layout node's child nodes come after it: boxes and counts from the last one back */
    f32 area_after = 0.0f;
    for (u32 i = layout_count; i > 0; --i)
    {
        struct DBVHWideLayout *l = layout + i - 1;
        l->box = empty;
        l->count = 0;
        for (u32 s = 0; s < 4; ++s)
        {
            const u32 child = l->child[s];
            if (child == U32_MAX)
            {
                continue;
            }

            if (child & DBVH_WIDE_ITEM)
            {
                l->box = BboxUnion(l->box, item[child & ~DBVH_WIDE_ITEM].box);
                l->count += item[child & ~DBVH_WIDE_ITEM].count;
            }
            else
            {
                l->box = BboxUnion(l->box, layout[child].box);
                l->count += layout[child].count;
            }
        }

        area_after += BodySah(&l->box);
    }

    /* (3) write it */
    if (area_after < area_before)
    {
        const u32 root_parent = nodes[root].parent;
        u32 *real = stack;
        for (u32 i = 0; i < layout_count; ++i)
        {
            if (i < old_count)
            {
                real[i] = old[i];
            }
            else
            {
                real[i] = DBVHWideNodeAdd(bvh);
            }
        }

        nodes = bvh->node.buf;
        for (u32 i = 0; i < layout_count; ++i)
        {
            struct DBVHWideNode *node = nodes + real[i];
            for (u32 s = 0; s < 4; ++s)
            {
                const u32 child = layout[i].child[s];
                if (child == U32_MAX)
                {
                    DBVHWideSlotSet(node, s, U32_MAX, &empty);
                }
                else if (child & DBVH_WIDE_ITEM)
                {
                    const struct DBVHWideItem *it = item + (child & ~DBVH_WIDE_ITEM);
                    DBVHWideSlotSet(node, s, it->child, &it->box);
                    if (it->child & DBVH3_LEAF)
                    {
                        leaves[it->child & ~DBVH3_LEAF].parent = real[i];
                    }
                    else
                    {
                        nodes[it->child].parent = real[i];
                    }
                }
                else
                {
                    DBVHWideSlotSet(node, s, real[child], &layout[child].box);
                }
            }

            node->parent = root_parent;
            if (i > 0)
            {
                node->parent = real[layout[i].parent];
            }

            node->count = layout[i].count;
            node->dirty = layout[i].count < item_limit;
        }

        for (u32 i = layout_count; i < old_count; ++i)
        {
            free[*free_count] = old[i];
            *free_count += 1;
        }
    }
    ArenaPopRecord(mem);

    return item_count;
}

/*
 * The partial rebuild of the wide tree, DBVH3RebuildPartial3's scheme without its rotations. The units are the
 * nodes with fewer than limit leaves under a node with limit or more (the root, if it is under the limit), in the
 * order a walk from the root meets them; limit is rebuild_window_size on one pass over the units and twice that
 * on the next. From where the last call stopped, a unit is rebuilt over its leaves (DBVHWideRebuild) if a walk
 * passed through it since its last rebuild, until the units looked at and four times the leaves of the rebuilt
 * ones add up to node_budget. When a pass is complete, the levels above are rebuilt, each over the level below:
 * the nodes with fewer than limit*F leaves over the units, those with fewer than limit*F*F over these, and so on
 * up to the root, F = rebuild_window_size (at least 2); these are not counted against the budget.
 */
void DBVHWideRebuildPartial(struct DBVHWide *bvh, const u32 node_budget)
{
    if (bvh->root == U32_MAX)
    {
        return;
    }

    const u32 limit = bvh->rebuild_window_size << (bvh->rebuild_sweep & 1);
    struct arena *tmp = ArenaPushScratch();
    u32 *unit = ArenaPush(tmp, bvh->node.count*sizeof(u32));
    u32 *free = ArenaPush(tmp, bvh->node.count*sizeof(u32));
    u32 *stack = ArenaPush(tmp, (bvh->leaf.count + 1)*sizeof(u32));
    u32 unit_count = 0;
    u32 top_leaf_count = 0;
    u32 free_count = 0;

    /* (1) list the units */
    u32 sc = 1;
    stack[0] = bvh->root;
    while (sc)
    {
        sc -= 1;
        const struct DBVHWideNode *node = bvh->node.buf + stack[sc];
        if (node->count < limit)
        {
            unit[unit_count] = stack[sc];
            unit_count += 1;
            continue;
        }

        for (u32 s = 0; s < 4; ++s)
        {
            const u32 child = node->child[3 - s];
            if (child == U32_MAX)
            {
                continue;
            }

            if (child & DBVH3_LEAF)
            {
                top_leaf_count += 1;
                continue;
            }

            stack[sc] = child;
            sc += 1;
        }
    }

    /* (2) rebuild from where the last call stopped */
    u32 work = 0;
    while (work < node_budget && bvh->rebuild_cursor < unit_count)
    {
        const u32 root = unit[bvh->rebuild_cursor];
        bvh->rebuild_cursor += 1;
        work += 1;
        if (bvh->node.buf[root].dirty && bvh->node.buf[root].count >= 3)
        {
            work += 4*DBVHWideRebuild(tmp, bvh, free, &free_count, root, 0, bvh->node.buf[root].count);
        }
    }

    /* (3) past the last unit the pass is complete: the levels above, each over the one below */
    if (bvh->rebuild_cursor >= unit_count)
    {
        const u64 factor = U32Max(bvh->rebuild_window_size, 2);
        for (u64 item_limit = limit; bvh->node.buf[bvh->root].count >= item_limit; item_limit *= factor)
        {
            sc = 1;
            stack[0] = bvh->root;
            while (sc)
            {
                sc -= 1;
                const u32 at = stack[sc];
                if (bvh->node.buf[at].count < item_limit*factor)
                {
                    if (bvh->node.buf[at].dirty)
                    {
                        DBVHWideRebuild(tmp, bvh, free, &free_count, at, item_limit, unit_count + top_leaf_count);
                    }
                    continue;
                }

                for (u32 s = 0; s < 4; ++s)
                {
                    const u32 child = bvh->node.buf[at].child[s];
                    if (child != U32_MAX && !(child & DBVH3_LEAF) && bvh->node.buf[child].count >= item_limit)
                    {
                        stack[sc] = child;
                        sc += 1;
                    }
                }
            }
        }

        bvh->rebuild_cursor = 0;
        bvh->rebuild_sweep += 1;
    }

    /* (4) free the nodes the rebuilds left over, the highest index first, so that the node moved is never one of them */
    for (u32 i = 1; i < free_count; ++i)
    {
        const u32 index = free[i];
        u32 j = i;
        for (; j > 0 && free[j - 1] < index; --j)
        {
            free[j] = free[j - 1];
        }

        free[j] = index;
    }

    for (u32 i = 0; i < free_count; ++i)
    {
        DBVHWideNodeRemove(bvh, free[i]);
    }
    ArenaPopScratch();
}

ds_Array(u32) DBVHWideQuery(struct arena *mem, const struct DBVHWide *bvh, const struct aabb *bbox, const u32 filter, const i32 group)
{
    if (bvh->root == U32_MAX) { return (ds_Array(u32)) { .buf = NULL, .length = 0, .base = U32_MAX }; }
    const struct DBVH3Leaf *leaves = bvh->leaf.buf;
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
    u32 sc = 1;
    stack[0] = bvh->root;

    const __m128 box_min_x = _mm_set1_ps(bbox->min.x);
    const __m128 box_min_y = _mm_set1_ps(bbox->min.y);
    const __m128 box_min_z = _mm_set1_ps(bbox->min.z);
    const __m128 box_max_x = _mm_set1_ps(bbox->max.x);
    const __m128 box_max_y = _mm_set1_ps(bbox->max.y);
    const __m128 box_max_z = _mm_set1_ps(bbox->max.z);
    while (sc--)
    {
        /* the four slots at once, as AabbTest: min <= max both ways on every axis; an empty slot never passes */
        const struct DBVHWideNode *node = nodes + stack[sc];
        __m128 hit = _mm_cmple_ps(_mm_loadu_ps(node->min_x), box_max_x);
        hit = _mm_and_ps(hit, _mm_cmple_ps(box_min_x, _mm_loadu_ps(node->max_x)));
        hit = _mm_and_ps(hit, _mm_cmple_ps(_mm_loadu_ps(node->min_y), box_max_y));
        hit = _mm_and_ps(hit, _mm_cmple_ps(box_min_y, _mm_loadu_ps(node->max_y)));
        hit = _mm_and_ps(hit, _mm_cmple_ps(_mm_loadu_ps(node->min_z), box_max_z));
        hit = _mm_and_ps(hit, _mm_cmple_ps(box_min_z, _mm_loadu_ps(node->max_z)));

        /* room for four children before any is pushed */
        if (sc + 4 > stack_arr.len)
        {
            LogString(T_PHYSICS, S_FATAL, "out-of-memory in query stack, increase arena size!");
            FatalCleanupAndExit();
        }

        for (u32 mask = (u32) _mm_movemask_ps(hit); mask; mask &= mask - 1)
        {
            const u32 child = node->child[Ctz32(mask)];
            if (!(child & DBVH3_LEAF))
            {
                stack[sc] = child;
                sc += 1;
                continue;
            }

            const struct DBVH3Leaf *l = leaves + (child & ~DBVH3_LEAF);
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
    }

    ArenaPopScratch();

    ArenaPopPacked(mem, (mem_arr.len - query.length)*sizeof(u32));

    return query;
}

void MeshConstruct(struct arena *mem, struct mesh *mesh, const u32 bin_count)
{
	ds_Assert(bin_count && bin_count <= 255);	/* bin indices are bytes */
	mesh->bvh = (struct BVH) { 0 };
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
	struct BVHNode *node = root.address;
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

				struct BVHNode *child_left = slot_left.address;
				struct BVHNode *child_right = slot_right.address;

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
		const u64 size_required = ds_PoolAllocMemoryRequirement(max_node_count_required, sizeof(struct BVHNode))
			+ mesh->tri_count*sizeof(u32) 
			+ mesh->tri_count*sizeof(struct aabb)
			+ 3*mesh->tri_count*sizeof(u8) 
			+ 3*bin_count*(sizeof(struct aabb) + sizeof(u32));
		Log(T_SYSTEM, S_ERROR, "Failed to allocate bvh from triangle mesh, minimum size required: %lu", size_required);
		mesh->bvh = (struct BVH) { 0 };
		BTFlush(mesh->bvh.bt);
		mesh->leaf_tri = NULL;
		mesh->depth = 0;
	}

    ArenaPopScratch();
    ArenaPopScratch();

	BVHValidate(&mesh->bvh);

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
    const struct BVHNode *node = mesh->bvh.pool.buf;
    const struct BVHNode **stack = ArenaPush(tmp, (mesh->depth + 1)*sizeof(struct BVHNode *));
    u32 stack_count = 0;
    const struct BVHNode *root = node + mesh->bvh.bt.root;
    if (AabbTest(bbox, &root->bbox))
    {
        stack[stack_count++] = root;
    }

    while (stack_count)
    {
        const struct BVHNode *n = stack[--stack_count];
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
            const struct BVHNode *left = node + n->bt_child[0];
            const struct BVHNode *right = node + n->bt_child[1];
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
		.node = (struct BVHNode *) bvh->pool.buf,
		.ray = RayAabb(ray),
		.bvh = bvh,
	};

	if (bvh->bt.count) 
	{
		const f32 root_hit_param = BVHNodeRayCastParameter(&info.ray, &info.node[info.bvh->bt.root].bbox);
		if (root_hit_param < F32_INFINITY) 
		{
			info.hit_queue = MQAllocAll(mem);
			MQPush(&info.hit_queue, bvh->bt.root, root_hit_param);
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
		.node = (struct BVHNode *) bvh->pool.buf,
		.ray = RayAabb(&ray),
		.bvh = bvh,
	};

	info.ray.origin = *box;

	if (bvh->bt.count)
	{
		const f32 root_hit_param = BVHNodeRayCastParameter(&info.ray, &info.node[info.bvh->bt.root].bbox);
		if (root_hit_param < F32_INFINITY)
		{
			info.hit_queue = MQAllocAll(mem);
			MQPush(&info.hit_queue, bvh->bt.root, root_hit_param);
		}
	}

	return info;
}

void BVHCastTestAndPushChildren(struct BVHCastInfo *info, const u32f32 popped_tuple)
{
	const struct BVHNode *node = info->node;
	const f32 distance_left = BVHNodeRayCastParameter(&info->ray, &node[node[popped_tuple.u].bt_child[0]].bbox);
	const f32 distance_right = BVHNodeRayCastParameter(&info->ray, &node[node[popped_tuple.u].bt_child[1]].bbox);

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
