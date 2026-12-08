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

void MeshConstruct(struct arena *mem, struct mesh *mesh, const u32 bin_count)
{
}

struct aabb MeshBbox(const struct mesh *mesh)
{
	return BboxVertexSet(mesh->v, mesh->v_count);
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
