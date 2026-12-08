/*
==========================================================================
    Copyright (C) 2026 Axel Sandstedt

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

#include <stdio.h>

#include "ds_test.h"
#include "ds_init.h"
#include "ds_geometry.h"
#include "ds_collision.h"
#include "ds_dynamics.h"

/*
Bounding volume hierarchies (bvh.c): the dynamic BVH's queries against brute force over the leaves through
inserts, removals and re-inserts, its invariants (BVHOldValidate), its serialization, and the mesh BVH's leaves.
*/

#define BVH_TEST_LEAF_MAX 256

struct BVHTestLeaf
{
    struct aabb box;
    u32 body;
    u32 node;       /* DBVHOldInsert's handle, BT_INDEX_NULL when not in the tree */
};

/* x, y, z drawn in that order: calls inside one argument list have no order the compilers agree on */
static v3 BVHTestRandomV3(const v3 min, const v3 max)
{
    v3 r;
    r.x = RngF32Range(min.x, max.x);
    r.y = RngF32Range(min.y, max.y);
    r.z = RngF32Range(min.z, max.z);
    return r;
}

static struct aabb BVHTestRandomBox(const f32 range, const f32 size_max)
{
    const v3 c = BVHTestRandomV3(V3(-range, -range, -range), V3(range, range, range));
    const v3 hw = BVHTestRandomV3(V3(0.01f, 0.01f, 0.01f), V3(size_max, size_max, size_max));
    return (struct aabb) { .min = V3Sub(c, hw), .max = V3Add(c, hw) };
}

/*
A query for leaf q (its box, its body) must return exactly the shapes whose leaf box overlaps it; with the body
filter, only those of a larger body index or those of another body that are not dirty. The engine's query set
is compared as a set against brute force over the leaves in the tree (shape i is in the tree iff
leaf[i].node != BT_INDEX_NULL). dirty: the shapes' dirty bits for the filter (unused without it); q's bit is
set for the query, the filter's precondition, and put back afterwards.
*/
static u32 BVHTestQueriesAgree(struct arena *mem, const struct BVHOld *bvh, const struct BVHTestLeaf *leaf, const u32 count, const u32 q, const u32 filter, struct ds_BitSet *dirty)
{
    ArenaPushRecord(mem);
    const struct BVHOldNode probe = { .bbox = leaf[q].box, .bt_child = { q, leaf[q].body } };
    const u32 q_dirty = (filter) ? ds_BitSetGet(dirty, q) : 0;
    if (filter) { ds_BitSetSet(dirty, q, 1); }
    const ds_Array(u32) set = (filter)
        ? DBVHOldQueryOnGreaterBody(mem, bvh, &probe, dirty, 0)
        : BVHOldQuery(mem, bvh, &probe.bbox, 0);

    u8 found[BVH_TEST_LEAF_MAX] = { 0 };
    u32 ok = 1;
    for (u32 i = 0; i < set.length; ++i)
    {
        if (set.buf[i] >= count || found[set.buf[i]])
        {
            ok = 0;	/* out of range, or twice */
            break;
        }
        found[set.buf[i]] = 1;
    }
    for (u32 i = 0; ok && i < count; ++i)
    {
        const u32 expected = (leaf[i].node != BT_INDEX_NULL) && AabbTest(&leaf[q].box, &leaf[i].box)
                             && (!filter || leaf[q].body < leaf[i].body || (leaf[q].body != leaf[i].body && !ds_BitSetGet(dirty, i)));
        if (expected != found[i])
        {
            fprintf(stderr, "query %u (filter %u): shape %u %s, expected %s\n", q, filter, i, found[i] ? "returned" : "missing", expected ? "returned" : "absent");
            ok = 0;
        }
    }
    if (filter) { ds_BitSetSet(dirty, q, q_dirty); }
    ArenaPopRecord(mem);
    return ok;
}

/* Insert random leaves, query every leaf, remove half, query again, re-insert, flush: brute force agrees throughout */
struct test_Output DBVHOldQueryTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct BVHOld bvh = DBVHOldAlloc(NULL, 16, GROWABLE);	/* small: the pool and the sets grow */
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;
    for (u32 i = 0; i < count; ++i)
    {
        leaf[i].box = BVHTestRandomBox(10.0f, (i % 8 == 0) ? 4.0f : 0.5f);
        leaf[i].body = (u32) RngU64Range(0, 63);	/* several shapes per body */
        leaf[i].node = DBVHOldInsert(&bvh, leaf[i].body, i, 0, &leaf[i].box);
    }
    BVHOldValidate(&bvh);
    /* about half the shapes dirty: the filter's one-sided reports are exercised both ways */
    struct ds_BitSet dirty = ds_BitSetAlloc(NULL, count, 0, NOT_GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        ds_BitSetSet(&dirty, i, (u32) RngU64Range(0, 1));
    }
    TEST_NOT_ZERO(BTLeafCount(bvh.bt) == count);

    for (u32 q = 0; q < count; ++q)
    {
        if (!BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, q, 0, NULL) || !BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, q, 1, &dirty))
        {
            BVHOldFree(&bvh);
            TEST_FAILURE;
        }
    }

    /* remove every other leaf, in a scrambled order */
    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        if (leaf[i].node != BT_INDEX_NULL)
        {
            DBVHOldRemove(&bvh, leaf[i].node);
            leaf[i].node = BT_INDEX_NULL;
        }
    }
    BVHOldValidate(&bvh);
    for (u32 q = 0; q < count; ++q)
    {
        if (!BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, q, 0, NULL) || !BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, q, 1, &dirty))
        {
            BVHOldFree(&bvh);
            TEST_FAILURE;
        }
    }

    /* re-insert them moved */
    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == BT_INDEX_NULL)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVHOldInsert(&bvh, leaf[i].body, i, 0, &leaf[i].box);
        }
    }
    BVHOldValidate(&bvh);
    TEST_NOT_ZERO(BTLeafCount(bvh.bt) == count);
    for (u32 q = 0; q < count; ++q)
    {
        if (!BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, q, 0, NULL))
        {
            BVHOldFree(&bvh);
            TEST_FAILURE;
        }
    }

    /* remove everything: an empty tree answers nothing and takes a leaf again */
    for (u32 i = 0; i < count; ++i)
    {
        DBVHOldRemove(&bvh, leaf[i].node);
        leaf[i].node = BT_INDEX_NULL;
    }
    TEST_NOT_ZERO(bvh.bt.root == BT_INDEX_NULL && BTLeafCount(bvh.bt) == 0);
    TEST_NOT_ZERO(BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, 0, 0, NULL));
    leaf[0].node = DBVHOldInsert(&bvh, leaf[0].body, 0, 0, &leaf[0].box);
    BVHOldValidate(&bvh);
    TEST_NOT_ZERO(BTLeafCount(bvh.bt) == 1 && BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, 0, 0, NULL));

    DBVHOldFlush(&bvh);
    TEST_NOT_ZERO(bvh.bt.root == BT_INDEX_NULL);
    BVHOldFree(&bvh);
    ds_BitSetDealloc(&dirty);

    return output;
}

#define BVH_TEST_FILTER_A   ((u32) 1 << 0)
#define BVH_TEST_FILTER_B   ((u32) 1 << 30)     /* the highest bit a leaf can hold */

/*
One pass of DBVHOldFilterTest. Every leaf in the tree holds its shape index, its body index and its filtered_by
(bt_child[0], bt_child[1], pool_flags). For every leaf q in the tree and each of the four filters over
BVH_TEST_FILTER_A and BVH_TEST_FILTER_B, as a set against brute force over the leaves: BVHOldQuery (mode 0) returns
the leaves whose box overlaps q's and whose filtered_by shares no bit with the filter; DBVHOldQueryOnGreaterBody
(mode 1) returns those of them its body rule allows (q's dirty bit set for the query).
*/
static u32 BVHTestFilterPass(struct arena *mem, const struct BVHOld *bvh, const struct BVHTestLeaf *leaf, const u32 *filtered_by, const u32 count, struct ds_BitSet *dirty)
{
    const u32 filter_set[4] = { 0, BVH_TEST_FILTER_A, BVH_TEST_FILTER_B, BVH_TEST_FILTER_A | BVH_TEST_FILTER_B };
    u32 ok = 1;
    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == BT_INDEX_NULL)
        {
            continue;
        }

        const struct BVHOldNode *node = bvh->pool.buf + leaf[i].node;
        if (node->bt_child[0] != i || node->bt_child[1] != leaf[i].body || node->pool_flags != filtered_by[i])
        {
            fprintf(stderr, "leaf %u holds (%u, %u, %08x), expected (%u, %u, %08x)\n", i, node->bt_child[0], node->bt_child[1], node->pool_flags, i, leaf[i].body, filtered_by[i]);
            ok = 0;
        }
    }

    for (u32 q = 0; q < count; ++q)
    {
        if (leaf[q].node == BT_INDEX_NULL)
        {
            continue;
        }

        const struct BVHOldNode probe = { .bbox = leaf[q].box, .bt_child = { q, leaf[q].body } };
        const u32 q_dirty = ds_BitSetGet(dirty, q);
        ds_BitSetSet(dirty, q, 1);
        for (u32 k = 0; k < 8; ++k)
        {
            const u32 filter = filter_set[k / 2];
            const u32 mode = k % 2;
            ArenaPushRecord(mem);
            ds_Array(u32) set;
            if (mode == 1)
            {
                set = DBVHOldQueryOnGreaterBody(mem, bvh, &probe, dirty, filter);
            }
            else
            {
                set = BVHOldQuery(mem, bvh, &probe.bbox, filter);
            }

            u8 found[BVH_TEST_LEAF_MAX] = { 0 };
            for (u32 i = 0; i < set.length; ++i)
            {
                if (set.buf[i] >= count || found[set.buf[i]])
                {
                    fprintf(stderr, "query %u (filter %08x, mode %u): shape %u out of range or returned twice\n", q, filter, mode, set.buf[i]);
                    ok = 0;
                    break;
                }

                found[set.buf[i]] = 1;
            }

            for (u32 i = 0; i < count; ++i)
            {
                u32 expected = (leaf[i].node != BT_INDEX_NULL) && AabbTest(&leaf[q].box, &leaf[i].box);
                if (filtered_by[i] & filter)
                {
                    expected = 0;
                }

                if (mode == 1 && !(leaf[q].body < leaf[i].body || (leaf[q].body != leaf[i].body && !ds_BitSetGet(dirty, i))))
                {
                    expected = 0;
                }

                if (expected != found[i])
                {
                    fprintf(stderr, "query %u (filter %08x, mode %u): shape %u (filtered by %08x) %s, expected %s\n", q, filter, mode, i, filtered_by[i], found[i] ? "returned" : "missing", expected ? "returned" : "absent");
                    ok = 0;
                }
            }
            ArenaPopRecord(mem);
        }
        ds_BitSetSet(dirty, q, q_dirty);
    }

    return ok;
}

/*
Leaf filters (DBVHOldInsert's filtered_by against the queries' filter): random leaves filtered by nothing, by
BVH_TEST_FILTER_A, by BVH_TEST_FILTER_B or by both, about half the shapes dirty. BVHTestFilterPass holds after the
inserts, after every other leaf is removed, after those are inserted again, moved, with their filtered_by, and on
a copy of the tree read back from its serialization; a stream with DS_FREE in a node's pool_flags is refused.
*/
struct test_Output DBVHOldFilterTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 filtered_by_set[4] = { 0, BVH_TEST_FILTER_A, BVH_TEST_FILTER_B, BVH_TEST_FILTER_A | BVH_TEST_FILTER_B };
    struct BVHOld bvh = DBVHOldAlloc(NULL, 16, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 filtered_by[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;
    struct ds_BitSet dirty = ds_BitSetAlloc(NULL, count, 0, NOT_GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        f32 size_max = 0.5f;
        if (i % 8 == 0)
        {
            size_max = 4.0f;
        }

        leaf[i].box = BVHTestRandomBox(10.0f, size_max);
        leaf[i].body = (u32) RngU64Range(0, 63);
        filtered_by[i] = filtered_by_set[i % 4];
        leaf[i].node = DBVHOldInsert(&bvh, leaf[i].body, i, filtered_by[i], &leaf[i].box);
        const u32 bit = (u32) RngU64Range(0, 1);
        ds_BitSetSet(&dirty, i, bit);
    }
    BVHOldValidate(&bvh);
    u32 ok = (BTLeafCount(bvh.bt) == count) && BVHTestFilterPass(env->mem_1, &bvh, leaf, filtered_by, count, &dirty);

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        if (leaf[i].node != BT_INDEX_NULL)
        {
            DBVHOldRemove(&bvh, leaf[i].node);
            leaf[i].node = BT_INDEX_NULL;
        }
    }
    BVHOldValidate(&bvh);
    ok = ok && BVHTestFilterPass(env->mem_1, &bvh, leaf, filtered_by, count, &dirty);

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == BT_INDEX_NULL)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVHOldInsert(&bvh, leaf[i].body, i, filtered_by[i], &leaf[i].box);
        }
    }
    BVHOldValidate(&bvh);
    ok = ok && (BTLeafCount(bvh.bt) == count) && BVHTestFilterPass(env->mem_1, &bvh, leaf, filtered_by, count, &dirty);

    const u64 size = BVHOldSerializeSize(&bvh);
    u8 *buf = ArenaPush(env->mem_1, size);
    struct SS out = SSBuffered(buf, size);
    BVHOldSerialize(&out, &bvh);
    struct SS in = SSBuffered(buf, size);
    struct BVHOld copy;
    const u32 read = BVHOldTryDeserialize(NULL, &in, &copy, GROWABLE);
    if (read)
    {
        BVHOldValidate(&copy);
        ok = ok && BVHTestFilterPass(env->mem_1, &copy, leaf, filtered_by, count, &dirty);
        BVHOldFree(&copy);
    }

    /* DS_FREE in a node's pool_flags fails the read: the first node's word follows the two words of the tree, the two sets, the pool's counts and free list, the node's index and its three link words */
    const u64 flags_offset = 2*sizeof(u32) + ds_BitSetSerializeSize(&bvh.leaf_set) + ds_BitSetSerializeSize(&bvh.internal_set) + 3*sizeof(u32) + (u64) (bvh.pool.count_max - bvh.pool.count)*sizeof(u32) + sizeof(u32) + 3*sizeof(u32);
    buf[flags_offset + 3] |= 0x80;
    struct SS bad = SSBuffered(buf, size);
    struct BVHOld none;
    const u32 rejected = !BVHOldTryDeserialize(NULL, &bad, &none, GROWABLE) && bad.bit_index == 0;

    BVHOldFree(&bvh);
    ds_BitSetDealloc(&dirty);
    TEST_TRUE(ok && read && rejected);

    return output;
}

/* A serialized dynamic BVH deserializes to a tree with the same shape, boxes and query answers */
struct test_Output DBVHOldSerializeTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct BVHOld bvh = DBVHOldAlloc(NULL, 64, GROWABLE);
    struct BVHTestLeaf leaf[64];
    const u32 count = 64;
    for (u32 i = 0; i < count; ++i)
    {
        leaf[i].box = BVHTestRandomBox(5.0f, 1.0f);
        leaf[i].body = i / 2;
        leaf[i].node = DBVHOldInsert(&bvh, leaf[i].body, i, 0, &leaf[i].box);
    }
    struct ds_BitSet dirty = ds_BitSetAlloc(NULL, count, 0, NOT_GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        ds_BitSetSet(&dirty, i, (u32) RngU64Range(0, 1));
    }

    const u64 size = BVHOldSerializeSize(&bvh);
    u8 *buf = ArenaPush(env->mem_1, size);
    struct SS out = SSBuffered(buf, size);
    BVHOldSerialize(&out, &bvh);
    TEST_NOT_ZERO(out.bit_index == 8*size);

    struct SS in = SSBuffered(buf, size);
    struct BVHOld copy;
    TEST_NOT_ZERO(BVHOldTryDeserialize(NULL, &in, &copy, GROWABLE));
    TEST_NOT_ZERO(in.bit_index == 8*size);
    BVHOldValidate(&copy);
    TEST_NOT_ZERO(copy.bt.root == bvh.bt.root && copy.bt.count == bvh.bt.count);
    for (u32 i = 0; i < count; ++i)
    {
        const struct BVHOldNode *a = (const struct BVHOldNode *) bvh.pool.buf + leaf[i].node;
        const struct BVHOldNode *b = (const struct BVHOldNode *) copy.pool.buf + leaf[i].node;
        TEST_NOT_ZERO(a->bt_parent == b->bt_parent && a->bt_child[0] == b->bt_child[0] && a->bt_child[1] == b->bt_child[1]);
        TEST_NOT_ZERO(a->bbox.min.x == b->bbox.min.x && a->bbox.min.y == b->bbox.min.y && a->bbox.min.z == b->bbox.min.z);
        TEST_NOT_ZERO(a->bbox.max.x == b->bbox.max.x && a->bbox.max.y == b->bbox.max.y && a->bbox.max.z == b->bbox.max.z);
        TEST_NOT_ZERO(ds_BitSetGet(&copy.leaf_set, leaf[i].node) == ds_BitSetGet(&bvh.leaf_set, leaf[i].node));
    }
    for (u32 q = 0; q < count; ++q)
    {
        if (!BVHTestQueriesAgree(env->mem_1, &copy, leaf, count, q, 1, &dirty))
        {
            BVHOldFree(&copy);
            BVHOldFree(&bvh);
            TEST_FAILURE;
        }
    }

    /* the copy keeps working: a removal and an insert */
    DBVHOldRemove(&copy, leaf[3].node);
    leaf[3].node = BT_INDEX_NULL;
    BVHOldValidate(&copy);
    TEST_NOT_ZERO(BVHTestQueriesAgree(env->mem_1, &copy, leaf, count, 5, 0, NULL));
    leaf[3].node = DBVHOldInsert(&copy, leaf[3].body, 3, 0, &leaf[3].box);
    BVHOldValidate(&copy);

    /* a truncated stream fails and leaves nothing behind */
    struct SS truncated = SSBuffered(buf, size / 2);
    struct BVHOld none;
    TEST_NOT_ZERO(!BVHOldTryDeserialize(NULL, &truncated, &none, GROWABLE));
    TEST_NOT_ZERO(none.bt.root == BT_INDEX_NULL && truncated.bit_index == 0);

    BVHOldFree(&copy);
    BVHOldFree(&bvh);
    ds_BitSetDealloc(&dirty);
    return output;
}

/*
The mesh BVH's leaves partition the triangle order [0, tri_count), each leaf's box contains its triangles, every
triangle index appears once in leaf_tri, the depth is the deepest leaf's, and BVHOldValidate holds. An empty mesh gives
the empty hierarchy.
*/
struct test_Output MeshTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    for (u32 round = 0; round < 6; ++round)
    {
        ArenaPushRecord(env->mem_1);
        const u32 tri_count = (round == 0) ? 1 : (round == 1) ? 2 : 50 + round * 137;
        struct mesh mesh = { .v_count = 3*tri_count, .tri_count = tri_count };
        mesh.v = ArenaPush(env->mem_1, mesh.v_count*sizeof(v3));
        mesh.tri = ArenaPush(env->mem_1, tri_count*sizeof(v3u32));
        for (u32 i = 0; i < tri_count; ++i)
        {
            const v3 c = BVHTestRandomV3(V3(-20.0f, -2.0f, -20.0f), V3(20.0f, 2.0f, 20.0f));
            for (u32 k = 0; k < 3; ++k)
            {
                mesh.v[3*i + k] = V3Add(c, BVHTestRandomV3(V3(-1.0f, -1.0f, -1.0f), V3(1.0f, 1.0f, 1.0f)));
            }
            mesh.tri[i] = (v3u32) { .buf = { 3*i, 3*i + 1, 3*i + 2 } };
        }

        MeshConstruct(env->mem_1, &mesh, 8);
        TEST_NOT_ZERO(mesh.leaf_tri && mesh.tri_count == tri_count && mesh.v_count == 3*tri_count);
        BVHOldValidate(&mesh.bvh);

        u8 *seen = ArenaPush(env->mem_1, tri_count);
        for (u32 i = 0; i < tri_count; ++i) { seen[i] = 0; }
        u32 covered = 0;
        u32 depth_max = 0;
        const struct BVHOldNode *node = mesh.bvh.pool.buf;
        BTI it;
        BTDFInit(it, mesh.bvh.pool.buf, mesh.bvh.bt.root);
        do
        {
            const struct BVHOldNode *n = node + it.at;
            u32 depth = 0;
            for (u32 p = n->bt_parent & BT_INDEX_MASK; p != BT_INDEX_NULL; p = node[p].bt_parent & BT_INDEX_MASK) { depth += 1; }
            depth_max = (depth > depth_max) ? depth : depth_max;
            if (BTLeafCheck(n))
            {
                const u32 first = n->bt_child[0], leaf_count = n->bt_child[1];
                TEST_NOT_ZERO(leaf_count >= 1 && first + leaf_count <= tri_count);
                for (u32 i = first; i < first + leaf_count; ++i)
                {
                    const u32 tri = mesh.leaf_tri[i];
                    TEST_NOT_ZERO(tri < tri_count && !seen[tri]);
                    seen[tri] = 1;
                    covered += 1;
                    const struct aabb box = BboxTriangle(mesh.v[mesh.tri[tri].x], mesh.v[mesh.tri[tri].y], mesh.v[mesh.tri[tri].z]);
                    TEST_NOT_ZERO(AabbContainsMargin(&n->bbox, &box, 0.0f));
                }
            }
            BTDFAdvance(it, mesh.bvh.pool.buf);
        }
        while (it.at != it.root);
        TEST_NOT_ZERO(covered == tri_count && depth_max == mesh.depth);
        TEST_NOT_ZERO(BVHOldCost(&mesh.bvh) > 0.0f);
        ArenaPopRecord(env->mem_1);
    }

    struct mesh none = { 0 };
    MeshConstruct(env->mem_1, &none, 8);
    TEST_NOT_ZERO(none.leaf_tri == NULL && none.bvh.bt.count == 0 && none.bvh.bt.root == BT_INDEX_NULL);
    BVHOldValidate(&none.bvh);

    return output;
}

/*
MeshQuery on random meshes and boxes returns exactly the leaf_tri ranges of the leaves whose boxes overlap the
box, every leaf scanned without pruning, in leaf_tri order (a left subtree holds the lower positions). The mesh's
own box returns every triangle; an empty mesh returns none.
*/
struct test_Output MeshQueryTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    for (u32 round = 0; round < 4; ++round)
    {
        ArenaPushRecord(env->mem_1);
        const u32 tri_count = (round == 0) ? 1 : 100 + round * 300;
        struct mesh mesh = { .v_count = 3*tri_count, .tri_count = tri_count };
        mesh.v = ArenaPush(env->mem_1, mesh.v_count*sizeof(v3));
        mesh.tri = ArenaPush(env->mem_1, tri_count*sizeof(v3u32));
        for (u32 i = 0; i < tri_count; ++i)
        {
            const v3 c = BVHTestRandomV3(V3(-20.0f, -2.0f, -20.0f), V3(20.0f, 2.0f, 20.0f));
            for (u32 k = 0; k < 3; ++k)
            {
                mesh.v[3*i + k] = V3Add(c, BVHTestRandomV3(V3(-1.0f, -1.0f, -1.0f), V3(1.0f, 1.0f, 1.0f)));
            }
            mesh.tri[i] = (v3u32) { .buf = { 3*i, 3*i + 1, 3*i + 2 } };
        }
        MeshConstruct(env->mem_1, &mesh, 8);

        const struct aabb all = MeshBbox(&mesh);
        ArenaPushRecord(env->mem_1);
        TEST_EQUAL(tri_count, MeshQuery(env->mem_1, &mesh, &all).length);
        ArenaPopRecord(env->mem_1);

        u8 *hit = ArenaPush(env->mem_1, tri_count);
        const struct BVHOldNode *node = mesh.bvh.pool.buf;
        for (u32 q = 0; q < 200; ++q)
        {
            const v3 c = BVHTestRandomV3(V3(-25.0f, -4.0f, -25.0f), V3(25.0f, 4.0f, 25.0f));
            const v3 h = BVHTestRandomV3(V3(0.0f, 0.0f, 0.0f), V3(6.0f, 3.0f, 6.0f));
            const struct aabb bbox = { .min = V3Sub(c, h), .max = V3Add(c, h) };

            for (u32 i = 0; i < tri_count; ++i) { hit[i] = 0; }
            BTI it;
            BTDFInit(it, mesh.bvh.pool.buf, mesh.bvh.bt.root);
            do
            {
                const struct BVHOldNode *n = node + it.at;
                if (BTLeafCheck(n) && AabbTest(&bbox, &n->bbox))
                {
                    for (u32 i = n->bt_child[0]; i < n->bt_child[0] + n->bt_child[1]; ++i) { hit[i] = 1; }
                }
                BTDFAdvance(it, mesh.bvh.pool.buf);
            }
            while (it.at != it.root);

            ArenaPushRecord(env->mem_1);
            const ds_Array(u32) tri = MeshQuery(env->mem_1, &mesh, &bbox);
            u32 expected = 0;
            for (u32 i = 0; i < tri_count; ++i)
            {
                if (hit[i])
                {
                    TEST_NOT_ZERO(expected < tri.length && tri.buf[expected] == mesh.leaf_tri[i]);
                    expected += 1;
                }
            }
            TEST_EQUAL(expected, tri.length);
            ArenaPopRecord(env->mem_1);
        }
        ArenaPopRecord(env->mem_1);
    }

    struct mesh none = { 0 };
    MeshConstruct(env->mem_1, &none, 8);
    const struct aabb box = { .min = V3(-1.0f, -1.0f, -1.0f), .max = V3(1.0f, 1.0f, 1.0f) };
    TEST_EQUAL(0, MeshQuery(env->mem_1, &none, &box).length);

    return output;
}

/* the category and the group shape i is inserted with */
static u32 DBVH3TestCategory(const u32 i)
{
    return (u32) 1 << (i % 32);
}

static i32 DBVH3TestGroup(const u32 i)
{
    return (i32) (i % 5) - 2;
}

/*
leaf[i].node, i < count, is DBVH3Insert's index for shape i of body leaf[i].body, or U32_MAX while the shape is
not in the tree. 1 if the pools hold as many leaves as are in the tree and one node less (an empty tree: no root),
every leaf holds what it was inserted with, and the nodes from a leaf's parent upwards all contain its box and end
at the root (a lone leaf has no parent).
*/
static u32 DBVH3TestTreeHolds(const struct DBVH3 *bvh, const struct BVHTestLeaf *leaf, const u32 count)
{
    u32 present = 0;
    for (u32 i = 0; i < count; ++i)
    {
        present += leaf[i].node != U32_MAX;
    }

    if (present == 0)
    {
        return bvh->root == U32_MAX && bvh->leaf.count == 0 && bvh->node.count == 0;
    }

    if (bvh->leaf.count != present || bvh->node.count + 1 != present)
    {
        fprintf(stderr, "%u leaves, %u nodes, expected %u, %u\n", bvh->leaf.count, bvh->node.count, present, present - 1);
        return 0;
    }

    u32 top = U32_MAX;
    if (present > 1)
    {
        top = bvh->root;
    }

    u32 ok = 1;
    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            continue;
        }

        if (leaf[i].node >= bvh->leaf.count_max)
        {
            fprintf(stderr, "leaf %u: index %u out of range\n", i, leaf[i].node);
            ok = 0;
            continue;
        }

        const struct DBVH3Leaf *l = bvh->leaf.buf + leaf[i].node;
        const u32 same_box = AabbContains(&l->bbox, &leaf[i].box) && AabbContains(&leaf[i].box, &l->bbox);
        const u32 same_ids = l->pool_flags == leaf[i].body && l->shape == i;
        const u32 same_filter = l->category == DBVH3TestCategory(i) && l->group == DBVH3TestGroup(i);
        if (!same_box || !same_ids || !same_filter)
        {
            fprintf(stderr, "leaf %u does not hold what it was inserted with\n", i);
            ok = 0;
            continue;
        }

        u32 last = U32_MAX;
        u32 steps = 0;
        for (u32 p = l->parent; p != U32_MAX && steps <= present; p = bvh->node.buf[p].parent)
        {
            if (p >= bvh->node.count || !AabbContains(&bvh->node.buf[p].bbox, &leaf[i].box))
            {
                fprintf(stderr, "leaf %u: node %u above it is out of range or does not contain its box\n", i, p);
                steps = present + 1;
                break;
            }

            last = p;
            steps += 1;
        }

        if (steps > present || last != top)
        {
            fprintf(stderr, "leaf %u: its parents do not end at the root\n", i);
            ok = 0;
        }
    }

    return ok;
}

/*
DBVH3Insert, DBVH3Reinsert and DBVH3Remove: random leaves are inserted; every leaf is re-inserted with a moved
box, its index unchanged; every other leaf is removed and inserted again, moved; then all are removed. Scrambled
orders; the tree is valid (DBVH3Validate) and DBVH3TestTreeHolds after every call. Then the small trees: a
re-insert of the only leaf and of both leaves of a two-leaf tree, and their removal down to the empty tree.
*/
struct test_Output DBVH3InsertRemoveTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct DBVH3 bvh = DBVH3Alloc(NULL, 16, 8, 1, GROWABLE);	/* small: both pools grow */
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;
    u32 ok = 1;
    for (u32 i = 0; i < count; ++i)
    {
        f32 size_max = 0.5f;
        if (i % 8 == 0)
        {
            size_max = 4.0f;
        }

        leaf[i].box = BVHTestRandomBox(10.0f, size_max);
        leaf[i].body = (u32) RngU64Range(0, 63);
        leaf[i].node = DBVH3Insert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        DBVH3Validate(&bvh);
        ok = ok && DBVH3TestTreeHolds(&bvh, leaf, i + 1);
    }

    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
        DBVH3Validate(&bvh);
        ok = ok && DBVH3TestTreeHolds(&bvh, leaf, count);
    }

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        DBVH3Remove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
        DBVH3Validate(&bvh);
        ok = ok && DBVH3TestTreeHolds(&bvh, leaf, count);
    }

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVH3Insert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
            DBVH3Validate(&bvh);
            ok = ok && DBVH3TestTreeHolds(&bvh, leaf, count);
        }
    }

    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 101) % count;
        DBVH3Remove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
        DBVH3Validate(&bvh);
        ok = ok && DBVH3TestTreeHolds(&bvh, leaf, count);
    }

    DBVH3Flush(&bvh);
    DBVH3Validate(&bvh);
    ok = ok && DBVH3TestTreeHolds(&bvh, leaf, count);
    for (u32 i = 0; i < 2; ++i)
    {
        leaf[i].node = DBVH3Insert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        for (u32 j = 0; j <= i; ++j)
        {
            leaf[j].box = BVHTestRandomBox(10.0f, 1.0f);
            DBVH3Reinsert(&bvh, leaf[j].node, &leaf[j].box);
            DBVH3Validate(&bvh);
            ok = ok && DBVH3TestTreeHolds(&bvh, leaf, count);
        }
    }

    for (u32 i = 0; i < 2; ++i)
    {
        DBVH3Remove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
        DBVH3Validate(&bvh);
        ok = ok && DBVH3TestTreeHolds(&bvh, leaf, count);
    }

    DBVH3Free(&bvh);
    TEST_TRUE(ok);

    return output;
}

#define DBVH3_TEST_CATEGORY_A   ((u32) 1 << 0)
#define DBVH3_TEST_CATEGORY_B   ((u32) 1 << 31)     /* the highest bit of a category */

/*
One pass of DBVH3QueryTest. leaf[i].node as in DBVH3TestTreeHolds; shape i has category[i] and DBVH3TestGroup(i).
For every leaf q in the tree and each of the four filters over the two categories, as a set against brute force
over the leaves: DBVH3Query (mode 0) with q's box and group returns the leaves whose box overlaps q's and that
pass the leaf rule (the same non-zero group: only a positive one; otherwise a category sharing no bit with the
filter); DBVH3QueryOnGreaterBody (mode 1) returns those of them its body rule allows (q's dirty bit set for the
query).
*/
static u32 DBVH3TestQueryPass(struct arena *mem, const struct DBVH3 *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 count, struct ds_BitSet *dirty)
{
    const u32 filter_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    u32 ok = 1;
    for (u32 q = 0; q < count; ++q)
    {
        if (leaf[q].node == U32_MAX)
        {
            continue;
        }

        const struct DBVH3Leaf probe =
        {
            .pool_flags = leaf[q].body,
            .bbox = leaf[q].box,
            .group = DBVH3TestGroup(q),
            .shape = q,
        };
        const u32 q_dirty = ds_BitSetGet(dirty, q);
        ds_BitSetSet(dirty, q, 1);
        for (u32 k = 0; k < 8; ++k)
        {
            const u32 filter = filter_set[k / 2];
            const u32 mode = k % 2;
            ArenaPushRecord(mem);
            ds_Array(u32) set;
            if (mode == 1)
            {
                set = DBVH3QueryOnGreaterBody(mem, bvh, &probe, dirty, filter);
            }
            else
            {
                set = DBVH3Query(mem, bvh, &probe.bbox, filter, probe.group);
            }

            u8 found[BVH_TEST_LEAF_MAX] = { 0 };
            for (u32 i = 0; i < set.length; ++i)
            {
                if (set.buf[i] >= count || found[set.buf[i]])
                {
                    fprintf(stderr, "query %u (filter %08x, mode %u): shape %u out of range or returned twice\n", q, filter, mode, set.buf[i]);
                    ok = 0;
                    break;
                }

                found[set.buf[i]] = 1;
            }

            for (u32 i = 0; i < count; ++i)
            {
                u32 expected = (leaf[i].node != U32_MAX) && AabbTest(&leaf[q].box, &leaf[i].box);
                const i32 group = DBVH3TestGroup(i);
                if (group == probe.group && group != 0)
                {
                    if (group < 0)
                    {
                        expected = 0;
                    }
                }
                else if (category[i] & filter)
                {
                    expected = 0;
                }

                if (mode == 1 && !(leaf[q].body < leaf[i].body || (leaf[q].body != leaf[i].body && !ds_BitSetGet(dirty, i))))
                {
                    expected = 0;
                }

                if (expected != found[i])
                {
                    fprintf(stderr, "query %u (filter %08x, mode %u): shape %u (category %08x, group %d) %s\n", q, filter, mode, i, category[i], group, found[i] ? "returned" : "missing");
                    ok = 0;
                }
            }
            ArenaPopRecord(mem);
        }
        ds_BitSetSet(dirty, q, q_dirty);
    }

    return ok;
}

/*
DBVH3Query and DBVH3QueryOnGreaterBody against brute force: random leaves of no category, A, B or both and of
groups -2 to 2, about half the shapes dirty. DBVH3TestQueryPass holds after the inserts, after every leaf is
re-inserted with a moved box, after every other leaf is removed, and after those are inserted again, moved.
*/
struct test_Output DBVH3QueryTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    struct DBVH3 bvh = DBVH3Alloc(NULL, 16, 1, 1, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 category[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;
    struct ds_BitSet dirty = ds_BitSetAlloc(NULL, count, 0, NOT_GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        f32 size_max = 0.5f;
        if (i % 8 == 0)
        {
            size_max = 4.0f;
        }

        leaf[i].box = BVHTestRandomBox(10.0f, size_max);
        leaf[i].body = (u32) RngU64Range(0, 63);
        category[i] = category_set[i % 4];
        leaf[i].node = DBVH3Insert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        const u32 bit = (u32) RngU64Range(0, 1);
        ds_BitSetSet(&dirty, i, bit);
    }
    DBVH3Validate(&bvh);
    u32 ok = DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
    }
    DBVH3Validate(&bvh);
    ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        DBVH3Remove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
    }
    DBVH3Validate(&bvh);
    ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVH3Insert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        }
    }
    DBVH3Validate(&bvh);
    ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    DBVH3Free(&bvh);
    ds_BitSetDealloc(&dirty);
    TEST_TRUE(ok);

    return output;
}

/* the summed box measure of the tree's nodes: a sweep's refits and rotations never raise it */
static f32 DBVH3TestCost(const struct DBVH3 *bvh)
{
    f32 cost = 0.0f;
    for (u32 i = 0; i < bvh->node.count; ++i)
    {
        const v3 hw = V3Scale(V3Sub(bvh->node.buf[i].bbox.max, bvh->node.buf[i].bbox.min), 0.5f);
        cost += hw.x*(hw.y + hw.z) + hw.y*hw.z;
    }

    return cost;
}

/* the most nodes above any leaf in the tree (leaf[i].node as in DBVH3TestTreeHolds) */
static u32 DBVH3TestDepth(const struct DBVH3 *bvh, const struct BVHTestLeaf *leaf, const u32 count)
{
    u32 depth_max = 0;
    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            continue;
        }

        u32 depth = 0;
        for (u32 p = bvh->leaf.buf[leaf[i].node].parent; p != U32_MAX && depth < count; p = bvh->node.buf[p].parent)
        {
            depth += 1;
        }

        if (depth > depth_max)
        {
            depth_max = depth;
        }
    }

    return depth_max;
}

/*
DBVH3RebuildPartial1, the tree valid (DBVH3Validate) after every call and the queries against brute force
(DBVH3TestQueryPass) after every phase:
    1. called on the empty tree and after every insert, the one- and two-leaf trees included;
    2. every leaf re-inserted into a small region, then two sweeps' worth of attempts in calls of 7 with nothing
       in between: the summed box measure never rises, and the root's box ends as the hull of the leaf boxes;
    3. calls of 5 with leaves re-inserted, removed and inserted between them;
    4. the leaves re-inserted one after the other along a line, each beyond the last, which makes the tree deeper
       than the 64 levels the stored path holds: calls of 3 still end with a stored path of at most 64 levels.
*/
struct test_Output DBVH3RebuildPartial1Test(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    struct DBVH3 bvh = DBVH3Alloc(NULL, 16, 1, 1, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 category[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;
    struct ds_BitSet dirty = ds_BitSetAlloc(NULL, count, 0, NOT_GROWABLE);

    /* 1 */
    DBVH3RebuildPartial1(&bvh, 8);
    DBVH3Validate(&bvh);
    for (u32 i = 0; i < count; ++i)
    {
        f32 size_max = 0.5f;
        if (i % 8 == 0)
        {
            size_max = 4.0f;
        }

        leaf[i].box = BVHTestRandomBox(10.0f, size_max);
        leaf[i].body = (u32) RngU64Range(0, 63);
        category[i] = category_set[i % 4];
        leaf[i].node = DBVH3Insert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        const u32 bit = (u32) RngU64Range(0, 1);
        ds_BitSetSet(&dirty, i, bit);
        DBVH3RebuildPartial1(&bvh, 3);
        DBVH3Validate(&bvh);
    }
    u32 ok = DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    /* 2 */
    struct aabb hull = { 0 };
    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(2.0f, 0.5f);
        DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
        hull = (k == 0) ? leaf[i].box : BboxUnion(hull, leaf[i].box);
    }
    DBVH3Validate(&bvh);
    f32 cost = DBVH3TestCost(&bvh);
    for (u32 attempts = 0; attempts < 2*bvh.node.count; attempts += 7)
    {
        DBVH3RebuildPartial1(&bvh, 7);
        DBVH3Validate(&bvh);
        const f32 cost_now = DBVH3TestCost(&bvh);
        ok = ok && cost_now <= cost;
        cost = cost_now;
    }
    const struct aabb *root_box = &bvh.node.buf[bvh.root].bbox;
    ok = ok && AabbContains(&hull, root_box) && AabbContains(root_box, &hull);
    ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    /* 3 */
    for (u32 round = 0; round < 64; ++round)
    {
        for (u32 j = 0; j < 8; ++j)
        {
            const u32 i = ((round*8 + j) * 37) % count;
            if (leaf[i].node != U32_MAX)
            {
                leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
                DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
            }
        }

        const u32 t = (round * 101) % count;
        if (leaf[t].node != U32_MAX)
        {
            DBVH3Remove(&bvh, leaf[t].node);
            leaf[t].node = U32_MAX;
        }
        else
        {
            leaf[t].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[t].node = DBVH3Insert(&bvh, leaf[t].body, t, category[t], DBVH3TestGroup(t), &leaf[t].box);
        }

        DBVH3RebuildPartial1(&bvh, 5);
        DBVH3Validate(&bvh);
        if (round % 16 == 15)
        {
            ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);
        }
    }

    /* 4 */
    /* a limit above the leaf count: the re-insert is the quick descent from the root, which chains them */
    bvh.rebuild_window_size = 2*count;
    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node != U32_MAX)
        {
            const f32 x = 100.0f + 2.0f * (f32) i;
            leaf[i].box = (struct aabb) { .min = V3(x, 0.0f, 0.0f), .max = V3(x + 1.0f, 1.0f, 1.0f) };
            DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
        }
    }
    DBVH3Validate(&bvh);
    const u32 depth = DBVH3TestDepth(&bvh, leaf, count);
    if (depth <= 64)
    {
        fprintf(stderr, "the tree is %u deep, expected more than 64\n", depth);
        ok = 0;
    }

    for (u32 call = 0; call < 400; ++call)
    {
        DBVH3RebuildPartial1(&bvh, 3);
        DBVH3Validate(&bvh);
        ok = ok && bvh.rebuild_depth <= 64;
    }
    ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    DBVH3Free(&bvh);
    ds_BitSetDealloc(&dirty);
    TEST_TRUE(ok);

    return output;
}

/*
DBVH3RebuildPartial2, the tree valid (DBVH3Validate) after every call and the queries against brute force
(DBVH3TestQueryPass) after every phase:
    1. called on the empty tree and after every insert, the one- and two-leaf trees included;
    2. every leaf re-inserted with a moved box, which the quick descent places badly, then four passes over the
       nodes' children in calls of 7: the summed box measure never rises and ends lower than it started;
    3. calls of 5 with leaves re-inserted, removed and inserted between them.
*/
struct test_Output DBVH3RebuildPartial2Test(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    struct DBVH3 bvh = DBVH3Alloc(NULL, 16, 16, 1, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 category[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;
    struct ds_BitSet dirty = ds_BitSetAlloc(NULL, count, 0, NOT_GROWABLE);

    /* 1 */
    DBVH3RebuildPartial2(&bvh, 8);
    DBVH3Validate(&bvh);
    for (u32 i = 0; i < count; ++i)
    {
        f32 size_max = 0.5f;
        if (i % 8 == 0)
        {
            size_max = 4.0f;
        }

        leaf[i].box = BVHTestRandomBox(10.0f, size_max);
        leaf[i].body = (u32) RngU64Range(0, 63);
        category[i] = category_set[i % 4];
        leaf[i].node = DBVH3Insert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        const u32 bit = (u32) RngU64Range(0, 1);
        ds_BitSetSet(&dirty, i, bit);
        DBVH3RebuildPartial2(&bvh, 3);
        DBVH3Validate(&bvh);
    }
    u32 ok = DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    /* 2 */
    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
    }
    DBVH3Validate(&bvh);
    const f32 cost_start = DBVH3TestCost(&bvh);
    f32 cost_end = cost_start;
    for (u32 steps = 0; steps < 8*bvh.node.count; steps += 7)
    {
        DBVH3RebuildPartial2(&bvh, 7);
        DBVH3Validate(&bvh);
        const f32 cost_now = DBVH3TestCost(&bvh);
        ok = ok && cost_now <= cost_end * 1.00001f;
        cost_end = cost_now;
    }
    if (!(cost_end < cost_start))
    {
        fprintf(stderr, "the box measure went from %f to %f, expected lower\n", cost_start, cost_end);
        ok = 0;
    }
    ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    /* 3 */
    for (u32 round = 0; round < 64; ++round)
    {
        for (u32 j = 0; j < 8; ++j)
        {
            const u32 i = ((round*8 + j) * 37) % count;
            if (leaf[i].node != U32_MAX)
            {
                leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
                DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
            }
        }

        const u32 t = (round * 101) % count;
        if (leaf[t].node != U32_MAX)
        {
            DBVH3Remove(&bvh, leaf[t].node);
            leaf[t].node = U32_MAX;
        }
        else
        {
            leaf[t].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[t].node = DBVH3Insert(&bvh, leaf[t].body, t, category[t], DBVH3TestGroup(t), &leaf[t].box);
        }

        DBVH3RebuildPartial2(&bvh, 5);
        DBVH3Validate(&bvh);
        if (round % 16 == 15)
        {
            ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);
        }
    }

    /* the small trees again: everything removed but three, two, one leaf; calls of 1 cover a call of one kind of step */
    u32 present = 0;
    for (u32 i = 0; i < count; ++i)
    {
        present += leaf[i].node != U32_MAX;
    }

    for (u32 i = 0; i < count && present > 0; ++i)
    {
        if (leaf[i].node != U32_MAX)
        {
            DBVH3Remove(&bvh, leaf[i].node);
            leaf[i].node = U32_MAX;
            present -= 1;
            if (present <= 3)
            {
                DBVH3RebuildPartial2(&bvh, 8);
                DBVH3Validate(&bvh);
                for (u32 call = 0; call < 4; ++call)
                {
                    DBVH3RebuildPartial2(&bvh, 1);
                    DBVH3Validate(&bvh);
                }
                ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);
            }
        }
    }

    DBVH3Free(&bvh);
    ds_BitSetDealloc(&dirty);
    TEST_TRUE(ok);

    return output;
}

/*
DBVH3RebuildPartial3, the tree valid (DBVH3Validate) after every call and the queries against brute force
(DBVH3TestQueryPass) after every phase:
    1. called on the empty tree and after every insert, with a limit of 8 leaves (16 on every other sweep);
    2. every leaf re-inserted with a moved box, then calls with a limit of 32 leaves, three sweeps' worth:
       the summed box measure never rises and ends lower than it started;
    3. the same with a limit above the leaf count, so that the whole tree is one subtree;
    4. calls with leaves re-inserted, removed and inserted between them;
    5. the leaves re-inserted along a line, which makes the tree deeper than the 64 levels the stored path holds:
       calls with a small budget still end with a stored path of at most 64 levels.
*/
struct test_Output DBVH3RebuildPartial3Test(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    struct DBVH3 bvh = DBVH3Alloc(NULL, 16, 32, 1, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 category[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;
    struct ds_BitSet dirty = ds_BitSetAlloc(NULL, count, 0, NOT_GROWABLE);

    /* 1 */
    DBVH3RebuildPartial3(&bvh, 8, 16);
    DBVH3Validate(&bvh);
    for (u32 i = 0; i < count; ++i)
    {
        f32 size_max = 0.5f;
        if (i % 8 == 0)
        {
            size_max = 4.0f;
        }

        leaf[i].box = BVHTestRandomBox(10.0f, size_max);
        leaf[i].body = (u32) RngU64Range(0, 63);
        category[i] = category_set[i % 4];
        leaf[i].node = DBVH3Insert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        const u32 bit = (u32) RngU64Range(0, 1);
        ds_BitSetSet(&dirty, i, bit);
        DBVH3RebuildPartial3(&bvh, 8, 16);
        DBVH3Validate(&bvh);
    }
    u32 ok = DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    /* 2 and 3 */
    const u32 limit[2] = { 32, 2*BVH_TEST_LEAF_MAX };
    for (u32 pass = 0; pass < 2; ++pass)
    {
        for (u32 k = 0; k < count; ++k)
        {
            const u32 i = (k * 37) % count;
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
        }
        DBVH3Validate(&bvh);
        const f32 cost_start = DBVH3TestCost(&bvh);
        f32 cost_end = cost_start;
        for (u32 work = 0; work < 18*count; work += 64)
        {
            DBVH3RebuildPartial3(&bvh, limit[pass], 64);
            DBVH3Validate(&bvh);
            const f32 cost_now = DBVH3TestCost(&bvh);
            ok = ok && cost_now <= cost_end * 1.00001f;
            cost_end = cost_now;
        }

        if (!(cost_end < cost_start))
        {
            fprintf(stderr, "limit %u: the box measure went from %f to %f, expected lower\n", limit[pass], cost_start, cost_end);
            ok = 0;
        }
        ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);
    }

    /* 4 */
    for (u32 round = 0; round < 64; ++round)
    {
        for (u32 j = 0; j < 8; ++j)
        {
            const u32 i = ((round*8 + j) * 37) % count;
            if (leaf[i].node != U32_MAX)
            {
                leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
                DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
            }
        }

        const u32 t = (round * 101) % count;
        if (leaf[t].node != U32_MAX)
        {
            DBVH3Remove(&bvh, leaf[t].node);
            leaf[t].node = U32_MAX;
        }
        else
        {
            leaf[t].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[t].node = DBVH3Insert(&bvh, leaf[t].body, t, category[t], DBVH3TestGroup(t), &leaf[t].box);
        }

        DBVH3RebuildPartial3(&bvh, 16, 40);
        DBVH3Validate(&bvh);
        if (round % 16 == 15)
        {
            ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);
        }
    }

    /* 5 */
    /* a limit above the leaf count: the re-insert is the quick descent from the root, which chains them */
    bvh.rebuild_window_size = 2*count;
    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node != U32_MAX)
        {
            const f32 x = 100.0f + 2.0f * (f32) i;
            leaf[i].box = (struct aabb) { .min = V3(x, 0.0f, 0.0f), .max = V3(x + 1.0f, 1.0f, 1.0f) };
            DBVH3Reinsert(&bvh, leaf[i].node, &leaf[i].box);
        }
    }
    DBVH3Validate(&bvh);
    const u32 depth = DBVH3TestDepth(&bvh, leaf, count);
    if (depth <= 64)
    {
        fprintf(stderr, "the tree is %u deep, expected more than 64\n", depth);
        ok = 0;
    }

    for (u32 call = 0; call < 400; ++call)
    {
        DBVH3RebuildPartial3(&bvh, 8, 3);
        DBVH3Validate(&bvh);
        ok = ok && bvh.rebuild_depth <= 64;
    }
    ok = ok && DBVH3TestQueryPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    DBVH3Free(&bvh);
    ds_BitSetDealloc(&dirty);
    TEST_TRUE(ok);

    return output;
}

/* 1 if the tree's root is a node without a parent, without leaves below and with every slot empty */
static u32 DBVHTestRootEmpty(const struct BVH *bvh)
{
    if (bvh->node.shared.a_count_max == 0)
    {
        return 0;
    }

    const struct BVHNode *root = bvh->node.buf + BVH_ROOT;
    u32 ok = root->parent == U32_MAX && root->count == 0 && root->flags == 0;
    for (u32 s = 0; s < 4; ++s)
    {
        const struct aabb box = AABBWideGet(&root->box, s);
        ok = ok && root->child[s] == U32_MAX && box.min.x == F32_INFINITY && box.max.x == -F32_INFINITY;
    }

    return ok;
}

/*
DBVHAlloc, DBVHFlush, BVHFree, on the heap (the leaf pool grows) and on an arena: a new tree holds an
empty root, a flush leaves one empty root again, a free leaves no buffer behind.
*/
struct test_Output DBVHAllocTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 fill[2] = { 40, 12 };
    u32 ok = 1;
    for (u32 pass = 0; pass < 2; ++pass)
    {
        ArenaPushRecord(env->mem_1);
        struct BVH bvh;
        if (pass == 0)
        {
            bvh = DBVHAlloc(NULL, 16, 64, g_config->thread_count, GROWABLE);
        }
        else
        {
            bvh = DBVHAlloc(env->mem_1, 16, 16, g_config->thread_count, NOT_GROWABLE);
        }
        ok = ok && bvh.leaf.count == 0 && bvh.node.shared.a_count_max == 1 && DBVHTestRootEmpty(&bvh);

        for (u32 i = 0; i < fill[pass]; ++i)
        {
            ds_PoolAdd(bvh.leaf);
            ds_TPoolAdd(bvh.node);
        }
        bvh.node.buf[BVH_ROOT].count = fill[pass];
        bvh.node.buf[BVH_ROOT].flags = BVH_SLOTS_ALLOCATED;
        ok = ok && bvh.leaf.count == fill[pass] && bvh.node.shared.a_count_max == fill[pass] + 1;

        DBVHFlush(&bvh);
        ok = ok && DBVHTestRootEmpty(&bvh);
        ok = ok && bvh.leaf.count == 0 && bvh.leaf.count_max == 0 && bvh.node.shared.a_count_max == 1;

        BVHFree(&bvh);
        ok = ok && bvh.leaf.buf == NULL && bvh.node.buf == NULL;
        ArenaPopRecord(env->mem_1);
    }
    TEST_TRUE(ok);

    return output;
}

/*
leaf[i].node, i < count, is DBVHInsert's index for shape i of body leaf[i].body, or U32_MAX while the shape is
not in the tree. 1 if the pool holds as many leaves as are in the tree, every leaf holds what it was inserted
with, and from a leaf's node up to the root every node holds the leaf's box inside the slot the walk came
through. An empty tree is one empty root. The structure itself is BVHValidate's to check.
*/
static u32 DBVHTestTreeHolds(const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 count)
{
    u32 present = 0;
    for (u32 i = 0; i < count; ++i)
    {
        present += leaf[i].node != U32_MAX;
    }

    if (present == 0)
    {
        return bvh->leaf.count == 0 && DBVHTestRootEmpty(bvh);
    }

    if (bvh->leaf.count != present || bvh->node.shared.a_count_max == 0)
    {
        fprintf(stderr, "wide tree: %u leaves, expected %u; %u node slots used\n", bvh->leaf.count, present, bvh->node.shared.a_count_max);
        return 0;
    }

    const struct BVHNode *nodes = bvh->node.buf;
    u32 ok = 1;
    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            continue;
        }

        if (leaf[i].node >= bvh->leaf.count_max)
        {
            fprintf(stderr, "wide tree: leaf %u: index %u out of range\n", i, leaf[i].node);
            ok = 0;
            continue;
        }

        const struct BVHLeaf *l = bvh->leaf.buf + leaf[i].node;
        const u32 same_box = AabbContains(&l->bbox, &leaf[i].box) && AabbContains(&leaf[i].box, &l->bbox);
        const u32 same_ids = l->body == leaf[i].body && l->shape == i;
        const u32 same_filter = l->category == DBVH3TestCategory(i) && l->group == DBVH3TestGroup(i);
        if (!same_box || !same_ids || !same_filter)
        {
            fprintf(stderr, "wide tree: leaf %u does not hold what it was inserted with\n", i);
            ok = 0;
            continue;
        }

        u32 below = BVH_LEAF | leaf[i].node;
        u32 at = l->parent;
        for (u32 step = 0; at < bvh->node.shared.a_count_max && step < bvh->node.shared.a_count_max; ++step)
        {
            u32 slot = 0;
            while (slot < 4 && nodes[at].child[slot] != below)
            {
                slot += 1;
            }

            if (slot == 4)
            {
                break;
            }

            const struct aabb box = AABBWideGet(&nodes[at].box, slot);
            if (!AabbContains(&box, &leaf[i].box))
            {
                break;
            }

            below = at;
            at = nodes[at].parent;
        }

        if (at != U32_MAX || below != BVH_ROOT)
        {
            fprintf(stderr, "wide tree: leaf %u: the walk to the root stops at node %u\n", i, below);
            ok = 0;
        }
    }

    return ok;
}

/*
DBVHInsert of BVH_TEST_LEAF_MAX leaves, BVHValidate and DBVHTestTreeHolds after every insert: boxes
scattered, crowded, and all the same box (every growth ties: a deep chain); on the heap (the pools grow from 4
slots) and on an arena. The first four leaves take the root's slots in order.
*/
struct test_Output DBVHInsertTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    ds_StaticAssert(sizeof(struct BVHNode) == 2*DS_CACHE_LINE, "a node is two cache lines");
    const u32 count = BVH_TEST_LEAF_MAX;
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 pass = 0; pass < 3*2*4; ++pass)
    {
        const u32 boxes = pass % 3;
        ArenaPushRecord(env->mem_1);
        struct BVH bvh;
        if ((pass / 3) % 2 == 0)
        {
            bvh = DBVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        }
        else
        {
            bvh = DBVHAlloc(env->mem_1, count, count, g_config->thread_count, NOT_GROWABLE);
        }

        for (u32 i = 0; i < count; ++i)
        {
            leaf[i].node = U32_MAX;
        }
        BVHValidate(&bvh);
        ok = ok && DBVHTestTreeHolds(&bvh, leaf, count);

        const struct aabb same = BVHTestRandomBox(10.0f, 1.0f);
        for (u32 i = 0; i < count && ok; ++i)
        {
            leaf[i].box = same;
            if (boxes == 0)
            {
                leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
            }
            else if (boxes == 1)
            {
                leaf[i].box = BVHTestRandomBox(2.0f, 2.0f);
            }

            leaf[i].body = (u32) RngU64Range(0, 63);
            leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
            BVHValidate(&bvh);
            ok = ok && DBVHTestTreeHolds(&bvh, leaf, count);
            if (i < 4)
            {
                ok = ok && bvh.node.shared.a_count_max == 1 && bvh.node.buf[BVH_ROOT].child[i] == (BVH_LEAF | leaf[i].node);
            }
        }

        BVHFree(&bvh);
        ArenaPopRecord(env->mem_1);
    }
    TEST_TRUE(ok);

    return output;
}

/*
DBVHInsert and DBVHRemove, BVHValidate and DBVHTestTreeHolds after every call:
    1. every leaf goes in;
    2. every third leaf goes out and comes back with a new box;
    3. 2000 random steps: a leaf in the tree goes out, a leaf outside comes back with a new box;
    4. every leaf goes out, in an order unlike the one they came in: one empty root is left.
Boxes scattered, crowded, or all the same box; on the heap (the pools grow from 4 slots) and on an arena.
*/
struct test_Output DBVHInsertRemoveTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 pass = 0; pass < 3*2*2; ++pass)
    {
        const u32 boxes = pass % 3;
        ArenaPushRecord(env->mem_1);
        struct BVH bvh;
        if ((pass / 3) % 2 == 0)
        {
            bvh = DBVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        }
        else
        {
            bvh = DBVHAlloc(env->mem_1, count, count, g_config->thread_count, NOT_GROWABLE);
        }

        const struct aabb same = BVHTestRandomBox(10.0f, 1.0f);
        for (u32 i = 0; i < count; ++i)
        {
            leaf[i].node = U32_MAX;
            leaf[i].body = (u32) RngU64Range(0, 63);
        }

        /* steps 0 .. count - 1: 1; then 2: out and in for every third; then 3: random; then 4: all out */
        const u32 third = (count + 2) / 3;
        const u32 steps = count + 2*third + 2000 + count;
        u32 out = 0;
        for (u32 step = 0; step < steps && ok; ++step)
        {
            u32 i = step;
            u32 insert = 1;
            if (step >= count + 2*third + 2000)
            {
                i = ((step - count - 2*third - 2000) * 37) % count;
                insert = 0;
                if (leaf[i].node == U32_MAX)
                {
                    continue;
                }
            }
            else if (step >= count + 2*third)
            {
                i = (u32) RngU64Range(0, count - 1);
                insert = leaf[i].node == U32_MAX;
            }
            else if (step >= count + third)
            {
                i = 3*(step - count - third);
            }
            else if (step >= count)
            {
                i = 3*(step - count);
                insert = 0;
            }

            if (insert)
            {
                leaf[i].box = same;
                if (boxes == 0)
                {
                    leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
                }
                else if (boxes == 1)
                {
                    leaf[i].box = BVHTestRandomBox(2.0f, 2.0f);
                }

                leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
            }
            else
            {
                DBVHRemove(&bvh, leaf[i].node);
                leaf[i].node = U32_MAX;
                out += 1;
            }

            BVHValidate(&bvh);
            ok = ok && DBVHTestTreeHolds(&bvh, leaf, count);
        }

        ok = ok && bvh.leaf.count == 0 && DBVHTestRootEmpty(&bvh) && out >= count + third;
        BVHFree(&bvh);
        ArenaPopRecord(env->mem_1);
    }
    TEST_TRUE(ok);

    return output;
}

/*
DBVHReinsertGreedy, BVHValidate and DBVHTestTreeHolds after every call; the leaf keeps its index.
    1. one to four leaves: every leaf is held by the root and keeps its slot;
    2. BVH_TEST_LEAF_MAX leaves, 6000 steps: a leaf nudged (a short step), a leaf thrown (a new box anywhere), a
       leaf taken out, or one put back. Boxes scattered, crowded, or all the same box.
*/
struct test_Output DBVHReinsertGreedyTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 count = 1; count <= 4; ++count)
    {
        struct BVH bvh = DBVHAlloc(NULL, 4, 4, g_config->thread_count, GROWABLE);
        for (u32 i = 0; i < count; ++i)
        {
            leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
            leaf[i].body = (u32) RngU64Range(0, 63);
            leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        }

        for (u32 step = 0; step < 200 && ok; ++step)
        {
            const u32 i = (u32) RngU64Range(0, count - 1);
            const u32 word = BVH_LEAF | leaf[i].node;
            u32 slot = 0;
            while (slot < 4 && bvh.node.buf[BVH_ROOT].child[slot] != word)
            {
                slot += 1;
            }

            leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
            DBVHReinsertGreedy(&bvh, leaf[i].node, &leaf[i].box);
            BVHValidate(&bvh);
            ok = ok && DBVHTestTreeHolds(&bvh, leaf, count);
            ok = ok && slot < 4 && bvh.node.buf[BVH_ROOT].child[slot] == word && bvh.node.shared.a_count_max == 1;
        }

        BVHFree(&bvh);
    }
    TEST_TRUE(ok);

    const u32 count = BVH_TEST_LEAF_MAX;
    u64 moves = 0;
    for (u32 pass = 0; pass < 3*2; ++pass)
    {
        const u32 boxes = pass % 3;
        struct BVH bvh = DBVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        const struct aabb same = BVHTestRandomBox(10.0f, 1.0f);
        for (u32 i = 0; i < count; ++i)
        {
            leaf[i].box = same;
            if (boxes == 0)
            {
                leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
            }
            else if (boxes == 1)
            {
                leaf[i].box = BVHTestRandomBox(2.0f, 2.0f);
            }

            leaf[i].body = (u32) RngU64Range(0, 63);
            leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        }
        BVHValidate(&bvh);

        for (u32 step = 0; step < 6000 && ok; ++step)
        {
            const u32 i = (u32) RngU64Range(0, count - 1);
            const u32 kind = (u32) RngU64Range(0, 9);
            if (leaf[i].node == U32_MAX)
            {
                leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
                leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
            }
            else if (kind == 0)
            {
                DBVHRemove(&bvh, leaf[i].node);
                leaf[i].node = U32_MAX;
            }
            else
            {
                struct aabb box = BVHTestRandomBox(50.0f, 1.0f);
                if (kind > 2)
                {
                    const v3 nudge = BVHTestRandomV3(V3(-0.3f, -0.3f, -0.3f), V3(0.3f, 0.3f, 0.3f));
                    box.min = V3Add(leaf[i].box.min, nudge);
                    box.max = V3Add(leaf[i].box.max, nudge);
                }

                DBVHReinsertGreedy(&bvh, leaf[i].node, &box);
                leaf[i].box = box;
                moves += 1;
            }

            BVHValidate(&bvh);
            ok = ok && DBVHTestTreeHolds(&bvh, leaf, count);
        }

        BVHFree(&bvh);
    }
    TEST_TRUE(ok);
    fprintf(stdout, "\tDBVHReinsertGreedyTest: %llu re-inserts\n", (unsigned long long) moves);

    return output;
}

/*
BVHQuery with box, filter and group against brute force over the leaves, as a set; found[i] is set for every
shape i returned. Shape i, in the tree iff leaf[i].node != U32_MAX, has category[i] and DBVH3TestGroup(i). It is
expected iff its box overlaps box (touching included) and it passes the leaf rule (the same non-zero group: only
a positive one; otherwise a category sharing no bit with the filter).
*/
static u32 DBVHTestQueryAgrees(struct arena *mem, u8 found[BVH_TEST_LEAF_MAX], const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 count, const struct aabb *box, const u32 filter, const i32 group)
{
    u32 ok = 1;
    memset(found, 0, BVH_TEST_LEAF_MAX);
    ArenaPushRecord(mem);
    const ds_Array(u32) set = BVHQuery(mem, bvh, box, filter, group);
    for (u32 i = 0; i < set.length; ++i)
    {
        if (set.buf[i] >= count || found[set.buf[i]])
        {
            fprintf(stderr, "wide query (filter %08x, group %d): shape %u out of range or returned twice\n", filter, group, set.buf[i]);
            ok = 0;
            break;
        }

        found[set.buf[i]] = 1;
    }

    for (u32 i = 0; i < count; ++i)
    {
        u32 expected = (leaf[i].node != U32_MAX) && AabbTest(box, &leaf[i].box);
        const i32 leaf_group = DBVH3TestGroup(i);
        if (leaf_group == group && leaf_group != 0)
        {
            if (leaf_group < 0)
            {
                expected = 0;
            }
        }
        else if (category[i] & filter)
        {
            expected = 0;
        }

        if (expected != found[i])
        {
            fprintf(stderr, "wide query (filter %08x, group %d): shape %u (category %08x, group %d) %s\n", filter, group, i, category[i], leaf_group, found[i] ? "returned" : "missing");
            ok = 0;
        }
    }
    ArenaPopRecord(mem);

    return ok;
}

/* DBVHTestQueryAgrees for every leaf in the tree, with its box and group, and each of the four filters */
static u32 DBVHTestQueryPass(struct arena *mem, const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 count)
{
    const u32 filter_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    u8 found[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 q = 0; q < count; ++q)
    {
        if (leaf[q].node == U32_MAX)
        {
            continue;
        }

        for (u32 k = 0; k < 4; ++k)
        {
            const u32 agrees = DBVHTestQueryAgrees(mem, found, bvh, leaf, category, count, &leaf[q].box, filter_set[k], DBVH3TestGroup(q));
            ok = ok && agrees;
        }
    }

    return ok;
}

/*
BVHQuery against brute force: random leaves of no category, A, B or both and of groups -2 to 2.
    1. the empty tree returns nothing;
    2. DBVHTestQueryPass holds after the inserts, after every leaf got a new box by DBVHReinsertGreedy,
       after every other leaf is removed, and after those are inserted again, moved;
    3. a box that only touches a leaf's box on one face returns that leaf.
*/
struct test_Output DBVHQueryTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    struct BVH bvh = DBVHAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 category[BVH_TEST_LEAF_MAX];
    u8 found[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;

    const struct aabb everything = { .min = V3(-100.0f, -100.0f, -100.0f), .max = V3(100.0f, 100.0f, 100.0f) };
    ArenaPushRecord(env->mem_1);
    const ds_Array(u32) none = BVHQuery(env->mem_1, &bvh, &everything, 0, 0);
    u32 ok = (none.length == 0);
    ArenaPopRecord(env->mem_1);

    for (u32 i = 0; i < count; ++i)
    {
        f32 size_max = 0.5f;
        if (i % 8 == 0)
        {
            size_max = 4.0f;
        }

        leaf[i].box = BVHTestRandomBox(10.0f, size_max);
        leaf[i].body = (u32) RngU64Range(0, 63);
        category[i] = category_set[i % 4];
        leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestQueryPass(env->mem_1, &bvh, leaf, category, count);

    u64 everything_count = 0;
    ok = ok && DBVHTestQueryAgrees(env->mem_1, found, &bvh, leaf, category, count, &everything, 0, 0);
    for (u32 i = 0; i < count; ++i)
    {
        everything_count += found[i];
    }
    ok = ok && (everything_count == count);

    for (u32 q = 0; q < count; q += 16)
    {
        struct aabb touching = leaf[q].box;
        touching.min.x = leaf[q].box.max.x;
        touching.max.x = leaf[q].box.max.x + 1.0f;
        ok = ok && DBVHTestQueryAgrees(env->mem_1, found, &bvh, leaf, category, count, &touching, 0, 0);
        ok = ok && found[q];
    }

    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        DBVHReinsertGreedy(&bvh, leaf[i].node, &leaf[i].box);
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestQueryPass(env->mem_1, &bvh, leaf, category, count);

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        DBVHRemove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestQueryPass(env->mem_1, &bvh, leaf, category, count);

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        }
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestQueryPass(env->mem_1, &bvh, leaf, category, count);

    BVHFree(&bvh);
    TEST_TRUE(ok);

    return output;
}

/*
DBVHQueryOnGreaterBody for the leaf of shape q (its box, group and body) with filter against brute force
over the leaves, as a set: the shapes BVHQuery returns (DBVHTestQueryAgrees) that are of a greater body than
q's, or of another body and not dirty.
*/
static u32 DBVHTestGreaterBodyAgrees(struct arena *mem, const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 count, const u32 q, const struct ds_BitSet *dirty, const u32 filter)
{
    u8 found[BVH_TEST_LEAF_MAX] = { 0 };
    u32 ok = 1;
    ArenaPushRecord(mem);
    const struct BVHLeaf *probe = bvh->leaf.buf + leaf[q].node;
    const ds_Array(u32) set = DBVHQueryOnGreaterBody(mem, bvh, probe, dirty, filter);
    for (u32 i = 0; i < set.length; ++i)
    {
        if (set.buf[i] >= count || found[set.buf[i]])
        {
            fprintf(stderr, "wide greater-body query %u (filter %08x): shape %u out of range or returned twice\n", q, filter, set.buf[i]);
            ok = 0;
            break;
        }

        found[set.buf[i]] = 1;
    }

    const i32 q_group = DBVH3TestGroup(q);
    for (u32 i = 0; i < count; ++i)
    {
        u32 expected = (leaf[i].node != U32_MAX) && AabbTest(&leaf[q].box, &leaf[i].box);
        const i32 group = DBVH3TestGroup(i);
        if (group == q_group && group != 0)
        {
            if (group < 0)
            {
                expected = 0;
            }
        }
        else if (category[i] & filter)
        {
            expected = 0;
        }

        if (!(leaf[q].body < leaf[i].body || (leaf[q].body != leaf[i].body && !ds_BitSetGet(dirty, i))))
        {
            expected = 0;
        }

        if (expected != found[i])
        {
            fprintf(stderr, "wide greater-body query %u (body %u, filter %08x): shape %u (body %u, category %08x, group %d, dirty %u) %s\n",
                q, leaf[q].body, filter, i, leaf[i].body, category[i], group, (u32) ds_BitSetGet(dirty, i), found[i] ? "returned" : "missing");
            ok = 0;
        }
    }
    ArenaPopRecord(mem);

    return ok;
}

/* DBVHTestGreaterBodyAgrees for every leaf in the tree and each of the four filters */
static u32 DBVHTestGreaterBodyPass(struct arena *mem, const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 count, const struct ds_BitSet *dirty)
{
    const u32 filter_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    u32 ok = 1;
    for (u32 q = 0; q < count; ++q)
    {
        if (leaf[q].node == U32_MAX)
        {
            continue;
        }

        for (u32 k = 0; k < 4; ++k)
        {
            const u32 agrees = DBVHTestGreaterBodyAgrees(mem, bvh, leaf, category, count, q, dirty, filter_set[k]);
            ok = ok && agrees;
        }
    }

    return ok;
}

/*
DBVHQueryOnGreaterBody against brute force: random leaves of 64 bodies, of no
category, A, B or both and of groups -2 to 2, about half the shapes dirty. DBVHTestGreaterBodyPass holds
after the inserts, after every leaf got a new box by DBVHReinsertGreedy, after every other leaf is removed,
after those are inserted again, moved, and then with every shape dirty and with none.
*/
struct test_Output DBVHQueryOnGreaterBodyTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    struct BVH bvh = DBVHAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 category[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;
    struct ds_BitSet dirty = ds_BitSetAlloc(NULL, count, 0, NOT_GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        f32 size_max = 0.5f;
        if (i % 8 == 0)
        {
            size_max = 4.0f;
        }

        leaf[i].box = BVHTestRandomBox(10.0f, size_max);
        leaf[i].body = (u32) RngU64Range(0, 63);
        category[i] = category_set[i % 4];
        leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        const u32 bit = (u32) RngU64Range(0, 1);
        ds_BitSetSet(&dirty, i, bit);
    }
    BVHValidate(&bvh);
    u32 ok = DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        DBVHReinsertGreedy(&bvh, leaf[i].node, &leaf[i].box);
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        DBVHRemove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        }
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    ds_BitSetClear(&dirty, 1);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    ds_BitSetClear(&dirty, 0);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    ds_BitSetDealloc(&dirty);
    BVHFree(&bvh);
    TEST_TRUE(ok);

    return output;
}

/*
The subtrees below node at (at depth), slot 0's first, appended to subtree[count ...]; returns the new count. A
subtree is a node that holds at most subtree_limit leaves under nodes that hold more, or any node 32 levels
deep; at itself if it is one. deepest: the deepest subtree's depth.
*/
static u32 DBVHTestSubtrees(u32 *subtree, u32 *deepest, const struct BVH *bvh, const u32 subtree_limit, const u32 at, const u32 depth, u32 count)
{
    const struct BVHNode *node = bvh->node.buf + at;
    if (node->count <= subtree_limit || depth == 32)
    {
        *deepest = U32Max(*deepest, depth);
        subtree[count] = at;

        return count + 1;
    }

    for (u32 s = 0; s < 4; ++s)
    {
        if (!(node->child[s] & BVH_LEAF))
        {
            count = DBVHTestSubtrees(subtree, deepest, bvh, subtree_limit, node->child[s], depth + 1, count);
        }
    }

    return count;
}

/*
DBVHSubtreesOnWalk with a leaf budget of 1, calls times: a call returns one subtree, the one after the subtree
of the call before, in DBVHTestSubtrees's order; the first call's may be any of them. The call that returns
the last subtree leaves the walk at the root moving up; the next call returns none and so does one more; the walk
is then started again ({ 0 }) and the next call returns the first subtree.
*/
static u32 DBVHTestWalk(struct arena *mem, struct BVHWalk *walk, const struct BVH *bvh, const u32 subtree_limit, const u32 calls)
{
    u32 subtree[2*BVH_TEST_LEAF_MAX];
    u32 deepest = 0;
    const u32 subtree_count = DBVHTestSubtrees(subtree, &deepest, bvh, subtree_limit, BVH_ROOT, 0, 0);
    u32 expected = U32_MAX;
    u32 ok = 1;
    for (u32 call = 0; ok && call < calls; ++call)
    {
        ArenaPushRecord(mem);
        const ds_Array(u32) set = DBVHSubtreesOnWalk(mem, walk, bvh, subtree_limit, 1);
        if (set.length == 0)
        {
            const ds_Array(u32) again = DBVHSubtreesOnWalk(mem, walk, bvh, subtree_limit, 1);
            if ((expected != U32_MAX && expected != subtree_count) || again.length != 0 || walk->depth != 0 || walk->next != BVH_UP)
            {
                fprintf(stderr, "walk call %u: no subtree before subtree number %u of %u, then %u; the walk at depth %u, next %u\n",
                    call, expected, subtree_count, (u32) again.length, walk->depth, (u32) walk->next);
                ok = 0;
            }

            *walk = (struct BVHWalk) { 0 };
            expected = 0;
        }
        else
        {
            if (set.length != 1)
            {
                fprintf(stderr, "walk call %u: %u subtrees returned for a budget of 1 leaf\n", call, (u32) set.length);
                ok = 0;
            }

            for (u32 i = 0; ok && expected == U32_MAX && i < subtree_count; ++i)
            {
                if (subtree[i] == set.buf[0])
                {
                    expected = i;
                }
            }

            if (ok && (expected >= subtree_count || subtree[expected] != set.buf[0]))
            {
                fprintf(stderr, "walk call %u: node %u returned, expected subtree number %u of %u\n", call, set.buf[0], expected, subtree_count);
                ok = 0;
            }

            expected += 1;
            if (ok && expected == subtree_count && (walk->depth != 0 || walk->next != BVH_UP))
            {
                fprintf(stderr, "walk call %u: the last subtree returned, the walk at depth %u, next %u, expected the root, moving up\n",
                    call, walk->depth, (u32) walk->next);
                ok = 0;
            }
        }
        ArenaPopRecord(mem);
    }

    return ok;
}

/* 1 if set holds subtree[first], subtree[first + 1], ..., count of them, the first after the last of subtree_count */
static u32 DBVHTestWalkSetIs(const ds_Array(u32) set, const u32 *subtree, const u32 subtree_count, const u32 first, const u32 count)
{
    u32 ok = (set.length == count);
    for (u32 i = 0; ok && i < count; ++i)
    {
        ok = (set.buf[i] == subtree[(first + i) % subtree_count]);
    }

    return ok;
}

/*
DBVHSubtreesOnWalk:
    1. a subtree_limit under 4 returns nothing; the empty tree and a tree at or under the limit return the
       root alone and leave the walk as it is;
    2. random leaves, subtree_limit 8: two rounds of calls with a budget of 1 return every subtree twice, one
       a call, in order; the call that returns a round's last subtree leaves the walk at the root moving up,
       where calls return none (DBVHTestWalk);
    3. the budget: a new walk with a budget of 100 leaves returns the subtrees from the first up to the one
       with which their leaves reach 100;
    4. a round ends at the root: a new walk with a budget above every leaf returns every subtree once and
       stands at the root moving up; the call after it returns none;
    5. a walk stopped in the middle of a round, then half of the leaves removed and inserted again elsewhere:
       the walk goes on through the new tree's subtrees in order;
    6. nested boxes, subtree_limit 4: a tree 84 levels deep with two subtrees under the root; the node 32
       levels deep, which holds more than the limit, is returned as a subtree.
*/
struct test_Output DBVHSubtreesOnWalkTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 subtree[2*BVH_TEST_LEAF_MAX];
    u32 deepest = 0;
    struct BVHWalk walk = { 0 };
    u32 ok = 1;

    struct BVH bvh = DBVHAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < 4; ++i)
    {
        ArenaPushRecord(env->mem_1);
        const ds_Array(u32) none = DBVHSubtreesOnWalk(env->mem_1, &walk, &bvh, 3, 100);
        const ds_Array(u32) root = DBVHSubtreesOnWalk(env->mem_1, &walk, &bvh, 8, 100);
        if (none.length != 0 || root.length != 1 || root.buf[0] != BVH_ROOT || walk.path != 0 || walk.depth != 0 || walk.next != BVH_DOWN_0)
        {
            fprintf(stderr, "walk on a tree of %u leaves: %u subtrees under a limit of 3, %u under a limit of 8, expected 0 and the root\n", i, (u32) none.length, (u32) root.length);
            ok = 0;
        }
        ArenaPopRecord(env->mem_1);

        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].node = DBVHInsert(&bvh, i, i, 0, 0, &leaf[i].box);
    }

    for (u32 i = 4; i < count; ++i)
    {
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].node = DBVHInsert(&bvh, i, i, 0, 0, &leaf[i].box);
    }
    BVHValidate(&bvh);
    const u32 subtree_count = DBVHTestSubtrees(subtree, &deepest, &bvh, 8, BVH_ROOT, 0, 0);
    ok = ok && DBVHTestWalk(env->mem_1, &walk, &bvh, 8, 2*subtree_count + 2);

    u32 reached = 0;
    u32 leaves = 0;
    while (leaves < 100)
    {
        leaves += bvh.node.buf[subtree[reached]].count;
        reached += 1;
    }

    ArenaPushRecord(env->mem_1);
    struct BVHWalk fresh = { 0 };
    const ds_Array(u32) hundred = DBVHSubtreesOnWalk(env->mem_1, &fresh, &bvh, 8, 100);
    if (!DBVHTestWalkSetIs(hundred, subtree, subtree_count, 0, reached))
    {
        fprintf(stderr, "walk with a budget of 100 leaves: %u subtrees returned, expected the first %u (%u leaves)\n", (u32) hundred.length, reached, leaves);
        ok = 0;
    }
    ArenaPopRecord(env->mem_1);

    for (u32 round = 0; round < 2; ++round)
    {
        ArenaPushRecord(env->mem_1);
        fresh = (struct BVHWalk) { 0 };
        const ds_Array(u32) all = DBVHSubtreesOnWalk(env->mem_1, &fresh, &bvh, 8, U32_MAX);
        const u32 every_one = DBVHTestWalkSetIs(all, subtree, subtree_count, 0, subtree_count);
        const u32 at_root = (fresh.depth == 0 && fresh.next == BVH_UP);
        const ds_Array(u32) none = DBVHSubtreesOnWalk(env->mem_1, &fresh, &bvh, 8, U32_MAX);
        if (!every_one || !at_root || none.length != 0 || fresh.depth != 0 || fresh.next != BVH_UP)
        {
            fprintf(stderr, "walk with a budget above every leaf, round %u: %u subtrees, then %u, expected every one of %u once, then none\n",
                round, (u32) all.length, (u32) none.length, subtree_count);
            ok = 0;
        }
        ArenaPopRecord(env->mem_1);
    }

    for (u32 round = 0; round < 8; ++round)
    {
        ArenaPushRecord(env->mem_1);
        DBVHSubtreesOnWalk(env->mem_1, &walk, &bvh, 8, 5 + 9*round);
        ArenaPopRecord(env->mem_1);
        for (u32 k = round % 2; k < count; k += 2)
        {
            DBVHRemove(&bvh, leaf[k].node);
        }

        for (u32 k = round % 2; k < count; k += 2)
        {
            leaf[k].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[k].node = DBVHInsert(&bvh, k, k, 0, 0, &leaf[k].box);
        }
        BVHValidate(&bvh);
        ok = ok && DBVHTestWalk(env->mem_1, &walk, &bvh, 8, 2*count);
    }
    BVHFree(&bvh);

    /*
    Box 0 and three small far boxes fill the root; 250 boxes, each inside the one before, then go down slot 0,
    three to a node; a second box beside two of the far ones makes two nodes of two leaves under the root.
    */
    struct BVH deep = DBVHAlloc(NULL, 16, 2*BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    const v3 far_center[3] = { V3(1000.0f, 0.0f, 0.0f), V3(0.0f, 1000.0f, 0.0f), V3(0.0f, 0.0f, 1000.0f) };
    u32 shape = 0;
    for (u32 i = 0; i < 251; ++i)
    {
        const f32 half = 100.0f - 0.25f * (f32) i;
        const struct aabb box = { .min = V3(-half, -half, -half), .max = V3(half, half, half) };
        DBVHInsert(&deep, shape, shape, 0, 0, &box);
        shape += 1;
        for (u32 k = 0; i == 0 && k < 3; ++k)
        {
            const struct aabb small = { .min = V3Sub(far_center[k], V3(0.1f, 0.1f, 0.1f)), .max = V3Add(far_center[k], V3(0.1f, 0.1f, 0.1f)) };
            DBVHInsert(&deep, shape, shape, 0, 0, &small);
            shape += 1;
        }
    }

    for (u32 k = 0; k < 2; ++k)
    {
        const struct aabb beside = { .min = V3Add(far_center[k], V3(0.4f, 0.4f, 0.4f)), .max = V3Add(far_center[k], V3(0.6f, 0.6f, 0.6f)) };
        DBVHInsert(&deep, shape, shape, 0, 0, &beside);
        shape += 1;
    }
    BVHValidate(&deep);

    deepest = 0;
    const u32 deep_count = DBVHTestSubtrees(subtree, &deepest, &deep, 4, BVH_ROOT, 0, 0);
    if (deep_count != 3 || deepest != 32 || deep.node.buf[subtree[0]].count <= 4)
    {
        fprintf(stderr, "walk: the nested tree has %u subtrees, the deepest at level %u, expected 3 and 32 (a node above the limit)\n", deep_count, deepest);
        ok = 0;
    }

    walk = (struct BVHWalk) { 0 };
    ok = ok && DBVHTestWalk(env->mem_1, &walk, &deep, 4, 9);
    BVHFree(&deep);

    TEST_TRUE(ok);

    return output;
}

/*
DBVHSubtreeRebuild on the subtrees DBVHSubtreesOnWalk returns, BVHValidate and DBVHTestTreeHolds
after every rebuild: boxes scattered, crowded, and all the same box (every bin's leaves fall in one sub-bin);
subtree limits of 4, 16, 64 and every leaf (the root alone is rebuilt); two rounds, the second over the tree the
first one made. Then every leaf but three is removed and the root is rebuilt: its three leaves take slots 0 to 2.
*/
struct test_Output DBVHSubtreeRebuildTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    const u32 limit[4] = { 4, 16, 64, BVH_TEST_LEAF_MAX };
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 pass = 0; pass < 3*4; ++pass)
    {
        const u32 boxes = pass % 3;
        struct BVH bvh = DBVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        const struct aabb same = BVHTestRandomBox(10.0f, 1.0f);
        for (u32 i = 0; i < count; ++i)
        {
            leaf[i].box = same;
            if (boxes == 0)
            {
                leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
            }
            else if (boxes == 1)
            {
                leaf[i].box = BVHTestRandomBox(2.0f, 2.0f);
            }

            leaf[i].body = (u32) RngU64Range(0, 63);
            leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        }

        for (u32 round = 0; round < 2; ++round)
        {
            ArenaPushRecord(env->mem_1);
            struct BVHWalk walk = { 0 };
            const ds_Array(u32) subtrees = DBVHSubtreesOnWalk(env->mem_1, &walk, &bvh, limit[pass / 3], count);
            if (subtrees.length == 0)
            {
                fprintf(stderr, "rebuild: pass %u, round %u: the walk returned no subtree\n", pass, round);
                ok = 0;
            }

            for (u32 s = 0; s < subtrees.length; ++s)
            {
                DBVHSubtreeRebuild(env->mem_1, &bvh, subtrees.buf[s]);
                BVHValidate(&bvh);
                ok = ok && DBVHTestTreeHolds(&bvh, leaf, count);
            }
            ArenaPopRecord(env->mem_1);
        }

        for (u32 i = 3; i < count; ++i)
        {
            DBVHRemove(&bvh, leaf[i].node);
            leaf[i].node = U32_MAX;
        }

        DBVHSubtreeRebuild(env->mem_1, &bvh, BVH_ROOT);
        BVHValidate(&bvh);
        ok = ok && DBVHTestTreeHolds(&bvh, leaf, count);
        const struct BVHNode *root = bvh.node.buf + BVH_ROOT;
        if (root->count != 3 || (root->flags & BVH_SLOTS_ALLOCATED) != 0x7)
        {
            const u32 slots = root->flags & BVH_SLOTS_ALLOCATED;
            fprintf(stderr, "rebuild: pass %u: a root of three leaves holds %u leaves in slots %x\n", pass, root->count, slots);
            ok = 0;
        }

        BVHFree(&bvh);
    }
    TEST_TRUE(ok);

    return output;
}

/*
The line below node at, slot 0's first, appended to line[count ...]; returns the new count. The line holds every
child, leaf or node, of at most subtree_limit leaves whose node holds more. free[*free_count ...]: the nodes
that hold more, below at and at itself unless it is the root, a node after the nodes below it.
*/
static u32 DBVHTestLine(u32 *line, u32 *free, u32 *free_count, const struct BVH *bvh, const u32 subtree_limit, const u32 at, u32 count)
{
    const struct BVHNode *node = bvh->node.buf + at;
    for (u32 s = 0; s < 4; ++s)
    {
        const u32 child = node->child[s];
        if (child == U32_MAX)
        {
            continue;
        }

        if (!(child & BVH_LEAF) && bvh->node.buf[child].count > subtree_limit)
        {
            count = DBVHTestLine(line, free, free_count, bvh, subtree_limit, child, count);
            continue;
        }

        line[count] = child;
        count += 1;
    }

    if (at != BVH_ROOT)
    {
        free[*free_count] = at;
        *free_count += 1;
    }

    return count;
}

/*
1 if DBVHSubtreeLine returns DBVHTestLine's entries and free nodes in its order (nothing for a root of
at most subtree_limit leaves), every entry of at most subtree_limit leaves in a node that holds more, and the
entries' leaves add up to the tree's. deepest: the deepest entry's depth, if deeper.
*/
static u32 DBVHTestLineIs(struct arena *mem, u32 *deepest, const struct BVH *bvh, const u32 subtree_limit)
{
    u32 expected[2*BVH_TEST_LEAF_MAX];
    u32 expected_free[2*BVH_TEST_LEAF_MAX];
    const struct BVHNode *nodes = bvh->node.buf;
    const u32 leaf_count = nodes[BVH_ROOT].count;
    u32 expected_count = 0;
    u32 expected_free_count = 0;
    if (leaf_count > subtree_limit)
    {
        expected_count = DBVHTestLine(expected, expected_free, &expected_free_count, bvh, subtree_limit, BVH_ROOT, 0);
    }

    ArenaPushRecord(mem);
    ds_Array(u32) line;
    ds_Array(u32) free;
    DBVHSubtreeLine(mem, &line, &free, bvh, subtree_limit);
    u32 ok = 1;
    if (line.length != expected_count || free.length != expected_free_count)
    {
        fprintf(stderr, "line under a limit of %u: %u entries and %u free nodes, expected %u and %u\n",
                subtree_limit, (u32) line.length, (u32) free.length, expected_count, expected_free_count);
        ok = 0;
    }

    for (u32 i = 0; ok && i < expected_free_count; ++i)
    {
        if (free.buf[i] != expected_free[i])
        {
            fprintf(stderr, "line under a limit of %u: free node %u is %u, expected %u\n", subtree_limit, i, free.buf[i], expected_free[i]);
            ok = 0;
        }
    }

    u32 leaves = 0;
    for (u32 i = 0; ok && i < expected_count; ++i)
    {
        const u32 entry = line.buf[i];
        if (entry != expected[i])
        {
            fprintf(stderr, "line under a limit of %u: entry %u is %x, expected %x\n", subtree_limit, i, entry, expected[i]);
            ok = 0;
            continue;
        }

        u32 below = 1;
        u32 at = U32_MAX;
        if (entry & BVH_LEAF)
        {
            at = bvh->leaf.buf[entry & ~BVH_LEAF].parent;
        }
        else
        {
            below = nodes[entry].count;
            at = nodes[entry].parent;
        }

        if (below > subtree_limit || nodes[at].count <= subtree_limit)
        {
            fprintf(stderr, "line under a limit of %u: entry %u holds %u leaves, its node %u\n", subtree_limit, i, below, nodes[at].count);
            ok = 0;
        }

        leaves += below;
        u32 depth = 1;
        while (at != BVH_ROOT)
        {
            at = nodes[at].parent;
            depth += 1;
        }
        *deepest = U32Max(*deepest, depth);
    }

    if (ok && expected_count && leaves != leaf_count)
    {
        fprintf(stderr, "line under a limit of %u: its entries hold %u leaves, the tree %u\n", subtree_limit, leaves, leaf_count);
        ok = 0;
    }
    ArenaPopRecord(mem);

    return ok;
}

/*
DBVHSubtreeLine, its line and its free nodes (DBVHTestLineIs):
    1. the empty tree and a tree at or under the limit return nothing;
    2. random leaves, limits of 4, 8, 64 and every leaf (nothing);
    3. eight rounds: half of the leaves removed (free slots above the line), then inserted again elsewhere;
    4. nested boxes, limit 4: a tree 84 levels deep, the line's deepest entry more than 32 levels down.
*/
struct test_Output DBVHSubtreeLineTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    const u32 limit[4] = { 4, 8, 64, BVH_TEST_LEAF_MAX };
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 deepest = 0;
    u32 ok = 1;

    struct BVH bvh = DBVHAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        if (i <= 4)
        {
            ok = ok && DBVHTestLineIs(env->mem_1, &deepest, &bvh, 4);
        }

        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].node = DBVHInsert(&bvh, i, i, 0, 0, &leaf[i].box);
    }
    BVHValidate(&bvh);

    for (u32 round = 0; round < 8; ++round)
    {
        for (u32 l = 0; l < 4; ++l)
        {
            ok = ok && DBVHTestLineIs(env->mem_1, &deepest, &bvh, limit[l]);
        }

        for (u32 k = round % 2; k < count; k += 2)
        {
            DBVHRemove(&bvh, leaf[k].node);
        }
        BVHValidate(&bvh);

        for (u32 l = 0; l < 4; ++l)
        {
            ok = ok && DBVHTestLineIs(env->mem_1, &deepest, &bvh, limit[l]);
        }

        for (u32 k = round % 2; k < count; k += 2)
        {
            leaf[k].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[k].node = DBVHInsert(&bvh, k, k, 0, 0, &leaf[k].box);
        }
        BVHValidate(&bvh);
    }
    BVHFree(&bvh);

    /* Box 0 and three small far boxes fill the root; 250 boxes, each inside the one before, go down slot 0, three to a node. */
    struct BVH deep = DBVHAlloc(NULL, 16, 2*BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    const v3 far_center[3] = { V3(1000.0f, 0.0f, 0.0f), V3(0.0f, 1000.0f, 0.0f), V3(0.0f, 0.0f, 1000.0f) };
    u32 shape = 0;
    for (u32 i = 0; i < 251; ++i)
    {
        const f32 half = 100.0f - 0.25f * (f32) i;
        const struct aabb box = { .min = V3(-half, -half, -half), .max = V3(half, half, half) };
        DBVHInsert(&deep, shape, shape, 0, 0, &box);
        shape += 1;
        for (u32 k = 0; i == 0 && k < 3; ++k)
        {
            const struct aabb small =
            {
                .min = V3Sub(far_center[k], V3(0.1f, 0.1f, 0.1f)),
                .max = V3Add(far_center[k], V3(0.1f, 0.1f, 0.1f)),
            };
            DBVHInsert(&deep, shape, shape, 0, 0, &small);
            shape += 1;
        }
    }
    BVHValidate(&deep);

    deepest = 0;
    ok = ok && DBVHTestLineIs(env->mem_1, &deepest, &deep, 4);
    if (deepest <= 32)
    {
        fprintf(stderr, "line: the nested tree's deepest entry is %u levels down, expected more than 32\n", deepest);
        ok = 0;
    }
    BVHFree(&deep);

    TEST_TRUE(ok);

    return output;
}

/* the box of the slot that holds word, a node index or BVH_LEAF | leaf; an empty box if no slot of its parent does */
static struct aabb DBVHTestSlotBox(const struct BVH *bvh, const u32 word)
{
    const struct BVHNode *nodes = bvh->node.buf;
    u32 at = U32_MAX;
    if (word & BVH_LEAF)
    {
        at = bvh->leaf.buf[word & ~BVH_LEAF].parent;
    }
    else
    {
        at = nodes[word].parent;
    }

    for (u32 s = 0; s < 4; ++s)
    {
        if (nodes[at].child[s] == word)
        {
            return AABBWideGet(&nodes[at].box, s);
        }
    }

    return (struct aabb)
    {
        .min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY),
        .max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY),
    };
}

/*
DBVHSubtreeLine at subtree_limit, then DBVHTopRebuild on its line and free nodes. 1 if the tree is valid and
holds its leaves (BVHValidate, DBVHTestTreeHolds), every line entry has kept its slot's box, and every
node below the line is as it was (an entry node but for its parent and its slot in it).
*/
static u32 DBVHTestTopRebuild(struct arena *mem, struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 count, const u32 subtree_limit)
{
    ArenaPushRecord(mem);
    ds_Array(u32) line;
    ds_Array(u32) free;
    DBVHSubtreeLine(mem, &line, &free, bvh, subtree_limit);

    const u32 node_count = bvh->node.shared.a_count_max;
    struct BVHNode *before = ArenaPushAligned(mem, node_count*sizeof(struct BVHNode), DS_CACHE_LINE);
    memcpy(before, bvh->node.buf, node_count*sizeof(struct BVHNode));
    struct aabb *entry_box = ArenaPush(mem, (line.length + 1)*sizeof(struct aabb));
    for (u32 i = 0; i < line.length; ++i)
    {
        entry_box[i] = DBVHTestSlotBox(bvh, line.buf[i]);
    }

    DBVHTopRebuild(mem, bvh, line, free);
    BVHValidate(bvh);
    u32 ok = DBVHTestTreeHolds(bvh, leaf, count);

    const struct BVHNode *nodes = bvh->node.buf;
    u32 stack[2*BVH_TEST_LEAF_MAX];
    for (u32 i = 0; ok && i < line.length; ++i)
    {
        const u32 entry = line.buf[i];
        const struct aabb box = DBVHTestSlotBox(bvh, entry);
        if (!AabbContains(&box, entry_box + i) || !AabbContains(entry_box + i, &box))
        {
            fprintf(stderr, "top rebuild under a limit of %u: entry %u (%x) has not kept its slot's box\n", subtree_limit, i, entry);
            ok = 0;
        }

        if (entry & BVH_LEAF)
        {
            continue;
        }

        u32 sc = 1;
        stack[0] = entry;
        while (ok && sc)
        {
            sc -= 1;
            const u32 at = stack[sc];
            const struct BVHNode *now = nodes + at;
            const struct BVHNode *was = before + at;
            u32 same = now->count == was->count && (now->flags & BVH_SLOTS_ALLOCATED) == (was->flags & BVH_SLOTS_ALLOCATED);
            if (at != entry)
            {
                same = same && now->parent == was->parent && now->flags == was->flags;
            }

            for (u32 s = 0; s < 4; ++s)
            {
                const struct aabb box_now = AABBWideGet(&now->box, s);
                const struct aabb box_was = AABBWideGet(&was->box, s);
                same = same && now->child[s] == was->child[s] && AabbContains(&box_now, &box_was) && AabbContains(&box_was, &box_now);
                if (now->child[s] != U32_MAX && !(now->child[s] & BVH_LEAF))
                {
                    stack[sc] = now->child[s];
                    sc += 1;
                }
            }

            if (!same)
            {
                fprintf(stderr, "top rebuild under a limit of %u: node %u below entry %u (%x) has changed\n", subtree_limit, at, i, entry);
                ok = 0;
            }
        }
    }
    ArenaPopRecord(mem);

    return ok;
}

/*
DBVHTopRebuild on DBVHSubtreeLine's line and free nodes (DBVHTestTopRebuild):
    1. trees of 0 to 16 leaves, limit 4: nothing to rebuild up to four leaves, then lines of at most four entries
       (placed in the root) and of a few more;
    2. boxes scattered, crowded, and all the same box (every item falls in one sub-bin), limits of 4, 16 and 64:
       three rebuilds, the second and third over the tree the one before made; the line of every rebuilt tree is
       DBVHTestLine's (DBVHTestLineIs);
    3. nested boxes, limit 4: the tree 84 levels deep comes out with its deepest line entry at most 10 levels down.
*/
struct test_Output DBVHTopRebuildTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    const u32 limit[3] = { 4, 16, 64 };
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 deepest = 0;
    u32 ok = 1;

    for (u32 i = 0; i < count; ++i)
    {
        leaf[i].node = U32_MAX;
    }

    struct BVH few = DBVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < 16; ++i)
    {
        ok = ok && DBVHTestTopRebuild(env->mem_1, &few, leaf, count, 4);
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].body = (u32) RngU64Range(0, 63);
        leaf[i].node = DBVHInsert(&few, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
    }
    ok = ok && DBVHTestTopRebuild(env->mem_1, &few, leaf, count, 4);
    BVHFree(&few);

    for (u32 pass = 0; pass < 3*3; ++pass)
    {
        const u32 boxes = pass % 3;
        struct BVH bvh = DBVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        const struct aabb same = BVHTestRandomBox(10.0f, 1.0f);
        for (u32 i = 0; i < count; ++i)
        {
            leaf[i].box = same;
            if (boxes == 0)
            {
                leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
            }
            else if (boxes == 1)
            {
                leaf[i].box = BVHTestRandomBox(2.0f, 2.0f);
            }

            leaf[i].body = (u32) RngU64Range(0, 63);
            leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        }

        for (u32 round = 0; round < 3; ++round)
        {
            ok = ok && DBVHTestTopRebuild(env->mem_1, &bvh, leaf, count, limit[pass / 3]);
            ok = ok && DBVHTestLineIs(env->mem_1, &deepest, &bvh, limit[pass / 3]);
        }
        BVHFree(&bvh);
    }

    /* Box 0 and three small far boxes fill the root; 250 boxes, each inside the one before, go down slot 0, three to a node. */
    struct BVH deep = DBVHAlloc(NULL, 16, 2*BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    const v3 far_center[3] = { V3(1000.0f, 0.0f, 0.0f), V3(0.0f, 1000.0f, 0.0f), V3(0.0f, 0.0f, 1000.0f) };
    for (u32 i = 0; i < count; ++i)
    {
        leaf[i].node = U32_MAX;
    }

    u32 shape = 0;
    for (u32 i = 0; i < 251; ++i)
    {
        const f32 half = 100.0f - 0.25f * (f32) i;
        leaf[shape].box = (struct aabb) { .min = V3(-half, -half, -half), .max = V3(half, half, half) };
        leaf[shape].body = shape;
        leaf[shape].node = DBVHInsert(&deep, shape, shape, DBVH3TestCategory(shape), DBVH3TestGroup(shape), &leaf[shape].box);
        shape += 1;
        for (u32 k = 0; i == 0 && k < 3; ++k)
        {
            leaf[shape].box = (struct aabb)
            {
                .min = V3Sub(far_center[k], V3(0.1f, 0.1f, 0.1f)),
                .max = V3Add(far_center[k], V3(0.1f, 0.1f, 0.1f)),
            };
            leaf[shape].body = shape;
            leaf[shape].node = DBVHInsert(&deep, shape, shape, DBVH3TestCategory(shape), DBVH3TestGroup(shape), &leaf[shape].box);
            shape += 1;
        }
    }
    BVHValidate(&deep);

    ok = ok && DBVHTestTopRebuild(env->mem_1, &deep, leaf, count, 4);
    deepest = 0;
    ok = ok && DBVHTestLineIs(env->mem_1, &deepest, &deep, 4);
    if (deepest > 10)
    {
        fprintf(stderr, "top rebuild: the nested tree's deepest entry is %u levels down after the rebuild, expected at most 10\n", deepest);
        ok = 0;
    }
    BVHFree(&deep);

    TEST_TRUE(ok);

    return output;
}

/* the area of node's box, box, and of every node box below it, by recursion */
static f64 BVHTestCostBelow(const struct BVH *bvh, const u32 node, const struct aabb *box)
{
    const struct BVHNode *n = bvh->node.buf + node;
    const v3 size = V3Sub(box->max, box->min);
    f64 cost = 2.0f*(size.x*(size.y + size.z) + size.y*size.z);
    for (u32 s = 0; s < 4; ++s)
    {
        if ((n->flags & ((u32) 1 << s)) && !(n->child[s] & BVH_LEAF))
        {
            const struct aabb child_box = AABBWideGet(&n->box, s);
            cost += BVHTestCostBelow(bvh, n->child[s], &child_box);
        }
    }

    return cost;
}

/*
BVHCost, BVHCostRelativeBaseline; every box is on a grid of quarters, so every area and sum is exact:
    1. an empty tree costs 0, relative 1; one point box costs 0, relative 1 (the rebuilt tree costs 0 too); one
       unit cube costs its area, 6;
    2. four unit cubes in a row, 10 apart, cost the root's area, 126; a fifth beside the second turns that slot
       into a node of area 10: 136. A whole rebuild of the five makes the same tree: relative 1;
    3. a 6x6x6 lattice of boxes inserted in a scattered order, every fifth removed again: the cost is the
       recursion's, the relative cost is the cost over the cost after DBVHSubtreeRebuild from the root, and 1 after
       that rebuild. (Lattice boxes of one node never fall in a single sub-bin, so the rebuilt tree's nodes do not
       depend on the order its leaves are gathered in.)
*/
struct test_Output BVHCostTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    u32 ok = 1;

    struct BVH point = DBVHAlloc(NULL, 4, 8, g_config->thread_count, GROWABLE);
    ok = ok && BVHCost(&point) == 0.0f && BVHCostRelativeBaseline(env->mem_1, &point) == 1.0f;
    const struct aabb point_box = { .min = V3(1.0f, 2.0f, 3.0f), .max = V3(1.0f, 2.0f, 3.0f) };
    DBVHInsert(&point, 0, 0, 0, 0, &point_box);
    ok = ok && BVHCost(&point) == 0.0f && BVHCostRelativeBaseline(env->mem_1, &point) == 1.0f;
    BVHFree(&point);

    struct BVH row = DBVHAlloc(NULL, 4, 8, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < 4; ++i)
    {
        const f32 x = 10.0f*(f32) i;
        const struct aabb box = { .min = V3(x - 0.5f, -0.5f, -0.5f), .max = V3(x + 0.5f, 0.5f, 0.5f) };
        DBVHInsert(&row, i, i, 0, 0, &box);
        ok = ok && (i != 0 || BVHCost(&row) == 6.0f);
    }
    ok = ok && BVHCost(&row) == 126.0f;

    const struct aabb fifth = { .min = V3(10.5f, -0.5f, -0.5f), .max = V3(11.5f, 0.5f, 0.5f) };
    DBVHInsert(&row, 4, 4, 0, 0, &fifth);
    BVHValidate(&row);
    ok = ok && BVHCost(&row) == 136.0f && BVHCostRelativeBaseline(env->mem_1, &row) == 1.0f;
    BVHFree(&row);

    /* lattice point (77*i) % 216 is the i'th inserted: 77 and 216 are coprime */
    u32 node[6*6*6];
    const u32 side = 6;
    const u32 count = sizeof(node) / sizeof(node[0]);
    const v3 hw = V3(0.25f, 0.25f, 0.25f);
    struct BVH bvh = DBVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        const u32 at = (77*i) % count;
        const v3 c = V3((f32) (at % side), (f32) ((at / side) % side), (f32) (at / (side*side)));
        const struct aabb box = { .min = V3Sub(c, hw), .max = V3Add(c, hw) };
        node[i] = DBVHInsert(&bvh, i, i, 0, 0, &box);
    }

    for (u32 i = 0; i < count; i += 5)
    {
        DBVHRemove(&bvh, node[i]);
    }
    BVHValidate(&bvh);

    const struct aabb maintained_box = AABBWideUnion(&bvh.node.buf[BVH_ROOT].box);
    const f32 maintained = BVHCost(&bvh);
    const f32 relative = BVHCostRelativeBaseline(env->mem_1, &bvh);
    ok = ok && maintained == (f32) BVHTestCostBelow(&bvh, BVH_ROOT, &maintained_box);

    DBVHSubtreeRebuild(env->mem_1, &bvh, BVH_ROOT);
    BVHValidate(&bvh);
    const struct aabb rebuilt_box = AABBWideUnion(&bvh.node.buf[BVH_ROOT].box);
    const f32 rebuilt = BVHCost(&bvh);
    const f32 after = BVHCostRelativeBaseline(env->mem_1, &bvh);
    ok = ok && rebuilt == (f32) BVHTestCostBelow(&bvh, BVH_ROOT, &rebuilt_box);
    if (rebuilt <= 0.0f || relative != maintained / rebuilt || after != 1.0f)
    {
        fprintf(stderr, "cost: %f, rebuilt %f, relative %f, then %f\n", maintained, rebuilt, relative, after);
        ok = 0;
    }
    BVHFree(&bvh);

    TEST_TRUE(ok);

    return output;
}

/* the entry t of ray into box's volume (0 from inside), F32_INFINITY on a miss */
static f32 BVHTestBoxEntry(const struct rayAabb *ray, const struct aabb *box)
{
    const intv t = AabbRayCastInterval(ray, box);
    const f32 t_entry = F32Max(t.low, 0.0f);
    return (t_entry <= t.high)
        ? t_entry
        : F32_INFINITY;
}

/*
The caller's loop over info, each leaf's box as its primitive; leaf i's shape is i and its box is box[i]. 1 if the
loop ends at the nearest entry t of reference into box[0 .. count), found by brute force, on a shape entered at that
t (U32_MAX when no box is entered).
*/
static u32 BVHTestCastIsNearest(struct BVHCastInfo *info, const struct rayAabb *reference, const struct aabb *box, const u32 count)
{
    f32 nearest = F32_INFINITY;
    for (u32 i = 0; i < count; ++i)
    {
        nearest = F32Min(BVHTestBoxEntry(reference, box + i), nearest);
    }

    while (info->hit_queue.count)
    {
        const u32f32 tuple = MQPop(&info->hit_queue);
        if (info->hit.f < tuple.f)
        {
            break;
        }

        if (tuple.u & BVH_LEAF)
        {
            const struct BVHLeaf *leaf = info->bvh->leaf.buf + (tuple.u & ~BVH_LEAF);
            const f32 t = BVHTestBoxEntry(&info->ray, &leaf->bbox);
            if (t < info->hit.f)
            {
                info->hit = u32f32_inline(leaf->shape, t);
            }
        }
        else
        {
            BVHCastTestAndPushChildren(info, tuple);
        }
    }

    u32 ok = info->hit.f == nearest && info->hit.u == U32_MAX;
    if (nearest < F32_INFINITY)
    {
        ok = info->hit.f == nearest && info->hit.u < count;
        ok = ok && BVHTestBoxEntry(reference, box + info->hit.u) == nearest;
    }

    if (!ok)
    {
        fprintf(stderr, "cast: shape %u at %f, brute force %f\n", info->hit.u, info->hit.f, nearest);
    }

    return ok;
}

/*
1 if, for every node of the tree, AABBWideRayCastInterval's four intervals are AabbRayCastInterval's of the four
slot boxes (empty slots too), and BVHCastTestAndPushChildren queues exactly the children whose slot box ray enters,
each keyed by BVHTestBoxEntry of that box: the four boxes at once against the scalar test, bit for bit.
*/
static u32 BVHTestCastChildrenAreScalar(struct arena *mem, const struct BVH *bvh, const struct rayAabb *ray)
{
    u32 stack[BVH_TEST_LEAF_MAX];
    u32 sc = 1;
    u32 ok = 1;
    stack[0] = BVH_ROOT;
    while (ok && sc)
    {
        sc -= 1;
        const u32 at = stack[sc];
        const struct BVHNode *node = bvh->node.buf + at;

        ArenaPushRecord(mem);
        struct BVHCastInfo info =
        {
            .hit = u32f32_inline(U32_MAX, F32_INFINITY),
            .ray = *ray,
            .hit_queue = MQAllocAll(mem),
            .bvh = bvh,
        };
        BVHCastTestAndPushChildren(&info, u32f32_inline(at, 0.0f));

        f32 low[4];
        f32 high[4];
        AABBWideRayCastInterval(low, high, ray, &node->box);

        f32 entry[4] = { F32_INFINITY, F32_INFINITY, F32_INFINITY, F32_INFINITY };
        u32 expected = 0;
        u32 same = 1;
        for (u32 s = 0; s < 4; ++s)
        {
            const struct aabb box = AABBWideGet(&node->box, s);
            const intv t = AabbRayCastInterval(ray, &box);
            same = same && low[s] == t.low && F32SignBit(low[s]) == F32SignBit(t.low);
            same = same && high[s] == t.high && F32SignBit(high[s]) == F32SignBit(t.high);
            if (node->flags & ((u32) 1 << s))
            {
                entry[s] = BVHTestBoxEntry(ray, &box);
                expected += (entry[s] < F32_INFINITY);
                if (!(node->child[s] & BVH_LEAF))
                {
                    stack[sc] = node->child[s];
                    sc += 1;
                }
            }
        }

        ok = same && info.hit_queue.count == expected;
        while (ok && info.hit_queue.count)
        {
            const u32f32 tuple = MQPop(&info.hit_queue);
            u32 slot = 0;
            while (slot < 4 && (entry[slot] == F32_INFINITY || node->child[slot] != tuple.u))
            {
                slot += 1;
            }

            ok = slot < 4 && tuple.f == entry[slot];
        }
        ArenaPopRecord(mem);

        if (!ok)
        {
            fprintf(stderr, "cast: node %u differs from the scalar test (intervals equal: %u)\n", at, same);
        }
    }

    return ok;
}

/*
BVHRayCastInit, BVHAabbCastInit, BVHCastTestAndPushChildren against brute force over the leaf boxes
(BVHTestCastIsNearest), and every node's queued children against the scalar test (BVHTestCastChildrenAreScalar):
    1. an empty tree: no hit;
    2. 256 random boxes, the tree as inserted and again after DBVHSubtreeRebuild from the root: 256 rays, by turns
       a random one, one along an axis from a point on a box's slab plane (0*inf on that axis), one from a box's
       centre (t = 0) and one outside pointing away (no hit);
       after each ray a box swept from its origin along its direction, every 16th with a zero translation.
*/
struct test_Output BVHCastTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    struct aabb box[BVH_TEST_LEAF_MAX];
    u32 ok = 1;

    struct BVH bvh = DBVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
    const struct ray along_x = { .origin = V3Zero(), .dir = V3(1.0f, 0.0f, 0.0f) };
    const struct rayAabb along_x_reference = RayAabb(&along_x);
    ArenaPushRecord(env->mem_1);
    struct BVHCastInfo empty = BVHRayCastInit(env->mem_1, &bvh, &along_x);
    ok = BVHTestCastIsNearest(&empty, &along_x_reference, box, 0);
    ArenaPopRecord(env->mem_1);

    for (u32 i = 0; i < count; ++i)
    {
        box[i] = BVHTestRandomBox(10.0f, 1.0f);
        DBVHInsert(&bvh, i, i, 0, 0, &box[i]);
    }

    for (u32 pass = 0; pass < 2; ++pass)
    {
        for (u32 c = 0; ok && c < count; ++c)
        {
            struct ray ray;
            ray.origin = BVHTestRandomV3(V3(-12.0f, -12.0f, -12.0f), V3(12.0f, 12.0f, 12.0f));
            ray.dir = BVHTestRandomV3(V3(-1.0f, -1.0f, -1.0f), V3(1.0f, 1.0f, 1.0f));
            if (c % 4 == 1)
            {
                ray.dir = V3Zero();
                ray.dir.buf[c % 3] = (c & 4) ? 1.0f : -1.0f;
                ray.origin.buf[(c + 1) % 3] = box[c].min.buf[(c + 1) % 3];
            }
            else if (c % 4 == 2)
            {
                ray.origin = V3Scale(V3Add(box[c].min, box[c].max), 0.5f);
            }
            else if (c % 4 == 3)
            {
                ray.origin.x = 30.0f;
                ray.dir = V3(1.0f, 0.0f, 0.0f);
            }

            const struct rayAabb ray_reference = RayAabb(&ray);
            ArenaPushRecord(env->mem_1);
            struct BVHCastInfo ray_info = BVHRayCastInit(env->mem_1, &bvh, &ray);
            ok = BVHTestCastIsNearest(&ray_info, &ray_reference, box, count);
            ArenaPopRecord(env->mem_1);
            ok = ok && BVHTestCastChildrenAreScalar(env->mem_1, &bvh, &ray_reference);

            const v3 hw = BVHTestRandomV3(V3(0.01f, 0.01f, 0.01f), V3(1.0f, 1.0f, 1.0f));
            const struct aabb swept = { .min = V3Sub(ray.origin, hw), .max = V3Add(ray.origin, hw) };
            struct ray sweep = { .origin = V3Zero(), .dir = ray.dir };
            if (c % 16 == 0)
            {
                sweep.dir = V3Zero();
            }

            struct rayAabb sweep_reference = RayAabb(&sweep);
            sweep_reference.origin = swept;
            ArenaPushRecord(env->mem_1);
            struct BVHCastInfo sweep_info = BVHAabbCastInit(env->mem_1, &bvh, &swept, sweep.dir);
            ok = ok && BVHTestCastIsNearest(&sweep_info, &sweep_reference, box, count);
            ArenaPopRecord(env->mem_1);
            ok = ok && BVHTestCastChildrenAreScalar(env->mem_1, &bvh, &sweep_reference);
        }

        DBVHSubtreeRebuild(env->mem_1, &bvh, BVH_ROOT);
        BVHValidate(&bvh);
    }
    BVHFree(&bvh);

    TEST_TRUE(ok);

    return output;
}

/* the stream's layout, as BVHSerialize writes it: the leaf pool, a node count, the nodes */
#define BVH_TEST_LEAF_BYTES 40
#define BVH_TEST_NODE_BYTES 112

static u32 BVHTestStreamU32(u8 *buf, const u64 offset)
{
    struct SS view = SSBuffered(buf + offset, sizeof(u32));
    return SSReadU32Le(&view);
}

static void BVHTestStreamSetU32(u8 *buf, const u64 offset, const u32 value)
{
    struct SS view = SSBuffered(buf + offset, sizeof(u32));
    SSWriteU32Le(&view, value);
}

/* 1 if a and b serialize to the same bytes, of the size BVHSerializeSize gives */
static u32 BVHTestSerializeEqual(struct arena *mem, const struct BVH *a, const struct BVH *b)
{
    ArenaPushRecord(mem);
    const u64 size = BVHSerializeSize(a);
    u32 ok = (size == BVHSerializeSize(b));
    if (ok)
    {
        struct SS stream_a = SSAlloc(mem, size);
        struct SS stream_b = SSAlloc(mem, size);
        BVHSerialize(&stream_a, a);
        BVHSerialize(&stream_b, b);
        ok = (stream_a.bit_index == 8*size && stream_b.bit_index == 8*size);
        for (u64 i = 0; ok && i < size; ++i)
        {
            ok = (stream_a.buf[i] == stream_b.buf[i]);
        }
    }
    ArenaPopRecord(mem);

    return ok;
}

/* 1 if BVHQuery returns the same leaves in the same order on a and b for count random boxes */
static u32 BVHTestQueriesEqual(struct arena *mem, const struct BVH *a, const struct BVH *b, const u32 count)
{
    u32 ok = 1;
    for (u32 q = 0; ok && q < count; ++q)
    {
        const struct aabb box = BVHTestRandomBox(10.0f, 3.0f);
        ArenaPushRecord(mem);
        const ds_Array(u32) set_a = BVHQuery(mem, a, &box, 0, 0);
        const ds_Array(u32) set_b = BVHQuery(mem, b, &box, 0, 0);
        ok = (set_a.length == set_b.length);
        for (u32 i = 0; ok && i < set_a.length; ++i)
        {
            ok = (set_a.buf[i] == set_b.buf[i]);
        }
        ArenaPopRecord(mem);
    }

    return ok;
}

/*
1 if BVHTryDeserialize fails on stream[0, size), onto mem and onto the heap, and leaves everything as it was: the
tree zeroed, the stream at its start, mem's free bytes unchanged.
*/
static u32 BVHTestDeserializeFails(struct arena *mem, u8 *stream, const u64 size, const u32 node_length)
{
    const u64 mem_left = mem->mem_left;
    struct SS in = SSBuffered(stream, size);
    struct BVH bvh;
    const u32 loaded = BVHTryDeserialize(mem, &in, &bvh, node_length, 1, NOT_GROWABLE);
    const u32 zeroed = (bvh.leaf.buf == NULL && bvh.node.buf == NULL);
    const u32 untouched = (zeroed && in.bit_index == 0 && mem->mem_left == mem_left);

    struct SS heap_in = SSBuffered(stream, size);
    struct BVH heap_bvh;
    const u32 heap_loaded = BVHTryDeserialize(NULL, &heap_in, &heap_bvh, node_length, 1, GROWABLE);
    const u32 heap_zeroed = (heap_bvh.leaf.buf == NULL && heap_bvh.node.buf == NULL);
    const u32 heap_untouched = (heap_zeroed && heap_in.bit_index == 0);
    if (heap_loaded)
    {
        BVHFree(&heap_bvh);
    }

    return !loaded && untouched && !heap_loaded && heap_untouched;
}

#define BVH_TEST_SERIALIZE_BOXES (BVH_TEST_LEAF_MAX + 40 + 64)

/*
The serialize test's history on an empty bvh: box[0, 256) inserted, every third removed, 40 boxes inserted into
the freed leaves, 64 leaves re-inserted with new boxes. leaf[i] is the leaf of the i'th insert.
*/
static void BVHTestSerializeHistory(struct BVH *bvh, u32 *leaf, const struct aabb *box)
{
    const u32 count = BVH_TEST_LEAF_MAX;
    for (u32 i = 0; i < count; ++i)
    {
        leaf[i] = DBVHInsert(bvh, i, i, (u32) 1 << (i % 5), (i32) (i % 3) - 1, box + i);
    }

    for (u32 i = 0; i < count; i += 3)
    {
        DBVHRemove(bvh, leaf[i]);
    }

    for (u32 i = 0; i < 40; ++i)
    {
        leaf[3*i] = DBVHInsert(bvh, 3*i, 3*i, 1, 0, box + count + i);
    }

    for (u32 i = 0; i < 64; ++i)
    {
        DBVHReinsertGreedy(bvh, leaf[3*i + 1], box + count + 40 + i);
    }
}

/*
BVHSerializeSize, BVHSerialize, BVHTryDeserialize:
    1. an empty tree: read back, it serializes to the same bytes;
    2. a tree with a history (BVHTestSerializeHistory) and a second one given the same history after 7 node slots
       were taken from its slab, so its nodes have other indices: the same bytes;
    3. the first tree read back (heap with 1 thread, heap with thread_count + 3 threads and no spare node, arena):
       valid, its nodes packed, the same bytes and the same query results;
    4. the written tree and the one read back, given the same 64 inserts (the same leaf indices come back), 32
       removals and 32 re-inserts, then DBVHSubtreeRebuild from the root: the same bytes and query results
       after each;
    5. failures, each leaving tree, stream and arena as they were: the stream cut short (every 13th length and
       the last 16), node_length one under the node count, the node count one off either way, a leaf child
       that is out of range, free, or held by a second slot, a leaf child emptied, an empty slot made a child
       node, a child node written as 5 instead of the stream's 0.
*/
struct test_Output BVHSerializeTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    const u32 node_length = 2*BVH_TEST_LEAF_MAX;
    struct aabb box[BVH_TEST_SERIALIZE_BOXES];
    u32 leaf[BVH_TEST_LEAF_MAX + 64];
    u32 shifted_leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;

    struct BVH bvh = DBVHAlloc(NULL, 4, node_length, g_config->thread_count, GROWABLE);
    struct BVH read;

    /* 1 */
    const u64 empty_size = BVHSerializeSize(&bvh);
    struct SS empty = SSAlloc(NULL, empty_size);
    BVHSerialize(&empty, &bvh);
    struct SS empty_in = SSBuffered(empty.buf, empty_size);
    ok = BVHTryDeserialize(NULL, &empty_in, &read, node_length, 1, GROWABLE);
    if (ok)
    {
        BVHValidate(&read);
        ok = (empty_in.bit_index == 8*empty_size && read.leaf.count == 0);
        ok = ok && BVHTestSerializeEqual(env->mem_1, &bvh, &read);
        BVHFree(&read);
    }
    SSDealloc(&empty);
    TEST_TRUE(ok);

    /* 2 */
    for (u32 i = 0; i < BVH_TEST_SERIALIZE_BOXES; ++i)
    {
        box[i] = BVHTestRandomBox(10.0f, 1.0f);
    }

    struct BVH shifted = DBVHAlloc(NULL, 4, node_length, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < 7; ++i)
    {
        ds_TPoolAdd(shifted.node);
    }

    BVHTestSerializeHistory(&bvh, leaf, box);
    BVHTestSerializeHistory(&shifted, shifted_leaf, box);
    BVHValidate(&bvh);
    BVHValidate(&shifted);
    TEST_EQUAL(bvh.node.shared.a_count_max + 7, shifted.node.shared.a_count_max);
    TEST_TRUE(BVHTestSerializeEqual(env->mem_1, &bvh, &shifted));
    BVHFree(&shifted);

    /* 3 */
    const u64 size = BVHSerializeSize(&bvh);
    struct SS stream = SSAlloc(NULL, size);
    BVHSerialize(&stream, &bvh);
    TEST_EQUAL(stream.bit_index, 8*size);

    const u64 leaf_bytes = (u64) bvh.leaf.count_max*sizeof(u32) + (u64) bvh.leaf.count*BVH_TEST_LEAF_BYTES;
    const u64 node_count_offset = 3*sizeof(u32) + leaf_bytes;
    const u64 nodes_offset = node_count_offset + sizeof(u32);
    const u32 node_count = BVHTestStreamU32(stream.buf, node_count_offset);
    const u32 leaf_count_max = bvh.leaf.count_max;
    TEST_EQUAL(size, nodes_offset + (u64) node_count*BVH_TEST_NODE_BYTES);

    u32 free_leaf = U32_MAX;
    for (u32 pass = 0; ok && pass < 3; ++pass)
    {
        struct SS in = SSBuffered(stream.buf, size);
        ArenaPushRecord(env->mem_1);
        if (pass == 0)
        {
            ok = BVHTryDeserialize(NULL, &in, &read, node_length, 1, GROWABLE);
        }
        else if (pass == 1)
        {
            ok = BVHTryDeserialize(NULL, &in, &read, node_count, g_config->thread_count + 3, NOT_GROWABLE);
        }
        else
        {
            ok = BVHTryDeserialize(env->mem_1, &in, &read, node_count, 1, NOT_GROWABLE);
        }

        if (ok)
        {
            BVHValidate(&read);
            ok = (in.bit_index == 8*size);
            ok = ok && (read.leaf.count == bvh.leaf.count && read.leaf.count_max == bvh.leaf.count_max);
            ok = ok && (read.node.shared.a_count_max == node_count);
            ok = ok && BVHTestSerializeEqual(env->mem_2, &bvh, &read);
            ok = ok && BVHTestQueriesEqual(env->mem_2, &bvh, &read, 64);
        }

        /* a leaf index that is free in the stream's tree, for 5 */
        for (u32 i = 0; ok && i < read.leaf.count_max; ++i)
        {
            if (!ds_PoolSlotAllocated(read.leaf.buf + i))
            {
                free_leaf = i;
            }
        }

        if (ok && pass < 2)
        {
            BVHFree(&read);
        }
        ArenaPopRecord(env->mem_1);
    }
    TEST_TRUE(ok);
    TEST_TRUE(free_leaf != U32_MAX);

    /* 4 */
    struct SS in = SSBuffered(stream.buf, size);
    ok = BVHTryDeserialize(NULL, &in, &read, node_length, 1, GROWABLE);
    TEST_TRUE(ok);
    for (u32 i = 0; ok && i < 64; ++i)
    {
        const struct aabb added = BVHTestRandomBox(10.0f, 1.0f);
        leaf[count + i] = DBVHInsert(&bvh, count + i, count + i, 1, 0, &added);
        ok = (DBVHInsert(&read, count + i, count + i, 1, 0, &added) == leaf[count + i]);
    }

    for (u32 i = 0; ok && i < 32; ++i)
    {
        const struct aabb moved = BVHTestRandomBox(10.0f, 1.0f);
        DBVHRemove(&bvh, leaf[3*i + 2]);
        DBVHRemove(&read, leaf[3*i + 2]);
        DBVHReinsertGreedy(&bvh, leaf[count + i], &moved);
        DBVHReinsertGreedy(&read, leaf[count + i], &moved);
    }
    BVHValidate(&bvh);
    BVHValidate(&read);
    ok = ok && BVHTestSerializeEqual(env->mem_1, &bvh, &read) && BVHTestQueriesEqual(env->mem_1, &bvh, &read, 64);
    TEST_TRUE(ok);

    DBVHSubtreeRebuild(env->mem_1, &bvh, BVH_ROOT);
    DBVHSubtreeRebuild(env->mem_1, &read, BVH_ROOT);
    BVHValidate(&read);
    ok = BVHTestSerializeEqual(env->mem_1, &bvh, &read) && BVHTestQueriesEqual(env->mem_1, &bvh, &read, 64);
    TEST_TRUE(ok);
    BVHFree(&read);

    /* 5 */
    u64 cut = 0;
    while (ok && cut < size)
    {
        ok = BVHTestDeserializeFails(env->mem_1, stream.buf, cut, node_count);
        if (cut + 16 < size)
        {
            cut += 13;
        }
        else
        {
            cut += 1;
        }
    }
    TEST_TRUE(ok);
    TEST_TRUE(BVHTestDeserializeFails(env->mem_1, stream.buf, size, node_count - 1));

    /* in the stream's nodes: a leaf child, another leaf child, an empty slot and a child node */
    u64 leaf_child = 0;
    u64 other_leaf_child = 0;
    u64 empty_child = 0;
    u64 child_node = 0;
    for (u32 n = 0; n < node_count; ++n)
    {
        for (u32 slot = 0; slot < 4; ++slot)
        {
            const u64 offset = nodes_offset + (u64) n*BVH_TEST_NODE_BYTES + 24*sizeof(f32) + slot*sizeof(u32);
            const u32 child = BVHTestStreamU32(stream.buf, offset);
            if (child == U32_MAX)
            {
                empty_child = offset;
            }
            else if (!(child & BVH_LEAF))
            {
                child_node = offset;
            }
            else if (leaf_child == 0)
            {
                leaf_child = offset;
            }
            else
            {
                other_leaf_child = offset;
            }
        }
    }
    TEST_TRUE(leaf_child && other_leaf_child && empty_child && child_node);

    const u64 corrupt_offset[8] =
    {
        node_count_offset,
        node_count_offset,
        leaf_child,
        leaf_child,
        leaf_child,
        leaf_child,
        empty_child,
        child_node,
    };
    const u32 corrupt_value[8] =
    {
        node_count + 1,
        node_count - 1,
        BVH_LEAF | leaf_count_max,
        BVH_LEAF | free_leaf,
        BVHTestStreamU32(stream.buf, other_leaf_child),
        U32_MAX,
        0,
        5,
    };
    u8 *bad = ArenaPush(env->mem_2, size);
    for (u32 c = 0; ok && c < 8; ++c)
    {
        memcpy(bad, stream.buf, size);
        BVHTestStreamSetU32(bad, corrupt_offset[c], corrupt_value[c]);
        ok = BVHTestDeserializeFails(env->mem_1, bad, size, node_length);
        if (!ok)
        {
            fprintf(stderr, "serialize: corrupted stream %u was read\n", c);
        }
    }
    TEST_TRUE(ok);

    SSDealloc(&stream);
    BVHFree(&bvh);

    return output;
}

struct test_Output DBVHPerfQueryInputsTest(struct test_Environment *env);

static struct test_Output (*bvh_tests[])(struct test_Environment *) =
{
    DBVHOldQueryTest,
    DBVHOldFilterTest,
    DBVHOldSerializeTest,
    DBVH3InsertRemoveTest,
    DBVH3QueryTest,
    DBVH3RebuildPartial1Test,
    DBVH3RebuildPartial2Test,
    DBVH3RebuildPartial3Test,
    DBVHAllocTest,
    DBVHInsertTest,
    DBVHInsertRemoveTest,
    DBVHReinsertGreedyTest,
    DBVHQueryTest,
    DBVHQueryOnGreaterBodyTest,
    DBVHSubtreesOnWalkTest,
    DBVHSubtreeRebuildTest,
    DBVHSubtreeLineTest,
    DBVHTopRebuildTest,
    BVHCostTest,
    BVHCastTest,
    BVHSerializeTest,
    DBVHPerfQueryInputsTest,
    MeshTest,
    MeshQueryTest,
};

struct suite_Correctness m_bvh_suite =
{
    .id = "BVH",
    .unit_test = bvh_tests,
    .unit_test_count = sizeof(bvh_tests) / sizeof(bvh_tests[0]),
};

struct suite_Correctness *bvh_correctness_suite = &m_bvh_suite;

/************************************ performance ************************************/

/*
The boxes of the editor's large scene: 32 x 32 towers 3 m apart, each 4 unit boxes high and leaning, every box
with the 0.05 m proxy margin. Inserted in scene order (tower by tower, bottom to top) or in a shuffled order
(fixed seed). One repetition flushes the tree and inserts all 4096 boxes; the pools
are sized ahead, so nothing grows. The tester's size is the insert count: its cycles/B are cycles per insert.
The checksum is over every node's child words, parent and count, and the root.
*/
#define DBVH_PERF_COUNT    (32*32*4)

typedef u32 (*DBVHPerfInsert)(struct BVH *bvh, const u32 body, const u32 shape, const u32 category, const i32 group, const struct aabb *bbox);

struct DBVHPerfInput
{
    struct BVH     bvh;
    struct aabb         box[DBVH_PERF_COUNT];
    DBVHPerfInsert  insert;

    /* the remove + insert tests: the leaf of box i, the order the boxes move in, and where each moves to */
    u32                 leaf[DBVH_PERF_COUNT];
    u32                 order[DBVH_PERF_COUNT];
    struct aabb         moved[DBVH_PERF_COUNT];
};

/* the scene's boxes in scene order: tower by tower, bottom to top */
static void DBVHPerfSceneBoxes(struct aabb box[DBVH_PERF_COUNT])
{
    const v3 lean_direction[4] =
    {
        V3(1.0f, 0.0f, 0.0f),
        V3(0.0f, 0.0f, 1.0f),
        V3(-1.0f, 0.0f, 0.0f),
        V3(0.0f, 0.0f, -1.0f),
    };
    const f32 half = 0.5f + 0.05f;
    u32 n = 0;
    for (u32 z = 0; z < 32; ++z)
    {
        for (u32 x = 0; x < 32; ++x)
        {
            const v3 base = V3(3.0f*((f32) x + 0.5f) - 48.0f, 0.5f, 3.0f*((f32) z + 0.5f) - 48.0f);
            for (u32 level = 0; level < 4; ++level)
            {
                v3 position = V3AddScaled(base, lean_direction[(x + 2*z) % 4], 0.4f*(f32) level);
                position.y += (f32) level;
                box[n].min = V3Sub(position, V3(half, half, half));
                box[n].max = V3Add(position, V3(half, half, half));
                n += 1;
            }
        }
    }
}

static void *DBVHPerfInit(const u32 shuffled, const DBVHPerfInsert insert)
{
    struct DBVHPerfInput *in = ds_Alloc(sizeof(struct DBVHPerfInput), DS_CACHE_LINE);
    in->bvh = DBVHAlloc(NULL, DBVH_PERF_COUNT, DBVH_PERF_COUNT, g_config->thread_count, NOT_GROWABLE);
    in->insert = insert;
    DBVHPerfSceneBoxes(in->box);

    if (shuffled)
    {
        struct rng rng;
        RngLocalInit(&rng, 0x9e3779b97f4a7c15);
        for (u32 i = DBVH_PERF_COUNT - 1; i > 0; --i)
        {
            const u32 j = (u32) RngLocalU64Range(&rng, 0, i);
            const struct aabb tmp = in->box[i];
            in->box[i] = in->box[j];
            in->box[j] = tmp;
        }
    }

    return in;
}

static void DBVHPerfReset(void *args)
{
    struct DBVHPerfInput *in = args;
    DBVHFlush(&in->bvh);
}

static void DBVHPerfRun(void *args)
{
    struct DBVHPerfInput *in = args;
    for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
    {
        in->insert(&in->bvh, i, i, 1, 0, in->box + i);
    }
}

static void DBVHPerfFree(void *args)
{
    struct DBVHPerfInput *in = args;
    const struct BVHNode *nodes = in->bvh.node.buf;
    u64 checksum = BVH_ROOT;
    for (u32 n = 0; n < in->bvh.node.shared.a_count_max; ++n)
    {
        for (u32 s = 0; s < 4; ++s)
        {
            checksum = (checksum ^ nodes[n].child[s]) * 0x100000001b3;
        }
        checksum = (checksum ^ nodes[n].parent) * 0x100000001b3;
        checksum = (checksum ^ nodes[n].count) * 0x100000001b3;
    }

    /* levels walked: the nodes from each leaf's node up to the root */
    u64 levels = 0;
    for (u32 i = 0; i < in->bvh.leaf.count_max; ++i)
    {
        for (u32 at = in->bvh.leaf.buf[i].parent; at != U32_MAX; at = nodes[at].parent)
        {
            levels += 1;
        }
    }
    fprintf(stdout, "\t\tchecksum %016llx, %u leaves, %u nodes, %.2f levels per leaf\n", (unsigned long long) checksum,
        in->bvh.leaf.count, in->bvh.node.shared.a_count_max, (f64) levels / (f64) in->bvh.leaf.count);

    BVHFree(&in->bvh);
    ds_Free(in);
}

/*
The remove + insert tests: the tree is filled in scene order (untimed), then every box is taken out and put back
0.1 m further along each axis, in pool order or in a shuffled order (fixed seed). The tester's size is the box
count: its cycles/B are cycles per remove + insert.
*/
static void *DBVHPerfMoveInit(const u32 shuffled, const DBVHPerfInsert insert)
{
    struct DBVHPerfInput *in = DBVHPerfInit(0, insert);
    for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
    {
        in->order[i] = i;
        in->moved[i].min = V3Add(in->box[i].min, V3(0.1f, 0.1f, 0.1f));
        in->moved[i].max = V3Add(in->box[i].max, V3(0.1f, 0.1f, 0.1f));
    }

    if (shuffled)
    {
        struct rng rng;
        RngLocalInit(&rng, 0x9e3779b97f4a7c15);
        for (u32 i = DBVH_PERF_COUNT - 1; i > 0; --i)
        {
            const u32 j = (u32) RngLocalU64Range(&rng, 0, i);
            const u32 tmp = in->order[i];
            in->order[i] = in->order[j];
            in->order[j] = tmp;
        }
    }

    return in;
}

static void DBVHPerfMoveReset(void *args)
{
    struct DBVHPerfInput *in = args;
    DBVHFlush(&in->bvh);
    for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
    {
        in->leaf[i] = in->insert(&in->bvh, i, i, 1, 0, in->box + i);
    }
}

static void DBVHPerfMoveRun(void *args)
{
    struct DBVHPerfInput *in = args;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        DBVHRemove(&in->bvh, in->leaf[i]);
        in->leaf[i] = in->insert(&in->bvh, i, i, 1, 0, in->moved + i);
    }
}

/* the same moves by DBVHReinsertGreedy: the leaf keeps its index */
static void DBVHPerfReinsertRun(void *args)
{
    struct DBVHPerfInput *in = args;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        DBVHReinsertGreedy(&in->bvh, in->leaf[i], in->moved + i);
    }
}

static void *DBVHPerfInitScene(void)        { return DBVHPerfInit(0, &DBVHInsert); }
static void *DBVHPerfInitShuffled(void)     { return DBVHPerfInit(1, &DBVHInsert); }
static void *DBVHPerfInitMove(void)         { return DBVHPerfMoveInit(0, &DBVHInsert); }
static void *DBVHPerfInitMoveShuffled(void) { return DBVHPerfMoveInit(1, &DBVHInsert); }

/*
The query tests: a tree holds the scene's boxes, shape i = box i, inserted in scene order or in a shuffled order
(fixed seed). A "moved" DBVH then had every leaf re-inserted DBVH_PERF_PASSES times by
DBVHReinsertGreedy, in scene order, to its box 0.1 m further along each axis and back: the boxes end where
they began, the tree is what the re-inserts left. One repetition queries with every box of the scene (filter 0,
group 0), in scene order or in a shuffled order. The tester's size is the query count: its cycles/B are cycles
per query. The checksum is over every (query, shape returned), in any order: the same for every tree.
DBVH3Query and BVHOldQuery on trees filled by DBVH3Insert and DBVHOldInsert stand beside BVHQuery.
The greater-body tests (DBVHQueryOnGreaterBody, the other trees' QueryOnGreaterBody) query with every leaf of the tree instead, in scene order; every box is its own body and
every shape is dirty, so a pair of overlapping boxes is returned once, to the smaller body.
"Nothing met": every query box lifted 1000 m, so a query tests the root's boxes and returns nothing: the cost
of a query before its walk.
*/
#define DBVH_PERF_PASSES   10
#define DBVH_PERF_DBVH3_LEAF   ((u32) 1 << 31)     /* bvh.c's DBVH3_LEAF */

enum DBVHPerfTree
{
    DBVH_PERF_TREE_DBVH,
    DBVH_PERF_TREE_DBVH3,
    DBVH_PERF_TREE_DBVH_OLD,
};

struct DBVHPerfQueryInput
{
    struct arena        mem;
    struct BVH     wide;
    struct DBVH3        dbvh3;
    struct BVHOld          dbvh;
    enum DBVHPerfTree tree;
    struct aabb         box[DBVH_PERF_COUNT];
    struct aabb         query[DBVH_PERF_COUNT];    /* the box of query i */
    u32                 leaf[DBVH_PERF_COUNT];     /* the tree's handle of box i */
    u32                 order[DBVH_PERF_COUNT];    /* the order the queries run in */
    u32                 insert[DBVH_PERF_COUNT];   /* the order the boxes were inserted in */
    u32                 moved;                          /* the rebuild tests: the boxes are 0.1 m from their place */
    struct ds_BitSet    dirty;                          /* every shape */
    u64                 checksum;
    u64                 results;
};

static void DBVHPerfShuffle(u32 order[DBVH_PERF_COUNT], struct rng *rng)
{
    for (u32 i = DBVH_PERF_COUNT - 1; i > 0; --i)
    {
        const u32 j = (u32) RngLocalU64Range(rng, 0, i);
        const u32 tmp = order[i];
        order[i] = order[j];
        order[j] = tmp;
    }
}

static void *DBVHPerfQueryInit(const enum DBVHPerfTree tree, const u32 shuffled_inserts, const u32 passes, const u32 shuffled_queries, const u32 nothing_met)
{
    struct DBVHPerfQueryInput *in = ds_Alloc(sizeof(struct DBVHPerfQueryInput), DS_CACHE_LINE);
    in->mem = ArenaAlloc(NULL, 1024*1024);
    in->tree = tree;
    in->checksum = 0;
    in->results = 0;
    in->dirty = ds_BitSetAlloc(NULL, DBVH_PERF_COUNT, 1, NOT_GROWABLE);
    DBVHPerfSceneBoxes(in->box);

    struct rng rng;
    RngLocalInit(&rng, 0x9e3779b97f4a7c15);
    for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
    {
        in->order[i] = i;
    }

    if (shuffled_inserts)
    {
        DBVHPerfShuffle(in->order, &rng);
    }

    in->moved = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        in->insert[k] = in->order[k];
    }

    switch (tree)
    {
        case DBVH_PERF_TREE_DBVH:
        {
            in->wide = DBVHAlloc(NULL, DBVH_PERF_COUNT, DBVH_PERF_COUNT, g_config->thread_count, NOT_GROWABLE);
            for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
            {
                const u32 i = in->order[k];
                in->leaf[i] = DBVHInsert(&in->wide, i, i, 1, 0, in->box + i);
            }

            /* an even count: the last pass puts every box back */
            ds_Assert(passes % 2 == 0);
            for (u32 p = 0; p < passes; ++p)
            {
                for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
                {
                    struct aabb target = in->box[i];
                    if (p % 2 == 0)
                    {
                        target.min = V3Add(target.min, V3(0.1f, 0.1f, 0.1f));
                        target.max = V3Add(target.max, V3(0.1f, 0.1f, 0.1f));
                    }

                    DBVHReinsertGreedy(&in->wide, in->leaf[i], &target);
                }
            }
        } break;

        case DBVH_PERF_TREE_DBVH3:
        {
            in->dbvh3 = DBVH3Alloc(NULL, DBVH_PERF_COUNT, 1, 1, GROWABLE);
            for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
            {
                const u32 i = in->order[k];
                in->leaf[i] = DBVH3Insert(&in->dbvh3, i, i, 1, 0, in->box + i);
            }
        } break;

        case DBVH_PERF_TREE_DBVH_OLD:
        {
            in->dbvh = DBVHOldAlloc(NULL, 2*DBVH_PERF_COUNT, GROWABLE);
            for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
            {
                const u32 i = in->order[k];
                in->leaf[i] = DBVHOldInsert(&in->dbvh, i, i, 0, in->box + i);
            }
        } break;
    }

    for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
    {
        in->order[i] = i;
        in->query[i] = in->box[i];
        if (nothing_met)
        {
            in->query[i].min.y += 1000.0f;
            in->query[i].max.y += 1000.0f;
        }
    }

    if (shuffled_queries)
    {
        DBVHPerfShuffle(in->order, &rng);
    }

    return in;
}

static void DBVHPerfQueryReset(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    in->checksum = 0;
    in->results = 0;
}

static void DBVHPerfQueryRun(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const ds_Array(u32) set = BVHQuery(&in->mem, &in->wide, in->query + i, 0, 0);
        for (u32 r = 0; r < set.length; ++r)
        {
            checksum += ((((u64) i) << 32) | set.buf[r]) * 0x9e3779b97f4a7c15;
        }
        results += set.length;
        ArenaPopRecord(&in->mem);
    }
    in->checksum = checksum;
    in->results = results;
}

static void DBVHPerfQueryRunDBVH3(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const ds_Array(u32) set = DBVH3Query(&in->mem, &in->dbvh3, in->query + i, 0, 0);
        for (u32 r = 0; r < set.length; ++r)
        {
            checksum += ((((u64) i) << 32) | set.buf[r]) * 0x9e3779b97f4a7c15;
        }
        results += set.length;
        ArenaPopRecord(&in->mem);
    }
    in->checksum = checksum;
    in->results = results;
}

static void DBVHPerfQueryRunDBVHOld(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const ds_Array(u32) set = BVHOldQuery(&in->mem, &in->dbvh, in->query + i, 0);
        for (u32 r = 0; r < set.length; ++r)
        {
            checksum += ((((u64) i) << 32) | set.buf[r]) * 0x9e3779b97f4a7c15;
        }
        results += set.length;
        ArenaPopRecord(&in->mem);
    }
    in->checksum = checksum;
    in->results = results;
}

static void DBVHPerfGreaterBodyRun(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const struct BVHLeaf *leaf = in->wide.leaf.buf + in->leaf[i];
        const ds_Array(u32) set = DBVHQueryOnGreaterBody(&in->mem, &in->wide, leaf, &in->dirty, 0);
        for (u32 r = 0; r < set.length; ++r)
        {
            checksum += ((((u64) i) << 32) | set.buf[r]) * 0x9e3779b97f4a7c15;
        }
        results += set.length;
        ArenaPopRecord(&in->mem);
    }
    in->checksum = checksum;
    in->results = results;
}

static void DBVHPerfGreaterBodyRunDBVH3(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const ds_Array(u32) set = DBVH3QueryOnGreaterBody(&in->mem, &in->dbvh3, in->dbvh3.leaf.buf + in->leaf[i], &in->dirty, 0);
        for (u32 r = 0; r < set.length; ++r)
        {
            checksum += ((((u64) i) << 32) | set.buf[r]) * 0x9e3779b97f4a7c15;
        }
        results += set.length;
        ArenaPopRecord(&in->mem);
    }
    in->checksum = checksum;
    in->results = results;
}

static void DBVHPerfGreaterBodyRunDBVHOld(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const ds_Array(u32) set = DBVHOldQueryOnGreaterBody(&in->mem, &in->dbvh, in->dbvh.pool.buf + in->leaf[i], &in->dirty, 0);
        for (u32 r = 0; r < set.length; ++r)
        {
            checksum += ((((u64) i) << 32) | set.buf[r]) * 0x9e3779b97f4a7c15;
        }
        results += set.length;
        ArenaPopRecord(&in->mem);
    }
    in->checksum = checksum;
    in->results = results;
}

/*
What the queries of one repetition walk, counted with each query's own walk: the nodes whose child boxes are
tested and the leaf boxes that pass. Then the tree's node count and the nodes from each leaf's parent up to the
root.
*/
static void DBVHPerfQueryFree(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u32 *stack = ds_Alloc(DBVH_PERF_COUNT*sizeof(u32), DS_CACHE_LINE);
    u64 nodes_visited = 0;
    u64 leaf_boxes_hit = 0;
    u64 levels = 0;
    u32 node_count = 0;
    /* the boxes of the tree's nodes, each as half its width x height + height x depth + depth x width, summed */
    f64 area = 0.0;
    switch (in->tree)
    {
        case DBVH_PERF_TREE_DBVH:
        {
            const struct BVHNode *nodes = in->wide.node.buf;
            for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
            {
                u32 sc = 0;
                stack[sc] = BVH_ROOT;
                sc += 1;
                while (sc--)
                {
                    const u32 at = stack[sc];
                    if (at & BVH_LEAF)
                    {
                        leaf_boxes_hit += 1;
                        continue;
                    }

                    nodes_visited += 1;
                    const u32 hit = AABBWideTest(&nodes[at].box, in->query + i);
                    for (u32 slot = 0; slot < 4; ++slot)
                    {
                        if (hit & ((u32) 1 << slot))
                        {
                            stack[sc] = nodes[at].child[slot];
                            sc += 1;
                        }
                    }
                }

                for (u32 at = in->wide.leaf.buf[in->leaf[i]].parent; at != U32_MAX; at = nodes[at].parent)
                {
                    levels += 1;
                }
            }
            /* the nodes linked from the root: the reinserts freed nodes, and the slab counts no slots in use */
            u32 sc = 0;
            stack[sc] = BVH_ROOT;
            sc += 1;
            while (sc--)
            {
                const u32 at = stack[sc];
                const struct aabb box = AABBWideUnion(&nodes[at].box);
                const v3 hw = V3Scale(V3Sub(box.max, box.min), 0.5f);
                area += (f64) (hw.x*(hw.y + hw.z) + hw.y*hw.z);
                node_count += 1;
                for (u32 slot = 0; slot < 4; ++slot)
                {
                    const u32 child = nodes[at].child[slot];
                    if (child != U32_MAX && !(child & BVH_LEAF))
                    {
                        stack[sc] = child;
                        sc += 1;
                    }
                }
            }
            BVHFree(&in->wide);
        } break;

        case DBVH_PERF_TREE_DBVH3:
        {
            const struct DBVH3Leaf *leaves = in->dbvh3.leaf.buf;
            const struct DBVH3Node *nodes = in->dbvh3.node.buf;
            for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
            {
                u32 sc = 0;
                if (AabbTest(in->query + i, &nodes[in->dbvh3.root].bbox))
                {
                    stack[sc] = in->dbvh3.root;
                    sc += 1;
                }

                while (sc--)
                {
                    const u32 at = stack[sc];
                    if (at & DBVH_PERF_DBVH3_LEAF)
                    {
                        leaf_boxes_hit += 1;
                        continue;
                    }

                    nodes_visited += 1;
                    for (u32 k = 0; k < 2; ++k)
                    {
                        const u32 child = nodes[at].child[k];
                        const struct aabb *child_box;
                        if (child & DBVH_PERF_DBVH3_LEAF)
                        {
                            child_box = &leaves[child & ~DBVH_PERF_DBVH3_LEAF].bbox;
                        }
                        else
                        {
                            child_box = &nodes[child].bbox;
                        }

                        if (AabbTest(in->query + i, child_box))
                        {
                            stack[sc] = child;
                            sc += 1;
                        }
                    }
                }

                for (u32 at = leaves[in->leaf[i]].parent; at != U32_MAX; at = nodes[at].parent)
                {
                    levels += 1;
                }
            }
            for (u32 i = 0; i < in->dbvh3.node.count; ++i)
            {
                const v3 hw = V3Scale(V3Sub(nodes[i].bbox.max, nodes[i].bbox.min), 0.5f);
                area += (f64) (hw.x*(hw.y + hw.z) + hw.y*hw.z);
            }
            node_count = in->dbvh3.node.count;
            DBVH3Free(&in->dbvh3);
        } break;

        case DBVH_PERF_TREE_DBVH_OLD:
        {
            const struct BVHOldNode *nodes = in->dbvh.pool.buf;
            for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
            {
                u32 sc = 0;
                if (AabbTest(in->query + i, &nodes[in->dbvh.bt.root].bbox))
                {
                    stack[sc] = in->dbvh.bt.root;
                    sc += 1;
                }

                while (sc--)
                {
                    const struct BVHOldNode *n = nodes + stack[sc];
                    if (BTLeafCheck(n))
                    {
                        leaf_boxes_hit += 1;
                        continue;
                    }

                    nodes_visited += 1;
                    for (u32 k = 0; k < 2; ++k)
                    {
                        if (AabbTest(in->query + i, &nodes[n->bt_child[k]].bbox))
                        {
                            stack[sc] = n->bt_child[k];
                            sc += 1;
                        }
                    }
                }

                /* a leaf's bt_parent carries the leaf bit */
                for (u32 at = nodes[in->leaf[i]].bt_parent & BT_INDEX_MASK; at != BT_INDEX_NULL; at = nodes[at].bt_parent & BT_INDEX_MASK)
                {
                    levels += 1;
                }
            }
            u32 sc = 0;
            stack[sc] = in->dbvh.bt.root;
            sc += 1;
            while (sc--)
            {
                const struct BVHOldNode *n = nodes + stack[sc];
                if (BTLeafCheck(n))
                {
                    continue;
                }

                const v3 hw = V3Scale(V3Sub(n->bbox.max, n->bbox.min), 0.5f);
                area += (f64) (hw.x*(hw.y + hw.z) + hw.y*hw.z);
                stack[sc] = n->bt_child[0];
                stack[sc + 1] = n->bt_child[1];
                sc += 2;
            }
            node_count = DBVH_PERF_COUNT - 1;
            BVHOldFree(&in->dbvh);
        } break;
    }

    fprintf(stdout, "\t\tquery checksum %016llx, %.2f results, %.2f nodes visited, %.2f leaf boxes hit per query; "
        "%u nodes, %.2f levels per leaf, node area %.0f\n",
        (unsigned long long) in->checksum,
        (f64) in->results / (f64) DBVH_PERF_COUNT,
        (f64) nodes_visited / (f64) DBVH_PERF_COUNT,
        (f64) leaf_boxes_hit / (f64) DBVH_PERF_COUNT,
        node_count,
        (f64) levels / (f64) DBVH_PERF_COUNT,
        area);

    ds_Free(stack);
    ds_BitSetDealloc(&in->dirty);
    ArenaFree(&in->mem);
    ds_Free(in);
}

static void *DBVHPerfQueryInitScene(void)           { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH, 0, 0, 0, 0); }
static void *DBVHPerfQueryInitShuffled(void)        { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH, 1, 0, 0, 0); }
static void *DBVHPerfQueryInitSceneRandom(void)     { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH, 0, 0, 1, 0); }
static void *DBVHPerfQueryInitSceneMoved(void)      { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH, 0, DBVH_PERF_PASSES, 0, 0); }
static void *DBVHPerfQueryInitShuffledMoved(void)   { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH, 1, DBVH_PERF_PASSES, 0, 0); }
static void *DBVHPerfQueryInitDBVH3Scene(void)      { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH3, 0, 0, 0, 0); }
static void *DBVHPerfQueryInitDBVH3Shuffled(void)   { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH3, 1, 0, 0, 0); }
static void *DBVHPerfQueryInitDBVHOldScene(void)       { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH_OLD, 0, 0, 0, 0); }
static void *DBVHPerfQueryInitDBVHOldShuffled(void)    { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH_OLD, 1, 0, 0, 0); }
static void *DBVHPerfQueryInitNothing(void)         { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH, 1, 0, 0, 1); }
static void *DBVHPerfQueryInitDBVH3Nothing(void)    { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH3, 1, 0, 0, 1); }
static void *DBVHPerfQueryInitDBVHOldNothing(void)     { return DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH_OLD, 1, 0, 0, 1); }

/*
The rebuild tests, on the query tests' scene and inputs; DBVH_PERF_SUBTREE_LIMIT is the config's default
dynamics_subtree_limit.
One round of the wide tree: DBVHSubtreesOnWalk from a fresh walk with every leaf as its budget, then
DBVHSubtreeRebuild on each subtree it returns, on this thread. One sweep of DBVH3: DBVH3RebuildPartial3 with
the same leaf limit and one node of budget a call (a call then ends at the first node it arrives at, so the loop
stops exactly where the sweep count goes up); a tree's first sweep rebuilds subtrees under the limit, its
second under twice the limit, and so on in turn.
"After the inserts": a repetition empties the tree, inserts every box and times one round (sweep). "Steady": a
repetition re-inserts every box 0.1 m along each axis, or back, and times one round (DBVH3: the sweep under the
limit; when the one under twice the limit is next it runs first, untimed). The tester's size is the leaf count:
its cycles/B are cycles per leaf of the tree. When a test ends the boxes go back, one more round runs, and the
query tests' queries run once on the tree that is left: its checksum and its statistics are printed.
The rebuilt query inputs: the tree of a query test after a number of rounds (sweeps).
*/
#define DBVH_PERF_SUBTREE_LIMIT    512

static u32 DBVHPerfRebuildRound(struct DBVHPerfQueryInput *in)
{
    struct BVHWalk walk = { 0 };
    u32 leaves = 0;
    ArenaPushRecord(&in->mem);
    const ds_Array(u32) subtrees = DBVHSubtreesOnWalk(&in->mem, &walk, &in->wide, DBVH_PERF_SUBTREE_LIMIT, U32_MAX);
    for (u32 i = 0; i < subtrees.length; ++i)
    {
        leaves += in->wide.node.buf[subtrees.buf[i]].count;
        DBVHSubtreeRebuild(&in->mem, &in->wide, subtrees.buf[i]);
    }
    ArenaPopRecord(&in->mem);

    return leaves;
}

static void DBVHPerfRebuildSweepDBVH3(struct DBVHPerfQueryInput *in)
{
    const u32 sweep = in->dbvh3.rebuild_sweep;
    while (in->dbvh3.rebuild_sweep == sweep)
    {
        DBVH3RebuildPartial3(&in->dbvh3, DBVH_PERF_SUBTREE_LIMIT, 1);
    }
}

static void *DBVHPerfQueryInitRebuilt(const enum DBVHPerfTree tree, const u32 shuffled_inserts, const u32 rounds)
{
    ds_Assert(tree != DBVH_PERF_TREE_DBVH_OLD);
    struct DBVHPerfQueryInput *in = DBVHPerfQueryInit(tree, shuffled_inserts, 0, 0, 0);
    for (u32 r = 0; r < rounds; ++r)
    {
        if (tree == DBVH_PERF_TREE_DBVH)
        {
            DBVHPerfRebuildRound(in);
        }
        else
        {
            DBVHPerfRebuildSweepDBVH3(in);
        }
    }

    return in;
}

static void *DBVHPerfQueryInitRebuiltScene(void)            { return DBVHPerfQueryInitRebuilt(DBVH_PERF_TREE_DBVH, 0, 1); }
static void *DBVHPerfQueryInitRebuiltShuffled(void)         { return DBVHPerfQueryInitRebuilt(DBVH_PERF_TREE_DBVH, 1, 1); }
static void *DBVHPerfQueryInitRebuilt8Shuffled(void)        { return DBVHPerfQueryInitRebuilt(DBVH_PERF_TREE_DBVH, 1, 8); }
static void *DBVHPerfQueryInitDBVH3RebuiltScene(void)       { return DBVHPerfQueryInitRebuilt(DBVH_PERF_TREE_DBVH3, 0, 1); }
static void *DBVHPerfQueryInitDBVH3RebuiltShuffled(void)    { return DBVHPerfQueryInitRebuilt(DBVH_PERF_TREE_DBVH3, 1, 1); }
static void *DBVHPerfQueryInitDBVH3Rebuilt8Scene(void)      { return DBVHPerfQueryInitRebuilt(DBVH_PERF_TREE_DBVH3, 0, 8); }
static void *DBVHPerfQueryInitDBVH3Rebuilt8Shuffled(void)   { return DBVHPerfQueryInitRebuilt(DBVH_PERF_TREE_DBVH3, 1, 8); }

static void DBVHPerfRebuildResetInserted(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    in->results = 0;
    DBVHFlush(&in->wide);
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->insert[k];
        in->leaf[i] = DBVHInsert(&in->wide, i, i, 1, 0, in->box + i);
    }
}

static void DBVHPerfRebuildResetInsertedDBVH3(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    in->results = 0;
    DBVH3Flush(&in->dbvh3);
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->insert[k];
        in->leaf[i] = DBVH3Insert(&in->dbvh3, i, i, 1, 0, in->box + i);
    }
}

static void DBVHPerfRebuildResetMoved(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    in->results = 0;
    in->moved ^= 1;
    for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
    {
        struct aabb target = in->box[i];
        if (in->moved)
        {
            target.min = V3Add(target.min, V3(0.1f, 0.1f, 0.1f));
            target.max = V3Add(target.max, V3(0.1f, 0.1f, 0.1f));
        }

        DBVHReinsertGreedy(&in->wide, in->leaf[i], &target);
    }
}

static void DBVHPerfRebuildResetMovedDBVH3(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    in->results = 0;
    if (in->dbvh3.rebuild_sweep & 1)
    {
        DBVHPerfRebuildSweepDBVH3(in);
    }

    in->moved ^= 1;
    for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
    {
        struct aabb target = in->box[i];
        if (in->moved)
        {
            target.min = V3Add(target.min, V3(0.1f, 0.1f, 0.1f));
            target.max = V3Add(target.max, V3(0.1f, 0.1f, 0.1f));
        }

        DBVH3Reinsert(&in->dbvh3, in->leaf[i], &target);
    }
}

static void DBVHPerfRebuildRun(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    in->results = DBVHPerfRebuildRound(in);
}

static void DBVHPerfRebuildRunDBVH3(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    DBVHPerfRebuildSweepDBVH3(in);
}

/*
The boxes back in their places and one more round, then the query tests' queries once. Returns the leaves in the
subtrees of the last timed round.
*/
static u64 DBVHPerfRebuildSettle(struct DBVHPerfQueryInput *in)
{
    const u64 leaves = in->results;
    if (in->tree == DBVH_PERF_TREE_DBVH)
    {
        if (in->moved)
        {
            DBVHPerfRebuildResetMoved(in);
            DBVHPerfRebuildRound(in);
        }

        DBVHPerfQueryRun(in);
    }
    else
    {
        if (in->moved)
        {
            DBVHPerfRebuildResetMovedDBVH3(in);
            DBVHPerfRebuildSweepDBVH3(in);
        }

        DBVHPerfQueryRunDBVH3(in);
    }

    return leaves;
}

static void DBVHPerfRebuildFree(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    const u64 leaves = DBVHPerfRebuildSettle(in);
    if (in->tree == DBVH_PERF_TREE_DBVH)
    {
        fprintf(stdout, "\t\t%llu leaves in the subtrees of the last round\n", (unsigned long long) leaves);
    }

    DBVHPerfQueryFree(in);
}

/*
The query tests' inputs, each built, queried once and freed as the performance suite does it: the moved and the
rebuilt trees validate, and every tree returns the same shapes for every query (one checksum, one result count),
with the tree's Query and again on the greater body. Then the rebuild tests, three repetitions each: the tree
that is left validates and returns the same shapes.
*/
struct test_Output DBVHPerfQueryInputsTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    void *(*init[16])(void) =
    {
        &DBVHPerfQueryInitScene,
        &DBVHPerfQueryInitShuffled,
        &DBVHPerfQueryInitSceneRandom,
        &DBVHPerfQueryInitSceneMoved,
        &DBVHPerfQueryInitShuffledMoved,
        &DBVHPerfQueryInitDBVH3Scene,
        &DBVHPerfQueryInitDBVH3Shuffled,
        &DBVHPerfQueryInitDBVHOldScene,
        &DBVHPerfQueryInitDBVHOldShuffled,
        &DBVHPerfQueryInitRebuiltScene,
        &DBVHPerfQueryInitRebuiltShuffled,
        &DBVHPerfQueryInitRebuilt8Shuffled,
        &DBVHPerfQueryInitDBVH3RebuiltScene,
        &DBVHPerfQueryInitDBVH3RebuiltShuffled,
        &DBVHPerfQueryInitDBVH3Rebuilt8Scene,
        &DBVHPerfQueryInitDBVH3Rebuilt8Shuffled,
    };

    u32 ok = 1;
    u64 checksum = 0;
    u64 results = 0;
    u64 greater_checksum = 0;
    u64 greater_results = 0;
    for (u32 k = 0; k < 16; ++k)
    {
        struct DBVHPerfQueryInput *in = init[k]();
        DBVHPerfQueryReset(in);
        switch (in->tree)
        {
            case DBVH_PERF_TREE_DBVH:
            {
                BVHValidate(&in->wide);
                DBVHPerfQueryRun(in);
            } break;

            case DBVH_PERF_TREE_DBVH3:
            {
                DBVH3Validate(&in->dbvh3);
                DBVHPerfQueryRunDBVH3(in);
            } break;

            case DBVH_PERF_TREE_DBVH_OLD:
            {
                BVHOldValidate(&in->dbvh);
                DBVHPerfQueryRunDBVHOld(in);
            } break;
        }

        if (k == 0)
        {
            checksum = in->checksum;
            results = in->results;
        }

        if (in->checksum != checksum || in->results != results || results < DBVH_PERF_COUNT)
        {
            fprintf(stderr, "query input %u: checksum %016llx, %llu results; input 0: %016llx, %llu\n", k,
                (unsigned long long) in->checksum, (unsigned long long) in->results, (unsigned long long) checksum, (unsigned long long) results);
            ok = 0;
        }

        DBVHPerfQueryReset(in);
        switch (in->tree)
        {
            case DBVH_PERF_TREE_DBVH:
            {
                DBVHPerfGreaterBodyRun(in);
            } break;

            case DBVH_PERF_TREE_DBVH3:
            {
                DBVHPerfGreaterBodyRunDBVH3(in);
            } break;

            case DBVH_PERF_TREE_DBVH_OLD:
            {
                DBVHPerfGreaterBodyRunDBVHOld(in);
            } break;
        }

        if (k == 0)
        {
            greater_checksum = in->checksum;
            greater_results = in->results;
        }

        if (in->checksum != greater_checksum || in->results != greater_results || 2*greater_results + DBVH_PERF_COUNT != results)
        {
            fprintf(stderr, "greater-body query input %u: checksum %016llx, %llu results; input 0: %016llx, %llu\n", k,
                (unsigned long long) in->checksum, (unsigned long long) in->results, (unsigned long long) greater_checksum, (unsigned long long) greater_results);
            ok = 0;
        }

        DBVHPerfQueryFree(in);
    }
    TEST_TRUE(ok);

    const struct
    {
        void *(*init)(void);
        void (*reset)(void *);
        void (*run)(void *);
    } rebuild[6] =
    {
        { .init = &DBVHPerfQueryInitScene, .reset = &DBVHPerfRebuildResetInserted, .run = &DBVHPerfRebuildRun },
        { .init = &DBVHPerfQueryInitShuffled, .reset = &DBVHPerfRebuildResetInserted, .run = &DBVHPerfRebuildRun },
        { .init = &DBVHPerfQueryInitShuffled, .reset = &DBVHPerfRebuildResetMoved, .run = &DBVHPerfRebuildRun },
        { .init = &DBVHPerfQueryInitDBVH3Scene, .reset = &DBVHPerfRebuildResetInsertedDBVH3, .run = &DBVHPerfRebuildRunDBVH3 },
        { .init = &DBVHPerfQueryInitDBVH3Shuffled, .reset = &DBVHPerfRebuildResetInsertedDBVH3, .run = &DBVHPerfRebuildRunDBVH3 },
        { .init = &DBVHPerfQueryInitDBVH3Shuffled, .reset = &DBVHPerfRebuildResetMovedDBVH3, .run = &DBVHPerfRebuildRunDBVH3 },
    };

    for (u32 k = 0; k < 6; ++k)
    {
        struct DBVHPerfQueryInput *in = rebuild[k].init();
        for (u32 repetition = 0; repetition < 3; ++repetition)
        {
            rebuild[k].reset(in);
            rebuild[k].run(in);
        }

        const u64 leaves = DBVHPerfRebuildSettle(in);
        if (in->tree == DBVH_PERF_TREE_DBVH)
        {
            BVHValidate(&in->wide);
            TEST_TRUE(0 < leaves && leaves <= DBVH_PERF_COUNT);
        }
        else
        {
            DBVH3Validate(&in->dbvh3);
        }

        if (in->checksum != checksum || in->results != results)
        {
            fprintf(stderr, "rebuild input %u: checksum %016llx, %llu results; query input 0: %016llx, %llu\n", k,
                (unsigned long long) in->checksum, (unsigned long long) in->results, (unsigned long long) checksum, (unsigned long long) results);
            ok = 0;
        }

        DBVHPerfQueryFree(in);
    }
    TEST_TRUE(ok);

    return output;
}

/*
The interval tests: AabbRayCastInterval on every box against AABBWideRayCastInterval on the same boxes four at a
time (wide[g] holds box[4g .. 4g + 3]); the four boxes of group g are tested with ray g % ray_count. Both store
every interval. "Inlined" runs a copy of the function's body in the loop, without the call. "Ray broadcast once"
is the wide body reading a ray whose values were broadcast to four lanes beforehand (BVHPerfRayWide), inlined or
behind a call (through a function pointer). The tester's size is the box count: its cycles/B are cycles per box.
The checksum is over every interval's bits: the same for every variant.
    256 boxes (8 KB with the intervals): L1; 4,096 boxes (128 KB): L2; 262,144 boxes (8 MB): past the caches
    one ray; 64 rays of random directions (the sign of a direction picks each slab's near plane); one ray along +x
*/
struct BVHPerfRayWide
{
    f32 inv_dir[3][4];
    f32 origin_min[3][4];
    f32 origin_max[3][4];
    u32 sign[3];
};

typedef void BVHPerfIntervalBroadcast(f32 low[4], f32 high[4], const struct BVHPerfRayWide *ray, const struct AABBWide *wide);

struct BVHPerfIntervalInput
{
    u32                     count;
    u32                     ray_count;
    struct aabb *           box;
    struct AABBWide *       wide;
    struct rayAabb *        ray;
    struct BVHPerfRayWide * ray_wide;
    f32 *                   low;
    f32 *                   high;
    BVHPerfIntervalBroadcast *broadcast_called;
};

/* AABBWideRayCastInterval's body on a ray broadcast beforehand */
static ds_ForceInline void BVHPerfIntervalBroadcastBody(f32 low[4], f32 high[4], const struct BVHPerfRayWide *ray, const struct AABBWide *wide)
{
    const f32 *box_min[3] = { wide->min_x, wide->min_y, wide->min_z };
    const f32 *box_max[3] = { wide->max_x, wide->max_y, wide->max_z };
    const f32w128 t_far_scale = F32W128Broadcast(1.0f + 2.0f*(3.0f*0x1p-24f / (1.0f - 3.0f*0x1p-24f)));
    f32w128 t_min = F32W128Broadcast(-F32_INFINITY);
    f32w128 t_max = F32W128Broadcast(F32_INFINITY);
    for (u32 axis = 0; axis < 3; ++axis)
    {
        const f32w128 inv_dir = F32W128Load(ray->inv_dir[axis]);
        const f32w128 origin_min = F32W128Load(ray->origin_min[axis]);
        const f32w128 origin_max = F32W128Load(ray->origin_max[axis]);
        const f32w128 t0 = F32W128Mul(F32W128Sub(F32W128Load(box_min[axis]), origin_max), inv_dir);
        const f32w128 t1 = F32W128Mul(F32W128Sub(F32W128Load(box_max[axis]), origin_min), inv_dir);
        f32w128 t_near = t0;
        f32w128 t_far = t1;
        if (ray->sign[axis])
        {
            t_near = t1;
            t_far = t0;
        }

        t_min = F32W128Max(t_near, t_min);
        t_max = F32W128Min(F32W128Mul(t_far, t_far_scale), t_max);
    }

    F32W128Store(low, t_min);
    F32W128Store(high, t_max);
}

static void BVHPerfIntervalBroadcastCalled(f32 low[4], f32 high[4], const struct BVHPerfRayWide *ray, const struct AABBWide *wide)
{
    BVHPerfIntervalBroadcastBody(low, high, ray, wide);
}

enum BVHPerfIntervalRays
{
    BVH_PERF_INTERVAL_ONE_RAY,
    BVH_PERF_INTERVAL_MANY_RAYS,
    BVH_PERF_INTERVAL_AXIS_RAY,
};

/* a multiple of 0.01 in [-range, range] */
static f32 BVHPerfIntervalRandom(struct rng *rng, const f32 range)
{
    const u64 steps = RngLocalU64Range(rng, 0, (u64) (200.0f*range));
    return 0.01f*(f32) steps - range;
}

static void *BVHPerfIntervalInit(const u32 count, const enum BVHPerfIntervalRays rays)
{
    struct BVHPerfIntervalInput *in = ds_Alloc(sizeof(struct BVHPerfIntervalInput), DS_CACHE_LINE);
    in->count = count;
    in->ray_count = (rays == BVH_PERF_INTERVAL_MANY_RAYS) ? 64 : 1;
    in->box = ds_Alloc(count*sizeof(struct aabb), DS_CACHE_LINE);
    in->wide = ds_Alloc((count / 4)*sizeof(struct AABBWide), DS_CACHE_LINE);
    in->ray = ds_Alloc(in->ray_count*sizeof(struct rayAabb), DS_CACHE_LINE);
    in->ray_wide = ds_Alloc(in->ray_count*sizeof(struct BVHPerfRayWide), DS_CACHE_LINE);
    in->broadcast_called = &BVHPerfIntervalBroadcastCalled;
    in->low = ds_Alloc(count*sizeof(f32), DS_CACHE_LINE);
    in->high = ds_Alloc(count*sizeof(f32), DS_CACHE_LINE);

    struct rng rng;
    RngLocalInit(&rng, 0x2545f4914f6cdd1d);
    for (u32 i = 0; i < count; ++i)
    {
        v3 c;
        c.x = BVHPerfIntervalRandom(&rng, 50.0f);
        c.y = BVHPerfIntervalRandom(&rng, 50.0f);
        c.z = BVHPerfIntervalRandom(&rng, 50.0f);
        v3 hw;
        hw.x = 0.05f + 0.5f*(BVHPerfIntervalRandom(&rng, 4.0f) + 4.0f);
        hw.y = 0.05f + 0.5f*(BVHPerfIntervalRandom(&rng, 4.0f) + 4.0f);
        hw.z = 0.05f + 0.5f*(BVHPerfIntervalRandom(&rng, 4.0f) + 4.0f);
        in->box[i] = (struct aabb) { .min = V3Sub(c, hw), .max = V3Add(c, hw) };
        AABBWideSet(in->wide + i / 4, i % 4, in->box + i);
        in->low[i] = 0.0f;
        in->high[i] = 0.0f;
    }

    for (u32 r = 0; r < in->ray_count; ++r)
    {
        struct ray ray = { .origin = V3(-60.0f, 3.0f, 7.0f), .dir = V3(0.8f, -0.25f, 0.5f) };
        if (rays == BVH_PERF_INTERVAL_MANY_RAYS)
        {
            ray.origin.x = BVHPerfIntervalRandom(&rng, 60.0f);
            ray.origin.y = BVHPerfIntervalRandom(&rng, 60.0f);
            ray.origin.z = BVHPerfIntervalRandom(&rng, 60.0f);
            ray.dir.x = BVHPerfIntervalRandom(&rng, 1.0f) + 0.005f;
            ray.dir.y = BVHPerfIntervalRandom(&rng, 1.0f) + 0.005f;
            ray.dir.z = BVHPerfIntervalRandom(&rng, 1.0f) + 0.005f;
        }
        else if (rays == BVH_PERF_INTERVAL_AXIS_RAY)
        {
            ray.dir = V3(1.0f, 0.0f, 0.0f);
        }

        in->ray[r] = RayAabb(&ray);
        for (u32 axis = 0; axis < 3; ++axis)
        {
            F32W128Store(in->ray_wide[r].inv_dir[axis], F32W128Broadcast(in->ray[r].inv_dir.buf[axis]));
            F32W128Store(in->ray_wide[r].origin_min[axis], F32W128Broadcast(in->ray[r].origin.min.buf[axis]));
            F32W128Store(in->ray_wide[r].origin_max[axis], F32W128Broadcast(in->ray[r].origin.max.buf[axis]));
            in->ray_wide[r].sign[axis] = in->ray[r].sign.buf[axis];
        }
    }

    return in;
}

static void BVHPerfIntervalRunScalar(void *args)
{
    struct BVHPerfIntervalInput *in = args;
    const u32 ray_mask = in->ray_count - 1;
    for (u32 i = 0; i < in->count; ++i)
    {
        const intv t = AabbRayCastInterval(in->ray + ((i >> 2) & ray_mask), in->box + i);
        in->low[i] = t.low;
        in->high[i] = t.high;
    }
}

static void BVHPerfIntervalRunWide(void *args)
{
    struct BVHPerfIntervalInput *in = args;
    const u32 ray_mask = in->ray_count - 1;
    for (u32 g = 0; g < in->count / 4; ++g)
    {
        AABBWideRayCastInterval(in->low + 4*g, in->high + 4*g, in->ray + (g & ray_mask), in->wide + g);
    }
}

/* AabbRayCastInterval's body, for the loop without the call */
static ds_ForceInline intv BVHPerfIntervalScalarBody(const struct rayAabb *ray, const struct aabb *aabb)
{
    const f32 t_far_scale = 1.0f + 2.0f*(3.0f*0x1p-24f / (1.0f - 3.0f*0x1p-24f));
    f32 t_min = -F32_INFINITY;
    f32 t_max = F32_INFINITY;
    for (u32 axis = 0; axis < 3; ++axis)
    {
        const f32 t0 = (aabb->min.buf[axis] - ray->origin.max.buf[axis]) * ray->inv_dir.buf[axis];
        const f32 t1 = (aabb->max.buf[axis] - ray->origin.min.buf[axis]) * ray->inv_dir.buf[axis];
        const f32 t_near = (ray->sign.buf[axis]) ? t1 : t0;
        const f32 t_far_unscaled = (ray->sign.buf[axis]) ? t0 : t1;
        const f32 t_far = t_far_unscaled * t_far_scale;
        t_min = F32Max(t_near, t_min);
        t_max = F32Min(t_far, t_max);
    }

    return Intv(t_min, t_max);
}

/* AABBWideRayCastInterval's body, for the loop without the call */
static ds_ForceInline void BVHPerfIntervalWideBody(f32 low[4], f32 high[4], const struct rayAabb *ray, const struct AABBWide *wide)
{
    const f32 *box_min[3] = { wide->min_x, wide->min_y, wide->min_z };
    const f32 *box_max[3] = { wide->max_x, wide->max_y, wide->max_z };
    const f32w128 t_far_scale = F32W128Broadcast(1.0f + 2.0f*(3.0f*0x1p-24f / (1.0f - 3.0f*0x1p-24f)));
    f32w128 t_min = F32W128Broadcast(-F32_INFINITY);
    f32w128 t_max = F32W128Broadcast(F32_INFINITY);
    for (u32 axis = 0; axis < 3; ++axis)
    {
        const f32w128 inv_dir = F32W128Broadcast(ray->inv_dir.buf[axis]);
        const f32w128 origin_min = F32W128Broadcast(ray->origin.min.buf[axis]);
        const f32w128 origin_max = F32W128Broadcast(ray->origin.max.buf[axis]);
        const f32w128 t0 = F32W128Mul(F32W128Sub(F32W128Load(box_min[axis]), origin_max), inv_dir);
        const f32w128 t1 = F32W128Mul(F32W128Sub(F32W128Load(box_max[axis]), origin_min), inv_dir);
        f32w128 t_near = t0;
        f32w128 t_far = t1;
        if (ray->sign.buf[axis])
        {
            t_near = t1;
            t_far = t0;
        }

        t_min = F32W128Max(t_near, t_min);
        t_max = F32W128Min(F32W128Mul(t_far, t_far_scale), t_max);
    }

    F32W128Store(low, t_min);
    F32W128Store(high, t_max);
}

static void BVHPerfIntervalRunScalarInlined(void *args)
{
    struct BVHPerfIntervalInput *in = args;
    const u32 ray_mask = in->ray_count - 1;
    for (u32 i = 0; i < in->count; ++i)
    {
        const intv t = BVHPerfIntervalScalarBody(in->ray + ((i >> 2) & ray_mask), in->box + i);
        in->low[i] = t.low;
        in->high[i] = t.high;
    }
}

static void BVHPerfIntervalRunWideInlined(void *args)
{
    struct BVHPerfIntervalInput *in = args;
    const u32 ray_mask = in->ray_count - 1;
    for (u32 g = 0; g < in->count / 4; ++g)
    {
        BVHPerfIntervalWideBody(in->low + 4*g, in->high + 4*g, in->ray + (g & ray_mask), in->wide + g);
    }
}

static void BVHPerfIntervalRunBroadcastInlined(void *args)
{
    struct BVHPerfIntervalInput *in = args;
    const u32 ray_mask = in->ray_count - 1;
    for (u32 g = 0; g < in->count / 4; ++g)
    {
        const struct BVHPerfRayWide *ray = in->ray_wide + (g & ray_mask);
        BVHPerfIntervalBroadcastBody(in->low + 4*g, in->high + 4*g, ray, in->wide + g);
    }
}

static void BVHPerfIntervalRunBroadcastCalled(void *args)
{
    struct BVHPerfIntervalInput *in = args;
    const u32 ray_mask = in->ray_count - 1;
    for (u32 g = 0; g < in->count / 4; ++g)
    {
        in->broadcast_called(in->low + 4*g, in->high + 4*g, in->ray_wide + (g & ray_mask), in->wide + g);
    }
}

static void BVHPerfIntervalFree(void *args)
{
    struct BVHPerfIntervalInput *in = args;
    u64 checksum = 0;
    for (u32 i = 0; i < in->count; ++i)
    {
        const union { f32 f; u32 u; } low = { .f = in->low[i] };
        const union { f32 f; u32 u; } high = { .f = in->high[i] };
        checksum = (checksum ^ (((u64) low.u << 32) | high.u)) * 0x9e3779b97f4a7c15;
    }
    const unsigned long long sum = checksum;
    fprintf(stdout, "\t\tinterval checksum %016llx, %u boxes, %u rays\n", sum, in->count, in->ray_count);

    ds_Free(in->box);
    ds_Free(in->wide);
    ds_Free(in->ray);
    ds_Free(in->ray_wide);
    ds_Free(in->low);
    ds_Free(in->high);
    ds_Free(in);
}

static void *BVHPerfIntervalInitL1(void)     { return BVHPerfIntervalInit(256, BVH_PERF_INTERVAL_ONE_RAY); }
static void *BVHPerfIntervalInitL2(void)     { return BVHPerfIntervalInit(4096, BVH_PERF_INTERVAL_ONE_RAY); }
static void *BVHPerfIntervalInitMemory(void) { return BVHPerfIntervalInit(262144, BVH_PERF_INTERVAL_ONE_RAY); }
static void *BVHPerfIntervalInitRays(void)   { return BVHPerfIntervalInit(256, BVH_PERF_INTERVAL_MANY_RAYS); }
static void *BVHPerfIntervalInitAxis(void)   { return BVHPerfIntervalInit(256, BVH_PERF_INTERVAL_AXIS_RAY); }

/*
The cast tests: the query tests' trees; cast k is a ray from 20 m above the centre of box j, j a fixed scramble of
k, towards the centre of box k, with each leaf's box as its primitive (BVHTestBoxEntry). The tester's size is the
cast count: its cycles/B are cycles per cast. The checksum is over every cast's t: the same for every tree.
*/
static struct ray DBVHPerfCastRay(const struct DBVHPerfQueryInput *in, const u32 k)
{
    const u32 j = (2654435761u*k + 12345u) % DBVH_PERF_COUNT;
    const v3 above = V3Add(V3Scale(V3Add(in->box[j].min, in->box[j].max), 0.5f), V3(0.0f, 20.0f, 0.0f));
    const v3 target = V3Scale(V3Add(in->box[k].min, in->box[k].max), 0.5f);
    return (struct ray) { .origin = above, .dir = V3Sub(target, above) };
}

static void DBVHPerfRayCastRun(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct ray ray = DBVHPerfCastRay(in, k);
        ArenaPushRecord(&in->mem);
        struct BVHCastInfo info = BVHRayCastInit(&in->mem, &in->wide, &ray);
        while (info.hit_queue.count)
        {
            const u32f32 tuple = MQPop(&info.hit_queue);
            if (info.hit.f < tuple.f)
            {
                break;
            }

            if (tuple.u & BVH_LEAF)
            {
                const struct BVHLeaf *leaf = in->wide.leaf.buf + (tuple.u & ~BVH_LEAF);
                const f32 t = BVHTestBoxEntry(&info.ray, &leaf->bbox);
                if (t < info.hit.f)
                {
                    info.hit = u32f32_inline(leaf->shape, t);
                }
            }
            else
            {
                BVHCastTestAndPushChildren(&info, tuple);
            }
        }
        ArenaPopRecord(&in->mem);

        const union { f32 f; u32 u; } t = { .f = info.hit.f };
        checksum += ((((u64) k) << 32) | t.u) * 0x9e3779b97f4a7c15;
        results += (info.hit.u != U32_MAX);
    }
    in->checksum = checksum;
    in->results = results;
}

static void DBVHPerfRayCastRunDBVHOld(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct ray ray = DBVHPerfCastRay(in, k);
        ArenaPushRecord(&in->mem);
        struct BVHOldCastInfo info = BVHOldRayCastInit(&in->mem, &in->dbvh, &ray);
        while (info.hit_queue.count)
        {
            const u32f32 tuple = MQPop(&info.hit_queue);
            if (info.hit.f < tuple.f)
            {
                break;
            }

            if (BTLeafCheck(info.node + tuple.u))
            {
                const f32 t = BVHTestBoxEntry(&info.ray, &info.node[tuple.u].bbox);
                if (t < info.hit.f)
                {
                    info.hit = u32f32_inline(info.node[tuple.u].bt_child[0], t);
                }
            }
            else
            {
                BVHOldCastTestAndPushChildren(&info, tuple);
            }
        }
        ArenaPopRecord(&in->mem);

        const union { f32 f; u32 u; } t = { .f = info.hit.f };
        checksum += ((((u64) k) << 32) | t.u) * 0x9e3779b97f4a7c15;
        results += (info.hit.u != U32_MAX);
    }
    in->checksum = checksum;
    in->results = results;
}

/* the casts once more, counting what the caller's loop pops (nodes whose children are then tested, and leaves) */
static void DBVHPerfCastFree(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    u64 nodes = 0;
    u64 leaves = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct ray ray = DBVHPerfCastRay(in, k);
        ArenaPushRecord(&in->mem);
        if (in->tree == DBVH_PERF_TREE_DBVH)
        {
            struct BVHCastInfo info = BVHRayCastInit(&in->mem, &in->wide, &ray);
            while (info.hit_queue.count)
            {
                const u32f32 tuple = MQPop(&info.hit_queue);
                if (info.hit.f < tuple.f)
                {
                    break;
                }

                if (tuple.u & BVH_LEAF)
                {
                    const struct BVHLeaf *leaf = in->wide.leaf.buf + (tuple.u & ~BVH_LEAF);
                    const f32 t = BVHTestBoxEntry(&info.ray, &leaf->bbox);
                    leaves += 1;
                    if (t < info.hit.f)
                    {
                        info.hit = u32f32_inline(leaf->shape, t);
                    }
                }
                else
                {
                    nodes += 1;
                    BVHCastTestAndPushChildren(&info, tuple);
                }
            }
        }
        else
        {
            struct BVHOldCastInfo info = BVHOldRayCastInit(&in->mem, &in->dbvh, &ray);
            while (info.hit_queue.count)
            {
                const u32f32 tuple = MQPop(&info.hit_queue);
                if (info.hit.f < tuple.f)
                {
                    break;
                }

                if (BTLeafCheck(info.node + tuple.u))
                {
                    const f32 t = BVHTestBoxEntry(&info.ray, &info.node[tuple.u].bbox);
                    leaves += 1;
                    if (t < info.hit.f)
                    {
                        info.hit = u32f32_inline(info.node[tuple.u].bt_child[0], t);
                    }
                }
                else
                {
                    nodes += 1;
                    BVHOldCastTestAndPushChildren(&info, tuple);
                }
            }
        }
        ArenaPopRecord(&in->mem);
    }

    const f64 nodes_per_cast = (f64) nodes / (f64) DBVH_PERF_COUNT;
    const f64 leaves_per_cast = (f64) leaves / (f64) DBVH_PERF_COUNT;
    fprintf(stdout, "\t\tcast: %.2f nodes and %.2f leaves popped per cast\n", nodes_per_cast, leaves_per_cast);
    DBVHPerfQueryFree(args);
}

static void *DBVHPerfQueryInitRebuilt8Scene(void) { return DBVHPerfQueryInitRebuilt(DBVH_PERF_TREE_DBVH, 0, 8); }

/* inserted in scene order, then DBVHSubtreeRebuild from the root */
static void *DBVHPerfQueryInitWholeScene(void)
{
    struct DBVHPerfQueryInput *in = DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH, 0, 0, 0, 0);
    ArenaPushRecord(&in->mem);
    DBVHSubtreeRebuild(&in->mem, &in->wide, BVH_ROOT);
    ArenaPopRecord(&in->mem);
    return in;
}

/* the pipeline's rounds: the subtrees under DBVH_PERF_SUBTREE_LIMIT rebuilt, then the top (DBVH_PERF_TOP_LIMIT) */
#define DBVH_PERF_TOP_LIMIT 64

static void *DBVHPerfQueryInitMaintained(const u32 shuffled_inserts, const u32 rounds)
{
    struct DBVHPerfQueryInput *in = DBVHPerfQueryInit(DBVH_PERF_TREE_DBVH, shuffled_inserts, 0, 0, 0);
    for (u32 r = 0; r < rounds; ++r)
    {
        DBVHPerfRebuildRound(in);
        ArenaPushRecord(&in->mem);
        ds_Array(u32) line;
        ds_Array(u32) free;
        DBVHSubtreeLine(&in->mem, &line, &free, &in->wide, DBVH_PERF_TOP_LIMIT);
        DBVHTopRebuild(&in->mem, &in->wide, line, free);
        ArenaPopRecord(&in->mem);
    }

    return in;
}

static void *DBVHPerfQueryInitMaintainedScene(void)     { return DBVHPerfQueryInitMaintained(0, 1); }
static void *DBVHPerfQueryInitMaintained4Scene(void)    { return DBVHPerfQueryInitMaintained(0, 4); }
static void *DBVHPerfQueryInitMaintainedShuffled(void)  { return DBVHPerfQueryInitMaintained(1, 1); }

/*
DBVHPerfRayCastRun with BVHCastTestAndPushChildren's body in this file, its four intervals from
AABBWideRayCastInterval or, the ray broadcast once per cast (inside the timing), from
BVHPerfIntervalBroadcastCalled through a pointer the compiler cannot see through: both are calls.
*/
static BVHPerfIntervalBroadcast *volatile dbvh_perf_broadcast_called = &BVHPerfIntervalBroadcastCalled;

static ds_ForceInline void DBVHPerfRayCastRunLocal(struct DBVHPerfQueryInput *in, const u32 ray_broadcast_once)
{
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct ray ray = DBVHPerfCastRay(in, k);
        ArenaPushRecord(&in->mem);
        struct BVHCastInfo info = BVHRayCastInit(&in->mem, &in->wide, &ray);
        struct BVHPerfRayWide ray_wide;
        if (ray_broadcast_once)
        {
            for (u32 axis = 0; axis < 3; ++axis)
            {
                F32W128Store(ray_wide.inv_dir[axis], F32W128Broadcast(info.ray.inv_dir.buf[axis]));
                F32W128Store(ray_wide.origin_min[axis], F32W128Broadcast(info.ray.origin.min.buf[axis]));
                F32W128Store(ray_wide.origin_max[axis], F32W128Broadcast(info.ray.origin.max.buf[axis]));
                ray_wide.sign[axis] = info.ray.sign.buf[axis];
            }
        }

        while (info.hit_queue.count)
        {
            const u32f32 tuple = MQPop(&info.hit_queue);
            if (info.hit.f < tuple.f)
            {
                break;
            }

            if (tuple.u & BVH_LEAF)
            {
                const struct BVHLeaf *leaf = in->wide.leaf.buf + (tuple.u & ~BVH_LEAF);
                const f32 t = BVHTestBoxEntry(&info.ray, &leaf->bbox);
                if (t < info.hit.f)
                {
                    info.hit = u32f32_inline(leaf->shape, t);
                }
                continue;
            }

            const struct BVHNode *node = in->wide.node.buf + tuple.u;
            f32 low[4];
            f32 high[4];
            if (ray_broadcast_once)
            {
                dbvh_perf_broadcast_called(low, high, &ray_wide, &node->box);
            }
            else
            {
                AABBWideRayCastInterval(low, high, &info.ray, &node->box);
            }

            f32 distance[4];
            const f32w128 t_entry = F32W128Max(F32W128Load(low), F32W128Broadcast(0.0f));
            F32W128Store(distance, t_entry);
            const u32 entered = F32W128SignBitMask(F32W128LessEqual(t_entry, F32W128Load(high)));
            u32 hit = entered & node->flags & BVH_SLOTS_ALLOCATED;
            while (hit)
            {
                const u32 slot = Ctz32(hit);
                hit &= hit - 1;

                if (distance[slot] < F32_INFINITY)
                {
                    MQPush(&info.hit_queue, node->child[slot], distance[slot]);
                }
            }
        }
        ArenaPopRecord(&in->mem);

        const union { f32 f; u32 u; } t = { .f = info.hit.f };
        checksum += ((((u64) k) << 32) | t.u) * 0x9e3779b97f4a7c15;
        results += (info.hit.u != U32_MAX);
    }
    in->checksum = checksum;
    in->results = results;
}

static void DBVHPerfRayCastRunLocalPerCall(void *args)     { DBVHPerfRayCastRunLocal(args, 0); }
static void DBVHPerfRayCastRunLocalBroadcast(void *args)   { DBVHPerfRayCastRunLocal(args, 1); }

/*
The ray cast's parts, each alone, on the tree and the casts of "BVH ray cast, scene order, one round + top
rebuild". What every cast does is recorded once: the pushes before its first pop and after each pop, the nodes
and the leaves it tests. A row replays one part for every cast; the tester's size is the cast count, so its
cycles/B are cycles per cast.
    setup: the ray, BVHRayCastInit and the arena record around a cast, the cast rows' checksum
    queue: the cast's pushes and pops with their (id, t), in the cast's order: on MQ, and on the same heap
        written as loops in this file (called through pointers, or inlined)
    node tests: BVHCastTestAndPushChildren's work on the nodes the cast pops, a store for each push: the
        nodes' indices known ahead, or each one made to wait for the test before it (chained)
    leaf tests: BVHTestBoxEntry on the leaves the cast pops
*/
struct BVHPerfHeap
{
    u32f32 *    element;
    u32         count;
};

typedef void    BVHPerfHeapPush(struct BVHPerfHeap *heap, const u32 id, const f32 priority);
typedef u32f32  BVHPerfHeapPop(struct BVHPerfHeap *heap);

struct BVHPerfCastPartsInput
{
    struct DBVHPerfQueryInput * q;
    struct rayAabb *            ray;            /* cast k's ray */
    u8 *                        root_pushes;    /* cast k's pushes before its first pop */
    u32 *                       pop_first;      /* cast k's pops: [pop_first[k], pop_first[k + 1]) */
    u8 *                        pop_pushes;     /* the pushes that follow the pop */
    u32f32 *                    push;           /* every push, in order */
    u32 *                       node_first;     /* cast k's popped nodes: [node_first[k], node_first[k + 1]) */
    u32 *                       node;
    u32 *                       leaf_first;
    u32 *                       leaf;
    u32f32 *                    out;            /* the node tests' pushes */
    u32                         pop_count;
    u32                         push_count;
    u32                         node_count;
    u32                         leaf_count;
    u32                         break_count;    /* pops behind the hit, which end their cast */
    u32                         queue_max;
    u32                         out_count;
    u32                         zero;
    u64                         cast_checksum;
    u64                         pop_checksum;
    u64                         checksum;
    struct MQ                   queue;
    struct BVHPerfHeap          heap;
    BVHPerfHeapPush *           heap_push;
    BVHPerfHeapPop *            heap_pop;
};

/* MQPush on a BVHPerfHeap, its way up a loop; *moves counts the levels moved (NULL: not counted) */
static ds_ForceInline void BVHPerfHeapPushBody(struct BVHPerfHeap *heap, u64 *moves, const u32 id, const f32 priority)
{
    u32 i = heap->count;
    heap->count += 1;
    heap->element[i] = u32f32_inline(id, priority);
    while (i)
    {
        const u32 parent = (i - 1) / 2;
        if (!(heap->element[i].f < heap->element[parent].f))
        {
            break;
        }

        const u32f32 tuple = heap->element[i];
        heap->element[i] = heap->element[parent];
        heap->element[parent] = tuple;
        i = parent;
        if (moves)
        {
            *moves += 1;
        }
    }
}

/* MQPop on a BVHPerfHeap, its way down a loop; *moves counts the levels moved (NULL: not counted) */
static ds_ForceInline u32f32 BVHPerfHeapPopBody(struct BVHPerfHeap *heap, u64 *moves)
{
    heap->count -= 1;
    const u32f32 top = heap->element[0];
    heap->element[0] = heap->element[heap->count];
    u32 i = 0;
    for (;;)
    {
        const u32 left = 2*i + 1;
        const u32 right = 2*i + 2;
        u32 smallest = i;
        if (left < heap->count && heap->element[left].f < heap->element[smallest].f)
        {
            smallest = left;
        }

        if (right < heap->count && heap->element[right].f < heap->element[smallest].f)
        {
            smallest = right;
        }

        if (smallest == i)
        {
            break;
        }

        const u32f32 tuple = heap->element[i];
        heap->element[i] = heap->element[smallest];
        heap->element[smallest] = tuple;
        i = smallest;
        if (moves)
        {
            *moves += 1;
        }
    }

    return top;
}

static void BVHPerfHeapPushCalled(struct BVHPerfHeap *heap, const u32 id, const f32 priority)
{
    BVHPerfHeapPushBody(heap, NULL, id, priority);
}

static u32f32 BVHPerfHeapPopCalled(struct BVHPerfHeap *heap)
{
    return BVHPerfHeapPopBody(heap, NULL);
}

/* every cast as DBVHPerfRayCastRunLocal runs it; record: what it does goes into in's arrays (sized by a call without) */
static void BVHPerfCastPartsRecord(struct BVHPerfCastPartsInput *in, const u32 record)
{
    struct DBVHPerfQueryInput *q = in->q;
    u32 pops = 0;
    u32 pushes = 0;
    u32 nodes = 0;
    u32 leaves = 0;
    u32 breaks = 0;
    u32 queue_max = 0;
    u64 cast_checksum = 0;
    u64 pop_checksum = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct ray ray = DBVHPerfCastRay(q, k);
        ArenaPushRecord(&q->mem);
        struct BVHCastInfo info = BVHRayCastInit(&q->mem, &q->wide, &ray);
        const u32 root_pushes = info.hit_queue.count;
        if (record)
        {
            in->ray[k] = info.ray;
            in->pop_first[k] = pops;
            in->node_first[k] = nodes;
            in->leaf_first[k] = leaves;
            in->root_pushes[k] = (u8) root_pushes;
        }

        if (record && root_pushes)
        {
            in->push[pushes] = info.hit_queue.element[0];
        }
        pushes += root_pushes;

        while (info.hit_queue.count)
        {
            if (info.hit_queue.count > queue_max)
            {
                queue_max = info.hit_queue.count;
            }

            const u32f32 tuple = MQPop(&info.hit_queue);
            const u32 pop = pops;
            pops += 1;
            pop_checksum += tuple.u ^ pop;
            if (record)
            {
                in->pop_pushes[pop] = 0;
            }

            if (info.hit.f < tuple.f)
            {
                breaks += 1;
                break;
            }

            if (tuple.u & BVH_LEAF)
            {
                const struct BVHLeaf *leaf = q->wide.leaf.buf + (tuple.u & ~BVH_LEAF);
                const f32 t = BVHTestBoxEntry(&info.ray, &leaf->bbox);
                if (t < info.hit.f)
                {
                    info.hit = u32f32_inline(leaf->shape, t);
                }

                if (record)
                {
                    in->leaf[leaves] = tuple.u & ~BVH_LEAF;
                }
                leaves += 1;
                continue;
            }

            const struct BVHNode *node = q->wide.node.buf + tuple.u;
            f32 low[4];
            f32 high[4];
            AABBWideRayCastInterval(low, high, &info.ray, &node->box);

            f32 distance[4];
            const f32w128 t_entry = F32W128Max(F32W128Load(low), F32W128Broadcast(0.0f));
            F32W128Store(distance, t_entry);
            const u32 entered = F32W128SignBitMask(F32W128LessEqual(t_entry, F32W128Load(high)));
            u32 hit = entered & node->flags & BVH_SLOTS_ALLOCATED;
            u32 pushed = 0;
            while (hit)
            {
                const u32 slot = Ctz32(hit);
                hit &= hit - 1;

                if (distance[slot] < F32_INFINITY)
                {
                    if (record)
                    {
                        in->push[pushes] = u32f32_inline(node->child[slot], distance[slot]);
                    }
                    pushes += 1;
                    pushed += 1;
                    MQPush(&info.hit_queue, node->child[slot], distance[slot]);
                }
            }

            if (record)
            {
                in->node[nodes] = tuple.u;
                in->pop_pushes[pop] = (u8) pushed;
            }
            nodes += 1;
        }
        ArenaPopRecord(&q->mem);

        const union { f32 f; u32 u; } t = { .f = info.hit.f };
        cast_checksum += ((((u64) k) << 32) | t.u) * 0x9e3779b97f4a7c15;
    }

    if (record)
    {
        in->pop_first[DBVH_PERF_COUNT] = pops;
        in->node_first[DBVH_PERF_COUNT] = nodes;
        in->leaf_first[DBVH_PERF_COUNT] = leaves;
    }
    in->pop_count = pops;
    in->push_count = pushes;
    in->node_count = nodes;
    in->leaf_count = leaves;
    in->break_count = breaks;
    in->queue_max = queue_max;
    in->cast_checksum = cast_checksum;
    in->pop_checksum = pop_checksum;
}

static void *BVHPerfCastPartsInit(void)
{
    struct BVHPerfCastPartsInput *in = ds_Alloc(sizeof(struct BVHPerfCastPartsInput), DS_CACHE_LINE);
    memset(in, 0, sizeof(struct BVHPerfCastPartsInput));
    in->q = DBVHPerfQueryInitMaintainedScene();
    BVHPerfCastPartsRecord(in, 0);

    in->ray = ds_Alloc(DBVH_PERF_COUNT*sizeof(struct rayAabb), DS_CACHE_LINE);
    in->root_pushes = ds_Alloc(DBVH_PERF_COUNT*sizeof(u8), DS_CACHE_LINE);
    in->pop_first = ds_Alloc((DBVH_PERF_COUNT + 1)*sizeof(u32), DS_CACHE_LINE);
    in->node_first = ds_Alloc((DBVH_PERF_COUNT + 1)*sizeof(u32), DS_CACHE_LINE);
    in->leaf_first = ds_Alloc((DBVH_PERF_COUNT + 1)*sizeof(u32), DS_CACHE_LINE);
    in->pop_pushes = ds_Alloc((in->pop_count + 1)*sizeof(u8), DS_CACHE_LINE);
    in->push = ds_Alloc((in->push_count + 1)*sizeof(u32f32), DS_CACHE_LINE);
    in->node = ds_Alloc((in->node_count + 1)*sizeof(u32), DS_CACHE_LINE);
    in->leaf = ds_Alloc((in->leaf_count + 1)*sizeof(u32), DS_CACHE_LINE);
    in->out = ds_Alloc((in->push_count + 1)*sizeof(u32f32), DS_CACHE_LINE);
    BVHPerfCastPartsRecord(in, 1);

    in->queue = MQAlloc(NULL, in->queue_max + 1, NOT_GROWABLE);
    in->heap.element = ds_Alloc((in->queue_max + 1)*sizeof(u32f32), DS_CACHE_LINE);
    in->heap_push = &BVHPerfHeapPushCalled;
    in->heap_pop = &BVHPerfHeapPopCalled;
    return in;
}

static void BVHPerfCastPartsRunSetup(void *args)
{
    struct BVHPerfCastPartsInput *in = args;
    struct DBVHPerfQueryInput *q = in->q;
    u64 checksum = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct ray ray = DBVHPerfCastRay(q, k);
        ArenaPushRecord(&q->mem);
        const struct BVHCastInfo info = BVHRayCastInit(&q->mem, &q->wide, &ray);
        ArenaPopRecord(&q->mem);

        const union { f32 f; u32 u; } t = { .f = info.hit.f };
        checksum += ((((u64) k) << 32) | t.u) * 0x9e3779b97f4a7c15 + info.hit_queue.count;
    }
    in->checksum = checksum;
}

static void BVHPerfCastPartsRunQueueMQ(void *args)
{
    struct BVHPerfCastPartsInput *in = args;
    u64 checksum = 0;
    u32 push = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        MQFlush(&in->queue);
        for (u32 j = 0; j < in->root_pushes[k]; ++j)
        {
            MQPush(&in->queue, in->push[push].u, in->push[push].f);
            push += 1;
        }

        for (u32 pop = in->pop_first[k]; pop < in->pop_first[k + 1]; ++pop)
        {
            const u32f32 tuple = MQPop(&in->queue);
            checksum += tuple.u ^ pop;
            for (u32 j = 0; j < in->pop_pushes[pop]; ++j)
            {
                MQPush(&in->queue, in->push[push].u, in->push[push].f);
                push += 1;
            }
        }
    }
    in->checksum = checksum;
}

/* BVHPerfCastPartsRunQueueMQ on in->heap; called: through in's pointers */
static ds_ForceInline void BVHPerfCastPartsQueueLoops(struct BVHPerfCastPartsInput *in, u64 *push_moves, u64 *pop_moves, const u32 called)
{
    struct BVHPerfHeap *heap = &in->heap;
    u64 checksum = 0;
    u32 push = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        heap->count = 0;
        for (u32 j = 0; j < in->root_pushes[k]; ++j)
        {
            if (called)
            {
                in->heap_push(heap, in->push[push].u, in->push[push].f);
            }
            else
            {
                BVHPerfHeapPushBody(heap, push_moves, in->push[push].u, in->push[push].f);
            }
            push += 1;
        }

        for (u32 pop = in->pop_first[k]; pop < in->pop_first[k + 1]; ++pop)
        {
            u32f32 tuple;
            if (called)
            {
                tuple = in->heap_pop(heap);
            }
            else
            {
                tuple = BVHPerfHeapPopBody(heap, pop_moves);
            }

            checksum += tuple.u ^ pop;
            for (u32 j = 0; j < in->pop_pushes[pop]; ++j)
            {
                if (called)
                {
                    in->heap_push(heap, in->push[push].u, in->push[push].f);
                }
                else
                {
                    BVHPerfHeapPushBody(heap, push_moves, in->push[push].u, in->push[push].f);
                }
                push += 1;
            }
        }
    }
    in->checksum = checksum;
}

static void BVHPerfCastPartsRunQueueLoopsCalled(void *args)    { BVHPerfCastPartsQueueLoops(args, NULL, NULL, 1); }
static void BVHPerfCastPartsRunQueueLoopsInlined(void *args)   { BVHPerfCastPartsQueueLoops(args, NULL, NULL, 0); }

static ds_ForceInline void BVHPerfCastPartsNodeTests(struct BVHPerfCastPartsInput *in, const u32 chained)
{
    const struct BVHNode *node_buf = in->q->wide.node.buf;
    const u32 zero = in->zero;
    u32 chain = 0;
    u32 n = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct rayAabb *ray = in->ray + k;
        for (u32 i = in->node_first[k]; i < in->node_first[k + 1]; ++i)
        {
            u32 at = in->node[i];
            if (chained)
            {
                at += chain & zero;
            }

            const struct BVHNode *node = node_buf + at;
            f32 low[4];
            f32 high[4];
            AABBWideRayCastInterval(low, high, ray, &node->box);

            f32 distance[4];
            const f32w128 t_entry = F32W128Max(F32W128Load(low), F32W128Broadcast(0.0f));
            F32W128Store(distance, t_entry);
            const u32 entered = F32W128SignBitMask(F32W128LessEqual(t_entry, F32W128Load(high)));
            u32 hit = entered & node->flags & BVH_SLOTS_ALLOCATED;
            chain = hit;
            while (hit)
            {
                const u32 slot = Ctz32(hit);
                hit &= hit - 1;

                if (distance[slot] < F32_INFINITY)
                {
                    in->out[n] = u32f32_inline(node->child[slot], distance[slot]);
                    n += 1;
                }
            }
        }
    }
    in->out_count = n;
}

static void BVHPerfCastPartsRunNodeTests(void *args)           { BVHPerfCastPartsNodeTests(args, 0); }
static void BVHPerfCastPartsRunNodeTestsChained(void *args)    { BVHPerfCastPartsNodeTests(args, 1); }

static void BVHPerfCastPartsRunLeafTests(void *args)
{
    struct BVHPerfCastPartsInput *in = args;
    const struct BVHLeaf *leaf_buf = in->q->wide.leaf.buf;
    u64 checksum = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct rayAabb *ray = in->ray + k;
        f32 nearest = F32_INFINITY;
        for (u32 i = in->leaf_first[k]; i < in->leaf_first[k + 1]; ++i)
        {
            const f32 t = BVHTestBoxEntry(ray, &leaf_buf[in->leaf[i]].bbox);
            if (t < nearest)
            {
                nearest = t;
            }
        }

        const union { f32 f; u32 u; } t = { .f = nearest };
        checksum += ((((u64) k) << 32) | t.u) * 0x9e3779b97f4a7c15;
    }
    in->checksum = checksum;
}

/* 1 if every replay does what the recorded casts did, and those what DBVHPerfRayCastRun does */
static u32 BVHPerfCastPartsCheck(struct BVHPerfCastPartsInput *in)
{
    u32 ok = 1;
    DBVHPerfRayCastRun(in->q);
    ok &= (in->q->checksum == in->cast_checksum);

    BVHPerfCastPartsRunQueueMQ(in);
    ok &= (in->checksum == in->pop_checksum);
    BVHPerfCastPartsRunQueueLoopsCalled(in);
    ok &= (in->checksum == in->pop_checksum);
    BVHPerfCastPartsRunQueueLoopsInlined(in);
    ok &= (in->checksum == in->pop_checksum);
    BVHPerfCastPartsRunLeafTests(in);
    ok &= (in->checksum == in->cast_checksum);

    for (u32 chained = 0; chained < 2; ++chained)
    {
        if (chained)
        {
            BVHPerfCastPartsRunNodeTestsChained(in);
        }
        else
        {
            BVHPerfCastPartsRunNodeTests(in);
        }

        /* out is push without each cast's pushes before its first pop */
        u32 push = 0;
        u32 n = 0;
        for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
        {
            push += in->root_pushes[k];
            for (u32 pop = in->pop_first[k]; pop < in->pop_first[k + 1]; ++pop)
            {
                for (u32 j = 0; j < in->pop_pushes[pop]; ++j)
                {
                    const union { f32 f; u32 u; } recorded = { .f = in->push[push].f };
                    const union { f32 f; u32 u; } replayed = { .f = in->out[n].f };
                    ok &= (n < in->out_count && in->push[push].u == in->out[n].u && recorded.u == replayed.u);
                    push += 1;
                    n += 1;
                }
            }
        }
        ok &= (n == in->out_count && push == in->push_count);
    }

    return ok;
}

static void BVHPerfCastPartsFree(void *args)
{
    struct BVHPerfCastPartsInput *in = args;
    const u32 ok = BVHPerfCastPartsCheck(in);
    u64 push_moves = 0;
    u64 pop_moves = 0;
    BVHPerfCastPartsQueueLoops(in, &push_moves, &pop_moves, 0);

    const f64 casts = (f64) DBVH_PERF_COUNT;
    fprintf(stdout, "\t\tcast parts: replays %s; "
        "per cast %.2f pushes, %.2f pops (%.2f nodes, %.2f leaves, %.2f behind the hit)\n",
        (ok) ? "equal the casts" : "DIFFER FROM THE CASTS",
        (f64) in->push_count / casts,
        (f64) in->pop_count / casts,
        (f64) in->node_count / casts,
        (f64) in->leaf_count / casts,
        (f64) in->break_count / casts);
    fprintf(stdout, "\t\tcast parts: longest queue %u; levels moved per push %.3f, per pop %.3f\n",
        in->queue_max,
        (f64) push_moves / (f64) in->push_count,
        (f64) pop_moves / (f64) in->pop_count);

    MQDealloc(&in->queue);
    ds_Free(in->heap.element);
    ds_Free(in->ray);
    ds_Free(in->root_pushes);
    ds_Free(in->pop_first);
    ds_Free(in->node_first);
    ds_Free(in->leaf_first);
    ds_Free(in->pop_pushes);
    ds_Free(in->push);
    ds_Free(in->node);
    ds_Free(in->leaf);
    ds_Free(in->out);
    DBVHPerfCastFree(in->q);
    ds_Free(in);
}

struct test_PerformanceSerial bvh_serial_test[] =
{
    { .id = "DBVHInsert, scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRun, .test_init = &DBVHPerfInitScene, .test_reset = &DBVHPerfReset, .test_free = &DBVHPerfFree },
    { .id = "DBVHInsert, shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRun, .test_init = &DBVHPerfInitShuffled, .test_reset = &DBVHPerfReset, .test_free = &DBVHPerfFree },
    { .id = "DBVHRemove + DBVHInsert, pool order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfMoveRun, .test_init = &DBVHPerfInitMove, .test_reset = &DBVHPerfMoveReset, .test_free = &DBVHPerfFree },
    { .id = "DBVHRemove + DBVHInsert, shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfMoveRun, .test_init = &DBVHPerfInitMoveShuffled, .test_reset = &DBVHPerfMoveReset, .test_free = &DBVHPerfFree },
    { .id = "DBVHReinsertGreedy, pool order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfReinsertRun, .test_init = &DBVHPerfInitMove, .test_reset = &DBVHPerfMoveReset, .test_free = &DBVHPerfFree },
    { .id = "DBVHReinsertGreedy, shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfReinsertRun, .test_init = &DBVHPerfInitMoveShuffled, .test_reset = &DBVHPerfMoveReset, .test_free = &DBVHPerfFree },
    { .id = "BVHQuery, inserted in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted in scene order, queries shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitSceneRandom, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted in scene order, moved", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitSceneMoved, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted shuffled, moved", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitShuffledMoved, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3Query, inserted in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Scene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3Query, inserted shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Shuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHOldQuery, inserted in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVHOld, .test_init = &DBVHPerfQueryInitDBVHOldScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHOldQuery, inserted shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVHOld, .test_init = &DBVHPerfQueryInitDBVHOldShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, nothing met", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitNothing, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3Query, nothing met", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Nothing, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHOldQuery, nothing met", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVHOld, .test_init = &DBVHPerfQueryInitDBVHOldNothing, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted in scene order, moved", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitSceneMoved, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted shuffled, moved", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitShuffledMoved, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3QueryOnGreaterBody, inserted in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Scene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3QueryOnGreaterBody, inserted shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Shuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHOldQueryOnGreaterBody, inserted in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRunDBVHOld, .test_init = &DBVHPerfQueryInitDBVHOldScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHOldQueryOnGreaterBody, inserted shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRunDBVHOld, .test_init = &DBVHPerfQueryInitDBVHOldShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted in scene order, one rebuild round", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitRebuiltScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted shuffled, one rebuild round", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitRebuiltShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted shuffled, 8 rebuild rounds", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitRebuilt8Shuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3Query, inserted in scene order, one rebuild sweep", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3RebuiltScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3Query, inserted shuffled, one rebuild sweep", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3RebuiltShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3Query, inserted in scene order, 8 rebuild sweeps", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Rebuilt8Scene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3Query, inserted shuffled, 8 rebuild sweeps", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Rebuilt8Shuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted shuffled, one rebuild round", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitRebuiltShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH3QueryOnGreaterBody, inserted shuffled, 8 rebuild sweeps", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Rebuilt8Shuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH rebuild round, after the inserts in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRebuildRun, .test_init = &DBVHPerfQueryInitScene, .test_reset = &DBVHPerfRebuildResetInserted, .test_free = &DBVHPerfRebuildFree },
    { .id = "DBVH rebuild round, after the inserts shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRebuildRun, .test_init = &DBVHPerfQueryInitShuffled, .test_reset = &DBVHPerfRebuildResetInserted, .test_free = &DBVHPerfRebuildFree },
    { .id = "DBVH rebuild round, steady", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRebuildRun, .test_init = &DBVHPerfQueryInitShuffled, .test_reset = &DBVHPerfRebuildResetMoved, .test_free = &DBVHPerfRebuildFree },
    { .id = "DBVH3 rebuild sweep, after the inserts in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRebuildRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Scene, .test_reset = &DBVHPerfRebuildResetInsertedDBVH3, .test_free = &DBVHPerfRebuildFree },
    { .id = "DBVH3 rebuild sweep, after the inserts shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRebuildRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Shuffled, .test_reset = &DBVHPerfRebuildResetInsertedDBVH3, .test_free = &DBVHPerfRebuildFree },
    { .id = "DBVH3 rebuild sweep, steady", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRebuildRunDBVH3, .test_init = &DBVHPerfQueryInitDBVH3Shuffled, .test_reset = &DBVHPerfRebuildResetMovedDBVH3, .test_free = &DBVHPerfRebuildFree },
    {
        .id = "AabbRayCastInterval, 256 boxes, one ray",
        .size = 256,
        .test = &BVHPerfIntervalRunScalar,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval, 256 boxes, one ray",
        .size = 256,
        .test = &BVHPerfIntervalRunWide,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval inlined, 256 boxes, one ray",
        .size = 256,
        .test = &BVHPerfIntervalRunScalarInlined,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval inlined, 256 boxes, one ray",
        .size = 256,
        .test = &BVHPerfIntervalRunWideInlined,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "Wide, ray broadcast once, called, 256 boxes, one ray",
        .size = 256,
        .test = &BVHPerfIntervalRunBroadcastCalled,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "Wide, ray broadcast once, inlined, 256 boxes, one ray",
        .size = 256,
        .test = &BVHPerfIntervalRunBroadcastInlined,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval, 4096 boxes, one ray",
        .size = 4096,
        .test = &BVHPerfIntervalRunScalar,
        .test_init = &BVHPerfIntervalInitL2,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval, 4096 boxes, one ray",
        .size = 4096,
        .test = &BVHPerfIntervalRunWide,
        .test_init = &BVHPerfIntervalInitL2,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval inlined, 4096 boxes, one ray",
        .size = 4096,
        .test = &BVHPerfIntervalRunScalarInlined,
        .test_init = &BVHPerfIntervalInitL2,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval inlined, 4096 boxes, one ray",
        .size = 4096,
        .test = &BVHPerfIntervalRunWideInlined,
        .test_init = &BVHPerfIntervalInitL2,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval, 262144 boxes, one ray",
        .size = 262144,
        .test = &BVHPerfIntervalRunScalar,
        .test_init = &BVHPerfIntervalInitMemory,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval, 262144 boxes, one ray",
        .size = 262144,
        .test = &BVHPerfIntervalRunWide,
        .test_init = &BVHPerfIntervalInitMemory,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval inlined, 262144 boxes, one ray",
        .size = 262144,
        .test = &BVHPerfIntervalRunScalarInlined,
        .test_init = &BVHPerfIntervalInitMemory,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval inlined, 262144 boxes, one ray",
        .size = 262144,
        .test = &BVHPerfIntervalRunWideInlined,
        .test_init = &BVHPerfIntervalInitMemory,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval, 256 boxes, 64 rays",
        .size = 256,
        .test = &BVHPerfIntervalRunScalar,
        .test_init = &BVHPerfIntervalInitRays,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval, 256 boxes, 64 rays",
        .size = 256,
        .test = &BVHPerfIntervalRunWide,
        .test_init = &BVHPerfIntervalInitRays,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval inlined, 256 boxes, 64 rays",
        .size = 256,
        .test = &BVHPerfIntervalRunScalarInlined,
        .test_init = &BVHPerfIntervalInitRays,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval inlined, 256 boxes, 64 rays",
        .size = 256,
        .test = &BVHPerfIntervalRunWideInlined,
        .test_init = &BVHPerfIntervalInitRays,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "Wide, ray broadcast once, called, 256 boxes, 64 rays",
        .size = 256,
        .test = &BVHPerfIntervalRunBroadcastCalled,
        .test_init = &BVHPerfIntervalInitRays,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "Wide, ray broadcast once, inlined, 256 boxes, 64 rays",
        .size = 256,
        .test = &BVHPerfIntervalRunBroadcastInlined,
        .test_init = &BVHPerfIntervalInitRays,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval, 256 boxes, one ray along +x",
        .size = 256,
        .test = &BVHPerfIntervalRunScalar,
        .test_init = &BVHPerfIntervalInitAxis,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval, 256 boxes, one ray along +x",
        .size = 256,
        .test = &BVHPerfIntervalRunWide,
        .test_init = &BVHPerfIntervalInitAxis,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval inlined, 256 boxes, one ray along +x",
        .size = 256,
        .test = &BVHPerfIntervalRunScalarInlined,
        .test_init = &BVHPerfIntervalInitAxis,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval inlined, 256 boxes, one ray along +x",
        .size = 256,
        .test = &BVHPerfIntervalRunWideInlined,
        .test_init = &BVHPerfIntervalInitAxis,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval, 256 boxes, one ray, again",
        .size = 256,
        .test = &BVHPerfIntervalRunScalar,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval, 256 boxes, one ray, again",
        .size = 256,
        .test = &BVHPerfIntervalRunWide,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AabbRayCastInterval inlined, 256 boxes, one ray, again",
        .size = 256,
        .test = &BVHPerfIntervalRunScalarInlined,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "AABBWideRayCastInterval inlined, 256 boxes, one ray, again",
        .size = 256,
        .test = &BVHPerfIntervalRunWideInlined,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "BVHOld ray cast, inserted in scene order",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRunDBVHOld,
        .test_init = &DBVHPerfQueryInitDBVHOldScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, inserted in scene order",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVHOld ray cast, inserted shuffled",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRunDBVHOld,
        .test_init = &DBVHPerfQueryInitDBVHOldShuffled,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, inserted shuffled",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitShuffled,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, inserted shuffled, one rebuild round",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitRebuiltShuffled,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, inserted in scene order, one rebuild round",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitRebuiltScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, inserted in scene order, 8 rebuild rounds",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitRebuilt8Scene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, inserted in scene order, rebuilt whole",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitWholeScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVHOld ray cast, inserted in scene order, again",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRunDBVHOld,
        .test_init = &DBVHPerfQueryInitDBVHOldScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, inserted in scene order, again",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVHOld ray cast, inserted in scene order, third",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRunDBVHOld,
        .test_init = &DBVHPerfQueryInitDBVHOldScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, scene order, one round + top rebuild",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitMaintainedScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, scene order, 4 rounds + top rebuilds",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitMaintained4Scene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, shuffled, one round + top rebuild",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitMaintainedShuffled,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, own children test, one round + top rebuild",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRunLocalPerCall,
        .test_init = &DBVHPerfQueryInitMaintainedScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, own children test, ray broadcast once, one round + top rebuild",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRunLocalBroadcast,
        .test_init = &DBVHPerfQueryInitMaintainedScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, own children test, one round + top rebuild, again",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRunLocalPerCall,
        .test_init = &DBVHPerfQueryInitMaintainedScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, own children test, ray broadcast once, one round + top rebuild, again",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRunLocalBroadcast,
        .test_init = &DBVHPerfQueryInitMaintainedScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "BVH ray cast, scene order, one round + top rebuild, again",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitMaintainedScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "cast parts, setup",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunSetup,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, queue, MQ",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunQueueMQ,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, queue, the heap as loops, called",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunQueueLoopsCalled,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, queue, the heap as loops, inlined",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunQueueLoopsInlined,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, node tests, indices known ahead",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunNodeTests,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, node tests, chained",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunNodeTestsChained,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, leaf tests",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunLeafTests,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, the whole cast",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitMaintainedScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfCastFree,
    },
    {
        .id = "cast parts, queue, MQ, again",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunQueueMQ,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, node tests, chained, again",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunNodeTestsChained,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
};

struct suite_Performance m_bvh_performance_suite =
{
    .id = "BVH Performance",
    .serial_test = bvh_serial_test,
    .serial_test_count = sizeof(bvh_serial_test) / sizeof(bvh_serial_test[0]),
    .parallel_test = NULL,
    .parallel_test_count = 0,
};

struct suite_Performance *bvh_performance_suite = &m_bvh_performance_suite;
