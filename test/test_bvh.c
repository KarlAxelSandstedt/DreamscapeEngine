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
inserts, removals and re-inserts, its invariants (BVHValidate), its serialization, and the mesh BVH's leaves.
*/

#define BVH_TEST_LEAF_MAX 256

struct BVHTestLeaf
{
    struct aabb box;
    u32 body;
    u32 node;       /* DBVHInsert's handle, BT_INDEX_NULL when not in the tree */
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
static u32 BVHTestQueriesAgree(struct arena *mem, const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 count, const u32 q, const u32 filter, struct ds_BitSet *dirty)
{
    ArenaPushRecord(mem);
    const struct BVHNode probe = { .bbox = leaf[q].box, .bt_child = { q, leaf[q].body } };
    const u32 q_dirty = (filter) ? ds_BitSetGet(dirty, q) : 0;
    if (filter) { ds_BitSetSet(dirty, q, 1); }
    const ds_Array(u32) set = (filter)
        ? DBVHQueryOnGreaterBody(mem, bvh, &probe, dirty, 0)
        : BVHQuery(mem, bvh, &probe.bbox, 0);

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
struct test_Output DBVHQueryTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct BVH bvh = DBVHAlloc(NULL, 16, GROWABLE);	/* small: the pool and the sets grow */
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;
    for (u32 i = 0; i < count; ++i)
    {
        leaf[i].box = BVHTestRandomBox(10.0f, (i % 8 == 0) ? 4.0f : 0.5f);
        leaf[i].body = (u32) RngU64Range(0, 63);	/* several shapes per body */
        leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, 0, &leaf[i].box);
    }
    BVHValidate(&bvh);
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
            BVHFree(&bvh);
            TEST_FAILURE;
        }
    }

    /* remove every other leaf, in a scrambled order */
    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        if (leaf[i].node != BT_INDEX_NULL)
        {
            DBVHRemove(&bvh, leaf[i].node);
            leaf[i].node = BT_INDEX_NULL;
        }
    }
    BVHValidate(&bvh);
    for (u32 q = 0; q < count; ++q)
    {
        if (!BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, q, 0, NULL) || !BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, q, 1, &dirty))
        {
            BVHFree(&bvh);
            TEST_FAILURE;
        }
    }

    /* re-insert them moved */
    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == BT_INDEX_NULL)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, 0, &leaf[i].box);
        }
    }
    BVHValidate(&bvh);
    TEST_NOT_ZERO(BTLeafCount(bvh.bt) == count);
    for (u32 q = 0; q < count; ++q)
    {
        if (!BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, q, 0, NULL))
        {
            BVHFree(&bvh);
            TEST_FAILURE;
        }
    }

    /* remove everything: an empty tree answers nothing and takes a leaf again */
    for (u32 i = 0; i < count; ++i)
    {
        DBVHRemove(&bvh, leaf[i].node);
        leaf[i].node = BT_INDEX_NULL;
    }
    TEST_NOT_ZERO(bvh.bt.root == BT_INDEX_NULL && BTLeafCount(bvh.bt) == 0);
    TEST_NOT_ZERO(BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, 0, 0, NULL));
    leaf[0].node = DBVHInsert(&bvh, leaf[0].body, 0, 0, &leaf[0].box);
    BVHValidate(&bvh);
    TEST_NOT_ZERO(BTLeafCount(bvh.bt) == 1 && BVHTestQueriesAgree(env->mem_1, &bvh, leaf, count, 0, 0, NULL));

    DBVHFlush(&bvh);
    TEST_NOT_ZERO(bvh.bt.root == BT_INDEX_NULL);
    BVHFree(&bvh);
    ds_BitSetDealloc(&dirty);

    return output;
}

#define BVH_TEST_FILTER_A   ((u32) 1 << 0)
#define BVH_TEST_FILTER_B   ((u32) 1 << 30)     /* the highest bit a leaf can hold */

/*
One pass of DBVHFilterTest. Every leaf in the tree holds its shape index, its body index and its filtered_by
(bt_child[0], bt_child[1], pool_flags). For every leaf q in the tree and each of the four filters over
BVH_TEST_FILTER_A and BVH_TEST_FILTER_B, as a set against brute force over the leaves: BVHQuery (mode 0) returns
the leaves whose box overlaps q's and whose filtered_by shares no bit with the filter; DBVHQueryOnGreaterBody
(mode 1) returns those of them its body rule allows (q's dirty bit set for the query).
*/
static u32 BVHTestFilterPass(struct arena *mem, const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 *filtered_by, const u32 count, struct ds_BitSet *dirty)
{
    const u32 filter_set[4] = { 0, BVH_TEST_FILTER_A, BVH_TEST_FILTER_B, BVH_TEST_FILTER_A | BVH_TEST_FILTER_B };
    u32 ok = 1;
    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == BT_INDEX_NULL)
        {
            continue;
        }

        const struct BVHNode *node = bvh->pool.buf + leaf[i].node;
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

        const struct BVHNode probe = { .bbox = leaf[q].box, .bt_child = { q, leaf[q].body } };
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
                set = DBVHQueryOnGreaterBody(mem, bvh, &probe, dirty, filter);
            }
            else
            {
                set = BVHQuery(mem, bvh, &probe.bbox, filter);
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
Leaf filters (DBVHInsert's filtered_by against the queries' filter): random leaves filtered by nothing, by
BVH_TEST_FILTER_A, by BVH_TEST_FILTER_B or by both, about half the shapes dirty. BVHTestFilterPass holds after the
inserts, after every other leaf is removed, after those are inserted again, moved, with their filtered_by, and on
a copy of the tree read back from its serialization; a stream with DS_FREE in a node's pool_flags is refused.
*/
struct test_Output DBVHFilterTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 filtered_by_set[4] = { 0, BVH_TEST_FILTER_A, BVH_TEST_FILTER_B, BVH_TEST_FILTER_A | BVH_TEST_FILTER_B };
    struct BVH bvh = DBVHAlloc(NULL, 16, GROWABLE);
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
        leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, filtered_by[i], &leaf[i].box);
        const u32 bit = (u32) RngU64Range(0, 1);
        ds_BitSetSet(&dirty, i, bit);
    }
    BVHValidate(&bvh);
    u32 ok = (BTLeafCount(bvh.bt) == count) && BVHTestFilterPass(env->mem_1, &bvh, leaf, filtered_by, count, &dirty);

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        if (leaf[i].node != BT_INDEX_NULL)
        {
            DBVHRemove(&bvh, leaf[i].node);
            leaf[i].node = BT_INDEX_NULL;
        }
    }
    BVHValidate(&bvh);
    ok = ok && BVHTestFilterPass(env->mem_1, &bvh, leaf, filtered_by, count, &dirty);

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == BT_INDEX_NULL)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, filtered_by[i], &leaf[i].box);
        }
    }
    BVHValidate(&bvh);
    ok = ok && (BTLeafCount(bvh.bt) == count) && BVHTestFilterPass(env->mem_1, &bvh, leaf, filtered_by, count, &dirty);

    const u64 size = BVHSerializeSize(&bvh);
    u8 *buf = ArenaPush(env->mem_1, size);
    struct SS out = SSBuffered(buf, size);
    BVHSerialize(&out, &bvh);
    struct SS in = SSBuffered(buf, size);
    struct BVH copy;
    const u32 read = BVHTryDeserialize(NULL, &in, &copy, GROWABLE);
    if (read)
    {
        BVHValidate(&copy);
        ok = ok && BVHTestFilterPass(env->mem_1, &copy, leaf, filtered_by, count, &dirty);
        BVHFree(&copy);
    }

    /* DS_FREE in a node's pool_flags fails the read: the first node's word follows the two words of the tree, the two sets, the pool's counts and free list, the node's index and its three link words */
    const u64 flags_offset = 2*sizeof(u32) + ds_BitSetSerializeSize(&bvh.leaf_set) + ds_BitSetSerializeSize(&bvh.internal_set) + 3*sizeof(u32) + (u64) (bvh.pool.count_max - bvh.pool.count)*sizeof(u32) + sizeof(u32) + 3*sizeof(u32);
    buf[flags_offset + 3] |= 0x80;
    struct SS bad = SSBuffered(buf, size);
    struct BVH none;
    const u32 rejected = !BVHTryDeserialize(NULL, &bad, &none, GROWABLE) && bad.bit_index == 0;

    BVHFree(&bvh);
    ds_BitSetDealloc(&dirty);
    TEST_TRUE(ok && read && rejected);

    return output;
}

/* A serialized dynamic BVH deserializes to a tree with the same shape, boxes and query answers */
struct test_Output DBVHSerializeTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct BVH bvh = DBVHAlloc(NULL, 64, GROWABLE);
    struct BVHTestLeaf leaf[64];
    const u32 count = 64;
    for (u32 i = 0; i < count; ++i)
    {
        leaf[i].box = BVHTestRandomBox(5.0f, 1.0f);
        leaf[i].body = i / 2;
        leaf[i].node = DBVHInsert(&bvh, leaf[i].body, i, 0, &leaf[i].box);
    }
    struct ds_BitSet dirty = ds_BitSetAlloc(NULL, count, 0, NOT_GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        ds_BitSetSet(&dirty, i, (u32) RngU64Range(0, 1));
    }

    const u64 size = BVHSerializeSize(&bvh);
    u8 *buf = ArenaPush(env->mem_1, size);
    struct SS out = SSBuffered(buf, size);
    BVHSerialize(&out, &bvh);
    TEST_NOT_ZERO(out.bit_index == 8*size);

    struct SS in = SSBuffered(buf, size);
    struct BVH copy;
    TEST_NOT_ZERO(BVHTryDeserialize(NULL, &in, &copy, GROWABLE));
    TEST_NOT_ZERO(in.bit_index == 8*size);
    BVHValidate(&copy);
    TEST_NOT_ZERO(copy.bt.root == bvh.bt.root && copy.bt.count == bvh.bt.count);
    for (u32 i = 0; i < count; ++i)
    {
        const struct BVHNode *a = (const struct BVHNode *) bvh.pool.buf + leaf[i].node;
        const struct BVHNode *b = (const struct BVHNode *) copy.pool.buf + leaf[i].node;
        TEST_NOT_ZERO(a->bt_parent == b->bt_parent && a->bt_child[0] == b->bt_child[0] && a->bt_child[1] == b->bt_child[1]);
        TEST_NOT_ZERO(a->bbox.min.x == b->bbox.min.x && a->bbox.min.y == b->bbox.min.y && a->bbox.min.z == b->bbox.min.z);
        TEST_NOT_ZERO(a->bbox.max.x == b->bbox.max.x && a->bbox.max.y == b->bbox.max.y && a->bbox.max.z == b->bbox.max.z);
        TEST_NOT_ZERO(ds_BitSetGet(&copy.leaf_set, leaf[i].node) == ds_BitSetGet(&bvh.leaf_set, leaf[i].node));
    }
    for (u32 q = 0; q < count; ++q)
    {
        if (!BVHTestQueriesAgree(env->mem_1, &copy, leaf, count, q, 1, &dirty))
        {
            BVHFree(&copy);
            BVHFree(&bvh);
            TEST_FAILURE;
        }
    }

    /* the copy keeps working: a removal and an insert */
    DBVHRemove(&copy, leaf[3].node);
    leaf[3].node = BT_INDEX_NULL;
    BVHValidate(&copy);
    TEST_NOT_ZERO(BVHTestQueriesAgree(env->mem_1, &copy, leaf, count, 5, 0, NULL));
    leaf[3].node = DBVHInsert(&copy, leaf[3].body, 3, 0, &leaf[3].box);
    BVHValidate(&copy);

    /* a truncated stream fails and leaves nothing behind */
    struct SS truncated = SSBuffered(buf, size / 2);
    struct BVH none;
    TEST_NOT_ZERO(!BVHTryDeserialize(NULL, &truncated, &none, GROWABLE));
    TEST_NOT_ZERO(none.bt.root == BT_INDEX_NULL && truncated.bit_index == 0);

    BVHFree(&copy);
    BVHFree(&bvh);
    ds_BitSetDealloc(&dirty);
    return output;
}

/*
The mesh BVH's leaves partition the triangle order [0, tri_count), each leaf's box contains its triangles, every
triangle index appears once in leaf_tri, the depth is the deepest leaf's, and BVHValidate holds. An empty mesh gives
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
        BVHValidate(&mesh.bvh);

        u8 *seen = ArenaPush(env->mem_1, tri_count);
        for (u32 i = 0; i < tri_count; ++i) { seen[i] = 0; }
        u32 covered = 0;
        u32 depth_max = 0;
        const struct BVHNode *node = mesh.bvh.pool.buf;
        BTI it;
        BTDFInit(it, mesh.bvh.pool.buf, mesh.bvh.bt.root);
        do
        {
            const struct BVHNode *n = node + it.at;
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
        TEST_NOT_ZERO(BVHCost(&mesh.bvh) > 0.0f);
        ArenaPopRecord(env->mem_1);
    }

    struct mesh none = { 0 };
    MeshConstruct(env->mem_1, &none, 8);
    TEST_NOT_ZERO(none.leaf_tri == NULL && none.bvh.bt.count == 0 && none.bvh.bt.root == BT_INDEX_NULL);
    BVHValidate(&none.bvh);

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
        const struct BVHNode *node = mesh.bvh.pool.buf;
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
                const struct BVHNode *n = node + it.at;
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
static u32 DBVHWideTestRootEmpty(const struct DBVHWide *bvh)
{
    if (bvh->node.shared.a_count_max == 0)
    {
        return 0;
    }

    const struct DBVHWideNode *root = bvh->node.buf + DBVH_WIDE_ROOT;
    u32 ok = root->parent == U32_MAX && root->count == 0 && root->flags == 0;
    for (u32 s = 0; s < 4; ++s)
    {
        const struct aabb box = AABBWideGet(&root->box, s);
        ok = ok && root->child[s] == U32_MAX && box.min.x == F32_INFINITY && box.max.x == -F32_INFINITY;
    }

    return ok;
}

/*
DBVHWideAlloc, DBVHWideFlush, DBVHWideFree, on the heap (the leaf pool grows) and on an arena: a new tree holds an
empty root, a flush leaves one empty root again, a free leaves no buffer behind.
*/
struct test_Output DBVHWideAllocTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 fill[2] = { 40, 12 };
    u32 ok = 1;
    for (u32 pass = 0; pass < 2; ++pass)
    {
        ArenaPushRecord(env->mem_1);
        struct DBVHWide bvh;
        if (pass == 0)
        {
            bvh = DBVHWideAlloc(NULL, 16, 64, g_config->thread_count, GROWABLE);
        }
        else
        {
            bvh = DBVHWideAlloc(env->mem_1, 16, 16, g_config->thread_count, NOT_GROWABLE);
        }
        ok = ok && bvh.leaf.count == 0 && bvh.node.shared.a_count_max == 1 && DBVHWideTestRootEmpty(&bvh);

        for (u32 i = 0; i < fill[pass]; ++i)
        {
            ds_PoolAdd(bvh.leaf);
            ds_TPoolAdd(bvh.node);
        }
        bvh.node.buf[DBVH_WIDE_ROOT].count = fill[pass];
        bvh.node.buf[DBVH_WIDE_ROOT].flags = DBVH_WIDE_SLOTS_ALLOCATED;
        ok = ok && bvh.leaf.count == fill[pass] && bvh.node.shared.a_count_max == fill[pass] + 1;

        DBVHWideFlush(&bvh);
        ok = ok && DBVHWideTestRootEmpty(&bvh);
        ok = ok && bvh.leaf.count == 0 && bvh.leaf.count_max == 0 && bvh.node.shared.a_count_max == 1;

        DBVHWideFree(&bvh);
        ok = ok && bvh.leaf.buf == NULL && bvh.node.buf == NULL;
        ArenaPopRecord(env->mem_1);
    }
    TEST_TRUE(ok);

    return output;
}

/*
leaf[i].node, i < count, is DBVHWideInsert's index for shape i of body leaf[i].body, or U32_MAX while the shape is
not in the tree. 1 if the pool holds as many leaves as are in the tree, every leaf holds what it was inserted
with, and from a leaf's node up to the root every node holds the leaf's box inside the slot the walk came
through. An empty tree is one empty root. The structure itself is DBVHWideValidate's to check.
*/
static u32 DBVHWideTestTreeHolds(const struct DBVHWide *bvh, const struct BVHTestLeaf *leaf, const u32 count)
{
    u32 present = 0;
    for (u32 i = 0; i < count; ++i)
    {
        present += leaf[i].node != U32_MAX;
    }

    if (present == 0)
    {
        return bvh->leaf.count == 0 && DBVHWideTestRootEmpty(bvh);
    }

    if (bvh->leaf.count != present || bvh->node.shared.a_count_max == 0)
    {
        fprintf(stderr, "wide tree: %u leaves, expected %u; %u node slots used\n", bvh->leaf.count, present, bvh->node.shared.a_count_max);
        return 0;
    }

    const struct DBVHWideNode *nodes = bvh->node.buf;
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

        const struct DBVHWideLeaf *l = bvh->leaf.buf + leaf[i].node;
        const u32 same_box = AabbContains(&l->bbox, &leaf[i].box) && AabbContains(&leaf[i].box, &l->bbox);
        const u32 same_ids = l->pool_flags == leaf[i].body && l->shape == i;
        const u32 same_filter = l->category == DBVH3TestCategory(i) && l->group == DBVH3TestGroup(i);
        if (!same_box || !same_ids || !same_filter)
        {
            fprintf(stderr, "wide tree: leaf %u does not hold what it was inserted with\n", i);
            ok = 0;
            continue;
        }

        u32 below = DBVH_WIDE_LEAF | leaf[i].node;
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

        if (at != U32_MAX || below != DBVH_WIDE_ROOT)
        {
            fprintf(stderr, "wide tree: leaf %u: the walk to the root stops at node %u\n", i, below);
            ok = 0;
        }
    }

    return ok;
}

/*
DBVHWideInsert of BVH_TEST_LEAF_MAX leaves, DBVHWideValidate and DBVHWideTestTreeHolds after every insert: boxes
scattered, crowded, and all the same box (every growth ties: a deep chain); on the heap (the pools grow from 4
slots) and on an arena. The first four leaves take the root's slots in order.
*/
struct test_Output DBVHWideInsertTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    ds_StaticAssert(sizeof(struct DBVHWideNode) == 2*DS_CACHE_LINE, "a node is two cache lines");
    const u32 count = BVH_TEST_LEAF_MAX;
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 pass = 0; pass < 3*2*4; ++pass)
    {
        const u32 boxes = pass % 3;
        ArenaPushRecord(env->mem_1);
        struct DBVHWide bvh;
        if ((pass / 3) % 2 == 0)
        {
            bvh = DBVHWideAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        }
        else
        {
            bvh = DBVHWideAlloc(env->mem_1, count, count, g_config->thread_count, NOT_GROWABLE);
        }

        for (u32 i = 0; i < count; ++i)
        {
            leaf[i].node = U32_MAX;
        }
        DBVHWideValidate(&bvh);
        ok = ok && DBVHWideTestTreeHolds(&bvh, leaf, count);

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
            leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
            DBVHWideValidate(&bvh);
            ok = ok && DBVHWideTestTreeHolds(&bvh, leaf, count);
            if (i < 4)
            {
                ok = ok && bvh.node.shared.a_count_max == 1 && bvh.node.buf[DBVH_WIDE_ROOT].child[i] == (DBVH_WIDE_LEAF | leaf[i].node);
            }
        }

        DBVHWideFree(&bvh);
        ArenaPopRecord(env->mem_1);
    }
    TEST_TRUE(ok);

    return output;
}

/*
DBVHWideInsert and DBVHWideRemove, DBVHWideValidate and DBVHWideTestTreeHolds after every call:
    1. every leaf goes in;
    2. every third leaf goes out and comes back with a new box;
    3. 2000 random steps: a leaf in the tree goes out, a leaf outside comes back with a new box;
    4. every leaf goes out, in an order unlike the one they came in: one empty root is left.
Boxes scattered, crowded, or all the same box; on the heap (the pools grow from 4 slots) and on an arena.
*/
struct test_Output DBVHWideInsertRemoveTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 pass = 0; pass < 3*2*2; ++pass)
    {
        const u32 boxes = pass % 3;
        ArenaPushRecord(env->mem_1);
        struct DBVHWide bvh;
        if ((pass / 3) % 2 == 0)
        {
            bvh = DBVHWideAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        }
        else
        {
            bvh = DBVHWideAlloc(env->mem_1, count, count, g_config->thread_count, NOT_GROWABLE);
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

                leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
            }
            else
            {
                DBVHWideRemove(&bvh, leaf[i].node);
                leaf[i].node = U32_MAX;
                out += 1;
            }

            DBVHWideValidate(&bvh);
            ok = ok && DBVHWideTestTreeHolds(&bvh, leaf, count);
        }

        ok = ok && bvh.leaf.count == 0 && DBVHWideTestRootEmpty(&bvh) && out >= count + third;
        DBVHWideFree(&bvh);
        ArenaPopRecord(env->mem_1);
    }
    TEST_TRUE(ok);

    return output;
}

/*
DBVHWideReinsertGreedy, DBVHWideValidate and DBVHWideTestTreeHolds after every call; the leaf keeps its index.
    1. one to four leaves: every leaf is held by the root and keeps its slot;
    2. BVH_TEST_LEAF_MAX leaves, 6000 steps: a leaf nudged (a short step), a leaf thrown (a new box anywhere), a
       leaf taken out, or one put back. Boxes scattered, crowded, or all the same box.
*/
struct test_Output DBVHWideReinsertGreedyTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 count = 1; count <= 4; ++count)
    {
        struct DBVHWide bvh = DBVHWideAlloc(NULL, 4, 4, g_config->thread_count, GROWABLE);
        for (u32 i = 0; i < count; ++i)
        {
            leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
            leaf[i].body = (u32) RngU64Range(0, 63);
            leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        }

        for (u32 step = 0; step < 200 && ok; ++step)
        {
            const u32 i = (u32) RngU64Range(0, count - 1);
            const u32 word = DBVH_WIDE_LEAF | leaf[i].node;
            u32 slot = 0;
            while (slot < 4 && bvh.node.buf[DBVH_WIDE_ROOT].child[slot] != word)
            {
                slot += 1;
            }

            leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
            DBVHWideReinsertGreedy(&bvh, leaf[i].node, &leaf[i].box);
            DBVHWideValidate(&bvh);
            ok = ok && DBVHWideTestTreeHolds(&bvh, leaf, count);
            ok = ok && slot < 4 && bvh.node.buf[DBVH_WIDE_ROOT].child[slot] == word && bvh.node.shared.a_count_max == 1;
        }

        DBVHWideFree(&bvh);
    }
    TEST_TRUE(ok);

    const u32 count = BVH_TEST_LEAF_MAX;
    u64 moves = 0;
    for (u32 pass = 0; pass < 3*2; ++pass)
    {
        const u32 boxes = pass % 3;
        struct DBVHWide bvh = DBVHWideAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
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
            leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        }
        DBVHWideValidate(&bvh);

        for (u32 step = 0; step < 6000 && ok; ++step)
        {
            const u32 i = (u32) RngU64Range(0, count - 1);
            const u32 kind = (u32) RngU64Range(0, 9);
            if (leaf[i].node == U32_MAX)
            {
                leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
                leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
            }
            else if (kind == 0)
            {
                DBVHWideRemove(&bvh, leaf[i].node);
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

                DBVHWideReinsertGreedy(&bvh, leaf[i].node, &box);
                leaf[i].box = box;
                moves += 1;
            }

            DBVHWideValidate(&bvh);
            ok = ok && DBVHWideTestTreeHolds(&bvh, leaf, count);
        }

        DBVHWideFree(&bvh);
    }
    TEST_TRUE(ok);
    fprintf(stdout, "\tDBVHWideReinsertGreedyTest: %llu re-inserts\n", (unsigned long long) moves);

    return output;
}

/*
DBVHWideQuery with box, filter and group against brute force over the leaves, as a set; found[i] is set for every
shape i returned. Shape i, in the tree iff leaf[i].node != U32_MAX, has category[i] and DBVH3TestGroup(i). It is
expected iff its box overlaps box (touching included) and it passes the leaf rule (the same non-zero group: only
a positive one; otherwise a category sharing no bit with the filter).
*/
static u32 DBVHWideTestQueryAgrees(struct arena *mem, u8 found[BVH_TEST_LEAF_MAX], const struct DBVHWide *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 count, const struct aabb *box, const u32 filter, const i32 group)
{
    u32 ok = 1;
    memset(found, 0, BVH_TEST_LEAF_MAX);
    ArenaPushRecord(mem);
    const ds_Array(u32) set = DBVHWideQuery(mem, bvh, box, filter, group, 0, NULL, 0);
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

/* DBVHWideTestQueryAgrees for every leaf in the tree, with its box and group, and each of the four filters */
static u32 DBVHWideTestQueryPass(struct arena *mem, const struct DBVHWide *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 count)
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
            const u32 agrees = DBVHWideTestQueryAgrees(mem, found, bvh, leaf, category, count, &leaf[q].box, filter_set[k], DBVH3TestGroup(q));
            ok = ok && agrees;
        }
    }

    return ok;
}

/*
DBVHWideQuery against brute force: random leaves of no category, A, B or both and of groups -2 to 2.
    1. the empty tree returns nothing;
    2. DBVHWideTestQueryPass holds after the inserts, after every leaf got a new box by DBVHWideReinsertGreedy,
       after every other leaf is removed, and after those are inserted again, moved;
    3. a box that only touches a leaf's box on one face returns that leaf.
*/
struct test_Output DBVHWideQueryTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    struct DBVHWide bvh = DBVHWideAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 category[BVH_TEST_LEAF_MAX];
    u8 found[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;

    const struct aabb everything = { .min = V3(-100.0f, -100.0f, -100.0f), .max = V3(100.0f, 100.0f, 100.0f) };
    ArenaPushRecord(env->mem_1);
    const ds_Array(u32) none = DBVHWideQuery(env->mem_1, &bvh, &everything, 0, 0, 0, NULL, 0);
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
        leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
    }
    DBVHWideValidate(&bvh);
    ok = ok && DBVHWideTestQueryPass(env->mem_1, &bvh, leaf, category, count);

    u64 everything_count = 0;
    ok = ok && DBVHWideTestQueryAgrees(env->mem_1, found, &bvh, leaf, category, count, &everything, 0, 0);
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
        ok = ok && DBVHWideTestQueryAgrees(env->mem_1, found, &bvh, leaf, category, count, &touching, 0, 0);
        ok = ok && found[q];
    }

    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        DBVHWideReinsertGreedy(&bvh, leaf[i].node, &leaf[i].box);
    }
    DBVHWideValidate(&bvh);
    ok = ok && DBVHWideTestQueryPass(env->mem_1, &bvh, leaf, category, count);

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        DBVHWideRemove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
    }
    DBVHWideValidate(&bvh);
    ok = ok && DBVHWideTestQueryPass(env->mem_1, &bvh, leaf, category, count);

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        }
    }
    DBVHWideValidate(&bvh);
    ok = ok && DBVHWideTestQueryPass(env->mem_1, &bvh, leaf, category, count);

    DBVHWideFree(&bvh);
    TEST_TRUE(ok);

    return output;
}

/*
DBVHWideQuery with filter_on_canonical_body_ordering for the leaf of shape q (its box, group and body) with
filter against brute force over the leaves, as a set: the shapes it returns without the boolean
(DBVHWideTestQueryAgrees) that are of a greater body than q's, or of another body and not dirty.
*/
static u32 DBVHWideTestGreaterBodyAgrees(struct arena *mem, const struct DBVHWide *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 count, const u32 q, const struct ds_BitSet *dirty, const u32 filter)
{
    u8 found[BVH_TEST_LEAF_MAX] = { 0 };
    u32 ok = 1;
    ArenaPushRecord(mem);
    const struct DBVHWideLeaf *probe = bvh->leaf.buf + leaf[q].node;
    const ds_Array(u32) set = DBVHWideQuery(mem, bvh, &probe->bbox, filter, probe->group, probe->pool_flags, dirty, 1);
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

/* DBVHWideTestGreaterBodyAgrees for every leaf in the tree and each of the four filters */
static u32 DBVHWideTestGreaterBodyPass(struct arena *mem, const struct DBVHWide *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 count, const struct ds_BitSet *dirty)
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
            const u32 agrees = DBVHWideTestGreaterBodyAgrees(mem, bvh, leaf, category, count, q, dirty, filter_set[k]);
            ok = ok && agrees;
        }
    }

    return ok;
}

/*
DBVHWideQuery with filter_on_canonical_body_ordering against brute force: random leaves of 64 bodies, of no
category, A, B or both and of groups -2 to 2, about half the shapes dirty. DBVHWideTestGreaterBodyPass holds
after the inserts, after every leaf got a new box by DBVHWideReinsertGreedy, after every other leaf is removed,
after those are inserted again, moved, and then with every shape dirty and with none.
*/
struct test_Output DBVHWideQueryOnGreaterBodyTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, DBVH3_TEST_CATEGORY_A, DBVH3_TEST_CATEGORY_B, DBVH3_TEST_CATEGORY_A | DBVH3_TEST_CATEGORY_B };
    struct DBVHWide bvh = DBVHWideAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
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
        leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        const u32 bit = (u32) RngU64Range(0, 1);
        ds_BitSetSet(&dirty, i, bit);
    }
    DBVHWideValidate(&bvh);
    u32 ok = DBVHWideTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        DBVHWideReinsertGreedy(&bvh, leaf[i].node, &leaf[i].box);
    }
    DBVHWideValidate(&bvh);
    ok = ok && DBVHWideTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        DBVHWideRemove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
    }
    DBVHWideValidate(&bvh);
    ok = ok && DBVHWideTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, category[i], DBVH3TestGroup(i), &leaf[i].box);
        }
    }
    DBVHWideValidate(&bvh);
    ok = ok && DBVHWideTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    ds_BitSetClear(&dirty, 1);
    ok = ok && DBVHWideTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    ds_BitSetClear(&dirty, 0);
    ok = ok && DBVHWideTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, count, &dirty);

    ds_BitSetDealloc(&dirty);
    DBVHWideFree(&bvh);
    TEST_TRUE(ok);

    return output;
}

/*
The subtrees below node at (at depth), slot 0's first, appended to subtree[count ...]; returns the new count. A
subtree is a node that holds at most subtree_limit leaves under nodes that hold more, or any node 32 levels
deep; at itself if it is one. deepest: the deepest subtree's depth.
*/
static u32 DBVHWideTestSubtrees(u32 *subtree, u32 *deepest, const struct DBVHWide *bvh, const u32 subtree_limit, const u32 at, const u32 depth, u32 count)
{
    const struct DBVHWideNode *node = bvh->node.buf + at;
    if (node->count <= subtree_limit || depth == 32)
    {
        *deepest = U32Max(*deepest, depth);
        subtree[count] = at;

        return count + 1;
    }

    for (u32 s = 0; s < 4; ++s)
    {
        if (!(node->child[s] & DBVH_WIDE_LEAF))
        {
            count = DBVHWideTestSubtrees(subtree, deepest, bvh, subtree_limit, node->child[s], depth + 1, count);
        }
    }

    return count;
}

/*
DBVHWideSubtreesOnWalk with a leaf budget of 1, calls times: every call returns one subtree, the one after the
subtree of the call before, in DBVHWideTestSubtrees's order, the first after the last; the first call's may be
any of them.
*/
static u32 DBVHWideTestWalk(struct arena *mem, struct DBVHWideWalk *walk, const struct DBVHWide *bvh, const u32 subtree_limit, const u32 calls)
{
    u32 subtree[2*BVH_TEST_LEAF_MAX];
    u32 deepest = 0;
    const u32 subtree_count = DBVHWideTestSubtrees(subtree, &deepest, bvh, subtree_limit, DBVH_WIDE_ROOT, 0, 0);
    u32 expected = U32_MAX;
    u32 ok = 1;
    for (u32 call = 0; ok && call < calls; ++call)
    {
        ArenaPushRecord(mem);
        const ds_Array(u32) set = DBVHWideSubtreesOnWalk(mem, walk, bvh, subtree_limit, 1);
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

        if (ok && (expected == U32_MAX || subtree[expected] != set.buf[0]))
        {
            fprintf(stderr, "walk call %u: node %u returned, expected subtree number %u of %u\n", call, set.buf[0], expected, subtree_count);
            ok = 0;
        }

        expected = (expected + 1) % subtree_count;
        ArenaPopRecord(mem);
    }

    return ok;
}

/* 1 if set holds subtree[first], subtree[first + 1], ..., count of them, the first after the last of subtree_count */
static u32 DBVHWideTestWalkSetIs(const ds_Array(u32) set, const u32 *subtree, const u32 subtree_count, const u32 first, const u32 count)
{
    u32 ok = (set.length == count);
    for (u32 i = 0; ok && i < count; ++i)
    {
        ok = (set.buf[i] == subtree[(first + i) % subtree_count]);
    }

    return ok;
}

/*
DBVHWideSubtreesOnWalk:
    1. a subtree_limit under 4 returns nothing; the empty tree and a tree at or under the limit return the
       root alone and leave the walk as it is;
    2. random leaves, subtree_limit 8: two rounds of calls with a budget of 1 return every subtree twice, one
       a call, in order (DBVHWideTestWalk);
    3. the budget: a new walk with a budget of 100 leaves returns the subtrees from the first up to the one
       with which their leaves reach 100;
    4. no subtree twice: a new walk with a budget of every leaf returns every subtree once, and so does the
       call after it;
    5. a walk stopped in the middle of a round, then half of the leaves removed and inserted again elsewhere:
       the walk goes on through the new tree's subtrees in order;
    6. nested boxes, subtree_limit 4: a tree 84 levels deep with two subtrees under the root; the node 32
       levels deep, which holds more than the limit, is returned as a subtree.
*/
struct test_Output DBVHWideSubtreesOnWalkTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 subtree[2*BVH_TEST_LEAF_MAX];
    u32 deepest = 0;
    struct DBVHWideWalk walk = { 0 };
    u32 ok = 1;

    struct DBVHWide bvh = DBVHWideAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < 4; ++i)
    {
        ArenaPushRecord(env->mem_1);
        const ds_Array(u32) none = DBVHWideSubtreesOnWalk(env->mem_1, &walk, &bvh, 3, 100);
        const ds_Array(u32) root = DBVHWideSubtreesOnWalk(env->mem_1, &walk, &bvh, 8, 100);
        if (none.length != 0 || root.length != 1 || root.buf[0] != DBVH_WIDE_ROOT || walk.path != 0 || walk.depth != 0 || walk.next != DBVH_WIDE_DOWN_0)
        {
            fprintf(stderr, "walk on a tree of %u leaves: %u subtrees under a limit of 3, %u under a limit of 8, expected 0 and the root\n", i, (u32) none.length, (u32) root.length);
            ok = 0;
        }
        ArenaPopRecord(env->mem_1);

        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].node = DBVHWideInsert(&bvh, i, i, 0, 0, &leaf[i].box);
    }

    for (u32 i = 4; i < count; ++i)
    {
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].node = DBVHWideInsert(&bvh, i, i, 0, 0, &leaf[i].box);
    }
    DBVHWideValidate(&bvh);
    const u32 subtree_count = DBVHWideTestSubtrees(subtree, &deepest, &bvh, 8, DBVH_WIDE_ROOT, 0, 0);
    ok = ok && DBVHWideTestWalk(env->mem_1, &walk, &bvh, 8, 2*subtree_count);

    u32 reached = 0;
    u32 leaves = 0;
    while (leaves < 100)
    {
        leaves += bvh.node.buf[subtree[reached]].count;
        reached += 1;
    }

    ArenaPushRecord(env->mem_1);
    struct DBVHWideWalk fresh = { 0 };
    const ds_Array(u32) hundred = DBVHWideSubtreesOnWalk(env->mem_1, &fresh, &bvh, 8, 100);
    if (!DBVHWideTestWalkSetIs(hundred, subtree, subtree_count, 0, reached))
    {
        fprintf(stderr, "walk with a budget of 100 leaves: %u subtrees returned, expected the first %u (%u leaves)\n", (u32) hundred.length, reached, leaves);
        ok = 0;
    }
    ArenaPopRecord(env->mem_1);

    fresh = (struct DBVHWideWalk) { 0 };
    for (u32 round = 0; round < 2; ++round)
    {
        ArenaPushRecord(env->mem_1);
        const ds_Array(u32) all = DBVHWideSubtreesOnWalk(env->mem_1, &fresh, &bvh, 8, count);
        if (!DBVHWideTestWalkSetIs(all, subtree, subtree_count, 0, subtree_count))
        {
            fprintf(stderr, "walk with a budget of every leaf, call %u: %u subtrees returned, expected every one of %u once\n", round, (u32) all.length, subtree_count);
            ok = 0;
        }
        ArenaPopRecord(env->mem_1);
    }

    for (u32 round = 0; round < 8; ++round)
    {
        ArenaPushRecord(env->mem_1);
        DBVHWideSubtreesOnWalk(env->mem_1, &walk, &bvh, 8, 5 + 9*round);
        ArenaPopRecord(env->mem_1);
        for (u32 k = round % 2; k < count; k += 2)
        {
            DBVHWideRemove(&bvh, leaf[k].node);
        }

        for (u32 k = round % 2; k < count; k += 2)
        {
            leaf[k].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[k].node = DBVHWideInsert(&bvh, k, k, 0, 0, &leaf[k].box);
        }
        DBVHWideValidate(&bvh);
        ok = ok && DBVHWideTestWalk(env->mem_1, &walk, &bvh, 8, 2*count);
    }
    DBVHWideFree(&bvh);

    /*
    Box 0 and three small far boxes fill the root; 250 boxes, each inside the one before, then go down slot 0,
    three to a node; a second box beside two of the far ones makes two nodes of two leaves under the root.
    */
    struct DBVHWide deep = DBVHWideAlloc(NULL, 16, 2*BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    const v3 far_center[3] = { V3(1000.0f, 0.0f, 0.0f), V3(0.0f, 1000.0f, 0.0f), V3(0.0f, 0.0f, 1000.0f) };
    u32 shape = 0;
    for (u32 i = 0; i < 251; ++i)
    {
        const f32 half = 100.0f - 0.25f * (f32) i;
        const struct aabb box = { .min = V3(-half, -half, -half), .max = V3(half, half, half) };
        DBVHWideInsert(&deep, shape, shape, 0, 0, &box);
        shape += 1;
        for (u32 k = 0; i == 0 && k < 3; ++k)
        {
            const struct aabb small = { .min = V3Sub(far_center[k], V3(0.1f, 0.1f, 0.1f)), .max = V3Add(far_center[k], V3(0.1f, 0.1f, 0.1f)) };
            DBVHWideInsert(&deep, shape, shape, 0, 0, &small);
            shape += 1;
        }
    }

    for (u32 k = 0; k < 2; ++k)
    {
        const struct aabb beside = { .min = V3Add(far_center[k], V3(0.4f, 0.4f, 0.4f)), .max = V3Add(far_center[k], V3(0.6f, 0.6f, 0.6f)) };
        DBVHWideInsert(&deep, shape, shape, 0, 0, &beside);
        shape += 1;
    }
    DBVHWideValidate(&deep);

    deepest = 0;
    const u32 deep_count = DBVHWideTestSubtrees(subtree, &deepest, &deep, 4, DBVH_WIDE_ROOT, 0, 0);
    if (deep_count != 3 || deepest != 32 || deep.node.buf[subtree[0]].count <= 4)
    {
        fprintf(stderr, "walk: the nested tree has %u subtrees, the deepest at level %u, expected 3 and 32 (a node above the limit)\n", deep_count, deepest);
        ok = 0;
    }

    walk = (struct DBVHWideWalk) { 0 };
    ok = ok && DBVHWideTestWalk(env->mem_1, &walk, &deep, 4, 9);
    DBVHWideFree(&deep);

    TEST_TRUE(ok);

    return output;
}

/*
DBVHWideSubtreeRebuild on the subtrees DBVHWideSubtreesOnWalk returns, DBVHWideValidate and DBVHWideTestTreeHolds
after every rebuild: boxes scattered, crowded, and all the same box (every bin's leaves fall in one sub-bin);
subtree limits of 4, 16, 64 and every leaf (the root alone is rebuilt); two rounds, the second over the tree the
first one made. Then every leaf but three is removed and the root is rebuilt: its three leaves take slots 0 to 2.
*/
struct test_Output DBVHWideSubtreeRebuildTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    const u32 limit[4] = { 4, 16, 64, BVH_TEST_LEAF_MAX };
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 pass = 0; pass < 3*4; ++pass)
    {
        const u32 boxes = pass % 3;
        struct DBVHWide bvh = DBVHWideAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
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
            leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        }

        struct DBVHWideWalk walk = { 0 };
        for (u32 round = 0; round < 2; ++round)
        {
            ArenaPushRecord(env->mem_1);
            const ds_Array(u32) subtrees = DBVHWideSubtreesOnWalk(env->mem_1, &walk, &bvh, limit[pass / 3], count);
            if (subtrees.length == 0)
            {
                fprintf(stderr, "rebuild: pass %u, round %u: the walk returned no subtree\n", pass, round);
                ok = 0;
            }

            for (u32 s = 0; s < subtrees.length; ++s)
            {
                DBVHWideSubtreeRebuild(env->mem_1, &bvh, subtrees.buf[s]);
                DBVHWideValidate(&bvh);
                ok = ok && DBVHWideTestTreeHolds(&bvh, leaf, count);
            }
            ArenaPopRecord(env->mem_1);
        }

        for (u32 i = 3; i < count; ++i)
        {
            DBVHWideRemove(&bvh, leaf[i].node);
            leaf[i].node = U32_MAX;
        }

        DBVHWideSubtreeRebuild(env->mem_1, &bvh, DBVH_WIDE_ROOT);
        DBVHWideValidate(&bvh);
        ok = ok && DBVHWideTestTreeHolds(&bvh, leaf, count);
        const struct DBVHWideNode *root = bvh.node.buf + DBVH_WIDE_ROOT;
        if (root->count != 3 || (root->flags & DBVH_WIDE_SLOTS_ALLOCATED) != 0x7)
        {
            const u32 slots = root->flags & DBVH_WIDE_SLOTS_ALLOCATED;
            fprintf(stderr, "rebuild: pass %u: a root of three leaves holds %u leaves in slots %x\n", pass, root->count, slots);
            ok = 0;
        }

        DBVHWideFree(&bvh);
    }
    TEST_TRUE(ok);

    return output;
}

/*
The line below node at, slot 0's first, appended to line[count ...]; returns the new count. The line holds every
child, leaf or node, of at most subtree_limit leaves whose node holds more. free[*free_count ...]: the nodes
that hold more, below at and at itself unless it is the root, a node after the nodes below it.
*/
static u32 DBVHWideTestLine(u32 *line, u32 *free, u32 *free_count, const struct DBVHWide *bvh, const u32 subtree_limit, const u32 at, u32 count)
{
    const struct DBVHWideNode *node = bvh->node.buf + at;
    for (u32 s = 0; s < 4; ++s)
    {
        const u32 child = node->child[s];
        if (child == U32_MAX)
        {
            continue;
        }

        if (!(child & DBVH_WIDE_LEAF) && bvh->node.buf[child].count > subtree_limit)
        {
            count = DBVHWideTestLine(line, free, free_count, bvh, subtree_limit, child, count);
            continue;
        }

        line[count] = child;
        count += 1;
    }

    if (at != DBVH_WIDE_ROOT)
    {
        free[*free_count] = at;
        *free_count += 1;
    }

    return count;
}

/*
1 if DBVHWideSubtreeLine returns DBVHWideTestLine's entries and free nodes in its order (nothing for a root of
at most subtree_limit leaves), every entry of at most subtree_limit leaves in a node that holds more, and the
entries' leaves add up to the tree's. deepest: the deepest entry's depth, if deeper.
*/
static u32 DBVHWideTestLineIs(struct arena *mem, u32 *deepest, const struct DBVHWide *bvh, const u32 subtree_limit)
{
    u32 expected[2*BVH_TEST_LEAF_MAX];
    u32 expected_free[2*BVH_TEST_LEAF_MAX];
    const struct DBVHWideNode *nodes = bvh->node.buf;
    const u32 leaf_count = nodes[DBVH_WIDE_ROOT].count;
    u32 expected_count = 0;
    u32 expected_free_count = 0;
    if (leaf_count > subtree_limit)
    {
        expected_count = DBVHWideTestLine(expected, expected_free, &expected_free_count, bvh, subtree_limit, DBVH_WIDE_ROOT, 0);
    }

    ArenaPushRecord(mem);
    ds_Array(u32) line;
    ds_Array(u32) free;
    DBVHWideSubtreeLine(mem, &line, &free, bvh, subtree_limit);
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
        if (entry & DBVH_WIDE_LEAF)
        {
            at = bvh->leaf.buf[entry & ~DBVH_WIDE_LEAF].parent;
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
        while (at != DBVH_WIDE_ROOT)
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
DBVHWideSubtreeLine, its line and its free nodes (DBVHWideTestLineIs):
    1. the empty tree and a tree at or under the limit return nothing;
    2. random leaves, limits of 4, 8, 64 and every leaf (nothing);
    3. eight rounds: half of the leaves removed (free slots above the line), then inserted again elsewhere;
    4. nested boxes, limit 4: a tree 84 levels deep, the line's deepest entry more than 32 levels down.
*/
struct test_Output DBVHWideSubtreeLineTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    const u32 limit[4] = { 4, 8, 64, BVH_TEST_LEAF_MAX };
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 deepest = 0;
    u32 ok = 1;

    struct DBVHWide bvh = DBVHWideAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        if (i <= 4)
        {
            ok = ok && DBVHWideTestLineIs(env->mem_1, &deepest, &bvh, 4);
        }

        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].node = DBVHWideInsert(&bvh, i, i, 0, 0, &leaf[i].box);
    }
    DBVHWideValidate(&bvh);

    for (u32 round = 0; round < 8; ++round)
    {
        for (u32 l = 0; l < 4; ++l)
        {
            ok = ok && DBVHWideTestLineIs(env->mem_1, &deepest, &bvh, limit[l]);
        }

        for (u32 k = round % 2; k < count; k += 2)
        {
            DBVHWideRemove(&bvh, leaf[k].node);
        }
        DBVHWideValidate(&bvh);

        for (u32 l = 0; l < 4; ++l)
        {
            ok = ok && DBVHWideTestLineIs(env->mem_1, &deepest, &bvh, limit[l]);
        }

        for (u32 k = round % 2; k < count; k += 2)
        {
            leaf[k].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[k].node = DBVHWideInsert(&bvh, k, k, 0, 0, &leaf[k].box);
        }
        DBVHWideValidate(&bvh);
    }
    DBVHWideFree(&bvh);

    /* Box 0 and three small far boxes fill the root; 250 boxes, each inside the one before, go down slot 0, three to a node. */
    struct DBVHWide deep = DBVHWideAlloc(NULL, 16, 2*BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    const v3 far_center[3] = { V3(1000.0f, 0.0f, 0.0f), V3(0.0f, 1000.0f, 0.0f), V3(0.0f, 0.0f, 1000.0f) };
    u32 shape = 0;
    for (u32 i = 0; i < 251; ++i)
    {
        const f32 half = 100.0f - 0.25f * (f32) i;
        const struct aabb box = { .min = V3(-half, -half, -half), .max = V3(half, half, half) };
        DBVHWideInsert(&deep, shape, shape, 0, 0, &box);
        shape += 1;
        for (u32 k = 0; i == 0 && k < 3; ++k)
        {
            const struct aabb small =
            {
                .min = V3Sub(far_center[k], V3(0.1f, 0.1f, 0.1f)),
                .max = V3Add(far_center[k], V3(0.1f, 0.1f, 0.1f)),
            };
            DBVHWideInsert(&deep, shape, shape, 0, 0, &small);
            shape += 1;
        }
    }
    DBVHWideValidate(&deep);

    deepest = 0;
    ok = ok && DBVHWideTestLineIs(env->mem_1, &deepest, &deep, 4);
    if (deepest <= 32)
    {
        fprintf(stderr, "line: the nested tree's deepest entry is %u levels down, expected more than 32\n", deepest);
        ok = 0;
    }
    DBVHWideFree(&deep);

    TEST_TRUE(ok);

    return output;
}

/* the box of the slot that holds word, a node index or DBVH_WIDE_LEAF | leaf; an empty box if no slot of its parent does */
static struct aabb DBVHWideTestSlotBox(const struct DBVHWide *bvh, const u32 word)
{
    const struct DBVHWideNode *nodes = bvh->node.buf;
    u32 at = U32_MAX;
    if (word & DBVH_WIDE_LEAF)
    {
        at = bvh->leaf.buf[word & ~DBVH_WIDE_LEAF].parent;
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
DBVHWideSubtreeLine at subtree_limit, then DBVHWideTopRebuild on its line and free nodes. 1 if the tree is valid and
holds its leaves (DBVHWideValidate, DBVHWideTestTreeHolds), every line entry has kept its slot's box, and every
node below the line is as it was (an entry node but for its parent and its slot in it).
*/
static u32 DBVHWideTestTopRebuild(struct arena *mem, struct DBVHWide *bvh, const struct BVHTestLeaf *leaf, const u32 count, const u32 subtree_limit)
{
    ArenaPushRecord(mem);
    ds_Array(u32) line;
    ds_Array(u32) free;
    DBVHWideSubtreeLine(mem, &line, &free, bvh, subtree_limit);

    const u32 node_count = bvh->node.shared.a_count_max;
    struct DBVHWideNode *before = ArenaPushAligned(mem, node_count*sizeof(struct DBVHWideNode), DS_CACHE_LINE);
    memcpy(before, bvh->node.buf, node_count*sizeof(struct DBVHWideNode));
    struct aabb *entry_box = ArenaPush(mem, (line.length + 1)*sizeof(struct aabb));
    for (u32 i = 0; i < line.length; ++i)
    {
        entry_box[i] = DBVHWideTestSlotBox(bvh, line.buf[i]);
    }

    DBVHWideTopRebuild(mem, bvh, line, free);
    DBVHWideValidate(bvh);
    u32 ok = DBVHWideTestTreeHolds(bvh, leaf, count);

    const struct DBVHWideNode *nodes = bvh->node.buf;
    u32 stack[2*BVH_TEST_LEAF_MAX];
    for (u32 i = 0; ok && i < line.length; ++i)
    {
        const u32 entry = line.buf[i];
        const struct aabb box = DBVHWideTestSlotBox(bvh, entry);
        if (!AabbContains(&box, entry_box + i) || !AabbContains(entry_box + i, &box))
        {
            fprintf(stderr, "top rebuild under a limit of %u: entry %u (%x) has not kept its slot's box\n", subtree_limit, i, entry);
            ok = 0;
        }

        if (entry & DBVH_WIDE_LEAF)
        {
            continue;
        }

        u32 sc = 1;
        stack[0] = entry;
        while (ok && sc)
        {
            sc -= 1;
            const u32 at = stack[sc];
            const struct DBVHWideNode *now = nodes + at;
            const struct DBVHWideNode *was = before + at;
            u32 same = now->count == was->count && (now->flags & DBVH_WIDE_SLOTS_ALLOCATED) == (was->flags & DBVH_WIDE_SLOTS_ALLOCATED);
            if (at != entry)
            {
                same = same && now->parent == was->parent && now->flags == was->flags;
            }

            for (u32 s = 0; s < 4; ++s)
            {
                const struct aabb box_now = AABBWideGet(&now->box, s);
                const struct aabb box_was = AABBWideGet(&was->box, s);
                same = same && now->child[s] == was->child[s] && AabbContains(&box_now, &box_was) && AabbContains(&box_was, &box_now);
                if (now->child[s] != U32_MAX && !(now->child[s] & DBVH_WIDE_LEAF))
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
DBVHWideTopRebuild on DBVHWideSubtreeLine's line and free nodes (DBVHWideTestTopRebuild):
    1. trees of 0 to 16 leaves, limit 4: nothing to rebuild up to four leaves, then lines of at most four entries
       (placed in the root) and of a few more;
    2. boxes scattered, crowded, and all the same box (every item falls in one sub-bin), limits of 4, 16 and 64:
       three rebuilds, the second and third over the tree the one before made; the line of every rebuilt tree is
       DBVHWideTestLine's (DBVHWideTestLineIs);
    3. nested boxes, limit 4: the tree 84 levels deep comes out with its deepest line entry at most 10 levels down.
*/
struct test_Output DBVHWideTopRebuildTest(struct test_Environment *env)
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

    struct DBVHWide few = DBVHWideAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < 16; ++i)
    {
        ok = ok && DBVHWideTestTopRebuild(env->mem_1, &few, leaf, count, 4);
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].body = (u32) RngU64Range(0, 63);
        leaf[i].node = DBVHWideInsert(&few, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
    }
    ok = ok && DBVHWideTestTopRebuild(env->mem_1, &few, leaf, count, 4);
    DBVHWideFree(&few);

    for (u32 pass = 0; pass < 3*3; ++pass)
    {
        const u32 boxes = pass % 3;
        struct DBVHWide bvh = DBVHWideAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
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
            leaf[i].node = DBVHWideInsert(&bvh, leaf[i].body, i, DBVH3TestCategory(i), DBVH3TestGroup(i), &leaf[i].box);
        }

        for (u32 round = 0; round < 3; ++round)
        {
            ok = ok && DBVHWideTestTopRebuild(env->mem_1, &bvh, leaf, count, limit[pass / 3]);
            ok = ok && DBVHWideTestLineIs(env->mem_1, &deepest, &bvh, limit[pass / 3]);
        }
        DBVHWideFree(&bvh);
    }

    /* Box 0 and three small far boxes fill the root; 250 boxes, each inside the one before, go down slot 0, three to a node. */
    struct DBVHWide deep = DBVHWideAlloc(NULL, 16, 2*BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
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
        leaf[shape].node = DBVHWideInsert(&deep, shape, shape, DBVH3TestCategory(shape), DBVH3TestGroup(shape), &leaf[shape].box);
        shape += 1;
        for (u32 k = 0; i == 0 && k < 3; ++k)
        {
            leaf[shape].box = (struct aabb)
            {
                .min = V3Sub(far_center[k], V3(0.1f, 0.1f, 0.1f)),
                .max = V3Add(far_center[k], V3(0.1f, 0.1f, 0.1f)),
            };
            leaf[shape].body = shape;
            leaf[shape].node = DBVHWideInsert(&deep, shape, shape, DBVH3TestCategory(shape), DBVH3TestGroup(shape), &leaf[shape].box);
            shape += 1;
        }
    }
    DBVHWideValidate(&deep);

    ok = ok && DBVHWideTestTopRebuild(env->mem_1, &deep, leaf, count, 4);
    deepest = 0;
    ok = ok && DBVHWideTestLineIs(env->mem_1, &deepest, &deep, 4);
    if (deepest > 10)
    {
        fprintf(stderr, "top rebuild: the nested tree's deepest entry is %u levels down after the rebuild, expected at most 10\n", deepest);
        ok = 0;
    }
    DBVHWideFree(&deep);

    TEST_TRUE(ok);

    return output;
}

/*
A row of 64 unit boxes 3 m apart and four boxes thousands of metres wide centered inside the row, inserted in a
scattered order, then rebuilt: by DBVHWideSubtreeRebuild on the root (pass 0), and by that followed by the top
rebuild at limit 4 (pass 1). The sub-bin range is the bounds of the items' centers, so the wide boxes do not
stretch it: the root's four slots are used, the deepest leaf has at most four nodes above it (five in pass 1),
and the unit boxes below each root slot are neighbours in the row (the four stretches of the row add up to no
more than its length).
*/
struct test_Output DBVHWideRebuildWideBoxesTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 small = 64;
    const u32 count = small + 4;
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    for (u32 i = 0; i < small; ++i)
    {
        const v3 center = V3(3.0f * (f32) i, 0.0f, 0.0f);
        leaf[i].box = (struct aabb) { .min = V3Sub(center, V3(0.5f, 0.5f, 0.5f)), .max = V3Add(center, V3(0.5f, 0.5f, 0.5f)) };
    }

    for (u32 k = 0; k < 4; ++k)
    {
        const v3 center = V3(94.5f + 3.0f * (f32) k, 0.0f, 0.0f);
        const f32 half = 4000.0f + 1000.0f * (f32) k;
        leaf[small + k].box = (struct aabb) { .min = V3Sub(center, V3(half, half, half)), .max = V3Add(center, V3(half, half, half)) };
    }

    u32 ok = 1;
    for (u32 pass = 0; pass < 2; ++pass)
    {
        struct DBVHWide bvh = DBVHWideAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        for (u32 i = 0; i < count; ++i)
        {
            /* 37 and 68 share no factor: every box once, neighbours in the row far apart in the order */
            const u32 at = (37 * i) % count;
            leaf[at].body = at;
            leaf[at].node = DBVHWideInsert(&bvh, at, at, DBVH3TestCategory(at), DBVH3TestGroup(at), &leaf[at].box);
        }

        DBVHWideSubtreeRebuild(env->mem_1, &bvh, DBVH_WIDE_ROOT);
        DBVHWideValidate(&bvh);
        ok = ok && DBVHWideTestTreeHolds(&bvh, leaf, count);
        if (pass == 1)
        {
            ok = ok && DBVHWideTestTopRebuild(env->mem_1, &bvh, leaf, count, 4);
        }

        /* per root slot: the stretch of the row its unit boxes cover */
        const struct DBVHWideNode *root = bvh.node.buf + DBVH_WIDE_ROOT;
        f32 low[4] = { F32_INFINITY, F32_INFINITY, F32_INFINITY, F32_INFINITY };
        f32 high[4] = { -F32_INFINITY, -F32_INFINITY, -F32_INFINITY, -F32_INFINITY };
        u32 deepest = 0;
        u32 found = 1;
        for (u32 i = 0; i < count; ++i)
        {
            u32 word = DBVH_WIDE_LEAF | leaf[i].node;
            u32 depth = 1;
            for (u32 at = bvh.leaf.buf[leaf[i].node].parent; at != DBVH_WIDE_ROOT; at = bvh.node.buf[at].parent)
            {
                word = at;
                depth += 1;
            }
            deepest = U32Max(deepest, depth);

            u32 slot = 0;
            while (slot < 4 && root->child[slot] != word)
            {
                slot += 1;
            }

            if (slot == 4)
            {
                found = 0;
            }
            else if (i < small)
            {
                low[slot] = F32Min(low[slot], 3.0f * (f32) i);
                high[slot] = F32Max(high[slot], 3.0f * (f32) i);
            }
        }

        f32 stretch = 0.0f;
        for (u32 slot = 0; slot < 4; ++slot)
        {
            if (low[slot] <= high[slot])
            {
                stretch += high[slot] - low[slot];
            }
        }

        const u32 slots = root->flags & DBVH_WIDE_SLOTS_ALLOCATED;
        const f32 row = 3.0f * (f32) (small - 1);
        if (!found || slots != 0xf || deepest > 4 + pass || stretch > row)
        {
            fprintf(stderr, "wide boxes: pass %u: root slots %x, deepest leaf %u nodes down, stretches %.1f m of a %.1f m row", pass, slots, deepest, stretch, row);
            fprintf(stderr, " (expected: slots f, at most %u nodes, at most the row); every leaf under a root slot: %u\n", 4 + pass, found);
            ok = 0;
        }

        DBVHWideFree(&bvh);
    }
    TEST_TRUE(ok);

    return output;
}

struct test_Output DBVHWidePerfQueryInputsTest(struct test_Environment *env);

static struct test_Output (*bvh_tests[])(struct test_Environment *) =
{
    DBVHQueryTest,
    DBVHFilterTest,
    DBVHSerializeTest,
    DBVH3InsertRemoveTest,
    DBVH3QueryTest,
    DBVH3RebuildPartial1Test,
    DBVH3RebuildPartial2Test,
    DBVH3RebuildPartial3Test,
    DBVHWideAllocTest,
    DBVHWideInsertTest,
    DBVHWideInsertRemoveTest,
    DBVHWideReinsertGreedyTest,
    DBVHWideQueryTest,
    DBVHWideQueryOnGreaterBodyTest,
    DBVHWideSubtreesOnWalkTest,
    DBVHWideSubtreeRebuildTest,
    DBVHWideSubtreeLineTest,
    DBVHWideTopRebuildTest,
    DBVHWideRebuildWideBoxesTest,
    DBVHWidePerfQueryInputsTest,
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
#define DBVH_WIDE_PERF_COUNT    (32*32*4)

typedef u32 (*DBVHWidePerfInsert)(struct DBVHWide *bvh, const u32 body, const u32 shape, const u32 category, const i32 group, const struct aabb *bbox);

struct DBVHWidePerfInput
{
    struct DBVHWide     bvh;
    struct aabb         box[DBVH_WIDE_PERF_COUNT];
    DBVHWidePerfInsert  insert;

    /* the remove + insert tests: the leaf of box i, the order the boxes move in, and where each moves to */
    u32                 leaf[DBVH_WIDE_PERF_COUNT];
    u32                 order[DBVH_WIDE_PERF_COUNT];
    struct aabb         moved[DBVH_WIDE_PERF_COUNT];
};

/* the scene's boxes in scene order: tower by tower, bottom to top */
static void DBVHWidePerfSceneBoxes(struct aabb box[DBVH_WIDE_PERF_COUNT])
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

static void *DBVHWidePerfInit(const u32 shuffled, const DBVHWidePerfInsert insert)
{
    struct DBVHWidePerfInput *in = ds_Alloc(sizeof(struct DBVHWidePerfInput), DS_CACHE_LINE);
    in->bvh = DBVHWideAlloc(NULL, DBVH_WIDE_PERF_COUNT, DBVH_WIDE_PERF_COUNT, g_config->thread_count, NOT_GROWABLE);
    in->insert = insert;
    DBVHWidePerfSceneBoxes(in->box);

    if (shuffled)
    {
        struct rng rng;
        RngLocalInit(&rng, 0x9e3779b97f4a7c15);
        for (u32 i = DBVH_WIDE_PERF_COUNT - 1; i > 0; --i)
        {
            const u32 j = (u32) RngLocalU64Range(&rng, 0, i);
            const struct aabb tmp = in->box[i];
            in->box[i] = in->box[j];
            in->box[j] = tmp;
        }
    }

    return in;
}

static void DBVHWidePerfReset(void *args)
{
    struct DBVHWidePerfInput *in = args;
    DBVHWideFlush(&in->bvh);
}

static void DBVHWidePerfRun(void *args)
{
    struct DBVHWidePerfInput *in = args;
    for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
    {
        in->insert(&in->bvh, i, i, 1, 0, in->box + i);
    }
}

static void DBVHWidePerfFree(void *args)
{
    struct DBVHWidePerfInput *in = args;
    const struct DBVHWideNode *nodes = in->bvh.node.buf;
    u64 checksum = DBVH_WIDE_ROOT;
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

    DBVHWideFree(&in->bvh);
    ds_Free(in);
}

/*
The remove + insert tests: the tree is filled in scene order (untimed), then every box is taken out and put back
0.1 m further along each axis, in pool order or in a shuffled order (fixed seed). The tester's size is the box
count: its cycles/B are cycles per remove + insert.
*/
static void *DBVHWidePerfMoveInit(const u32 shuffled, const DBVHWidePerfInsert insert)
{
    struct DBVHWidePerfInput *in = DBVHWidePerfInit(0, insert);
    for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
    {
        in->order[i] = i;
        in->moved[i].min = V3Add(in->box[i].min, V3(0.1f, 0.1f, 0.1f));
        in->moved[i].max = V3Add(in->box[i].max, V3(0.1f, 0.1f, 0.1f));
    }

    if (shuffled)
    {
        struct rng rng;
        RngLocalInit(&rng, 0x9e3779b97f4a7c15);
        for (u32 i = DBVH_WIDE_PERF_COUNT - 1; i > 0; --i)
        {
            const u32 j = (u32) RngLocalU64Range(&rng, 0, i);
            const u32 tmp = in->order[i];
            in->order[i] = in->order[j];
            in->order[j] = tmp;
        }
    }

    return in;
}

static void DBVHWidePerfMoveReset(void *args)
{
    struct DBVHWidePerfInput *in = args;
    DBVHWideFlush(&in->bvh);
    for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
    {
        in->leaf[i] = in->insert(&in->bvh, i, i, 1, 0, in->box + i);
    }
}

static void DBVHWidePerfMoveRun(void *args)
{
    struct DBVHWidePerfInput *in = args;
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        DBVHWideRemove(&in->bvh, in->leaf[i]);
        in->leaf[i] = in->insert(&in->bvh, i, i, 1, 0, in->moved + i);
    }
}

/* the same moves by DBVHWideReinsertGreedy: the leaf keeps its index */
static void DBVHWidePerfReinsertRun(void *args)
{
    struct DBVHWidePerfInput *in = args;
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        DBVHWideReinsertGreedy(&in->bvh, in->leaf[i], in->moved + i);
    }
}

static void *DBVHWidePerfInitScene(void)        { return DBVHWidePerfInit(0, &DBVHWideInsert); }
static void *DBVHWidePerfInitShuffled(void)     { return DBVHWidePerfInit(1, &DBVHWideInsert); }
static void *DBVHWidePerfInitMove(void)         { return DBVHWidePerfMoveInit(0, &DBVHWideInsert); }
static void *DBVHWidePerfInitMoveShuffled(void) { return DBVHWidePerfMoveInit(1, &DBVHWideInsert); }

/*
The query tests: a tree holds the scene's boxes, shape i = box i, inserted in scene order or in a shuffled order
(fixed seed). A "moved" DBVHWide then had every leaf re-inserted DBVH_WIDE_PERF_PASSES times by
DBVHWideReinsertGreedy, in scene order, to its box 0.1 m further along each axis and back: the boxes end where
they began, the tree is what the re-inserts left. One repetition queries with every box of the scene (filter 0,
group 0), in scene order or in a shuffled order. The tester's size is the query count: its cycles/B are cycles
per query. The checksum is over every (query, shape returned), in any order: the same for every tree.
DBVH3Query and BVHQuery on trees filled by DBVH3Insert and DBVHInsert stand beside DBVHWideQuery.
The greater-body tests (DBVHWideQuery with filter_on_canonical_body_ordering, the other trees'
QueryOnGreaterBody) query with every leaf of the tree instead, in scene order; every box is its own body and
every shape is dirty, so a pair of overlapping boxes is returned once, to the smaller body.
"Nothing met": every query box lifted 1000 m, so a query tests the root's boxes and returns nothing: the cost
of a query before its walk.
*/
#define DBVH_WIDE_PERF_PASSES   10
#define DBVH_WIDE_PERF_DBVH3_LEAF   ((u32) 1 << 31)     /* bvh.c's DBVH3_LEAF */

enum DBVHWidePerfTree
{
    DBVH_WIDE_PERF_TREE_WIDE,
    DBVH_WIDE_PERF_TREE_DBVH3,
    DBVH_WIDE_PERF_TREE_DBVH,
};

struct DBVHWidePerfQueryInput
{
    struct arena        mem;
    struct DBVHWide     wide;
    struct DBVH3        dbvh3;
    struct BVH          dbvh;
    enum DBVHWidePerfTree tree;
    struct aabb         box[DBVH_WIDE_PERF_COUNT];
    struct aabb         query[DBVH_WIDE_PERF_COUNT];    /* the box of query i */
    u32                 leaf[DBVH_WIDE_PERF_COUNT];     /* the tree's handle of box i */
    u32                 order[DBVH_WIDE_PERF_COUNT];    /* the order the queries run in */
    u32                 insert[DBVH_WIDE_PERF_COUNT];   /* the order the boxes were inserted in */
    u32                 moved;                          /* the rebuild tests: the boxes are 0.1 m from their place */
    struct ds_BitSet    dirty;                          /* every shape */
    u64                 checksum;
    u64                 results;
};

static void DBVHWidePerfShuffle(u32 order[DBVH_WIDE_PERF_COUNT], struct rng *rng)
{
    for (u32 i = DBVH_WIDE_PERF_COUNT - 1; i > 0; --i)
    {
        const u32 j = (u32) RngLocalU64Range(rng, 0, i);
        const u32 tmp = order[i];
        order[i] = order[j];
        order[j] = tmp;
    }
}

static void *DBVHWidePerfQueryInit(const enum DBVHWidePerfTree tree, const u32 shuffled_inserts, const u32 passes, const u32 shuffled_queries, const u32 nothing_met)
{
    struct DBVHWidePerfQueryInput *in = ds_Alloc(sizeof(struct DBVHWidePerfQueryInput), DS_CACHE_LINE);
    in->mem = ArenaAlloc(NULL, 1024*1024);
    in->tree = tree;
    in->checksum = 0;
    in->results = 0;
    in->dirty = ds_BitSetAlloc(NULL, DBVH_WIDE_PERF_COUNT, 1, NOT_GROWABLE);
    DBVHWidePerfSceneBoxes(in->box);

    struct rng rng;
    RngLocalInit(&rng, 0x9e3779b97f4a7c15);
    for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
    {
        in->order[i] = i;
    }

    if (shuffled_inserts)
    {
        DBVHWidePerfShuffle(in->order, &rng);
    }

    in->moved = 0;
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
    {
        in->insert[k] = in->order[k];
    }

    switch (tree)
    {
        case DBVH_WIDE_PERF_TREE_WIDE:
        {
            in->wide = DBVHWideAlloc(NULL, DBVH_WIDE_PERF_COUNT, DBVH_WIDE_PERF_COUNT, g_config->thread_count, NOT_GROWABLE);
            for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
            {
                const u32 i = in->order[k];
                in->leaf[i] = DBVHWideInsert(&in->wide, i, i, 1, 0, in->box + i);
            }

            /* an even count: the last pass puts every box back */
            ds_Assert(passes % 2 == 0);
            for (u32 p = 0; p < passes; ++p)
            {
                for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
                {
                    struct aabb target = in->box[i];
                    if (p % 2 == 0)
                    {
                        target.min = V3Add(target.min, V3(0.1f, 0.1f, 0.1f));
                        target.max = V3Add(target.max, V3(0.1f, 0.1f, 0.1f));
                    }

                    DBVHWideReinsertGreedy(&in->wide, in->leaf[i], &target);
                }
            }
        } break;

        case DBVH_WIDE_PERF_TREE_DBVH3:
        {
            in->dbvh3 = DBVH3Alloc(NULL, DBVH_WIDE_PERF_COUNT, 1, 1, GROWABLE);
            for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
            {
                const u32 i = in->order[k];
                in->leaf[i] = DBVH3Insert(&in->dbvh3, i, i, 1, 0, in->box + i);
            }
        } break;

        case DBVH_WIDE_PERF_TREE_DBVH:
        {
            in->dbvh = DBVHAlloc(NULL, 2*DBVH_WIDE_PERF_COUNT, GROWABLE);
            for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
            {
                const u32 i = in->order[k];
                in->leaf[i] = DBVHInsert(&in->dbvh, i, i, 0, in->box + i);
            }
        } break;
    }

    for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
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
        DBVHWidePerfShuffle(in->order, &rng);
    }

    return in;
}

static void DBVHWidePerfQueryReset(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    in->checksum = 0;
    in->results = 0;
}

static void DBVHWidePerfQueryRun(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const ds_Array(u32) set = DBVHWideQuery(&in->mem, &in->wide, in->query + i, 0, 0, 0, NULL, 0);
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

static void DBVHWidePerfQueryRunDBVH3(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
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

static void DBVHWidePerfQueryRunDBVH(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const ds_Array(u32) set = BVHQuery(&in->mem, &in->dbvh, in->query + i, 0);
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

static void DBVHWidePerfGreaterBodyRun(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const struct DBVHWideLeaf *leaf = in->wide.leaf.buf + in->leaf[i];
        const ds_Array(u32) set = DBVHWideQuery(&in->mem, &in->wide, &leaf->bbox, 0, leaf->group, leaf->pool_flags, &in->dirty, 1);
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

static void DBVHWidePerfGreaterBodyRunDBVH3(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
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

static void DBVHWidePerfGreaterBodyRunDBVH(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        ArenaPushRecord(&in->mem);
        const ds_Array(u32) set = DBVHQueryOnGreaterBody(&in->mem, &in->dbvh, in->dbvh.pool.buf + in->leaf[i], &in->dirty, 0);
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
static void DBVHWidePerfQueryFree(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    u32 *stack = ds_Alloc(DBVH_WIDE_PERF_COUNT*sizeof(u32), DS_CACHE_LINE);
    u64 nodes_visited = 0;
    u64 leaf_boxes_hit = 0;
    u64 levels = 0;
    u32 node_count = 0;
    /* the boxes of the tree's nodes, each as half its width x height + height x depth + depth x width, summed */
    f64 area = 0.0;
    switch (in->tree)
    {
        case DBVH_WIDE_PERF_TREE_WIDE:
        {
            const struct DBVHWideNode *nodes = in->wide.node.buf;
            for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
            {
                u32 sc = 0;
                stack[sc] = DBVH_WIDE_ROOT;
                sc += 1;
                while (sc--)
                {
                    const u32 at = stack[sc];
                    if (at & DBVH_WIDE_LEAF)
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
            stack[sc] = DBVH_WIDE_ROOT;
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
                    if (child != U32_MAX && !(child & DBVH_WIDE_LEAF))
                    {
                        stack[sc] = child;
                        sc += 1;
                    }
                }
            }
            DBVHWideFree(&in->wide);
        } break;

        case DBVH_WIDE_PERF_TREE_DBVH3:
        {
            const struct DBVH3Leaf *leaves = in->dbvh3.leaf.buf;
            const struct DBVH3Node *nodes = in->dbvh3.node.buf;
            for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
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
                    if (at & DBVH_WIDE_PERF_DBVH3_LEAF)
                    {
                        leaf_boxes_hit += 1;
                        continue;
                    }

                    nodes_visited += 1;
                    for (u32 k = 0; k < 2; ++k)
                    {
                        const u32 child = nodes[at].child[k];
                        const struct aabb *child_box;
                        if (child & DBVH_WIDE_PERF_DBVH3_LEAF)
                        {
                            child_box = &leaves[child & ~DBVH_WIDE_PERF_DBVH3_LEAF].bbox;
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

        case DBVH_WIDE_PERF_TREE_DBVH:
        {
            const struct BVHNode *nodes = in->dbvh.pool.buf;
            for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
            {
                u32 sc = 0;
                if (AabbTest(in->query + i, &nodes[in->dbvh.bt.root].bbox))
                {
                    stack[sc] = in->dbvh.bt.root;
                    sc += 1;
                }

                while (sc--)
                {
                    const struct BVHNode *n = nodes + stack[sc];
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
                const struct BVHNode *n = nodes + stack[sc];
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
            node_count = DBVH_WIDE_PERF_COUNT - 1;
            BVHFree(&in->dbvh);
        } break;
    }

    fprintf(stdout, "\t\tquery checksum %016llx, %.2f results, %.2f nodes visited, %.2f leaf boxes hit per query; "
        "%u nodes, %.2f levels per leaf, node area %.0f\n",
        (unsigned long long) in->checksum,
        (f64) in->results / (f64) DBVH_WIDE_PERF_COUNT,
        (f64) nodes_visited / (f64) DBVH_WIDE_PERF_COUNT,
        (f64) leaf_boxes_hit / (f64) DBVH_WIDE_PERF_COUNT,
        node_count,
        (f64) levels / (f64) DBVH_WIDE_PERF_COUNT,
        area);

    ds_Free(stack);
    ds_BitSetDealloc(&in->dirty);
    ArenaFree(&in->mem);
    ds_Free(in);
}

static void *DBVHWidePerfQueryInitScene(void)           { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_WIDE, 0, 0, 0, 0); }
static void *DBVHWidePerfQueryInitShuffled(void)        { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_WIDE, 1, 0, 0, 0); }
static void *DBVHWidePerfQueryInitSceneRandom(void)     { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_WIDE, 0, 0, 1, 0); }
static void *DBVHWidePerfQueryInitSceneMoved(void)      { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_WIDE, 0, DBVH_WIDE_PERF_PASSES, 0, 0); }
static void *DBVHWidePerfQueryInitShuffledMoved(void)   { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_WIDE, 1, DBVH_WIDE_PERF_PASSES, 0, 0); }
static void *DBVHWidePerfQueryInitDBVH3Scene(void)      { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_DBVH3, 0, 0, 0, 0); }
static void *DBVHWidePerfQueryInitDBVH3Shuffled(void)   { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_DBVH3, 1, 0, 0, 0); }
static void *DBVHWidePerfQueryInitDBVHScene(void)       { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_DBVH, 0, 0, 0, 0); }
static void *DBVHWidePerfQueryInitDBVHShuffled(void)    { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_DBVH, 1, 0, 0, 0); }
static void *DBVHWidePerfQueryInitNothing(void)         { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_WIDE, 1, 0, 0, 1); }
static void *DBVHWidePerfQueryInitDBVH3Nothing(void)    { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_DBVH3, 1, 0, 0, 1); }
static void *DBVHWidePerfQueryInitDBVHNothing(void)     { return DBVHWidePerfQueryInit(DBVH_WIDE_PERF_TREE_DBVH, 1, 0, 0, 1); }

/*
The rebuild tests, on the query tests' scene and inputs; DBVH_WIDE_PERF_SUBTREE_LIMIT is the config's default
dynamics_subtree_limit.
One round of the wide tree: DBVHWideSubtreesOnWalk from a fresh walk with every leaf as its budget, then
DBVHWideSubtreeRebuild on each subtree it returns, on this thread. One sweep of DBVH3: DBVH3RebuildPartial3 with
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
#define DBVH_WIDE_PERF_SUBTREE_LIMIT    512

static u32 DBVHWidePerfRebuildRound(struct DBVHWidePerfQueryInput *in)
{
    struct DBVHWideWalk walk = { 0 };
    u32 leaves = 0;
    ArenaPushRecord(&in->mem);
    const ds_Array(u32) subtrees = DBVHWideSubtreesOnWalk(&in->mem, &walk, &in->wide, DBVH_WIDE_PERF_SUBTREE_LIMIT, U32_MAX);
    for (u32 i = 0; i < subtrees.length; ++i)
    {
        leaves += in->wide.node.buf[subtrees.buf[i]].count;
        DBVHWideSubtreeRebuild(&in->mem, &in->wide, subtrees.buf[i]);
    }
    ArenaPopRecord(&in->mem);

    return leaves;
}

static void DBVHWidePerfRebuildSweepDBVH3(struct DBVHWidePerfQueryInput *in)
{
    const u32 sweep = in->dbvh3.rebuild_sweep;
    while (in->dbvh3.rebuild_sweep == sweep)
    {
        DBVH3RebuildPartial3(&in->dbvh3, DBVH_WIDE_PERF_SUBTREE_LIMIT, 1);
    }
}

static void *DBVHWidePerfQueryInitRebuilt(const enum DBVHWidePerfTree tree, const u32 shuffled_inserts, const u32 rounds)
{
    ds_Assert(tree != DBVH_WIDE_PERF_TREE_DBVH);
    struct DBVHWidePerfQueryInput *in = DBVHWidePerfQueryInit(tree, shuffled_inserts, 0, 0, 0);
    for (u32 r = 0; r < rounds; ++r)
    {
        if (tree == DBVH_WIDE_PERF_TREE_WIDE)
        {
            DBVHWidePerfRebuildRound(in);
        }
        else
        {
            DBVHWidePerfRebuildSweepDBVH3(in);
        }
    }

    return in;
}

static void *DBVHWidePerfQueryInitRebuiltScene(void)            { return DBVHWidePerfQueryInitRebuilt(DBVH_WIDE_PERF_TREE_WIDE, 0, 1); }
static void *DBVHWidePerfQueryInitRebuiltShuffled(void)         { return DBVHWidePerfQueryInitRebuilt(DBVH_WIDE_PERF_TREE_WIDE, 1, 1); }
static void *DBVHWidePerfQueryInitRebuilt8Shuffled(void)        { return DBVHWidePerfQueryInitRebuilt(DBVH_WIDE_PERF_TREE_WIDE, 1, 8); }
static void *DBVHWidePerfQueryInitDBVH3RebuiltScene(void)       { return DBVHWidePerfQueryInitRebuilt(DBVH_WIDE_PERF_TREE_DBVH3, 0, 1); }
static void *DBVHWidePerfQueryInitDBVH3RebuiltShuffled(void)    { return DBVHWidePerfQueryInitRebuilt(DBVH_WIDE_PERF_TREE_DBVH3, 1, 1); }
static void *DBVHWidePerfQueryInitDBVH3Rebuilt8Scene(void)      { return DBVHWidePerfQueryInitRebuilt(DBVH_WIDE_PERF_TREE_DBVH3, 0, 8); }
static void *DBVHWidePerfQueryInitDBVH3Rebuilt8Shuffled(void)   { return DBVHWidePerfQueryInitRebuilt(DBVH_WIDE_PERF_TREE_DBVH3, 1, 8); }

static void DBVHWidePerfRebuildResetInserted(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    in->results = 0;
    DBVHWideFlush(&in->wide);
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
    {
        const u32 i = in->insert[k];
        in->leaf[i] = DBVHWideInsert(&in->wide, i, i, 1, 0, in->box + i);
    }
}

static void DBVHWidePerfRebuildResetInsertedDBVH3(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    in->results = 0;
    DBVH3Flush(&in->dbvh3);
    for (u32 k = 0; k < DBVH_WIDE_PERF_COUNT; ++k)
    {
        const u32 i = in->insert[k];
        in->leaf[i] = DBVH3Insert(&in->dbvh3, i, i, 1, 0, in->box + i);
    }
}

static void DBVHWidePerfRebuildResetMoved(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    in->results = 0;
    in->moved ^= 1;
    for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
    {
        struct aabb target = in->box[i];
        if (in->moved)
        {
            target.min = V3Add(target.min, V3(0.1f, 0.1f, 0.1f));
            target.max = V3Add(target.max, V3(0.1f, 0.1f, 0.1f));
        }

        DBVHWideReinsertGreedy(&in->wide, in->leaf[i], &target);
    }
}

static void DBVHWidePerfRebuildResetMovedDBVH3(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    in->results = 0;
    if (in->dbvh3.rebuild_sweep & 1)
    {
        DBVHWidePerfRebuildSweepDBVH3(in);
    }

    in->moved ^= 1;
    for (u32 i = 0; i < DBVH_WIDE_PERF_COUNT; ++i)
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

static void DBVHWidePerfRebuildRun(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    in->results = DBVHWidePerfRebuildRound(in);
}

static void DBVHWidePerfRebuildRunDBVH3(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    DBVHWidePerfRebuildSweepDBVH3(in);
}

/*
The boxes back in their places and one more round, then the query tests' queries once. Returns the leaves in the
subtrees of the last timed round.
*/
static u64 DBVHWidePerfRebuildSettle(struct DBVHWidePerfQueryInput *in)
{
    const u64 leaves = in->results;
    if (in->tree == DBVH_WIDE_PERF_TREE_WIDE)
    {
        if (in->moved)
        {
            DBVHWidePerfRebuildResetMoved(in);
            DBVHWidePerfRebuildRound(in);
        }

        DBVHWidePerfQueryRun(in);
    }
    else
    {
        if (in->moved)
        {
            DBVHWidePerfRebuildResetMovedDBVH3(in);
            DBVHWidePerfRebuildSweepDBVH3(in);
        }

        DBVHWidePerfQueryRunDBVH3(in);
    }

    return leaves;
}

static void DBVHWidePerfRebuildFree(void *args)
{
    struct DBVHWidePerfQueryInput *in = args;
    const u64 leaves = DBVHWidePerfRebuildSettle(in);
    if (in->tree == DBVH_WIDE_PERF_TREE_WIDE)
    {
        fprintf(stdout, "\t\t%llu leaves in the subtrees of the last round\n", (unsigned long long) leaves);
    }

    DBVHWidePerfQueryFree(in);
}

/*
The query tests' inputs, each built, queried once and freed as the performance suite does it: the moved and the
rebuilt trees validate, and every tree returns the same shapes for every query (one checksum, one result count),
with the tree's Query and again on the greater body. Then the rebuild tests, three repetitions each: the tree
that is left validates and returns the same shapes.
*/
struct test_Output DBVHWidePerfQueryInputsTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    void *(*init[16])(void) =
    {
        &DBVHWidePerfQueryInitScene,
        &DBVHWidePerfQueryInitShuffled,
        &DBVHWidePerfQueryInitSceneRandom,
        &DBVHWidePerfQueryInitSceneMoved,
        &DBVHWidePerfQueryInitShuffledMoved,
        &DBVHWidePerfQueryInitDBVH3Scene,
        &DBVHWidePerfQueryInitDBVH3Shuffled,
        &DBVHWidePerfQueryInitDBVHScene,
        &DBVHWidePerfQueryInitDBVHShuffled,
        &DBVHWidePerfQueryInitRebuiltScene,
        &DBVHWidePerfQueryInitRebuiltShuffled,
        &DBVHWidePerfQueryInitRebuilt8Shuffled,
        &DBVHWidePerfQueryInitDBVH3RebuiltScene,
        &DBVHWidePerfQueryInitDBVH3RebuiltShuffled,
        &DBVHWidePerfQueryInitDBVH3Rebuilt8Scene,
        &DBVHWidePerfQueryInitDBVH3Rebuilt8Shuffled,
    };

    u32 ok = 1;
    u64 checksum = 0;
    u64 results = 0;
    u64 greater_checksum = 0;
    u64 greater_results = 0;
    for (u32 k = 0; k < 16; ++k)
    {
        struct DBVHWidePerfQueryInput *in = init[k]();
        DBVHWidePerfQueryReset(in);
        switch (in->tree)
        {
            case DBVH_WIDE_PERF_TREE_WIDE:
            {
                DBVHWideValidate(&in->wide);
                DBVHWidePerfQueryRun(in);
            } break;

            case DBVH_WIDE_PERF_TREE_DBVH3:
            {
                DBVH3Validate(&in->dbvh3);
                DBVHWidePerfQueryRunDBVH3(in);
            } break;

            case DBVH_WIDE_PERF_TREE_DBVH:
            {
                BVHValidate(&in->dbvh);
                DBVHWidePerfQueryRunDBVH(in);
            } break;
        }

        if (k == 0)
        {
            checksum = in->checksum;
            results = in->results;
        }

        if (in->checksum != checksum || in->results != results || results < DBVH_WIDE_PERF_COUNT)
        {
            fprintf(stderr, "query input %u: checksum %016llx, %llu results; input 0: %016llx, %llu\n", k,
                (unsigned long long) in->checksum, (unsigned long long) in->results, (unsigned long long) checksum, (unsigned long long) results);
            ok = 0;
        }

        DBVHWidePerfQueryReset(in);
        switch (in->tree)
        {
            case DBVH_WIDE_PERF_TREE_WIDE:
            {
                DBVHWidePerfGreaterBodyRun(in);
            } break;

            case DBVH_WIDE_PERF_TREE_DBVH3:
            {
                DBVHWidePerfGreaterBodyRunDBVH3(in);
            } break;

            case DBVH_WIDE_PERF_TREE_DBVH:
            {
                DBVHWidePerfGreaterBodyRunDBVH(in);
            } break;
        }

        if (k == 0)
        {
            greater_checksum = in->checksum;
            greater_results = in->results;
        }

        if (in->checksum != greater_checksum || in->results != greater_results || 2*greater_results + DBVH_WIDE_PERF_COUNT != results)
        {
            fprintf(stderr, "greater-body query input %u: checksum %016llx, %llu results; input 0: %016llx, %llu\n", k,
                (unsigned long long) in->checksum, (unsigned long long) in->results, (unsigned long long) greater_checksum, (unsigned long long) greater_results);
            ok = 0;
        }

        DBVHWidePerfQueryFree(in);
    }
    TEST_TRUE(ok);

    const struct
    {
        void *(*init)(void);
        void (*reset)(void *);
        void (*run)(void *);
    } rebuild[6] =
    {
        { .init = &DBVHWidePerfQueryInitScene, .reset = &DBVHWidePerfRebuildResetInserted, .run = &DBVHWidePerfRebuildRun },
        { .init = &DBVHWidePerfQueryInitShuffled, .reset = &DBVHWidePerfRebuildResetInserted, .run = &DBVHWidePerfRebuildRun },
        { .init = &DBVHWidePerfQueryInitShuffled, .reset = &DBVHWidePerfRebuildResetMoved, .run = &DBVHWidePerfRebuildRun },
        { .init = &DBVHWidePerfQueryInitDBVH3Scene, .reset = &DBVHWidePerfRebuildResetInsertedDBVH3, .run = &DBVHWidePerfRebuildRunDBVH3 },
        { .init = &DBVHWidePerfQueryInitDBVH3Shuffled, .reset = &DBVHWidePerfRebuildResetInsertedDBVH3, .run = &DBVHWidePerfRebuildRunDBVH3 },
        { .init = &DBVHWidePerfQueryInitDBVH3Shuffled, .reset = &DBVHWidePerfRebuildResetMovedDBVH3, .run = &DBVHWidePerfRebuildRunDBVH3 },
    };

    for (u32 k = 0; k < 6; ++k)
    {
        struct DBVHWidePerfQueryInput *in = rebuild[k].init();
        for (u32 repetition = 0; repetition < 3; ++repetition)
        {
            rebuild[k].reset(in);
            rebuild[k].run(in);
        }

        const u64 leaves = DBVHWidePerfRebuildSettle(in);
        if (in->tree == DBVH_WIDE_PERF_TREE_WIDE)
        {
            DBVHWideValidate(&in->wide);
            TEST_TRUE(0 < leaves && leaves <= DBVH_WIDE_PERF_COUNT);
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

        DBVHWidePerfQueryFree(in);
    }
    TEST_TRUE(ok);

    return output;
}

struct test_PerformanceSerial bvh_serial_test[] =
{
    { .id = "DBVHWideInsert, scene order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfRun, .test_init = &DBVHWidePerfInitScene, .test_reset = &DBVHWidePerfReset, .test_free = &DBVHWidePerfFree },
    { .id = "DBVHWideInsert, shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfRun, .test_init = &DBVHWidePerfInitShuffled, .test_reset = &DBVHWidePerfReset, .test_free = &DBVHWidePerfFree },
    { .id = "DBVHWideRemove + DBVHWideInsert, pool order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfMoveRun, .test_init = &DBVHWidePerfInitMove, .test_reset = &DBVHWidePerfMoveReset, .test_free = &DBVHWidePerfFree },
    { .id = "DBVHWideRemove + DBVHWideInsert, shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfMoveRun, .test_init = &DBVHWidePerfInitMoveShuffled, .test_reset = &DBVHWidePerfMoveReset, .test_free = &DBVHWidePerfFree },
    { .id = "DBVHWideReinsertGreedy, pool order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfReinsertRun, .test_init = &DBVHWidePerfInitMove, .test_reset = &DBVHWidePerfMoveReset, .test_free = &DBVHWidePerfFree },
    { .id = "DBVHWideReinsertGreedy, shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfReinsertRun, .test_init = &DBVHWidePerfInitMoveShuffled, .test_reset = &DBVHWidePerfMoveReset, .test_free = &DBVHWidePerfFree },
    { .id = "DBVHWideQuery, inserted in scene order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRun, .test_init = &DBVHWidePerfQueryInitScene, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery, inserted shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRun, .test_init = &DBVHWidePerfQueryInitShuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery, inserted in scene order, queries shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRun, .test_init = &DBVHWidePerfQueryInitSceneRandom, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery, inserted in scene order, moved", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRun, .test_init = &DBVHWidePerfQueryInitSceneMoved, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery, inserted shuffled, moved", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRun, .test_init = &DBVHWidePerfQueryInitShuffledMoved, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3Query, inserted in scene order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Scene, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3Query, inserted shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Shuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "BVHQuery, inserted in scene order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH, .test_init = &DBVHWidePerfQueryInitDBVHScene, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "BVHQuery, inserted shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH, .test_init = &DBVHWidePerfQueryInitDBVHShuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery, nothing met", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRun, .test_init = &DBVHWidePerfQueryInitNothing, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3Query, nothing met", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Nothing, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "BVHQuery, nothing met", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH, .test_init = &DBVHWidePerfQueryInitDBVHNothing, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery on greater body, inserted in scene order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRun, .test_init = &DBVHWidePerfQueryInitScene, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery on greater body, inserted shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRun, .test_init = &DBVHWidePerfQueryInitShuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery on greater body, inserted in scene order, moved", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRun, .test_init = &DBVHWidePerfQueryInitSceneMoved, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery on greater body, inserted shuffled, moved", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRun, .test_init = &DBVHWidePerfQueryInitShuffledMoved, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3QueryOnGreaterBody, inserted in scene order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Scene, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3QueryOnGreaterBody, inserted shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Shuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted in scene order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRunDBVH, .test_init = &DBVHWidePerfQueryInitDBVHScene, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRunDBVH, .test_init = &DBVHWidePerfQueryInitDBVHShuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery, inserted in scene order, one rebuild round", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRun, .test_init = &DBVHWidePerfQueryInitRebuiltScene, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery, inserted shuffled, one rebuild round", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRun, .test_init = &DBVHWidePerfQueryInitRebuiltShuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery, inserted shuffled, 8 rebuild rounds", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRun, .test_init = &DBVHWidePerfQueryInitRebuilt8Shuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3Query, inserted in scene order, one rebuild sweep", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3RebuiltScene, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3Query, inserted shuffled, one rebuild sweep", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3RebuiltShuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3Query, inserted in scene order, 8 rebuild sweeps", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Rebuilt8Scene, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3Query, inserted shuffled, 8 rebuild sweeps", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfQueryRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Rebuilt8Shuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWideQuery on greater body, inserted shuffled, one rebuild round", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRun, .test_init = &DBVHWidePerfQueryInitRebuiltShuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVH3QueryOnGreaterBody, inserted shuffled, 8 rebuild sweeps", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfGreaterBodyRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Rebuilt8Shuffled, .test_reset = &DBVHWidePerfQueryReset, .test_free = &DBVHWidePerfQueryFree },
    { .id = "DBVHWide rebuild round, after the inserts in scene order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfRebuildRun, .test_init = &DBVHWidePerfQueryInitScene, .test_reset = &DBVHWidePerfRebuildResetInserted, .test_free = &DBVHWidePerfRebuildFree },
    { .id = "DBVHWide rebuild round, after the inserts shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfRebuildRun, .test_init = &DBVHWidePerfQueryInitShuffled, .test_reset = &DBVHWidePerfRebuildResetInserted, .test_free = &DBVHWidePerfRebuildFree },
    { .id = "DBVHWide rebuild round, steady", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfRebuildRun, .test_init = &DBVHWidePerfQueryInitShuffled, .test_reset = &DBVHWidePerfRebuildResetMoved, .test_free = &DBVHWidePerfRebuildFree },
    { .id = "DBVH3 rebuild sweep, after the inserts in scene order", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfRebuildRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Scene, .test_reset = &DBVHWidePerfRebuildResetInsertedDBVH3, .test_free = &DBVHWidePerfRebuildFree },
    { .id = "DBVH3 rebuild sweep, after the inserts shuffled", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfRebuildRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Shuffled, .test_reset = &DBVHWidePerfRebuildResetInsertedDBVH3, .test_free = &DBVHWidePerfRebuildFree },
    { .id = "DBVH3 rebuild sweep, steady", .size = DBVH_WIDE_PERF_COUNT, .test = &DBVHWidePerfRebuildRunDBVH3, .test_init = &DBVHWidePerfQueryInitDBVH3Shuffled, .test_reset = &DBVHWidePerfRebuildResetMovedDBVH3, .test_free = &DBVHWidePerfRebuildFree },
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
