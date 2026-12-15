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
Bounding volume hierarchies (ds_bvh.c): the dynamic BVH's queries against brute force over the leaves through
inserts, removals and re-inserts, its invariants (BVHValidate), its serialization, and the mesh BVH's leaves.
*/

#define BVH_TEST_LEAF_MAX 256

struct BVHTestLeaf
{
    struct aabb box;
    u32 body;
    u32 node;       /* BVHInsert's index, U32_MAX when not in the tree */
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

/* the category, the filter and the group shape i is inserted with */
static u32 BVHTestCategory(const u32 i)
{
    return (u32) 1 << (i % 32);
}

static u32 BVHTestFilter(const u32 i)
{
    return (u32) 1 << ((7*i + 3) % 32);
}

static i32 BVHTestGroup(const u32 i)
{
    return (i32) (i % 5) - 2;
}

#define BVH_TEST_CATEGORY_A   ((u32) 1 << 0)
#define BVH_TEST_CATEGORY_B   ((u32) 1 << 31)     /* the highest bit of a category */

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
BVHAlloc, BVHFlush, BVHFree, on the heap (the leaf pool grows) and on an arena: a new tree holds an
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
            bvh = BVHAlloc(NULL, 16, 64, g_config->thread_count, GROWABLE);
        }
        else
        {
            bvh = BVHAlloc(env->mem_1, 16, 16, g_config->thread_count, NOT_GROWABLE);
        }
        ok = ok && bvh.leaf.count == 0 && bvh.node.shared.a_count_max == 1 && DBVHTestRootEmpty(&bvh);

        for (u32 i = 0; i < fill[pass]; ++i)
        {
            ds_PoolAdd(bvh.leaf);
            ds_TPoolAdd(bvh.node);
        }
        bvh.node.buf[BVH_ROOT].count = fill[pass];
        bvh.node.buf[BVH_ROOT].flags = BVH_SLOTS_ALLOCATED_MASK;
        ok = ok && bvh.leaf.count == fill[pass] && bvh.node.shared.a_count_max == fill[pass] + 1;

        BVHFlush(&bvh);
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
leaf[i].node, i < count, is BVHInsert's index for shape i of body leaf[i].body, or U32_MAX while the shape is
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
        const u32 same_filter = l->category == BVHTestCategory(i) && l->filter == BVHTestFilter(i) && l->group == BVHTestGroup(i);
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
BVHInsert of BVH_TEST_LEAF_MAX leaves, BVHValidate and DBVHTestTreeHolds after every insert: boxes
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
            bvh = BVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        }
        else
        {
            bvh = BVHAlloc(env->mem_1, count, count, g_config->thread_count, NOT_GROWABLE);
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
            leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, BVHTestCategory(i), BVHTestFilter(i), BVHTestGroup(i));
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
BVHInsert and BVHRemove, BVHValidate and DBVHTestTreeHolds after every call:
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
            bvh = BVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
        }
        else
        {
            bvh = BVHAlloc(env->mem_1, count, count, g_config->thread_count, NOT_GROWABLE);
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

                leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, BVHTestCategory(i), BVHTestFilter(i), BVHTestGroup(i));
            }
            else
            {
                BVHRemove(&bvh, leaf[i].node);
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
BVHReinsertGreedy, BVHValidate and DBVHTestTreeHolds after every call; the leaf keeps its index.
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
        struct BVH bvh = BVHAlloc(NULL, 4, 4, g_config->thread_count, GROWABLE);
        for (u32 i = 0; i < count; ++i)
        {
            leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
            leaf[i].body = (u32) RngU64Range(0, 63);
            leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, BVHTestCategory(i), BVHTestFilter(i), BVHTestGroup(i));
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
            BVHReinsertGreedy(&bvh, leaf[i].node, &leaf[i].box);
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
        struct BVH bvh = BVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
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
            leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, BVHTestCategory(i), BVHTestFilter(i), BVHTestGroup(i));
        }
        BVHValidate(&bvh);

        for (u32 step = 0; step < 6000 && ok; ++step)
        {
            const u32 i = (u32) RngU64Range(0, count - 1);
            const u32 kind = (u32) RngU64Range(0, 9);
            if (leaf[i].node == U32_MAX)
            {
                leaf[i].box = BVHTestRandomBox(50.0f, 1.0f);
                leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, BVHTestCategory(i), BVHTestFilter(i), BVHTestGroup(i));
            }
            else if (kind == 0)
            {
                BVHRemove(&bvh, leaf[i].node);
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

                BVHReinsertGreedy(&bvh, leaf[i].node, &box);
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
BVHQuery with box, query_category, filter and group against brute force over the leaves, as a set; found[i] is
set for every shape i returned. Shape i, in the tree iff leaf[i].node != U32_MAX, has category[i], leaf_filter[i]
and BVHTestGroup(i). It is expected iff its box overlaps box (touching included) and it passes the leaf rule (the
same non-zero group: only a positive one; otherwise a category sharing no bit with filter and a leaf filter sharing
no bit with query_category).
*/
static u32 DBVHTestQueryAgrees(struct arena *mem, u8 found[BVH_TEST_LEAF_MAX], const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 *leaf_filter, const u32 count, const struct aabb *box, const u32 query_category, const u32 filter, const i32 group)
{
    u32 ok = 1;
    memset(found, 0, BVH_TEST_LEAF_MAX);
    ArenaPushRecord(mem);
    const ds_Array(u32) set = BVHQuery(mem, bvh, box, query_category, filter, group);
    for (u32 i = 0; i < set.length; ++i)
    {
        if (set.buf[i] >= count || found[set.buf[i]])
        {
            fprintf(stderr, "wide query (category %08x, filter %08x, group %d): shape %u out of range or returned twice\n", query_category, filter, group, set.buf[i]);
            ok = 0;
            break;
        }

        found[set.buf[i]] = 1;
    }

    for (u32 i = 0; i < count; ++i)
    {
        u32 expected = (leaf[i].node != U32_MAX) && AabbTest(box, &leaf[i].box);
        const i32 leaf_group = BVHTestGroup(i);
        if (leaf_group == group && leaf_group != 0)
        {
            if (leaf_group < 0)
            {
                expected = 0;
            }
        }
        else if ((category[i] & filter) || (query_category & leaf_filter[i]))
        {
            expected = 0;
        }

        if (expected != found[i])
        {
            fprintf(stderr, "wide query (category %08x, filter %08x, group %d): shape %u (category %08x, filter %08x, group %d) %s\n",
                query_category, filter, group, i, category[i], leaf_filter[i], leaf_group, found[i] ? "returned" : "missing");
            ok = 0;
        }
    }
    ArenaPopRecord(mem);

    return ok;
}

/* DBVHTestQueryAgrees for every leaf in the tree, with its box and group, and each of the four filters as filter and as query category */
static u32 DBVHTestQueryPass(struct arena *mem, const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 *leaf_filter, const u32 count)
{
    const u32 filter_set[4] = { 0, BVH_TEST_CATEGORY_A, BVH_TEST_CATEGORY_B, BVH_TEST_CATEGORY_A | BVH_TEST_CATEGORY_B };
    u8 found[BVH_TEST_LEAF_MAX];
    u32 ok = 1;
    for (u32 q = 0; q < count; ++q)
    {
        if (leaf[q].node == U32_MAX)
        {
            continue;
        }

        for (u32 c = 0; c < 4; ++c)
        {
            for (u32 k = 0; k < 4; ++k)
            {
                const u32 agrees = DBVHTestQueryAgrees(mem, found, bvh, leaf, category, leaf_filter, count, &leaf[q].box, filter_set[c], filter_set[k], BVHTestGroup(q));
                ok = ok && agrees;
            }
        }
    }

    return ok;
}

/*
BVHQuery against brute force: random leaves of no category, A, B or both, of no filter, A, B or both (independent
of the category) and of groups -2 to 2.
    1. the empty tree returns nothing;
    2. DBVHTestQueryPass holds after the inserts, after every leaf got a new box by BVHReinsertGreedy,
       after every other leaf is removed, and after those are inserted again, moved;
    3. a box that only touches a leaf's box on one face returns that leaf.
*/
struct test_Output DBVHQueryTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, BVH_TEST_CATEGORY_A, BVH_TEST_CATEGORY_B, BVH_TEST_CATEGORY_A | BVH_TEST_CATEGORY_B };
    struct BVH bvh = BVHAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 category[BVH_TEST_LEAF_MAX];
    u32 leaf_filter[BVH_TEST_LEAF_MAX];
    u8 found[BVH_TEST_LEAF_MAX];
    const u32 count = BVH_TEST_LEAF_MAX;

    const struct aabb everything = { .min = V3(-100.0f, -100.0f, -100.0f), .max = V3(100.0f, 100.0f, 100.0f) };
    ArenaPushRecord(env->mem_1);
    const ds_Array(u32) none = BVHQuery(env->mem_1, &bvh, &everything, 0, 0, 0);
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
        leaf_filter[i] = category_set[(i / 4) % 4];
        leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, category[i], leaf_filter[i], BVHTestGroup(i));
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestQueryPass(env->mem_1, &bvh, leaf, category, leaf_filter, count);

    u64 everything_count = 0;
    ok = ok && DBVHTestQueryAgrees(env->mem_1, found, &bvh, leaf, category, leaf_filter, count, &everything, 0, 0, 0);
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
        ok = ok && DBVHTestQueryAgrees(env->mem_1, found, &bvh, leaf, category, leaf_filter, count, &touching, 0, 0, 0);
        ok = ok && found[q];
    }

    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        BVHReinsertGreedy(&bvh, leaf[i].node, &leaf[i].box);
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestQueryPass(env->mem_1, &bvh, leaf, category, leaf_filter, count);

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        BVHRemove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestQueryPass(env->mem_1, &bvh, leaf, category, leaf_filter, count);

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, category[i], leaf_filter[i], BVHTestGroup(i));
        }
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestQueryPass(env->mem_1, &bvh, leaf, category, leaf_filter, count);

    BVHFree(&bvh);
    TEST_TRUE(ok);

    return output;
}

/*
DBVHQueryOnGreaterBody for the leaf of shape q (its box, category, filter, group and body) against brute force
over the leaves, as a set: the shapes BVHQuery returns (DBVHTestQueryAgrees) that are of a greater body than q's,
or of another body and not dirty.
*/
static u32 DBVHTestGreaterBodyAgrees(struct arena *mem, const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 *leaf_filter, const u32 count, const u32 q, const struct ds_BitSet *dirty)
{
    u8 found[BVH_TEST_LEAF_MAX] = { 0 };
    u32 ok = 1;
    ArenaPushRecord(mem);
    const struct BVHLeaf *probe = bvh->leaf.buf + leaf[q].node;
    const ds_Array(u32) set = DBVHQueryOnGreaterBody(mem, bvh, probe, dirty);
    for (u32 i = 0; i < set.length; ++i)
    {
        if (set.buf[i] >= count || found[set.buf[i]])
        {
            fprintf(stderr, "wide greater-body query %u: shape %u out of range or returned twice\n", q, set.buf[i]);
            ok = 0;
            break;
        }

        found[set.buf[i]] = 1;
    }

    const i32 q_group = BVHTestGroup(q);
    for (u32 i = 0; i < count; ++i)
    {
        u32 expected = (leaf[i].node != U32_MAX) && AabbTest(&leaf[q].box, &leaf[i].box);
        const i32 group = BVHTestGroup(i);
        if (group == q_group && group != 0)
        {
            if (group < 0)
            {
                expected = 0;
            }
        }
        else if ((category[i] & leaf_filter[q]) || (category[q] & leaf_filter[i]))
        {
            expected = 0;
        }

        if (!(leaf[q].body < leaf[i].body || (leaf[q].body != leaf[i].body && !ds_BitSetGet(dirty, i))))
        {
            expected = 0;
        }

        if (expected != found[i])
        {
            fprintf(stderr, "wide greater-body query %u (body %u, category %08x, filter %08x): shape %u (body %u, category %08x, filter %08x, group %d, dirty %u) %s\n",
                q, leaf[q].body, category[q], leaf_filter[q], i, leaf[i].body, category[i], leaf_filter[i], group, (u32) ds_BitSetGet(dirty, i), found[i] ? "returned" : "missing");
            ok = 0;
        }
    }
    ArenaPopRecord(mem);

    return ok;
}

/* DBVHTestGreaterBodyAgrees for every leaf in the tree */
static u32 DBVHTestGreaterBodyPass(struct arena *mem, const struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 *category, const u32 *leaf_filter, const u32 count, const struct ds_BitSet *dirty)
{
    u32 ok = 1;
    for (u32 q = 0; q < count; ++q)
    {
        if (leaf[q].node == U32_MAX)
        {
            continue;
        }

        const u32 agrees = DBVHTestGreaterBodyAgrees(mem, bvh, leaf, category, leaf_filter, count, q, dirty);
        ok = ok && agrees;
    }

    return ok;
}

/*
DBVHQueryOnGreaterBody against brute force: random leaves of 64 bodies, of no
category, A, B or both, of no filter, A, B or both and of groups -2 to 2, about half the shapes dirty. DBVHTestGreaterBodyPass holds
after the inserts, after every leaf got a new box by BVHReinsertGreedy, after every other leaf is removed,
after those are inserted again, moved, and then with every shape dirty and with none.
*/
struct test_Output DBVHQueryOnGreaterBodyTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 category_set[4] = { 0, BVH_TEST_CATEGORY_A, BVH_TEST_CATEGORY_B, BVH_TEST_CATEGORY_A | BVH_TEST_CATEGORY_B };
    struct BVH bvh = BVHAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 category[BVH_TEST_LEAF_MAX];
    u32 leaf_filter[BVH_TEST_LEAF_MAX];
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
        leaf_filter[i] = category_set[(i / 4) % 4];
        leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, category[i], leaf_filter[i], BVHTestGroup(i));
        const u32 bit = (u32) RngU64Range(0, 1);
        ds_BitSetSet(&dirty, i, bit);
    }
    BVHValidate(&bvh);
    u32 ok = DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, leaf_filter, count, &dirty);

    for (u32 k = 0; k < count; ++k)
    {
        const u32 i = (k * 37) % count;
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        BVHReinsertGreedy(&bvh, leaf[i].node, &leaf[i].box);
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, leaf_filter, count, &dirty);

    for (u32 k = 0; k < count; k += 2)
    {
        const u32 i = (k * 37) % count;
        BVHRemove(&bvh, leaf[i].node);
        leaf[i].node = U32_MAX;
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, leaf_filter, count, &dirty);

    for (u32 i = 0; i < count; ++i)
    {
        if (leaf[i].node == U32_MAX)
        {
            leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, category[i], leaf_filter[i], BVHTestGroup(i));
        }
    }
    BVHValidate(&bvh);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, leaf_filter, count, &dirty);

    ds_BitSetClear(&dirty, 1);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, leaf_filter, count, &dirty);

    ds_BitSetClear(&dirty, 0);
    ok = ok && DBVHTestGreaterBodyPass(env->mem_1, &bvh, leaf, category, leaf_filter, count, &dirty);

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
BVHSubtreesOnWalk with a leaf budget of 1, calls times: a call returns one subtree, the one after the subtree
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
        const ds_Array(u32) set = BVHSubtreesOnWalk(mem, walk, bvh, subtree_limit, 1);
        if (set.length == 0)
        {
            const ds_Array(u32) again = BVHSubtreesOnWalk(mem, walk, bvh, subtree_limit, 1);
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
BVHSubtreesOnWalk:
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

    struct BVH bvh = BVHAlloc(NULL, 16, BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < 4; ++i)
    {
        ArenaPushRecord(env->mem_1);
        const ds_Array(u32) none = BVHSubtreesOnWalk(env->mem_1, &walk, &bvh, 3, 100);
        const ds_Array(u32) root = BVHSubtreesOnWalk(env->mem_1, &walk, &bvh, 8, 100);
        if (none.length != 0 || root.length != 1 || root.buf[0] != BVH_ROOT || walk.path != 0 || walk.depth != 0 || walk.next != BVH_DOWN_0)
        {
            fprintf(stderr, "walk on a tree of %u leaves: %u subtrees under a limit of 3, %u under a limit of 8, expected 0 and the root\n", i, (u32) none.length, (u32) root.length);
            ok = 0;
        }
        ArenaPopRecord(env->mem_1);

        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].node = BVHInsert(&bvh, i, i, &leaf[i].box, 0, 0, 0);
    }

    for (u32 i = 4; i < count; ++i)
    {
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].node = BVHInsert(&bvh, i, i, &leaf[i].box, 0, 0, 0);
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
    const ds_Array(u32) hundred = BVHSubtreesOnWalk(env->mem_1, &fresh, &bvh, 8, 100);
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
        const ds_Array(u32) all = BVHSubtreesOnWalk(env->mem_1, &fresh, &bvh, 8, U32_MAX);
        const u32 every_one = DBVHTestWalkSetIs(all, subtree, subtree_count, 0, subtree_count);
        const u32 at_root = (fresh.depth == 0 && fresh.next == BVH_UP);
        const ds_Array(u32) none = BVHSubtreesOnWalk(env->mem_1, &fresh, &bvh, 8, U32_MAX);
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
        BVHSubtreesOnWalk(env->mem_1, &walk, &bvh, 8, 5 + 9*round);
        ArenaPopRecord(env->mem_1);
        for (u32 k = round % 2; k < count; k += 2)
        {
            BVHRemove(&bvh, leaf[k].node);
        }

        for (u32 k = round % 2; k < count; k += 2)
        {
            leaf[k].box = BVHTestRandomBox(10.0f, 1.0f);
            leaf[k].node = BVHInsert(&bvh, k, k, &leaf[k].box, 0, 0, 0);
        }
        BVHValidate(&bvh);
        ok = ok && DBVHTestWalk(env->mem_1, &walk, &bvh, 8, 2*count);
    }
    BVHFree(&bvh);

    /*
    Box 0 and three small far boxes fill the root; 250 boxes, each inside the one before, then go down slot 0,
    three to a node; a second box beside two of the far ones makes two nodes of two leaves under the root.
    */
    struct BVH deep = BVHAlloc(NULL, 16, 2*BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
    const v3 far_center[3] = { V3(1000.0f, 0.0f, 0.0f), V3(0.0f, 1000.0f, 0.0f), V3(0.0f, 0.0f, 1000.0f) };
    u32 shape = 0;
    for (u32 i = 0; i < 251; ++i)
    {
        const f32 half = 100.0f - 0.25f * (f32) i;
        const struct aabb box = { .min = V3(-half, -half, -half), .max = V3(half, half, half) };
        BVHInsert(&deep, shape, shape, &box, 0, 0, 0);
        shape += 1;
        for (u32 k = 0; i == 0 && k < 3; ++k)
        {
            const struct aabb small_box = { .min = V3Sub(far_center[k], V3(0.1f, 0.1f, 0.1f)), .max = V3Add(far_center[k], V3(0.1f, 0.1f, 0.1f)) };
            BVHInsert(&deep, shape, shape, &small_box, 0, 0, 0);
            shape += 1;
        }
    }

    for (u32 k = 0; k < 2; ++k)
    {
        const struct aabb beside = { .min = V3Add(far_center[k], V3(0.4f, 0.4f, 0.4f)), .max = V3Add(far_center[k], V3(0.6f, 0.6f, 0.6f)) };
        BVHInsert(&deep, shape, shape, &beside, 0, 0, 0);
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
BVHSubtreeRebuild on the subtrees BVHSubtreesOnWalk returns, BVHValidate and DBVHTestTreeHolds
after every rebuild: boxes scattered, crowded, and all the same box (every bin's leaves fall in one sub-bin);
subtree limits of 4, 16, 64 and every leaf (the root alone is rebuilt); two rounds, the second over the tree the
first one made. Then every leaf but three is removed and the root is rebuilt: its three leaves take slots 0 to 2.
Then those three are removed and the root is rebuilt: the empty tree stays empty.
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
        struct BVH bvh = BVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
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
            leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, BVHTestCategory(i), BVHTestFilter(i), BVHTestGroup(i));
        }

        for (u32 round = 0; round < 2; ++round)
        {
            ArenaPushRecord(env->mem_1);
            struct BVHWalk walk = { 0 };
            const ds_Array(u32) subtrees = BVHSubtreesOnWalk(env->mem_1, &walk, &bvh, limit[pass / 3], count);
            if (subtrees.length == 0)
            {
                fprintf(stderr, "rebuild: pass %u, round %u: the walk returned no subtree\n", pass, round);
                ok = 0;
            }

            for (u32 s = 0; s < subtrees.length; ++s)
            {
                BVHSubtreeRebuild(env->mem_1, &bvh, subtrees.buf[s]);
                BVHValidate(&bvh);
                ok = ok && DBVHTestTreeHolds(&bvh, leaf, count);
            }
            ArenaPopRecord(env->mem_1);
        }

        for (u32 i = 3; i < count; ++i)
        {
            BVHRemove(&bvh, leaf[i].node);
            leaf[i].node = U32_MAX;
        }

        BVHSubtreeRebuild(env->mem_1, &bvh, BVH_ROOT);
        BVHValidate(&bvh);
        ok = ok && DBVHTestTreeHolds(&bvh, leaf, count);
        const struct BVHNode *root = bvh.node.buf + BVH_ROOT;
        if (root->count != 3 || (root->flags & BVH_SLOTS_ALLOCATED_MASK) != 0x7)
        {
            const u32 slots = root->flags & BVH_SLOTS_ALLOCATED_MASK;
            fprintf(stderr, "rebuild: pass %u: a root of three leaves holds %u leaves in slots %x\n", pass, root->count, slots);
            ok = 0;
        }

        for (u32 i = 0; i < 3; ++i)
        {
            BVHRemove(&bvh, leaf[i].node);
            leaf[i].node = U32_MAX;
        }

        BVHSubtreeRebuild(env->mem_1, &bvh, BVH_ROOT);
        BVHValidate(&bvh);
        const struct BVHNode *empty = bvh.node.buf + BVH_ROOT;
        if (empty->count != 0 || (empty->flags & BVH_SLOTS_ALLOCATED_MASK) != 0)
        {
            const u32 slots = empty->flags & BVH_SLOTS_ALLOCATED_MASK;
            fprintf(stderr, "rebuild: pass %u: an empty root holds %u leaves in slots %x\n", pass, empty->count, slots);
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

/* the depth of the deepest entry of DBVHTestLine's line; 0 for a root of at most subtree_limit leaves */
static u32 DBVHTestLineDeepest(const struct BVH *bvh, const u32 subtree_limit)
{
    u32 line[2*BVH_TEST_LEAF_MAX];
    u32 free[2*BVH_TEST_LEAF_MAX];
    const struct BVHNode *nodes = bvh->node.buf;
    u32 line_count = 0;
    u32 free_count = 0;
    if (nodes[BVH_ROOT].count > subtree_limit)
    {
        line_count = DBVHTestLine(line, free, &free_count, bvh, subtree_limit, BVH_ROOT, 0);
    }

    u32 deepest = 0;
    for (u32 i = 0; i < line_count; ++i)
    {
        u32 at = U32_MAX;
        if (line[i] & BVH_LEAF)
        {
            at = bvh->leaf.buf[line[i] & ~BVH_LEAF].parent;
        }
        else
        {
            at = nodes[line[i]].parent;
        }

        u32 depth = 1;
        while (at != BVH_ROOT)
        {
            at = nodes[at].parent;
            depth += 1;
        }
        deepest = U32Max(deepest, depth);
    }

    return deepest;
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
BVHTopRebuild at subtree_limit (a limit under 4 is 4). 1 if it returns the length of DBVHTestLine's line (0
for a root of at most that many leaves), the tree is valid and holds its leaves (BVHValidate,
DBVHTestTreeHolds), every entry of that line has kept its slot's box, and every node below the line is as it
was (an entry node but for its parent and its slot in it).
*/
static u32 DBVHTestTopRebuild(struct arena *mem, struct BVH *bvh, const struct BVHTestLeaf *leaf, const u32 count, const u32 subtree_limit)
{
    const u32 limit = U32Max(subtree_limit, 4);
    u32 line[2*BVH_TEST_LEAF_MAX];
    u32 free[2*BVH_TEST_LEAF_MAX];
    u32 line_count = 0;
    u32 free_count = 0;
    if (bvh->node.buf[BVH_ROOT].count > limit)
    {
        line_count = DBVHTestLine(line, free, &free_count, bvh, limit, BVH_ROOT, 0);
    }

    ArenaPushRecord(mem);
    const u32 node_count = bvh->node.shared.a_count_max;
    /* the nodes below the line's entries only: a free slot must not be read */
    struct BVHNode *before = ArenaPushAligned(mem, node_count*sizeof(struct BVHNode), DS_CACHE_LINE);
    u32 stack[2*BVH_TEST_LEAF_MAX];
    for (u32 i = 0; i < line_count; ++i)
    {
        if (line[i] & BVH_LEAF)
        {
            continue;
        }

        u32 sc = 1;
        stack[0] = line[i];
        while (sc)
        {
            sc -= 1;
            const u32 at = stack[sc];
            before[at] = bvh->node.buf[at];
            for (u32 s = 0; s < 4; ++s)
            {
                const u32 child = bvh->node.buf[at].child[s];
                if (child != U32_MAX && !(child & BVH_LEAF))
                {
                    stack[sc] = child;
                    sc += 1;
                }
            }
        }
    }

    struct aabb *entry_box = ArenaPush(mem, (line_count + 1)*sizeof(struct aabb));
    for (u32 i = 0; i < line_count; ++i)
    {
        entry_box[i] = DBVHTestSlotBox(bvh, line[i]);
    }

    const u32 entries = BVHTopRebuild(mem, bvh, subtree_limit);
    BVHValidate(bvh);
    u32 ok = DBVHTestTreeHolds(bvh, leaf, count);
    if (entries != line_count)
    {
        fprintf(stderr, "top rebuild under a limit of %u: returned %u, the line holds %u entries\n", subtree_limit, entries, line_count);
        ok = 0;
    }

    const struct BVHNode *nodes = bvh->node.buf;
    for (u32 i = 0; ok && i < line_count; ++i)
    {
        const u32 entry = line[i];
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
            u32 same = now->count == was->count && (now->flags & BVH_SLOTS_ALLOCATED_MASK) == (was->flags & BVH_SLOTS_ALLOCATED_MASK);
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
BVHTopRebuild (DBVHTestTopRebuild):
    1. trees of 0 to 16 leaves, limit 4: nothing to rebuild up to four leaves, then lines of at most four entries
       (placed in the root) and of a few more; the 16 leaves again under a limit of 0, which is 4;
    2. boxes scattered, crowded, and all the same box (every item falls in one sub-bin), limits of 4, 16 and 64:
       three rebuilds, the second and third over the tree the one before made; then half of the leaves removed
       (free slots above the line) and one more;
    3. nested boxes, limit 4: the tree 84 levels deep, its deepest line entry more than 32 levels down, comes out
       with that entry at most 10 levels down.
*/
struct test_Output DBVHTopRebuildTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const u32 count = BVH_TEST_LEAF_MAX;
    const u32 limit[3] = { 4, 16, 64 };
    struct BVHTestLeaf leaf[BVH_TEST_LEAF_MAX];
    u32 ok = 1;

    for (u32 i = 0; i < count; ++i)
    {
        leaf[i].node = U32_MAX;
    }

    struct BVH few = BVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < 16; ++i)
    {
        ok = ok && DBVHTestTopRebuild(env->mem_1, &few, leaf, count, 4);
        leaf[i].box = BVHTestRandomBox(10.0f, 1.0f);
        leaf[i].body = (u32) RngU64Range(0, 63);
        leaf[i].node = BVHInsert(&few, leaf[i].body, i, &leaf[i].box, BVHTestCategory(i), BVHTestFilter(i), BVHTestGroup(i));
    }
    ok = ok && DBVHTestTopRebuild(env->mem_1, &few, leaf, count, 4);
    ok = ok && DBVHTestTopRebuild(env->mem_1, &few, leaf, count, 0);
    BVHFree(&few);

    for (u32 pass = 0; pass < 3*3; ++pass)
    {
        const u32 boxes = pass % 3;
        struct BVH bvh = BVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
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
            leaf[i].node = BVHInsert(&bvh, leaf[i].body, i, &leaf[i].box, BVHTestCategory(i), BVHTestFilter(i), BVHTestGroup(i));
        }

        for (u32 round = 0; round < 3; ++round)
        {
            ok = ok && DBVHTestTopRebuild(env->mem_1, &bvh, leaf, count, limit[pass / 3]);
        }

        for (u32 k = pass % 2; k < count; k += 2)
        {
            BVHRemove(&bvh, leaf[k].node);
            leaf[k].node = U32_MAX;
        }
        BVHValidate(&bvh);
        ok = ok && DBVHTestTopRebuild(env->mem_1, &bvh, leaf, count, limit[pass / 3]);
        BVHFree(&bvh);
    }

    /* Box 0 and three small far boxes fill the root; 250 boxes, each inside the one before, go down slot 0, three to a node. */
    struct BVH deep = BVHAlloc(NULL, 16, 2*BVH_TEST_LEAF_MAX, g_config->thread_count, GROWABLE);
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
        leaf[shape].node = BVHInsert(&deep, shape, shape, &leaf[shape].box, BVHTestCategory(shape), BVHTestFilter(shape), BVHTestGroup(shape));
        shape += 1;
        for (u32 k = 0; i == 0 && k < 3; ++k)
        {
            leaf[shape].box = (struct aabb)
            {
                .min = V3Sub(far_center[k], V3(0.1f, 0.1f, 0.1f)),
                .max = V3Add(far_center[k], V3(0.1f, 0.1f, 0.1f)),
            };
            leaf[shape].body = shape;
            leaf[shape].node = BVHInsert(&deep, shape, shape, &leaf[shape].box, BVHTestCategory(shape), BVHTestFilter(shape), BVHTestGroup(shape));
            shape += 1;
        }
    }
    BVHValidate(&deep);

    const u32 deepest_before = DBVHTestLineDeepest(&deep, 4);
    ok = ok && DBVHTestTopRebuild(env->mem_1, &deep, leaf, count, 4);
    const u32 deepest = DBVHTestLineDeepest(&deep, 4);
    if (deepest_before <= 32 || deepest > 10)
    {
        fprintf(stderr, "top rebuild: the nested tree's deepest entry is %u levels down before the rebuild and %u after, expected more than 32 and at most 10\n",
            deepest_before, deepest);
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
       recursion's, the relative cost is the cost over the cost after BVHSubtreeRebuild from the root, and 1 after
       that rebuild. (Lattice boxes of one node never fall in a single sub-bin, so the rebuilt tree's nodes do not
       depend on the order its leaves are gathered in.)
*/
struct test_Output BVHCostTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    u32 ok = 1;

    struct BVH point = BVHAlloc(NULL, 4, 8, g_config->thread_count, GROWABLE);
    ok = ok && BVHCost(&point) == 0.0f && BVHCostRelativeBaseline(env->mem_1, &point) == 1.0f;
    const struct aabb point_box = { .min = V3(1.0f, 2.0f, 3.0f), .max = V3(1.0f, 2.0f, 3.0f) };
    BVHInsert(&point, 0, 0, &point_box, 0, 0, 0);
    ok = ok && BVHCost(&point) == 0.0f && BVHCostRelativeBaseline(env->mem_1, &point) == 1.0f;
    BVHFree(&point);

    struct BVH row = BVHAlloc(NULL, 4, 8, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < 4; ++i)
    {
        const f32 x = 10.0f*(f32) i;
        const struct aabb box = { .min = V3(x - 0.5f, -0.5f, -0.5f), .max = V3(x + 0.5f, 0.5f, 0.5f) };
        BVHInsert(&row, i, i, &box, 0, 0, 0);
        ok = ok && (i != 0 || BVHCost(&row) == 6.0f);
    }
    ok = ok && BVHCost(&row) == 126.0f;

    const struct aabb fifth = { .min = V3(10.5f, -0.5f, -0.5f), .max = V3(11.5f, 0.5f, 0.5f) };
    BVHInsert(&row, 4, 4, &fifth, 0, 0, 0);
    BVHValidate(&row);
    ok = ok && BVHCost(&row) == 136.0f && BVHCostRelativeBaseline(env->mem_1, &row) == 1.0f;
    BVHFree(&row);

    /* lattice point (77*i) % 216 is the i'th inserted: 77 and 216 are coprime */
    u32 node[6*6*6];
    const u32 side = 6;
    const u32 count = sizeof(node) / sizeof(node[0]);
    const v3 hw = V3(0.25f, 0.25f, 0.25f);
    struct BVH bvh = BVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
    for (u32 i = 0; i < count; ++i)
    {
        const u32 at = (77*i) % count;
        const v3 c = V3((f32) (at % side), (f32) ((at / side) % side), (f32) (at / (side*side)));
        const struct aabb box = { .min = V3Sub(c, hw), .max = V3Add(c, hw) };
        node[i] = BVHInsert(&bvh, i, i, &box, 0, 0, 0);
    }

    for (u32 i = 0; i < count; i += 5)
    {
        BVHRemove(&bvh, node[i]);
    }
    BVHValidate(&bvh);

    const struct aabb maintained_box = AABBWideUnion(&bvh.node.buf[BVH_ROOT].box);
    const f32 maintained = BVHCost(&bvh);
    const f32 relative = BVHCostRelativeBaseline(env->mem_1, &bvh);
    ok = ok && maintained == (f32) BVHTestCostBelow(&bvh, BVH_ROOT, &maintained_box);

    BVHSubtreeRebuild(env->mem_1, &bvh, BVH_ROOT);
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
    2. 256 random boxes, the tree as inserted and again after BVHSubtreeRebuild from the root: 256 rays, by turns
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

    struct BVH bvh = BVHAlloc(NULL, 4, count, g_config->thread_count, GROWABLE);
    const struct ray along_x = { .origin = V3Zero(), .dir = V3(1.0f, 0.0f, 0.0f) };
    const struct rayAabb along_x_reference = RayAabb(&along_x);
    ArenaPushRecord(env->mem_1);
    struct BVHCastInfo empty = BVHRayCastInit(env->mem_1, &bvh, &along_x);
    ok = BVHTestCastIsNearest(&empty, &along_x_reference, box, 0);
    ArenaPopRecord(env->mem_1);

    for (u32 i = 0; i < count; ++i)
    {
        box[i] = BVHTestRandomBox(10.0f, 1.0f);
        BVHInsert(&bvh, i, i, &box[i], 0, 0, 0);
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

        BVHSubtreeRebuild(env->mem_1, &bvh, BVH_ROOT);
        BVHValidate(&bvh);
    }
    BVHFree(&bvh);

    TEST_TRUE(ok);

    return output;
}

/* the stream's layout, as BVHSerialize writes it: the leaf pool, a node count, the nodes */
#define BVH_TEST_LEAF_BYTES 44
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
        const ds_Array(u32) set_a = BVHQuery(mem, a, &box, 0, 0, 0);
        const ds_Array(u32) set_b = BVHQuery(mem, b, &box, 0, 0, 0);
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
        leaf[i] = BVHInsert(bvh, i, i, box + i, (u32) 1 << (i % 5), (u32) 1 << (i % 7), (i32) (i % 3) - 1);
    }

    for (u32 i = 0; i < count; i += 3)
    {
        BVHRemove(bvh, leaf[i]);
    }

    for (u32 i = 0; i < 40; ++i)
    {
        leaf[3*i] = BVHInsert(bvh, 3*i, 3*i, box + count + i, 1, 0, 0);
    }

    for (u32 i = 0; i < 64; ++i)
    {
        BVHReinsertGreedy(bvh, leaf[3*i + 1], box + count + 40 + i);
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
       removals and 32 re-inserts, then BVHSubtreeRebuild from the root: the same bytes and query results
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

    struct BVH bvh = BVHAlloc(NULL, 4, node_length, g_config->thread_count, GROWABLE);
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

    struct BVH shifted = BVHAlloc(NULL, 4, node_length, g_config->thread_count, GROWABLE);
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
        leaf[count + i] = BVHInsert(&bvh, count + i, count + i, &added, 1, 0, 0);
        ok = (BVHInsert(&read, count + i, count + i, &added, 1, 0, 0) == leaf[count + i]);
    }

    for (u32 i = 0; ok && i < 32; ++i)
    {
        const struct aabb moved = BVHTestRandomBox(10.0f, 1.0f);
        BVHRemove(&bvh, leaf[3*i + 2]);
        BVHRemove(&read, leaf[3*i + 2]);
        BVHReinsertGreedy(&bvh, leaf[count + i], &moved);
        BVHReinsertGreedy(&read, leaf[count + i], &moved);
    }
    BVHValidate(&bvh);
    BVHValidate(&read);
    ok = ok && BVHTestSerializeEqual(env->mem_1, &bvh, &read) && BVHTestQueriesEqual(env->mem_1, &bvh, &read, 64);
    TEST_TRUE(ok);

    BVHSubtreeRebuild(env->mem_1, &bvh, BVH_ROOT);
    BVHSubtreeRebuild(env->mem_1, &read, BVH_ROOT);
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

/*
tri_count triangles on mem, three vertices of their own each: a random centre in the box (-20, -2, -20) to
(20, 2, 20), the corners within 1 of it on every axis. box[i], the caller's, is triangle i's box.
*/
static struct mesh BVHTestMesh(struct arena *mem, struct aabb *box, const u32 tri_count)
{
    struct mesh mesh = { .v_count = 3*tri_count, .tri_count = tri_count };
    mesh.v = ArenaPush(mem, mesh.v_count*sizeof(v3));
    mesh.tri = ArenaPush(mem, tri_count*sizeof(v3u32));
    for (u32 i = 0; i < tri_count; ++i)
    {
        const v3 c = BVHTestRandomV3(V3(-20.0f, -2.0f, -20.0f), V3(20.0f, 2.0f, 20.0f));
        for (u32 k = 0; k < 3; ++k)
        {
            const v3 offset = BVHTestRandomV3(V3(-1.0f, -1.0f, -1.0f), V3(1.0f, 1.0f, 1.0f));
            mesh.v[3*i + k] = V3Add(c, offset);
        }
        mesh.tri[i] = (v3u32) { .buf = { 3*i, 3*i + 1, 3*i + 2 } };
        box[i] = BboxTriangle(mesh.v[3*i], mesh.v[3*i + 1], mesh.v[3*i + 2]);
    }

    return mesh;
}

static u32 BVHTestBoxEqual(const struct aabb *a, const struct aabb *b)
{
    u32 equal = 1;
    for (u32 k = 0; k < 3; ++k)
    {
        equal = equal && a->min.buf[k] == b->min.buf[k] && a->max.buf[k] == b->max.buf[k];
    }

    return equal;
}

/*
1 if mesh's tree holds one leaf per triangle: leaf i is triangle i (shape i, body U32_MAX, category 0, group 0,
the triangle's box box[i]), a walk from the root reaches every leaf once, in a slot whose box is the leaf's, and
both BVHNodeCount and the node slab's length are the number of nodes the walk visits. No triangles: one empty
root. The structure itself is BVHValidate's to check.
*/
static u32 BVHTestMeshTreeHolds(struct arena *mem, const struct mesh *mesh, const struct aabb *box)
{
    const struct BVH *bvh = &mesh->bvh;
    const u32 count = mesh->tri_count;
    if (bvh->leaf.count != count)
    {
        return 0;
    }

    if (count == 0)
    {
        return DBVHTestRootEmpty(bvh);
    }

    u32 ok = 1;
    for (u32 i = 0; i < count; ++i)
    {
        const struct BVHLeaf *leaf = bvh->leaf.buf + i;
        ok = ok && leaf->shape == i && leaf->body == U32_MAX && leaf->category == 0 && leaf->filter == 0 && leaf->group == 0;
        ok = ok && BVHTestBoxEqual(&leaf->bbox, box + i);
    }

    ArenaPushRecord(mem);
    u8 *seen = ArenaPush(mem, count);
    u32 *stack = ArenaPush(mem, count*sizeof(u32));
    for (u32 i = 0; i < count; ++i)
    {
        seen[i] = 0;
    }

    /* at most count - 1 nodes below the root, each pushed once */
    u32 reached = 0;
    u32 nodes = 0;
    u32 sc = 1;
    stack[0] = BVH_ROOT;
    while (ok && sc)
    {
        sc -= 1;
        nodes += 1;
        const struct BVHNode *node = bvh->node.buf + stack[sc];
        for (u32 s = 0; ok && s < 4; ++s)
        {
            const u32 child = node->child[s];
            if (child == U32_MAX)
            {
                continue;
            }

            if (!(child & BVH_LEAF))
            {
                ok = sc < count;
                if (ok)
                {
                    stack[sc] = child;
                    sc += 1;
                }
                continue;
            }

            const u32 i = child & ~BVH_LEAF;
            const struct aabb slot_box = AABBWideGet(&node->box, s);
            ok = i < count && !seen[i] && BVHTestBoxEqual(&slot_box, box + i);
            if (ok)
            {
                seen[i] = 1;
                reached += 1;
            }
        }
    }
    ArenaPopRecord(mem);

    return ok && reached == count && BVHNodeCount(bvh) == nodes && bvh->node.shared.length == nodes;
}

/*
MeshConstruct, BVHValidate and BVHTestMeshTreeHolds on
    1. random triangles: 1 to 5 of them (the root alone, then its first child nodes) and 187 to 735;
    2. 300 copies of one triangle: no axis separates them, every node is cut by count;
    3. 256 strips along x at random heights, all centred on x = 0 and z = 0.25: x is the longest side and only
       y separates them, so every slot of the root spans less than 0.6 of the mesh's height (a cut by count
       leaves each slot nearly all of it);
    4. no triangles: one empty root;
    5. an arena too small: a zeroed bvh, the arena as it was.
*/
struct test_Output MeshTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    u32 ok = 1;
    for (u32 round = 0; ok && round < 9; ++round)
    {
        ArenaPushRecord(env->mem_1);
        u32 tri_count = round + 1;
        if (round >= 5)
        {
            tri_count = 50 + (round - 4)*137;
        }

        struct aabb *box = ArenaPush(env->mem_1, tri_count*sizeof(struct aabb));
        struct mesh mesh = BVHTestMesh(env->mem_1, box, tri_count);
        MeshConstruct(env->mem_1, &mesh);
        ok = mesh.bvh.leaf.buf && mesh.tri_count == tri_count && mesh.v_count == 3*tri_count;
        if (ok)
        {
            BVHValidate(&mesh.bvh);
            ok = BVHTestMeshTreeHolds(env->mem_1, &mesh, box) && BVHCost(&mesh.bvh) > 0.0f;
            const struct aabb all = MeshBbox(&mesh);
            const struct aabb root = AABBWideUnion(&mesh.bvh.node.buf[BVH_ROOT].box);
            ok = ok && BVHTestBoxEqual(&all, &root);
        }
        ArenaPopRecord(env->mem_1);
    }
    TEST_TRUE(ok);

    {
        ArenaPushRecord(env->mem_1);
        const u32 tri_count = 300;
        struct aabb *box = ArenaPush(env->mem_1, tri_count*sizeof(struct aabb));
        struct mesh mesh = { .v_count = 3, .tri_count = tri_count };
        mesh.v = ArenaPush(env->mem_1, 3*sizeof(v3));
        mesh.tri = ArenaPush(env->mem_1, tri_count*sizeof(v3u32));
        mesh.v[0] = V3(0.0f, 0.0f, 0.0f);
        mesh.v[1] = V3(1.0f, 0.0f, 0.0f);
        mesh.v[2] = V3(0.0f, 0.5f, 1.0f);
        for (u32 i = 0; i < tri_count; ++i)
        {
            mesh.tri[i] = (v3u32) { .buf = { 0, 1, 2 } };
            box[i] = BboxTriangle(mesh.v[0], mesh.v[1], mesh.v[2]);
        }

        MeshConstruct(env->mem_1, &mesh);
        TEST_NOT_ZERO(mesh.bvh.leaf.buf);
        BVHValidate(&mesh.bvh);
        TEST_TRUE(BVHTestMeshTreeHolds(env->mem_1, &mesh, box));
        ArenaPopRecord(env->mem_1);
    }

    {
        ArenaPushRecord(env->mem_1);
        const u32 tri_count = 256;
        const f32 height = 8.0f;
        struct aabb *box = ArenaPush(env->mem_1, tri_count*sizeof(struct aabb));
        struct mesh mesh = { .v_count = 3*tri_count, .tri_count = tri_count };
        mesh.v = ArenaPush(env->mem_1, mesh.v_count*sizeof(v3));
        mesh.tri = ArenaPush(env->mem_1, tri_count*sizeof(v3u32));
        for (u32 i = 0; i < tri_count; ++i)
        {
            const f32 y = RngF32Range(0.0f, height);
            mesh.v[3*i + 0] = V3(-10.0f, y, 0.0f);
            mesh.v[3*i + 1] = V3(10.0f, y, 0.0f);
            mesh.v[3*i + 2] = V3(0.0f, y, 0.5f);
            mesh.tri[i] = (v3u32) { .buf = { 3*i, 3*i + 1, 3*i + 2 } };
            box[i] = BboxTriangle(mesh.v[3*i], mesh.v[3*i + 1], mesh.v[3*i + 2]);
        }

        MeshConstruct(env->mem_1, &mesh);
        TEST_NOT_ZERO(mesh.bvh.leaf.buf);
        BVHValidate(&mesh.bvh);
        TEST_TRUE(BVHTestMeshTreeHolds(env->mem_1, &mesh, box));

        const struct BVHNode *root = mesh.bvh.node.buf + BVH_ROOT;
        const struct aabb all = AABBWideUnion(&root->box);
        u32 slots = 0;
        for (u32 s = 0; s < 4; ++s)
        {
            if (root->child[s] != U32_MAX)
            {
                const struct aabb slot_box = AABBWideGet(&root->box, s);
                TEST_TRUE(slot_box.max.y - slot_box.min.y < 0.6f*(all.max.y - all.min.y));
                slots += 1;
            }
        }
        TEST_TRUE(slots >= 2);
        ArenaPopRecord(env->mem_1);
    }

    struct mesh none = { 0 };
    ArenaPushRecord(env->mem_1);
    MeshConstruct(env->mem_1, &none);
    TEST_NOT_ZERO(none.bvh.leaf.buf);
    BVHValidate(&none.bvh);
    TEST_TRUE(BVHTestMeshTreeHolds(env->mem_1, &none, NULL));
    ArenaPopRecord(env->mem_1);

    {
        ArenaPushRecord(env->mem_1);
        const u32 tri_count = 500;
        struct aabb *box = ArenaPush(env->mem_1, tri_count*sizeof(struct aabb));
        struct mesh mesh = BVHTestMesh(env->mem_1, box, tri_count);
        struct arena small_arena = ArenaAlloc(env->mem_1, 1024);
        TEST_NOT_ZERO(small_arena.mem_size);
        const u64 mem_left = small_arena.mem_left;
        MeshConstruct(&small_arena, &mesh);
        TEST_TRUE(mesh.bvh.leaf.buf == NULL && mesh.bvh.node.buf == NULL && small_arena.mem_left == mem_left);
        MeshConstruct(&small_arena, &none);
        TEST_TRUE(none.bvh.leaf.buf == NULL && none.bvh.node.buf == NULL && small_arena.mem_left == mem_left);
        ArenaPopRecord(env->mem_1);
    }

    return output;
}

/*
A mesh tree's queries and casts against brute force over the triangles' boxes, on 1, 400, 700 and 1000 random
triangles:
    1. BVHQuery: the mesh's own box returns every triangle; 200 random boxes each return the triangles whose box
       they overlap, once each;
    2. BVHRayCastInit, BVHAabbCastInit: 64 random rays, every third from above and downwards, and a box swept
       from each ray's origin along its direction (BVHTestCastIsNearest, BVHTestCastChildrenAreScalar);
    3. no triangles: no query result, no cast hit.
*/
struct test_Output MeshQueryTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    u32 ok = 1;
    for (u32 round = 0; ok && round < 4; ++round)
    {
        ArenaPushRecord(env->mem_1);
        u32 tri_count = 1;
        if (round > 0)
        {
            tri_count = 100 + round*300;
        }

        struct aabb *box = ArenaPush(env->mem_1, tri_count*sizeof(struct aabb));
        u8 *hit = ArenaPush(env->mem_1, tri_count);
        struct mesh mesh = BVHTestMesh(env->mem_1, box, tri_count);
        MeshConstruct(env->mem_1, &mesh);
        ok = mesh.bvh.leaf.buf != NULL;
        if (!ok)
        {
            ArenaPopRecord(env->mem_1);
            break;
        }

        const struct aabb all = MeshBbox(&mesh);
        ArenaPushRecord(env->mem_1);
        ok = BVHQuery(env->mem_1, &mesh.bvh, &all, 0, 0, 0).length == tri_count;
        ArenaPopRecord(env->mem_1);

        for (u32 q = 0; ok && q < 200; ++q)
        {
            const v3 c = BVHTestRandomV3(V3(-25.0f, -4.0f, -25.0f), V3(25.0f, 4.0f, 25.0f));
            const v3 h = BVHTestRandomV3(V3(0.0f, 0.0f, 0.0f), V3(6.0f, 3.0f, 6.0f));
            const struct aabb bbox = { .min = V3Sub(c, h), .max = V3Add(c, h) };

            u32 expected = 0;
            for (u32 i = 0; i < tri_count; ++i)
            {
                hit[i] = (u8) AabbTest(&bbox, box + i);
                expected += hit[i];
            }

            ArenaPushRecord(env->mem_1);
            const ds_Array(u32) tri = BVHQuery(env->mem_1, &mesh.bvh, &bbox, 0, 0, 0);
            ok = tri.length == expected;
            for (u32 k = 0; ok && k < tri.length; ++k)
            {
                const u32 i = tri.buf[k];
                ok = i < tri_count && hit[i] == 1;
                if (ok)
                {
                    hit[i] = 2;
                }
            }
            ArenaPopRecord(env->mem_1);

            if (!ok)
            {
                fprintf(stderr, "mesh query: %u triangles, box %u differs from brute force\n", tri_count, q);
            }
        }

        for (u32 c = 0; ok && c < 64; ++c)
        {
            struct ray ray;
            ray.origin = BVHTestRandomV3(V3(-25.0f, -6.0f, -25.0f), V3(25.0f, 6.0f, 25.0f));
            ray.dir = BVHTestRandomV3(V3(-1.0f, -1.0f, -1.0f), V3(1.0f, 1.0f, 1.0f));
            if (c % 3 == 0)
            {
                ray.origin.y = 8.0f;
                ray.dir.y = -F32Abs(ray.dir.y) - 0.1f;
            }

            const struct rayAabb ray_reference = RayAabb(&ray);
            ArenaPushRecord(env->mem_1);
            struct BVHCastInfo ray_info = BVHRayCastInit(env->mem_1, &mesh.bvh, &ray);
            ok = BVHTestCastIsNearest(&ray_info, &ray_reference, box, tri_count);
            ArenaPopRecord(env->mem_1);
            ok = ok && BVHTestCastChildrenAreScalar(env->mem_1, &mesh.bvh, &ray_reference);

            const v3 hw = BVHTestRandomV3(V3(0.01f, 0.01f, 0.01f), V3(1.0f, 1.0f, 1.0f));
            const struct aabb swept = { .min = V3Sub(ray.origin, hw), .max = V3Add(ray.origin, hw) };
            const struct ray sweep = { .origin = V3Zero(), .dir = ray.dir };
            struct rayAabb sweep_reference = RayAabb(&sweep);
            sweep_reference.origin = swept;
            ArenaPushRecord(env->mem_1);
            struct BVHCastInfo sweep_info = BVHAabbCastInit(env->mem_1, &mesh.bvh, &swept, sweep.dir);
            ok = ok && BVHTestCastIsNearest(&sweep_info, &sweep_reference, box, tri_count);
            ArenaPopRecord(env->mem_1);
            ok = ok && BVHTestCastChildrenAreScalar(env->mem_1, &mesh.bvh, &sweep_reference);
        }
        ArenaPopRecord(env->mem_1);
    }
    TEST_TRUE(ok);

    ArenaPushRecord(env->mem_1);
    struct mesh none = { 0 };
    MeshConstruct(env->mem_1, &none);
    TEST_NOT_ZERO(none.bvh.leaf.buf);
    const struct aabb bbox = { .min = V3(-1.0f, -1.0f, -1.0f), .max = V3(1.0f, 1.0f, 1.0f) };
    TEST_EQUAL(0, BVHQuery(env->mem_1, &none.bvh, &bbox, 0, 0, 0).length);
    const struct ray ray = { .origin = V3(0.0f, 5.0f, 0.0f), .dir = V3(0.0f, -1.0f, 0.0f) };
    const struct rayAabb reference = RayAabb(&ray);
    struct BVHCastInfo info = BVHRayCastInit(env->mem_1, &none.bvh, &ray);
    TEST_TRUE(BVHTestCastIsNearest(&info, &reference, NULL, 0));
    ArenaPopRecord(env->mem_1);

    return output;
}

struct test_Output DBVHPerfQueryInputsTest(struct test_Environment *env);
struct test_Output BVHPerfSizesTest(struct test_Environment *env);
struct test_Output BVHPerfPartsTest(struct test_Environment *env);

static struct test_Output (*bvh_tests[])(struct test_Environment *) =
{
    DBVHAllocTest,
    DBVHInsertTest,
    DBVHInsertRemoveTest,
    DBVHReinsertGreedyTest,
    DBVHQueryTest,
    DBVHQueryOnGreaterBodyTest,
    DBVHSubtreesOnWalkTest,
    DBVHSubtreeRebuildTest,
    DBVHTopRebuildTest,
    BVHCostTest,
    BVHCastTest,
    BVHSerializeTest,
    MeshTest,
    MeshQueryTest,
    DBVHPerfQueryInputsTest,
    BVHPerfSizesTest,
    BVHPerfPartsTest,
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

typedef u32 (*DBVHPerfInsert)(struct BVH *bvh, const u32 body, const u32 shape, const struct aabb *bbox, const u32 category, const u32 filter, const i32 group);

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
    in->bvh = BVHAlloc(NULL, DBVH_PERF_COUNT, DBVH_PERF_COUNT, g_config->thread_count, NOT_GROWABLE);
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
    BVHFlush(&in->bvh);
}

static void DBVHPerfRun(void *args)
{
    struct DBVHPerfInput *in = args;
    for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
    {
        in->insert(&in->bvh, i, i, in->box + i, 1, 0, 0);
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
    BVHFlush(&in->bvh);
    for (u32 i = 0; i < DBVH_PERF_COUNT; ++i)
    {
        in->leaf[i] = in->insert(&in->bvh, i, i, in->box + i, 1, 0, 0);
    }
}

static void DBVHPerfMoveRun(void *args)
{
    struct DBVHPerfInput *in = args;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        BVHRemove(&in->bvh, in->leaf[i]);
        in->leaf[i] = in->insert(&in->bvh, i, i, in->moved + i, 1, 0, 0);
    }
}

/* the same moves by BVHReinsertGreedy: the leaf keeps its index */
static void DBVHPerfReinsertRun(void *args)
{
    struct DBVHPerfInput *in = args;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        BVHReinsertGreedy(&in->bvh, in->leaf[i], in->moved + i);
    }
}

static void *DBVHPerfInitScene(void)        { return DBVHPerfInit(0, &BVHInsert); }
static void *DBVHPerfInitShuffled(void)     { return DBVHPerfInit(1, &BVHInsert); }
static void *DBVHPerfInitMove(void)         { return DBVHPerfMoveInit(0, &BVHInsert); }
static void *DBVHPerfInitMoveShuffled(void) { return DBVHPerfMoveInit(1, &BVHInsert); }

/*
The query tests: a tree holds the scene's boxes, shape i = box i, inserted in scene order or in a shuffled order
(fixed seed). A "moved" DBVH then had every leaf re-inserted DBVH_PERF_PASSES times by
BVHReinsertGreedy, in scene order, to its box 0.1 m further along each axis and back: the boxes end where
they began, the tree is what the re-inserts left. One repetition queries with every box of the scene (filter 0,
group 0), in scene order or in a shuffled order. The tester's size is the query count: its cycles/B are cycles
per query. The checksum is over every (query, shape returned), in any order: the same for every tree.
The greater-body tests (DBVHQueryOnGreaterBody) query with every leaf of the tree instead, in scene order; every box is its own body and
every shape is dirty, so a pair of overlapping boxes is returned once, to the smaller body.
"Nothing met": every query box lifted 1000 m, so a query tests the root's boxes and returns nothing: the cost
of a query before its walk.
*/
#define DBVH_PERF_PASSES   10

struct DBVHPerfQueryInput
{
    struct arena        mem;
    struct BVH     wide;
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

static void *DBVHPerfQueryInit(const u32 shuffled_inserts, const u32 passes, const u32 shuffled_queries, const u32 nothing_met)
{
    struct DBVHPerfQueryInput *in = ds_Alloc(sizeof(struct DBVHPerfQueryInput), DS_CACHE_LINE);
    in->mem = ArenaAlloc(NULL, 1024*1024);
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

    in->wide = BVHAlloc(NULL, DBVH_PERF_COUNT, DBVH_PERF_COUNT, g_config->thread_count, NOT_GROWABLE);
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->order[k];
        in->leaf[i] = BVHInsert(&in->wide, i, i, in->box + i, 1, 0, 0);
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

            BVHReinsertGreedy(&in->wide, in->leaf[i], &target);
        }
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
        const ds_Array(u32) set = BVHQuery(&in->mem, &in->wide, in->query + i, 0, 0, 0);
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
        const ds_Array(u32) set = DBVHQueryOnGreaterBody(&in->mem, &in->wide, leaf, &in->dirty);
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

static void *DBVHPerfQueryInitScene(void)           { return DBVHPerfQueryInit(0, 0, 0, 0); }
static void *DBVHPerfQueryInitShuffled(void)        { return DBVHPerfQueryInit(1, 0, 0, 0); }
static void *DBVHPerfQueryInitSceneRandom(void)     { return DBVHPerfQueryInit(0, 0, 1, 0); }
static void *DBVHPerfQueryInitSceneMoved(void)      { return DBVHPerfQueryInit(0, DBVH_PERF_PASSES, 0, 0); }
static void *DBVHPerfQueryInitShuffledMoved(void)   { return DBVHPerfQueryInit(1, DBVH_PERF_PASSES, 0, 0); }
static void *DBVHPerfQueryInitNothing(void)         { return DBVHPerfQueryInit(1, 0, 0, 1); }

/*
The rebuild tests, on the query tests' scene and inputs; DBVH_PERF_SUBTREE_LIMIT is the config's default
dynamics_subtree_limit.
One round: BVHSubtreesOnWalk from a fresh walk with every leaf as its budget, then BVHSubtreeRebuild on each
subtree it returns, on this thread.
"After the inserts": a repetition empties the tree, inserts every box and times one round. "Steady": a
repetition re-inserts every box 0.1 m along each axis, or back, and times one round. The tester's size is the
leaf count: its cycles/B are cycles per leaf of the tree. When a test ends the boxes go back, one more round
runs, and the query tests' queries run once on the tree that is left: its checksum and its statistics are
printed.
The rebuilt query inputs: the tree of a query test after a number of rounds.
*/
#define DBVH_PERF_SUBTREE_LIMIT    512

static u32 DBVHPerfRebuildRound(struct DBVHPerfQueryInput *in)
{
    struct BVHWalk walk = { 0 };
    u32 leaves = 0;
    ArenaPushRecord(&in->mem);
    const ds_Array(u32) subtrees = BVHSubtreesOnWalk(&in->mem, &walk, &in->wide, DBVH_PERF_SUBTREE_LIMIT, U32_MAX);
    for (u32 i = 0; i < subtrees.length; ++i)
    {
        leaves += in->wide.node.buf[subtrees.buf[i]].count;
        BVHSubtreeRebuild(&in->mem, &in->wide, subtrees.buf[i]);
    }
    ArenaPopRecord(&in->mem);

    return leaves;
}

static void *DBVHPerfQueryInitRebuilt(const u32 shuffled_inserts, const u32 rounds)
{
    struct DBVHPerfQueryInput *in = DBVHPerfQueryInit(shuffled_inserts, 0, 0, 0);
    for (u32 r = 0; r < rounds; ++r)
    {
        DBVHPerfRebuildRound(in);
    }

    return in;
}

static void *DBVHPerfQueryInitRebuiltScene(void)            { return DBVHPerfQueryInitRebuilt(0, 1); }
static void *DBVHPerfQueryInitRebuiltShuffled(void)         { return DBVHPerfQueryInitRebuilt(1, 1); }
static void *DBVHPerfQueryInitRebuilt8Shuffled(void)        { return DBVHPerfQueryInitRebuilt(1, 8); }

static void DBVHPerfRebuildResetInserted(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    in->results = 0;
    BVHFlush(&in->wide);
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const u32 i = in->insert[k];
        in->leaf[i] = BVHInsert(&in->wide, i, i, in->box + i, 1, 0, 0);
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

        BVHReinsertGreedy(&in->wide, in->leaf[i], &target);
    }
}

static void DBVHPerfRebuildRun(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    in->results = DBVHPerfRebuildRound(in);
}

/*
The boxes back in their places and one more round, then the query tests' queries once. Returns the leaves in the
subtrees of the last timed round.
*/
static u64 DBVHPerfRebuildSettle(struct DBVHPerfQueryInput *in)
{
    const u64 leaves = in->results;
    if (in->moved)
    {
        DBVHPerfRebuildResetMoved(in);
        DBVHPerfRebuildRound(in);
    }

    DBVHPerfQueryRun(in);

    return leaves;
}

static void DBVHPerfRebuildFree(void *args)
{
    struct DBVHPerfQueryInput *in = args;
    const u64 leaves = DBVHPerfRebuildSettle(in);
    fprintf(stdout, "\t\t%llu leaves in the subtrees of the last round\n", (unsigned long long) leaves);
    DBVHPerfQueryFree(in);
}

/*
The query tests' inputs, each built, queried once and freed as the performance suite does it: the moved and the
rebuilt trees validate, and every tree returns the same shapes for every query (one checksum, one result count),
with BVHQuery and again on the greater body. Then the rebuild tests, three repetitions
each: the tree that is left validates and returns the same shapes.
*/
struct test_Output DBVHPerfQueryInputsTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    void *(*init[8])(void) =
    {
        &DBVHPerfQueryInitScene,
        &DBVHPerfQueryInitShuffled,
        &DBVHPerfQueryInitSceneRandom,
        &DBVHPerfQueryInitSceneMoved,
        &DBVHPerfQueryInitShuffledMoved,
        &DBVHPerfQueryInitRebuiltScene,
        &DBVHPerfQueryInitRebuiltShuffled,
        &DBVHPerfQueryInitRebuilt8Shuffled,
    };

    u32 ok = 1;
    u64 checksum = 0;
    u64 results = 0;
    u64 greater_checksum = 0;
    u64 greater_results = 0;
    for (u32 k = 0; k < 8; ++k)
    {
        struct DBVHPerfQueryInput *in = init[k]();
        DBVHPerfQueryReset(in);
        BVHValidate(&in->wide);
        DBVHPerfQueryRun(in);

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
        DBVHPerfGreaterBodyRun(in);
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
    } rebuild[3] =
    {
        { .init = &DBVHPerfQueryInitScene, .reset = &DBVHPerfRebuildResetInserted, .run = &DBVHPerfRebuildRun },
        { .init = &DBVHPerfQueryInitShuffled, .reset = &DBVHPerfRebuildResetInserted, .run = &DBVHPerfRebuildRun },
        { .init = &DBVHPerfQueryInitShuffled, .reset = &DBVHPerfRebuildResetMoved, .run = &DBVHPerfRebuildRun },
    };

    for (u32 k = 0; k < 3; ++k)
    {
        struct DBVHPerfQueryInput *in = rebuild[k].init();
        for (u32 repetition = 0; repetition < 3; ++repetition)
        {
            rebuild[k].reset(in);
            rebuild[k].run(in);
        }

        const u64 leaves = DBVHPerfRebuildSettle(in);
        BVHValidate(&in->wide);
        TEST_TRUE(0 < leaves && leaves <= DBVH_PERF_COUNT);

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
The rebuild by tree size: K = 4096 / n trees of n leaves, tree k holding the scene's boxes k*n .. k*n + n - 1 in
scene order (whole towers, 4 boxes each, and the start of the next), each a BVH of its own on one arena with one
thread's slab, so the trees lie side by side. Every tree is inserted, then rebuilt untimed until its words repeat
those of one or two rounds before (a rebuild takes the freed nodes from the end of the list the gather filled, so
the same tree comes back with its nodes' indices swapped every other round); a repetition runs BVHSubtreeRebuild
on every root. The tester's size is K x n: its cycles/B are cycles per leaf.
When a test ends, what one rebuild did is counted from the trees it left: a node of more than 4 leaves is a bin it
split, one of 2 to 4 leaves a node BVHNodeSetItems filled. Each split bin's leaves are binned again as the rebuild
bins them (the bin's box is the node's box in its parent): the sub-bins holding leaves, BVHSplitBins's tables run
with more than 4 of them, a forced split with one.
*/
#define BVH_PERF_SIZES_LEAVES   DBVH_PERF_COUNT
#define BVH_PERF_SIZES_BINS     8   /* BVH_REBUILD_BINS */

struct BVHPerfSizesInput
{
    struct arena    mem;          /* the trees */
    struct arena    tmp;          /* the rebuild's scratch */
    struct BVH *    tree;
    u32             tree_count;
    u32             leaf_count;   /* n */
    u32             rounds;       /* untimed rebuilds until the words repeated */
    u32             period;       /* 1 or 2: the words repeat those of period rounds before; 0: no repeat */
    u64             checksum;     /* the words after them */
};

struct BVHPerfSizesCount
{
    u64 split;              /* bins split: nodes of more than 4 leaves */
    u64 tables;             /* split bins with more than 4 sub-bins holding leaves */
    u64 forced;             /* split bins with every leaf in one sub-bin */
    u64 binned;             /* leaves binned, summed over the split bins */
    u64 small_nodes;        /* nodes of 2 to 4 leaves */
    u64 split_by_size[4];   /* split bins of 5-8, 9-16, 17-64, 65+ leaves */
};

/* every node's child words, parent, count and flags in every tree, in node index order */
static u64 BVHPerfSizesChecksum(const struct BVHPerfSizesInput *in)
{
    u64 checksum = 0xcbf29ce484222325;
    for (u32 k = 0; k < in->tree_count; ++k)
    {
        const struct BVH *bvh = in->tree + k;
        for (u32 i = 0; i < bvh->node.shared.a_count_max; ++i)
        {
            const struct BVHNode *node = bvh->node.buf + i;
            for (u32 s = 0; s < 4; ++s)
            {
                checksum = (checksum ^ node->child[s]) * 0x100000001b3;
            }
            checksum = (checksum ^ node->parent) * 0x100000001b3;
            checksum = (checksum ^ node->count) * 0x100000001b3;
            checksum = (checksum ^ node->flags) * 0x100000001b3;
        }
    }

    return checksum;
}

static void BVHPerfSizesRun(void *args)
{
    struct BVHPerfSizesInput *in = args;
    for (u32 k = 0; k < in->tree_count; ++k)
    {
        BVHSubtreeRebuild(&in->tmp, in->tree + k, BVH_ROOT);
    }
}

static void *BVHPerfSizesInit(const u32 n)
{
    struct BVHPerfSizesInput *in = ds_Alloc(sizeof(struct BVHPerfSizesInput), DS_CACHE_LINE);
    struct aabb *box = ds_Alloc(BVH_PERF_SIZES_LEAVES*sizeof(struct aabb), DS_CACHE_LINE);
    DBVHPerfSceneBoxes(box);

    in->leaf_count = n;
    in->tree_count = BVH_PERF_SIZES_LEAVES / n;
    const u32 node_length = 2*n;
    const u64 tree_size = BVHAllocMemoryRequirement(n, node_length, 1) + 8*DS_CACHE_LINE;
    in->mem = ArenaAlloc(NULL, in->tree_count*tree_size);
    in->tmp = ArenaAlloc(NULL, 1024*1024);
    in->tree = ds_Alloc(in->tree_count*sizeof(struct BVH), DS_CACHE_LINE);
    for (u32 k = 0; k < in->tree_count; ++k)
    {
        in->tree[k] = BVHAlloc(&in->mem, n, node_length, 1, NOT_GROWABLE);
        for (u32 i = k*n; i < (k + 1)*n; ++i)
        {
            BVHInsert(in->tree + k, i, i, box + i, 1, 0, 0);
        }
    }
    ds_Free(box);

    u64 words[9];
    words[0] = BVHPerfSizesChecksum(in);
    in->rounds = 0;
    in->period = 0;
    while (in->rounds < 8 && in->period == 0)
    {
        BVHPerfSizesRun(in);
        in->rounds += 1;
        words[in->rounds] = BVHPerfSizesChecksum(in);
        if (words[in->rounds] == words[in->rounds - 1])
        {
            in->period = 1;
        }
        else if (in->rounds >= 2 && words[in->rounds] == words[in->rounds - 2])
        {
            in->period = 2;
        }
    }
    in->checksum = words[in->rounds];

    return in;
}

static void *BVHPerfSizesInit5(void)     { return BVHPerfSizesInit(5); }
static void *BVHPerfSizesInit6(void)     { return BVHPerfSizesInit(6); }
static void *BVHPerfSizesInit8(void)     { return BVHPerfSizesInit(8); }
static void *BVHPerfSizesInit12(void)    { return BVHPerfSizesInit(12); }
static void *BVHPerfSizesInit16(void)    { return BVHPerfSizesInit(16); }
static void *BVHPerfSizesInit24(void)    { return BVHPerfSizesInit(24); }
static void *BVHPerfSizesInit32(void)    { return BVHPerfSizesInit(32); }
static void *BVHPerfSizesInit48(void)    { return BVHPerfSizesInit(48); }
static void *BVHPerfSizesInit64(void)    { return BVHPerfSizesInit(64); }
static void *BVHPerfSizesInit128(void)   { return BVHPerfSizesInit(128); }
static void *BVHPerfSizesInit256(void)   { return BVHPerfSizesInit(256); }
static void *BVHPerfSizesInit512(void)   { return BVHPerfSizesInit(512); }
static void *BVHPerfSizesInit1024(void)  { return BVHPerfSizesInit(1024); }
static void *BVHPerfSizesInit4096(void)  { return BVHPerfSizesInit(4096); }

/* what one rebuild of bvh did, added to count */
static void BVHPerfSizesCountTree(struct BVHPerfSizesCount *count, struct arena *tmp, const struct BVH *bvh)
{
    const struct BVHNode *nodes = bvh->node.buf;
    const struct BVHLeaf *leaves = bvh->leaf.buf;
    const u32 n = nodes[BVH_ROOT].count;

    ArenaPushRecord(tmp);
    u32 *node_stack = ArenaPush(tmp, (n + 1)*sizeof(u32));
    struct aabb *box_stack = ArenaPush(tmp, (n + 1)*sizeof(struct aabb));
    u32 *below_stack = ArenaPush(tmp, (n + 1)*sizeof(u32));
    u32 *leaf = ArenaPush(tmp, n*sizeof(u32));

    node_stack[0] = BVH_ROOT;
    box_stack[0] = AABBWideUnion(&nodes[BVH_ROOT].box);
    u32 sc = 1;
    while (sc)
    {
        sc -= 1;
        const u32 at = node_stack[sc];
        const struct BVHNode *node = nodes + at;
        const struct aabb box = box_stack[sc];
        for (u32 s = 0; s < 4; ++s)
        {
            if (!(node->child[s] & BVH_LEAF))
            {
                node_stack[sc] = node->child[s];
                box_stack[sc] = AABBWideGet(&node->box, s);
                sc += 1;
            }
        }

        if (node->count <= 4)
        {
            count->small_nodes += 1;
            continue;
        }

        u32 leaf_count = 0;
        below_stack[0] = at;
        u32 bc = 1;
        while (bc)
        {
            bc -= 1;
            const struct BVHNode *below = nodes + below_stack[bc];
            for (u32 s = 0; s < 4; ++s)
            {
                const u32 child = below->child[s];
                if (child == U32_MAX)
                {
                    continue;
                }

                if (child & BVH_LEAF)
                {
                    leaf[leaf_count] = child & ~BVH_LEAF;
                    leaf_count += 1;
                }
                else
                {
                    below_stack[bc] = child;
                    bc += 1;
                }
            }
        }

        /* the rebuild's binning: the longest side of the bin's box, 8 sub-bins by box centre */
        const f32 min[3] = { box.min.x, box.min.y, box.min.z };
        const f32 max[3] = { box.max.x, box.max.y, box.max.z };
        u32 axis = 0;
        for (u32 a = 1; a < 3; ++a)
        {
            if (max[axis] - min[axis] < max[a] - min[a])
            {
                axis = a;
            }
        }

        f32 scale = 0.0f;
        if (max[axis] - min[axis] > 0.0f)
        {
            scale = (f32) BVH_PERF_SIZES_BINS / (max[axis] - min[axis]);
        }

        u32 occupied = 0;
        for (u32 i = 0; i < leaf_count; ++i)
        {
            const struct aabb *leaf_box = &leaves[leaf[i]].bbox;
            const f32 center = 0.5f*(leaf_box->min.buf[axis] + leaf_box->max.buf[axis]);
            const u32 b = U32Min((u32) ((center - min[axis])*scale), BVH_PERF_SIZES_BINS - 1);
            occupied |= (u32) 1 << b;
        }

        u32 sub_bins = 0;
        for (u32 b = 0; b < BVH_PERF_SIZES_BINS; ++b)
        {
            sub_bins += (occupied >> b) & 1;
        }

        count->split += 1;
        count->tables += (sub_bins > 4);
        count->forced += (sub_bins == 1);
        count->binned += leaf_count;
        const u32 size = (node->count > 8) + (node->count > 16) + (node->count > 64);
        count->split_by_size[size] += 1;
    }

    ArenaPopRecord(tmp);
}

static void BVHPerfSizesFree(void *args)
{
    struct BVHPerfSizesInput *in = args;
    u32 repeated = (BVHPerfSizesChecksum(in) == in->checksum);
    if (!repeated && in->period == 2)
    {
        BVHPerfSizesRun(in);
        repeated = (BVHPerfSizesChecksum(in) == in->checksum);
    }

    struct BVHPerfSizesCount count = { 0 };
    for (u32 k = 0; k < in->tree_count; ++k)
    {
        BVHPerfSizesCountTree(&count, &in->tmp, in->tree + k);
    }

    const f64 trees = (f64) in->tree_count;
    fprintf(stdout, "\t\t%u trees of %u leaves; %u untimed rebuilds, period %u; words repeat after the timed rebuilds: %s\n",
        in->tree_count, in->leaf_count, in->rounds, in->period, repeated ? "yes" : "no");
    fprintf(stdout, "\t\tper tree: %.3f split bins (%.3f run the tables, %.3f forced), %.3f leaves binned, %.3f small nodes\n",
        (f64) count.split / trees, (f64) count.tables / trees, (f64) count.forced / trees, (f64) count.binned / trees,
        (f64) count.small_nodes / trees);
    fprintf(stdout, "\t\tsplit bins per tree by leaves 5-8 / 9-16 / 17-64 / 65+: %.3f / %.3f / %.3f / %.3f\n",
        (f64) count.split_by_size[0] / trees, (f64) count.split_by_size[1] / trees,
        (f64) count.split_by_size[2] / trees, (f64) count.split_by_size[3] / trees);

    ArenaFree(&in->tmp);
    ArenaFree(&in->mem);
    ds_Free(in->tree);
    ds_Free(in);
}

/*
The rebuild-by-size inputs of a few sizes: every tree validates, its root holds its n leaves, the rebuilds reached
words that repeat, two more rebuilds leave them, and the rebuild after them does the same work (the same counts).
*/
struct test_Output BVHPerfSizesTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    void *(*init[4])(void) = { &BVHPerfSizesInit5, &BVHPerfSizesInit8, &BVHPerfSizesInit32, &BVHPerfSizesInit512 };
    for (u32 i = 0; i < 4; ++i)
    {
        struct BVHPerfSizesInput *in = init[i]();
        TEST_TRUE(in->period != 0);
        BVHPerfSizesRun(in);
        BVHPerfSizesRun(in);
        TEST_EQUAL(in->checksum, BVHPerfSizesChecksum(in));

        struct BVHPerfSizesCount count[2] = { 0 };
        for (u32 phase = 0; phase < 2; ++phase)
        {
            for (u32 k = 0; k < in->tree_count; ++k)
            {
                BVHPerfSizesCountTree(count + phase, &in->tmp, in->tree + k);
            }
            BVHPerfSizesRun(in);
        }
        u32 same = count[0].split == count[1].split && count[0].tables == count[1].tables;
        same = same && count[0].forced == count[1].forced && count[0].binned == count[1].binned;
        same = same && count[0].small_nodes == count[1].small_nodes;
        for (u32 size = 0; size < 4; ++size)
        {
            same = same && count[0].split_by_size[size] == count[1].split_by_size[size];
        }
        TEST_TRUE(same);
        BVHPerfSizesRun(in);
        BVHPerfSizesRun(in);
        TEST_EQUAL(in->checksum, BVHPerfSizesChecksum(in));
        for (u32 k = 0; k < in->tree_count; ++k)
        {
            BVHValidate(in->tree + k);
            TEST_EQUAL(in->leaf_count, in->tree[k].node.buf[BVH_ROOT].count);
        }

        BVHPerfSizesFree(in);
    }

    return output;
}

/*
The rebuild's parts (ds_bvh.c cleanup P1, level 2). Two trees of 512 leaves (the scene's boxes 0-1023 in scene
order, one BVH each on one arena) are rebuilt until their words repeat, then once more by copies of
BVHSubtreeRebuild and BVHRebuildFromLine that record every bin they split: the bin, its items as they came in, the
node each slot of more than one item took, and the bin's results (sub-bins, split, run starts, child boxes, its
items as they left). A row replays the recorded bins of one size class (5-8, 9-16, 17-64, 65-512 leaves) in the order
they were split, each up to a part:
    set-up          the longest side, the scale, the 8 sub-bins cleared
    + binning       every item binned, the forced-split test
    + split         BVHSplitBins
    + child boxes   run starts and ends, the four child boxes
    + partition     the items into the other buffer
    + slots         the four slot boxes and words, a lone item's leaf, a new child node's words, the bin's push
    + small nodes   BVHNodeSetItems for slots of 2-4 items
A part's cost is its row minus the row before. A replay writes what the rebuild wrote (the trees hold the recorded
result), so every repetition does the same work; a new child node comes from the record instead of the free list,
and a push goes to a sink. The tester's size is the class's bin count: its cycles/B are cycles per bin.
"Gather" replays the walk that fills the items (both trees), "copy" runs the copies, "engine" BVHSubtreeRebuild on
both roots: their size is the leaf count. When a row ends, every bin is replayed whole and checked against the
record, and the trees against the recorded words.
*/
#define BVH_PERF_PARTS_TREES    2
#define BVH_PERF_PARTS_LEAVES   512
#define BVH_PERF_PARTS_ITEMS    (BVH_PERF_PARTS_TREES*BVH_PERF_PARTS_LEAVES*16)
#define BVH_PERF_PARTS_BINS     8   /* BVH_REBUILD_BINS */

/* copies of ds_bvh.c's BVHRebuildItem and BVHBin */
struct BVHPerfRebuildItem
{
    v3  min;
    u32 child;
    v3  max;
    u32 bin;
    u32 count;
};

struct BVHPerfBin
{
    f32 min[4];
    f32 max[4];
    u32 low;
    u32 high;
    u32 buffer;
    u32 count;
    u32 node;
};

enum BVHPerfPart
{
    BVH_PERF_PART_SETUP = 1,
    BVH_PERF_PART_BINNING,
    BVH_PERF_PART_SPLIT,
    BVH_PERF_PART_CHILDREN,
    BVH_PERF_PART_PARTITION,
    BVH_PERF_PART_SLOTS,
    BVH_PERF_PART_SMALL,
};

/* a split bin as the rebuild met it */
struct BVHPerfPartsBin
{
    struct BVHPerfBin   bin;
    u32                 tree;
    u32                 offset;     /* its items: item[offset .. offset + high - low) */
    u32                 node[4];    /* the node slot n's items went to; U32_MAX: 0 or 1 item */
};

/* what the rebuild computed for it; of a sub-bin or a child, only min, max and count */
struct BVHPerfPartsResult
{
    struct BVHPerfBin   sub_bin[BVH_PERF_PARTS_BINS];
    u32                 sub_items[BVH_PERF_PARTS_BINS];
    u32                 split[BVH_PERF_PARTS_BINS];
    u32                 low[4];
    struct BVHPerfBin   child[4];
};

struct BVHPerfPartsInput
{
    struct arena                mem;            /* the trees */
    struct arena                tmp;            /* the rebuilds' scratch */
    struct BVH                  tree[BVH_PERF_PARTS_TREES];
    u64                         words_before;   /* the trees' words before the recorded rebuild */
    u64                         words_after;    /* and after it */
    u32                         copy_is_engine; /* the recorded rebuild left the engine's words */
    u32                         bin_count;
    u32                         item_count;
    struct BVHPerfPartsBin *    bin;
    struct BVHPerfPartsResult * result;
    struct BVHPerfRebuildItem * src;            /* every split bin's items as they came in */
    struct BVHPerfRebuildItem * dst;            /* the replays' output, laid out as src */
    struct BVHPerfRebuildItem * dst_record;     /* every split bin's items as they left */
    struct BVHPerfRebuildItem * gather;         /* the items the gather filled, tree by tree */
    struct BVHPerfRebuildItem * gather_record;
    u32 *                       stack;          /* the gather row's */
    u32 *                       reuse;
    u32                         reuse_count[BVH_PERF_PARTS_TREES];

    /* the row: bins of one size class, as indices into bin[] in the order they were split */
    u32 *                       class_bin;
    u32                         class_count;
    u32                         parts;

    /* the replay's work, where the rebuild keeps its locals */
    struct BVHPerfBin           sub_bin[BVH_PERF_PARTS_BINS];
    u32                         sub_items[BVH_PERF_PARTS_BINS];
    u32                         split[BVH_PERF_PARTS_BINS];
    u32                         low[4];
    u32                         high[4];
    struct BVHPerfBin           child[4];
    struct BVHPerfBin           pushed[4];
    u32                         axis;
    f32                         scale;
};

/* copy of BVHSplitBins */
static void BVHPerfSplitBins(u32 split[8], const struct BVHPerfBin *bin)
{
    /* rank[b]: bins with leaves before bin b */
    u32 rank[BVH_PERF_PARTS_BINS];
    u32 item_count = 0;
    for (u32 b = 0; b < BVH_PERF_PARTS_BINS; ++b)
    {
        rank[b] = item_count;
        split[b] = U32Min(item_count, 3);
        item_count += (bin[b].count != 0);
    }

    if (item_count <= 4)
    {
        return;
    }

    /* item: a bin with leaves; lane 3 of its box is 0 */
    const f32 lane_3[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
    const f32w128 xyz = F32W128LessEqual(F32W128Load(lane_3), F32W128Broadcast(0.0f));
    f32w128 item_min[BVH_PERF_PARTS_BINS];
    f32w128 item_max[BVH_PERF_PARTS_BINS];
    f32 item_leaves[BVH_PERF_PARTS_BINS];
    for (u32 b = 0, i = 0; b < BVH_PERF_PARTS_BINS; ++b)
    {
        item_min[i] = F32W128And(F32W128Load(bin[b].min), xyz);
        item_max[i] = F32W128And(F32W128Load(bin[b].max), xyz);
        item_leaves[i] = (f32) bin[b].count;
        i += (bin[b].count != 0);
    }

    /* run_cost[i][j]: area x leaves of items i to j - 1 as one segment, of at most run_max items */
    const u32 run_max = item_count - 3;
    f32 run_cost[BVH_PERF_PARTS_BINS][BVH_PERF_PARTS_BINS + 1];
    for (u32 i = 0; i < item_count; ++i)
    {
        f32w128 min = F32W128Broadcast(F32_INFINITY);
        f32w128 max = F32W128Broadcast(-F32_INFINITY);
        f32 leaves = 0.0f;
        const u32 j_max = U32Min(i + run_max, item_count);
        for (u32 j = i + 1; j <= j_max; ++j)
        {
            min = F32W128Min(min, item_min[j - 1]);
            max = F32W128Max(max, item_max[j - 1]);
            leaves += item_leaves[j - 1];

            f32 size[4];
            F32W128Store(size, F32W128Sub(max, min));
            run_cost[i][j] = (size[0]*(size[1] + size[2]) + size[1]*size[2])*leaves;
        }
    }

    /* cost_2[j], cut_2[j]: items 0 to j - 1 as two segments at least cost, the second from item cut_2[j] */
    f32 cost_2[BVH_PERF_PARTS_BINS];
    u32 cut_2[BVH_PERF_PARTS_BINS];
    for (u32 j = 2; j < item_count - 1; ++j)
    {
        f32 cost_best = F32_INFINITY;
        u32 cut_best = 1;
        for (u32 i = 1; i < j; ++i)
        {
            const f32 cost = run_cost[0][i] + run_cost[i][j];
            if (cost < cost_best)
            {
                cost_best = cost;
                cut_best = i;
            }
        }
        cost_2[j] = cost_best;
        cut_2[j] = cut_best;
    }

    /* cost_3[j], cut_3[j]: items 0 to j - 1 as three segments at least cost, the third from item cut_3[j] */
    f32 cost_3[BVH_PERF_PARTS_BINS];
    u32 cut_3[BVH_PERF_PARTS_BINS];
    for (u32 j = 3; j < item_count; ++j)
    {
        f32 cost_best = F32_INFINITY;
        u32 cut_best = 2;
        for (u32 i = 2; i < j; ++i)
        {
            const f32 cost = cost_2[i] + run_cost[i][j];
            if (cost < cost_best)
            {
                cost_best = cost;
                cut_best = i;
            }
        }
        cost_3[j] = cost_best;
        cut_3[j] = cut_best;
    }

    f32 cost_best = F32_INFINITY;
    u32 b3_best = 3;
    for (u32 b3 = 3; b3 < item_count; ++b3)
    {
        const f32 cost = cost_3[b3] + run_cost[b3][item_count];
        if (cost < cost_best)
        {
            cost_best = cost;
            b3_best = b3;
        }
    }
    const u32 b2_best = cut_3[b3_best];
    const u32 b1_best = cut_2[b2_best];

    for (u32 b = 0; b < BVH_PERF_PARTS_BINS; ++b)
    {
        split[b] = (u32) (rank[b] >= b1_best) + (u32) (rank[b] >= b2_best) + (u32) (rank[b] >= b3_best);
    }
}

/* copy of BVHNodeSetItem */
static void BVHPerfNodeSetItem(struct BVH *bvh, const u32 index, const u32 slot, const struct BVHPerfRebuildItem *item)
{
    struct BVHNode *nodes = bvh->node.buf;
    nodes[index].child[slot] = item->child;
    if (item->child & BVH_LEAF)
    {
        struct BVHLeaf *leaf = bvh->leaf.buf + (item->child & ~BVH_LEAF);
        leaf->parent = index;
        leaf->pool_flags = slot << BVH_PARENT_SLOT_SHIFT;
    }
    else
    {
        struct BVHNode *child = nodes + item->child;
        child->parent = index;
        child->flags = (child->flags & BVH_SLOTS_ALLOCATED_MASK) | (slot << BVH_PARENT_SLOT_SHIFT);
    }
}

/* copy of BVHNodeSetItems */
static void BVHPerfNodeSetItems(struct BVH *bvh, const u32 index, const struct BVHPerfRebuildItem *item, const u32 count)
{
    struct BVHNode *node = bvh->node.buf + index;
    for (u32 s = 0; s < 4; ++s)
    {
        node->child[s] = U32_MAX;
        AABBWideClear(&node->box, s);
    }

    for (u32 s = 0; s < count; ++s)
    {
        const struct aabb box = { .min = item[s].min, .max = item[s].max };
        AABBWideSet(&node->box, s, &box);
        BVHPerfNodeSetItem(bvh, index, s, item + s);
    }

    node->flags = (node->flags & BVH_PARENT_SLOT_MASK) | (((u32) 1 << count) - 1);
}

/* copy of BVHRebuildFromLine; record = 1 also writes every split bin into in */
static ds_ForceInline void BVHPerfRebuildFromLine(struct BVHPerfPartsInput *in, struct BVH *bvh, struct BVHPerfRebuildItem *buffer[2], struct BVHPerfBin *bin_stack, ds_Array(u32) free, const u32 tree, const u32 root, const u32 line_length, const u32 record)
{
    struct BVHNode *nodes = bvh->node.buf;

    const struct aabb box = AABBWideUnion(&nodes[root].box);
    bin_stack[0] = (struct BVHPerfBin)
    {
        .min = { box.min.x, box.min.y, box.min.z, 0.0f },
        .max = { box.max.x, box.max.y, box.max.z, 0.0f },
        .low = 0,
        .high = line_length,
        .buffer = 0,
        .count = nodes[root].count,
        .node = root,
    };

    u32 bin_sc = 1;
    if (line_length <= 4)
    {
        BVHPerfNodeSetItems(bvh, root, buffer[0], line_length);
        bin_sc = 0;
    }

    while (bin_sc--)
    {
        const struct BVHPerfBin bin = bin_stack[bin_sc];
        struct BVHPerfRebuildItem *src = buffer[bin.buffer];
        struct BVHPerfRebuildItem *dst = buffer[bin.buffer ^ 1];

        struct BVHPerfPartsBin *rec = NULL;
        struct BVHPerfPartsResult *res = NULL;
        if (record)
        {
            rec = in->bin + in->bin_count;
            res = in->result + in->bin_count;
            in->bin_count += 1;
            rec->bin = bin;
            rec->tree = tree;
            rec->offset = in->item_count;
            in->item_count += bin.high - bin.low;
            memcpy(in->src + rec->offset, src + bin.low, (bin.high - bin.low)*sizeof(struct BVHPerfRebuildItem));
            for (u32 n = 0; n < 4; ++n)
            {
                rec->node[n] = U32_MAX;
            }
        }

        u32 axis = 0;
        for (u32 a = 1; a < 3; ++a)
        {
            if (bin.max[axis] - bin.min[axis] < bin.max[a] - bin.min[a])
            {
                axis = a;
            }
        }

        f32 scale = 0.0f;
        if (bin.max[axis] - bin.min[axis] > 0.0f)
        {
            scale = (f32) BVH_PERF_PARTS_BINS / (bin.max[axis] - bin.min[axis]);
        }

        struct BVHPerfBin sub_bin[BVH_PERF_PARTS_BINS];
        u32 sub_items[BVH_PERF_PARTS_BINS];
        for (u32 b = 0; b < BVH_PERF_PARTS_BINS; ++b)
        {
            F32W128Store(sub_bin[b].min, F32W128Broadcast(F32_INFINITY));
            F32W128Store(sub_bin[b].max, F32W128Broadcast(-F32_INFINITY));
            sub_bin[b].count = 0;
            sub_items[b] = 0;
        }

        for (u32 i = bin.low; i < bin.high; ++i)
        {
            const f32 center = 0.5f*(src[i].min.buf[axis] + src[i].max.buf[axis]);
            const f32 bf = ((center - bin.min[axis])*scale);
            const u32 b = U32Min((u32) bf, BVH_PERF_PARTS_BINS - 1);
            ds_Assert(bf >= 0.0f);

            sub_bin[b].count += src[i].count;
            sub_items[b] += 1;
            F32W128Store(sub_bin[b].min, F32W128Min(F32W128Load(sub_bin[b].min), F32W128Load(src[i].min.buf)));
            F32W128Store(sub_bin[b].max, F32W128Max(F32W128Load(sub_bin[b].max), F32W128Load(src[i].max.buf)));
            //Note: vector code above read .bin through vector op, so ordering here is important for performance
            src[i].bin = b;
        }

        const u32 item_count = bin.high - bin.low;
        u32 force_split = 0;
        for (u32 b = 0; b < BVH_PERF_PARTS_BINS; ++b)
        {
            force_split |= (sub_items[b] == item_count);
        }

        if (force_split)
        {
            for (u32 b = 0; b < BVH_PERF_PARTS_BINS; ++b)
            {
                F32W128Store(sub_bin[b].min, F32W128Broadcast(F32_INFINITY));
                F32W128Store(sub_bin[b].max, F32W128Broadcast(-F32_INFINITY));
                sub_bin[b].count = 0;
                sub_items[b] = 0;
            }

            u32 at = bin.low;
            for (u32 b = 0; b < 4; ++b)
            {
                const u32 part = item_count/4 + (b < item_count % 4);
                for (u32 i = at; i < at + part; ++i)
                {
                    F32W128Store(sub_bin[b].min, F32W128Min(F32W128Load(sub_bin[b].min), F32W128Load(src[i].min.buf)));
                    F32W128Store(sub_bin[b].max, F32W128Max(F32W128Load(sub_bin[b].max), F32W128Load(src[i].max.buf)));
                    sub_bin[b].count += src[i].count;
                    src[i].bin = b;
                }

                sub_items[b] = part;
                at += part;
            }
        }

        if (record)
        {
            memcpy(res->sub_bin, sub_bin, sizeof(sub_bin));
            memcpy(res->sub_items, sub_items, sizeof(sub_items));
        }

        /* i -> { 0, 1, 2, 3 } */
        u32 split[8];
        BVHPerfSplitBins(split, sub_bin);

        u32 low[4] = { bin.low, bin.low, bin.low, bin.low };
        for (u32 b = 0; b < 8; ++b)
        {
            low[1] += sub_items[b] & ((u32) 0 - (u32) (split[b] < 1));
            low[2] += sub_items[b] & ((u32) 0 - (u32) (split[b] < 2));
            low[3] += sub_items[b] & ((u32) 0 - (u32) (split[b] < 3));
        }
        u32 high[4] = { low[1], low[2], low[3], bin.high };

        struct BVHPerfBin child[4];
        for (u32 n = 0; n < 4; ++n)
        {
            F32W128Store(child[n].min, F32W128Broadcast(F32_INFINITY));
            F32W128Store(child[n].max, F32W128Broadcast(-F32_INFINITY));
            child[n].count = 0;
        }

        for (u32 b = 0; b < 8; ++b)
        {
            const u32 n = split[b];
            F32W128Store(child[n].min, F32W128Min(F32W128Load(child[n].min), F32W128Load(sub_bin[b].min)));
            F32W128Store(child[n].max, F32W128Max(F32W128Load(child[n].max), F32W128Load(sub_bin[b].max)));
            child[n].count += sub_bin[b].count;
        }

        if (record)
        {
            memcpy(res->split, split, sizeof(split));
            memcpy(res->low, low, sizeof(low));
            memcpy(res->child, child, sizeof(child));
        }

        u32 start[4] = { low[0], low[1], low[2], low[3] };
        for (u32 i = bin.low; i < bin.high; ++i)
        {
            const u32 n = split[src[i].bin];
            dst[ start[n]++ ] = src[i];
        }

        if (record)
        {
            memcpy(in->dst_record + rec->offset, dst + bin.low, (bin.high - bin.low)*sizeof(struct BVHPerfRebuildItem));
        }

        struct BVHNode *node = nodes + bin.node;
        u32 used = 0;
        for (u32 n = 0; n < 4; ++n)
        {
            const u32 part = high[n] - low[n];
            const struct aabb box =
            {
                .min = V3(child[n].min[0], child[n].min[1], child[n].min[2]),
                .max = V3(child[n].max[0], child[n].max[1], child[n].max[2]),
            };
            AABBWideSet(&node->box, n, &box);
            node->child[n] = U32_MAX;

            if (part == 1)
            {
                BVHPerfNodeSetItem(bvh, bin.node, n, dst + low[n]);
                used |= (u32) 1 << n;
            }
            else if (part > 1)
            {
                u32 index;
                if (free.length)
                {
                    free.length -= 1;
                    index = free.buf[free.length];
                }
                else
                {
                    index = ds_TPoolAdd(bvh->node).index;
                    if (index == DS_TSLAB_NULL)
                    {
                        LogString(T_PHYSICS, S_FATAL, "out-of-memory in the BVH's node slab");
                        FatalCleanupAndExit();
                    }
                }

                if (record)
                {
                    rec->node[n] = index;
                }

                node->child[n] = index;
                nodes[index].parent = bin.node;
                nodes[index].count = child[n].count;
                nodes[index].flags = n << BVH_PARENT_SLOT_SHIFT;
                used |= (u32) 1 << n;

                if (part > 4)
                {
                    child[n].low = low[n];
                    child[n].high = high[n];
                    child[n].buffer = bin.buffer ^ 1;
                    child[n].node = index;
                    bin_stack[bin_sc] = child[n];
                    bin_sc += 1;
                }
                else
                {
                    BVHPerfNodeSetItems(bvh, index, dst + low[n], part);
                }
            }
        }
        node->flags = (node->flags & BVH_PARENT_SLOT_MASK) | used;
    }

    while (free.length--)
    {
        ds_TPoolRemove(bvh->node, free.buf[free.length]);
    }
}

/* copy of BVHSubtreeRebuild; record = 1 also writes every split bin and the gathered items into in */
static ds_ForceInline void BVHPerfSubtreeRebuild(struct BVHPerfPartsInput *in, struct arena *tmp, struct BVH *bvh, const u32 tree, const u32 subtree, const u32 record)
{
    const struct BVHLeaf *leaves = bvh->leaf.buf;
    struct BVHNode *nodes = bvh->node.buf;
    const u32 count = nodes[subtree].count;
    if (count == 0)
    {
        return;
    }

    ArenaPushRecord(tmp);
    struct BVHPerfRebuildItem *buffer[2];
    buffer[0] = ArenaPush(tmp, count*sizeof(struct BVHPerfRebuildItem));
    buffer[1] = ArenaPush(tmp, count*sizeof(struct BVHPerfRebuildItem));

    u32 *stack = ArenaPush(tmp, count*sizeof(u32));
    u32 *reuse = ArenaPush(tmp, count*sizeof(u32));
    struct BVHPerfBin *bin_stack = ArenaPush(tmp, (count + 1)*sizeof(struct BVHPerfBin));
    if (!buffer[0] || !buffer[1] || !stack || !reuse || !bin_stack)
    {
        LogString(T_PHYSICS, S_FATAL, "out-of-memory in subtree rebuild, increase arena size!");
        FatalCleanupAndExit();
    }

    u32 leaf_count = 0;
    u32 reuse_count = 0;
    u32 sc = 0;
    u32 at = subtree;
    while (1)
    {
        u32 allocated = nodes[at].flags & BVH_SLOTS_ALLOCATED_MASK;
        while (allocated)
        {
            const u32 child = nodes[at].child[Ctz32(allocated)];
            allocated &= allocated - 1;
            if (!(child & BVH_LEAF))
            {
                stack[sc] = child;
                sc += 1;
                reuse[reuse_count] = child;
                reuse_count += 1;
                continue;
            }

            const u32 index = child & ~BVH_LEAF;
            buffer[0][leaf_count] = (struct BVHPerfRebuildItem)
            {
                .min = leaves[index].bbox.min,
                .child = child,
                .max = leaves[index].bbox.max,
                .bin = 0,
                .count = 1,
            };
            leaf_count += 1;
        }

        if (sc == 0)
        {
            break;
        }

        sc -= 1;
        at = stack[sc];
    }
    ds_Assert(leaf_count == count);

    if (record)
    {
        memcpy(in->gather_record + tree*BVH_PERF_PARTS_LEAVES, buffer[0], count*sizeof(struct BVHPerfRebuildItem));
    }

    const ds_Array(u32) free = { .buf = reuse, .length = reuse_count, .base = U32_MAX };
    BVHPerfRebuildFromLine(in, bvh, buffer, bin_stack, free, tree, subtree, count, record);

    ArenaPopRecord(tmp);
}

/* the trees' words: every node's child words, parent, count and flags, in node index order */
static u64 BVHPerfPartsWords(const struct BVHPerfPartsInput *in)
{
    u64 checksum = 0xcbf29ce484222325;
    for (u32 t = 0; t < BVH_PERF_PARTS_TREES; ++t)
    {
        const struct BVH *bvh = in->tree + t;
        for (u32 i = 0; i < bvh->node.shared.a_count_max; ++i)
        {
            const struct BVHNode *node = bvh->node.buf + i;
            for (u32 s = 0; s < 4; ++s)
            {
                checksum = (checksum ^ node->child[s]) * 0x100000001b3;
            }
            checksum = (checksum ^ node->parent) * 0x100000001b3;
            checksum = (checksum ^ node->count) * 0x100000001b3;
            checksum = (checksum ^ node->flags) * 0x100000001b3;
        }
    }

    return checksum;
}

/* the size class of a bin of count items: 0: 5-8, 1: 9-16, 2: 17-64, 3: 65-512 */
static u32 BVHPerfPartsClass(const u32 count)
{
    return (count > 8) + (count > 16) + (count > 64);
}

static const u32 bvh_perf_parts_class_bins[4] = { 104, 32, 32, 10 };

static struct BVHPerfPartsInput *BVHPerfPartsAlloc(void)
{
    struct BVHPerfPartsInput *in = ds_Alloc(sizeof(struct BVHPerfPartsInput), DS_CACHE_LINE);
    struct aabb *box = ds_Alloc(DBVH_PERF_COUNT*sizeof(struct aabb), DS_CACHE_LINE);
    DBVHPerfSceneBoxes(box);

    const u32 n = BVH_PERF_PARTS_LEAVES;
    const u64 tree_size = BVHAllocMemoryRequirement(n, 2*n, 1) + 8*DS_CACHE_LINE;
    in->mem = ArenaAlloc(NULL, BVH_PERF_PARTS_TREES*tree_size);
    in->tmp = ArenaAlloc(NULL, 1024*1024);
    for (u32 t = 0; t < BVH_PERF_PARTS_TREES; ++t)
    {
        in->tree[t] = BVHAlloc(&in->mem, n, 2*n, 1, NOT_GROWABLE);
        for (u32 i = t*n; i < (t + 1)*n; ++i)
        {
            BVHInsert(in->tree + t, i, i, box + i, 1, 0, 0);
        }
    }
    ds_Free(box);

    const u32 item_size = sizeof(struct BVHPerfRebuildItem);
    in->bin = ds_Alloc(BVH_PERF_PARTS_TREES*n*sizeof(struct BVHPerfPartsBin), DS_CACHE_LINE);
    in->result = ds_Alloc(BVH_PERF_PARTS_TREES*n*sizeof(struct BVHPerfPartsResult), DS_CACHE_LINE);
    in->src = ds_Alloc(BVH_PERF_PARTS_ITEMS*item_size, DS_CACHE_LINE);
    in->dst = ds_Alloc(BVH_PERF_PARTS_ITEMS*item_size, DS_CACHE_LINE);
    in->dst_record = ds_Alloc(BVH_PERF_PARTS_ITEMS*item_size, DS_CACHE_LINE);
    in->gather = ds_Alloc(BVH_PERF_PARTS_TREES*n*item_size, DS_CACHE_LINE);
    in->gather_record = ds_Alloc(BVH_PERF_PARTS_TREES*n*item_size, DS_CACHE_LINE);
    in->stack = ds_Alloc(n*sizeof(u32), DS_CACHE_LINE);
    in->reuse = ds_Alloc(BVH_PERF_PARTS_TREES*n*sizeof(u32), DS_CACHE_LINE);
    in->class_bin = ds_Alloc(BVH_PERF_PARTS_TREES*n*sizeof(u32), DS_CACHE_LINE);
    in->class_count = 0;
    in->parts = 0;
    in->bin_count = 0;
    in->item_count = 0;

    /* rebuilt until the words repeat those of one or two rounds before; then the engine's next words are known */
    u64 words[9];
    words[0] = BVHPerfPartsWords(in);
    u32 rounds = 0;
    u32 period = 0;
    while (rounds < 8 && period == 0)
    {
        for (u32 t = 0; t < BVH_PERF_PARTS_TREES; ++t)
        {
            BVHSubtreeRebuild(&in->tmp, in->tree + t, BVH_ROOT);
        }
        rounds += 1;
        words[rounds] = BVHPerfPartsWords(in);
        if (words[rounds] == words[rounds - 1])
        {
            period = 1;
        }
        else if (rounds >= 2 && words[rounds] == words[rounds - 2])
        {
            period = 2;
        }
    }

    in->words_before = words[rounds];
    const u64 engine_after = (period == 2) ? words[rounds - 1] : words[rounds];
    for (u32 t = 0; t < BVH_PERF_PARTS_TREES; ++t)
    {
        BVHPerfSubtreeRebuild(in, &in->tmp, in->tree + t, t, BVH_ROOT, 1);
    }
    in->words_after = BVHPerfPartsWords(in);
    in->copy_is_engine = (period != 0) && (in->words_after == engine_after);
    ds_Assert(in->item_count <= BVH_PERF_PARTS_ITEMS);

    return in;
}

/*
The recorded bin's work up to parts, as BVHRebuildFromLine does it: its items from src to dst at the bin's offset,
a new child node from the record, a push into the sink.
*/
static ds_ForceInline void BVHPerfPartsReplayBin(struct BVHPerfPartsInput *in, const struct BVHPerfPartsBin *record, const u32 parts)
{
    const struct BVHPerfBin bin = record->bin;
    struct BVH *bvh = in->tree + record->tree;
    struct BVHNode *nodes = bvh->node.buf;
    struct BVHPerfRebuildItem *src = in->src + record->offset - bin.low;
    struct BVHPerfRebuildItem *dst = in->dst + record->offset - bin.low;

    u32 axis = 0;
    for (u32 a = 1; a < 3; ++a)
    {
        if (bin.max[axis] - bin.min[axis] < bin.max[a] - bin.min[a])
        {
            axis = a;
        }
    }

    f32 scale = 0.0f;
    if (bin.max[axis] - bin.min[axis] > 0.0f)
    {
        scale = (f32) BVH_PERF_PARTS_BINS / (bin.max[axis] - bin.min[axis]);
    }

    struct BVHPerfBin *sub_bin = in->sub_bin;
    u32 *sub_items = in->sub_items;
    for (u32 b = 0; b < BVH_PERF_PARTS_BINS; ++b)
    {
        F32W128Store(sub_bin[b].min, F32W128Broadcast(F32_INFINITY));
        F32W128Store(sub_bin[b].max, F32W128Broadcast(-F32_INFINITY));
        sub_bin[b].count = 0;
        sub_items[b] = 0;
    }

    if (parts < BVH_PERF_PART_BINNING)
    {
        in->axis = axis;
        in->scale = scale;
        return;
    }

    for (u32 i = bin.low; i < bin.high; ++i)
    {
        const f32 center = 0.5f*(src[i].min.buf[axis] + src[i].max.buf[axis]);
        const f32 bf = ((center - bin.min[axis])*scale);
        const u32 b = U32Min((u32) bf, BVH_PERF_PARTS_BINS - 1);
        ds_Assert(bf >= 0.0f);

        sub_bin[b].count += src[i].count;
        sub_items[b] += 1;
        F32W128Store(sub_bin[b].min, F32W128Min(F32W128Load(sub_bin[b].min), F32W128Load(src[i].min.buf)));
        F32W128Store(sub_bin[b].max, F32W128Max(F32W128Load(sub_bin[b].max), F32W128Load(src[i].max.buf)));
        src[i].bin = b;
    }

    const u32 item_count = bin.high - bin.low;
    u32 force_split = 0;
    for (u32 b = 0; b < BVH_PERF_PARTS_BINS; ++b)
    {
        force_split |= (sub_items[b] == item_count);
    }

    if (force_split)
    {
        for (u32 b = 0; b < BVH_PERF_PARTS_BINS; ++b)
        {
            F32W128Store(sub_bin[b].min, F32W128Broadcast(F32_INFINITY));
            F32W128Store(sub_bin[b].max, F32W128Broadcast(-F32_INFINITY));
            sub_bin[b].count = 0;
            sub_items[b] = 0;
        }

        u32 at = bin.low;
        for (u32 b = 0; b < 4; ++b)
        {
            const u32 part = item_count/4 + (b < item_count % 4);
            for (u32 i = at; i < at + part; ++i)
            {
                F32W128Store(sub_bin[b].min, F32W128Min(F32W128Load(sub_bin[b].min), F32W128Load(src[i].min.buf)));
                F32W128Store(sub_bin[b].max, F32W128Max(F32W128Load(sub_bin[b].max), F32W128Load(src[i].max.buf)));
                sub_bin[b].count += src[i].count;
                src[i].bin = b;
            }

            sub_items[b] = part;
            at += part;
        }
    }

    if (parts < BVH_PERF_PART_SPLIT)
    {
        return;
    }

    u32 *split = in->split;
    BVHPerfSplitBins(split, sub_bin);

    if (parts < BVH_PERF_PART_CHILDREN)
    {
        return;
    }

    u32 *low = in->low;
    u32 *high = in->high;
    low[0] = bin.low;
    low[1] = bin.low;
    low[2] = bin.low;
    low[3] = bin.low;
    for (u32 b = 0; b < 8; ++b)
    {
        low[1] += sub_items[b] & ((u32) 0 - (u32) (split[b] < 1));
        low[2] += sub_items[b] & ((u32) 0 - (u32) (split[b] < 2));
        low[3] += sub_items[b] & ((u32) 0 - (u32) (split[b] < 3));
    }
    high[0] = low[1];
    high[1] = low[2];
    high[2] = low[3];
    high[3] = bin.high;

    struct BVHPerfBin *child = in->child;
    for (u32 n = 0; n < 4; ++n)
    {
        F32W128Store(child[n].min, F32W128Broadcast(F32_INFINITY));
        F32W128Store(child[n].max, F32W128Broadcast(-F32_INFINITY));
        child[n].count = 0;
    }

    for (u32 b = 0; b < 8; ++b)
    {
        const u32 n = split[b];
        F32W128Store(child[n].min, F32W128Min(F32W128Load(child[n].min), F32W128Load(sub_bin[b].min)));
        F32W128Store(child[n].max, F32W128Max(F32W128Load(child[n].max), F32W128Load(sub_bin[b].max)));
        child[n].count += sub_bin[b].count;
    }

    if (parts < BVH_PERF_PART_PARTITION)
    {
        return;
    }

    u32 start[4] = { low[0], low[1], low[2], low[3] };
    for (u32 i = bin.low; i < bin.high; ++i)
    {
        const u32 n = split[src[i].bin];
        dst[ start[n]++ ] = src[i];
    }

    if (parts < BVH_PERF_PART_SLOTS)
    {
        return;
    }

    struct BVHNode *node = nodes + bin.node;
    u32 used = 0;
    for (u32 n = 0; n < 4; ++n)
    {
        const u32 part = high[n] - low[n];
        const struct aabb box =
        {
            .min = V3(child[n].min[0], child[n].min[1], child[n].min[2]),
            .max = V3(child[n].max[0], child[n].max[1], child[n].max[2]),
        };
        AABBWideSet(&node->box, n, &box);
        node->child[n] = U32_MAX;

        if (part == 1)
        {
            BVHPerfNodeSetItem(bvh, bin.node, n, dst + low[n]);
            used |= (u32) 1 << n;
        }
        else if (part > 1)
        {
            const u32 index = record->node[n];
            node->child[n] = index;
            nodes[index].parent = bin.node;
            nodes[index].count = child[n].count;
            nodes[index].flags = n << BVH_PARENT_SLOT_SHIFT;
            used |= (u32) 1 << n;

            if (part > 4)
            {
                child[n].low = low[n];
                child[n].high = high[n];
                child[n].buffer = bin.buffer ^ 1;
                child[n].node = index;
                in->pushed[n] = child[n];
            }
            else if (parts >= BVH_PERF_PART_SMALL)
            {
                BVHPerfNodeSetItems(bvh, index, dst + low[n], part);
            }
        }
    }
    node->flags = (node->flags & BVH_PARENT_SLOT_MASK) | used;
}

static ds_ForceInline void BVHPerfPartsReplay(struct BVHPerfPartsInput *in, const u32 parts)
{
    for (u32 k = 0; k < in->class_count; ++k)
    {
        BVHPerfPartsReplayBin(in, in->bin + in->class_bin[k], parts);
    }
}

static void BVHPerfPartsRun(void *args)
{
    struct BVHPerfPartsInput *in = args;
    switch (in->parts)
    {
        case BVH_PERF_PART_SETUP:       { BVHPerfPartsReplay(in, BVH_PERF_PART_SETUP); } break;
        case BVH_PERF_PART_BINNING:     { BVHPerfPartsReplay(in, BVH_PERF_PART_BINNING); } break;
        case BVH_PERF_PART_SPLIT:       { BVHPerfPartsReplay(in, BVH_PERF_PART_SPLIT); } break;
        case BVH_PERF_PART_CHILDREN:    { BVHPerfPartsReplay(in, BVH_PERF_PART_CHILDREN); } break;
        case BVH_PERF_PART_PARTITION:   { BVHPerfPartsReplay(in, BVH_PERF_PART_PARTITION); } break;
        case BVH_PERF_PART_SLOTS:       { BVHPerfPartsReplay(in, BVH_PERF_PART_SLOTS); } break;
        case BVH_PERF_PART_SMALL:       { BVHPerfPartsReplay(in, BVH_PERF_PART_SMALL); } break;
    }
}

/* the gather of the copy of BVHSubtreeRebuild, on both trees, into in->gather */
static void BVHPerfPartsGatherRun(void *args)
{
    struct BVHPerfPartsInput *in = args;
    for (u32 t = 0; t < BVH_PERF_PARTS_TREES; ++t)
    {
        const struct BVHLeaf *leaves = in->tree[t].leaf.buf;
        const struct BVHNode *nodes = in->tree[t].node.buf;
        struct BVHPerfRebuildItem *item = in->gather + t*BVH_PERF_PARTS_LEAVES;
        u32 *stack = in->stack;
        u32 *reuse = in->reuse + t*BVH_PERF_PARTS_LEAVES;

        u32 leaf_count = 0;
        u32 reuse_count = 0;
        u32 sc = 0;
        u32 at = BVH_ROOT;
        while (1)
        {
            u32 allocated = nodes[at].flags & BVH_SLOTS_ALLOCATED_MASK;
            while (allocated)
            {
                const u32 child = nodes[at].child[Ctz32(allocated)];
                allocated &= allocated - 1;
                if (!(child & BVH_LEAF))
                {
                    stack[sc] = child;
                    sc += 1;
                    reuse[reuse_count] = child;
                    reuse_count += 1;
                    continue;
                }

                const u32 index = child & ~BVH_LEAF;
                item[leaf_count] = (struct BVHPerfRebuildItem)
                {
                    .min = leaves[index].bbox.min,
                    .child = child,
                    .max = leaves[index].bbox.max,
                    .bin = 0,
                    .count = 1,
                };
                leaf_count += 1;
            }

            if (sc == 0)
            {
                break;
            }

            sc -= 1;
            at = stack[sc];
        }
        in->reuse_count[t] = reuse_count;
    }
}

static void BVHPerfPartsCopyRun(void *args)
{
    struct BVHPerfPartsInput *in = args;
    for (u32 t = 0; t < BVH_PERF_PARTS_TREES; ++t)
    {
        BVHPerfSubtreeRebuild(in, &in->tmp, in->tree + t, t, BVH_ROOT, 0);
    }
}

static void BVHPerfPartsEngineRun(void *args)
{
    struct BVHPerfPartsInput *in = args;
    for (u32 t = 0; t < BVH_PERF_PARTS_TREES; ++t)
    {
        BVHSubtreeRebuild(&in->tmp, in->tree + t, BVH_ROOT);
    }
}

static u32 BVHPerfBinEqual(const struct BVHPerfBin *a, const struct BVHPerfBin *b)
{
    u32 equal = (a->count == b->count);
    for (u32 c = 0; c < 3; ++c)
    {
        equal = equal && a->min[c] == b->min[c] && a->max[c] == b->max[c];
    }

    return equal;
}

static u32 BVHPerfItemEqual(const struct BVHPerfRebuildItem *a, const struct BVHPerfRebuildItem *b)
{
    u32 equal = (a->child == b->child && a->bin == b->bin && a->count == b->count);
    for (u32 c = 0; c < 3; ++c)
    {
        equal = equal && a->min.buf[c] == b->min.buf[c] && a->max.buf[c] == b->max.buf[c];
    }

    return equal;
}

/*
Every recorded bin replayed whole, in the order the rebuild split them, each checked against what the rebuild
computed; then the trees must hold the recorded words. Returns 1 if everything matches.
*/
static u32 BVHPerfPartsCheck(struct BVHPerfPartsInput *in)
{
    u32 ok = in->copy_is_engine;
    for (u32 k = 0; k < in->bin_count; ++k)
    {
        const struct BVHPerfPartsBin *record = in->bin + k;
        const struct BVHPerfPartsResult *result = in->result + k;
        BVHPerfPartsReplayBin(in, record, BVH_PERF_PART_SMALL);
        for (u32 b = 0; b < BVH_PERF_PARTS_BINS; ++b)
        {
            ok = ok && BVHPerfBinEqual(in->sub_bin + b, result->sub_bin + b);
            ok = ok && in->sub_items[b] == result->sub_items[b] && in->split[b] == result->split[b];
        }

        for (u32 n = 0; n < 4; ++n)
        {
            ok = ok && in->low[n] == result->low[n] && BVHPerfBinEqual(in->child + n, result->child + n);
        }

        for (u32 i = 0; i < record->bin.high - record->bin.low; ++i)
        {
            ok = ok && BVHPerfItemEqual(in->dst + record->offset + i, in->dst_record + record->offset + i);
        }
    }

    ok = ok && BVHPerfPartsWords(in) == in->words_after;

    BVHPerfPartsGatherRun(in);
    for (u32 i = 0; i < BVH_PERF_PARTS_TREES*BVH_PERF_PARTS_LEAVES; ++i)
    {
        ok = ok && BVHPerfItemEqual(in->gather + i, in->gather_record + i);
    }

    return ok;
}

static void *BVHPerfPartsInit(const u32 size_class, const u32 parts)
{
    struct BVHPerfPartsInput *in = BVHPerfPartsAlloc();
    in->parts = parts;
    for (u32 k = 0; k < in->bin_count; ++k)
    {
        if (BVHPerfPartsClass(in->bin[k].bin.high - in->bin[k].bin.low) == size_class)
        {
            in->class_bin[in->class_count] = k;
            in->class_count += 1;
        }
    }

    return in;
}

static void *BVHPerfPartsInitWhole(void)     { return BVHPerfPartsInit(0, 0); }
static void *BVHPerfPartsInit0Setup(void)    { return BVHPerfPartsInit(0, BVH_PERF_PART_SETUP); }
static void *BVHPerfPartsInit0Binning(void)  { return BVHPerfPartsInit(0, BVH_PERF_PART_BINNING); }
static void *BVHPerfPartsInit0Split(void)    { return BVHPerfPartsInit(0, BVH_PERF_PART_SPLIT); }
static void *BVHPerfPartsInit0Children(void) { return BVHPerfPartsInit(0, BVH_PERF_PART_CHILDREN); }
static void *BVHPerfPartsInit0Partition(void){ return BVHPerfPartsInit(0, BVH_PERF_PART_PARTITION); }
static void *BVHPerfPartsInit0Slots(void)    { return BVHPerfPartsInit(0, BVH_PERF_PART_SLOTS); }
static void *BVHPerfPartsInit0Small(void)    { return BVHPerfPartsInit(0, BVH_PERF_PART_SMALL); }
static void *BVHPerfPartsInit1Setup(void)    { return BVHPerfPartsInit(1, BVH_PERF_PART_SETUP); }
static void *BVHPerfPartsInit1Binning(void)  { return BVHPerfPartsInit(1, BVH_PERF_PART_BINNING); }
static void *BVHPerfPartsInit1Split(void)    { return BVHPerfPartsInit(1, BVH_PERF_PART_SPLIT); }
static void *BVHPerfPartsInit1Children(void) { return BVHPerfPartsInit(1, BVH_PERF_PART_CHILDREN); }
static void *BVHPerfPartsInit1Partition(void){ return BVHPerfPartsInit(1, BVH_PERF_PART_PARTITION); }
static void *BVHPerfPartsInit1Slots(void)    { return BVHPerfPartsInit(1, BVH_PERF_PART_SLOTS); }
static void *BVHPerfPartsInit1Small(void)    { return BVHPerfPartsInit(1, BVH_PERF_PART_SMALL); }
static void *BVHPerfPartsInit2Setup(void)    { return BVHPerfPartsInit(2, BVH_PERF_PART_SETUP); }
static void *BVHPerfPartsInit2Binning(void)  { return BVHPerfPartsInit(2, BVH_PERF_PART_BINNING); }
static void *BVHPerfPartsInit2Split(void)    { return BVHPerfPartsInit(2, BVH_PERF_PART_SPLIT); }
static void *BVHPerfPartsInit2Children(void) { return BVHPerfPartsInit(2, BVH_PERF_PART_CHILDREN); }
static void *BVHPerfPartsInit2Partition(void){ return BVHPerfPartsInit(2, BVH_PERF_PART_PARTITION); }
static void *BVHPerfPartsInit2Slots(void)    { return BVHPerfPartsInit(2, BVH_PERF_PART_SLOTS); }
static void *BVHPerfPartsInit2Small(void)    { return BVHPerfPartsInit(2, BVH_PERF_PART_SMALL); }
static void *BVHPerfPartsInit3Setup(void)    { return BVHPerfPartsInit(3, BVH_PERF_PART_SETUP); }
static void *BVHPerfPartsInit3Binning(void)  { return BVHPerfPartsInit(3, BVH_PERF_PART_BINNING); }
static void *BVHPerfPartsInit3Split(void)    { return BVHPerfPartsInit(3, BVH_PERF_PART_SPLIT); }
static void *BVHPerfPartsInit3Children(void) { return BVHPerfPartsInit(3, BVH_PERF_PART_CHILDREN); }
static void *BVHPerfPartsInit3Partition(void){ return BVHPerfPartsInit(3, BVH_PERF_PART_PARTITION); }
static void *BVHPerfPartsInit3Slots(void)    { return BVHPerfPartsInit(3, BVH_PERF_PART_SLOTS); }
static void *BVHPerfPartsInit3Small(void)    { return BVHPerfPartsInit(3, BVH_PERF_PART_SMALL); }

static void BVHPerfPartsDealloc(struct BVHPerfPartsInput *in)
{
    ds_Free(in->class_bin);
    ds_Free(in->reuse);
    ds_Free(in->stack);
    ds_Free(in->gather_record);
    ds_Free(in->gather);
    ds_Free(in->dst_record);
    ds_Free(in->dst);
    ds_Free(in->src);
    ds_Free(in->result);
    ds_Free(in->bin);
    ArenaFree(&in->tmp);
    ArenaFree(&in->mem);
    ds_Free(in);
}

static void BVHPerfPartsFree(void *args)
{
    struct BVHPerfPartsInput *in = args;
    u32 binned = 0;
    for (u32 k = 0; k < in->class_count; ++k)
    {
        binned += in->bin[in->class_bin[k]].bin.high - in->bin[in->class_bin[k]].bin.low;
    }

    const u32 ok = BVHPerfPartsCheck(in);
    fprintf(stdout, "\t\t%u bins split (%u items), the row's class: %u bins, %u items; record and replays match: %s\n",
        in->bin_count, in->item_count, in->class_count, binned, ok ? "yes" : "NO");
    BVHPerfPartsDealloc(in);
}

/*
The rebuild's parts inputs: the recording copy rebuilt the trees as the engine does, every replay matches the
record, partial replays of every class and the gather leave the record intact, the copy and the engine rebuild
the trees alike, and the size classes hold the bins the rows assume.
*/
struct test_Output BVHPerfPartsTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct BVHPerfPartsInput *in = BVHPerfPartsAlloc();
    TEST_TRUE(in->copy_is_engine);
    TEST_TRUE(BVHPerfPartsCheck(in));

    u32 class_bins[4] = { 0 };
    for (u32 k = 0; k < in->bin_count; ++k)
    {
        class_bins[BVHPerfPartsClass(in->bin[k].bin.high - in->bin[k].bin.low)] += 1;
    }

    for (u32 c = 0; c < 4; ++c)
    {
        TEST_EQUAL(bvh_perf_parts_class_bins[c], class_bins[c]);
        in->class_count = 0;
        for (u32 k = 0; k < in->bin_count; ++k)
        {
            if (BVHPerfPartsClass(in->bin[k].bin.high - in->bin[k].bin.low) == c)
            {
                in->class_bin[in->class_count] = k;
                in->class_count += 1;
            }
        }

        for (u32 parts = BVH_PERF_PART_SETUP; parts <= BVH_PERF_PART_SMALL; ++parts)
        {
            in->parts = parts;
            BVHPerfPartsRun(in);
            BVHPerfPartsRun(in);
        }
    }
    TEST_TRUE(BVHPerfPartsCheck(in));

    /* the copy, then the engine: two rounds of the cycle, back to the recorded words */
    BVHPerfPartsCopyRun(in);
    BVHPerfPartsEngineRun(in);
    for (u32 t = 0; t < BVH_PERF_PARTS_TREES; ++t)
    {
        BVHValidate(in->tree + t);
    }
    TEST_EQUAL(in->words_after, BVHPerfPartsWords(in));
    TEST_TRUE(BVHPerfPartsCheck(in));

    BVHPerfPartsDealloc(in);

    return output;
}

/*
The interval tests: AabbRayCastInterval on every box against AABBWideRayCastInterval on the same boxes four at a
time (wide[g] holds box[4g .. 4g + 3]); the four boxes of group g are tested with ray g % ray_count. Both store
every interval. "Inlined" runs a copy of the function's body in the loop, without the call. The tester's size is
the box count: its cycles/B are cycles per box.
The checksum is over every interval's bits: the same for every variant.
    256 boxes (8 KB with the intervals): L1; 4,096 boxes (128 KB): L2; 262,144 boxes (8 MB): past the caches
    one ray; 64 rays of random directions (the sign of a direction picks each slab's near plane); one ray along +x
*/
typedef void BVHPerfWideInterval(f32 low[4], f32 high[4], const struct rayAabb *ray, const struct AABBWide *wide);

struct BVHPerfIntervalInput
{
    u32                     count;
    u32                     ray_count;
    struct aabb *           box;
    struct AABBWide *       wide;
    struct rayAabb *        ray;
    f32 *                   low;
    f32 *                   high;
    BVHPerfWideInterval *   wide_call;
};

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

/*
Plan A7: AABBWideRayCastInterval called, as a copy in this file (as is), and the same copy
with its three constants loaded from 16-byte arrays. Both are called through in->wide_call.
*/
static const f32 bvh_perf_t_far_scale[4] =
{
    1.0f + 2.0f*(3.0f*0x1p-24f / (1.0f - 3.0f*0x1p-24f)),
    1.0f + 2.0f*(3.0f*0x1p-24f / (1.0f - 3.0f*0x1p-24f)),
    1.0f + 2.0f*(3.0f*0x1p-24f / (1.0f - 3.0f*0x1p-24f)),
    1.0f + 2.0f*(3.0f*0x1p-24f / (1.0f - 3.0f*0x1p-24f)),
};
static const union { u32 u[4]; f32 f[4]; } bvh_perf_minus_inf = { .u = { 0xff800000, 0xff800000, 0xff800000, 0xff800000 } };
static const union { u32 u[4]; f32 f[4]; } bvh_perf_plus_inf = { .u = { 0x7f800000, 0x7f800000, 0x7f800000, 0x7f800000 } };

static void BVHPerfIntervalWideAsIs(f32 low[4], f32 high[4], const struct rayAabb *ray, const struct AABBWide *wide)
{
    BVHPerfIntervalWideBody(low, high, ray, wide);
}

static void BVHPerfIntervalWideConstantsLoaded(f32 low[4], f32 high[4], const struct rayAabb *ray, const struct AABBWide *wide)
{
    const f32 *box_min[3] = { wide->min_x, wide->min_y, wide->min_z };
    const f32 *box_max[3] = { wide->max_x, wide->max_y, wide->max_z };
    const f32w128 t_far_scale = F32W128Load(bvh_perf_t_far_scale);
    f32w128 t_min = F32W128Load(bvh_perf_minus_inf.f);
    f32w128 t_max = F32W128Load(bvh_perf_plus_inf.f);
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

static void BVHPerfIntervalRunWideCall(void *args)
{
    struct BVHPerfIntervalInput *in = args;
    const u32 ray_mask = in->ray_count - 1;
    for (u32 g = 0; g < in->count / 4; ++g)
    {
        in->wide_call(in->low + 4*g, in->high + 4*g, in->ray + (g & ray_mask), in->wide + g);
    }
}

static void *BVHPerfIntervalInitL1AsIs(void)
{
    struct BVHPerfIntervalInput *in = BVHPerfIntervalInit(256, BVH_PERF_INTERVAL_ONE_RAY);
    in->wide_call = &BVHPerfIntervalWideAsIs;
    return in;
}

static void *BVHPerfIntervalInitL1ConstantsLoaded(void)
{
    struct BVHPerfIntervalInput *in = BVHPerfIntervalInit(256, BVH_PERF_INTERVAL_ONE_RAY);
    in->wide_call = &BVHPerfIntervalWideConstantsLoaded;
    return in;
}

static void *BVHPerfIntervalInitManyRaysAsIs(void)
{
    struct BVHPerfIntervalInput *in = BVHPerfIntervalInit(256, BVH_PERF_INTERVAL_MANY_RAYS);
    in->wide_call = &BVHPerfIntervalWideAsIs;
    return in;
}

static void *BVHPerfIntervalInitManyRaysConstantsLoaded(void)
{
    struct BVHPerfIntervalInput *in = BVHPerfIntervalInit(256, BVH_PERF_INTERVAL_MANY_RAYS);
    in->wide_call = &BVHPerfIntervalWideConstantsLoaded;
    return in;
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
        ArenaPopRecord(&in->mem);
    }

    const f64 nodes_per_cast = (f64) nodes / (f64) DBVH_PERF_COUNT;
    const f64 leaves_per_cast = (f64) leaves / (f64) DBVH_PERF_COUNT;
    fprintf(stdout, "\t\tcast: %.2f nodes and %.2f leaves popped per cast\n", nodes_per_cast, leaves_per_cast);
    DBVHPerfQueryFree(args);
}

static void *DBVHPerfQueryInitRebuilt8Scene(void) { return DBVHPerfQueryInitRebuilt(0, 8); }

/* inserted in scene order, then BVHSubtreeRebuild from the root */
static void *DBVHPerfQueryInitWholeScene(void)
{
    struct DBVHPerfQueryInput *in = DBVHPerfQueryInit(0, 0, 0, 0);
    ArenaPushRecord(&in->mem);
    BVHSubtreeRebuild(&in->mem, &in->wide, BVH_ROOT);
    ArenaPopRecord(&in->mem);
    return in;
}

/* the pipeline's rounds: the subtrees under DBVH_PERF_SUBTREE_LIMIT rebuilt, then the top (DBVH_PERF_TOP_LIMIT) */
#define DBVH_PERF_TOP_LIMIT 64

static void *DBVHPerfQueryInitMaintained(const u32 shuffled_inserts, const u32 rounds)
{
    struct DBVHPerfQueryInput *in = DBVHPerfQueryInit(shuffled_inserts, 0, 0, 0);
    for (u32 r = 0; r < rounds; ++r)
    {
        DBVHPerfRebuildRound(in);
        BVHTopRebuild(&in->mem, &in->wide, DBVH_PERF_TOP_LIMIT);
    }

    return in;
}

static void *DBVHPerfQueryInitMaintainedScene(void)     { return DBVHPerfQueryInitMaintained(0, 1); }
static void *DBVHPerfQueryInitMaintained4Scene(void)    { return DBVHPerfQueryInitMaintained(0, 4); }
static void *DBVHPerfQueryInitMaintainedShuffled(void)  { return DBVHPerfQueryInitMaintained(1, 1); }

/*
The box casts (BVHAabbCastInit): the ray casts' trees and loop, a box of half widths (0.3, 0.9, 0.3) m.
    sweep:      from 20 m above the centre of box j to the centre of box k (the ray casts' j and k)
    mover step: from 0.15 m beside box k, 0.2 m towards it, t limited to 1
The tester's size is the cast count: its cycles/B are cycles per cast.
*/
static struct aabb DBVHPerfSweep(v3 *translation, const struct DBVHPerfQueryInput *in, const u32 k, const u32 mover_step)
{
    const v3 hw = V3(0.3f, 0.9f, 0.3f);
    const v3 target = V3Scale(V3Add(in->box[k].min, in->box[k].max), 0.5f);
    v3 start = V3Add(target, V3(-1.0f, 0.4f, 0.0f));
    *translation = V3(0.2f, 0.0f, 0.0f);
    if (!mover_step)
    {
        const u32 j = (2654435761u*k + 12345u) % DBVH_PERF_COUNT;
        start = V3Add(V3Scale(V3Add(in->box[j].min, in->box[j].max), 0.5f), V3(0.0f, 20.0f, 0.0f));
        *translation = V3Sub(target, start);
    }

    return (struct aabb) { .min = V3Sub(start, hw), .max = V3Add(start, hw) };
}

/* the casts; nodes and leaves (both or neither NULL): what the caller's loop pops */
static ds_ForceInline void DBVHPerfBoxCasts(u64 *nodes, u64 *leaves, struct DBVHPerfQueryInput *in, const u32 mover_step)
{
    u64 checksum = 0;
    u64 results = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        v3 translation;
        const struct aabb box = DBVHPerfSweep(&translation, in, k, mover_step);
        ArenaPushRecord(&in->mem);
        struct BVHCastInfo info = BVHAabbCastInit(&in->mem, &in->wide, &box, translation);
        if (mover_step)
        {
            info.hit.f = 1.0f;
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
            }
            else
            {
                BVHCastTestAndPushChildren(&info, tuple);
            }

            if (nodes)
            {
                *leaves += ((tuple.u & BVH_LEAF) != 0);
                *nodes += ((tuple.u & BVH_LEAF) == 0);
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

static void DBVHPerfBoxCastRun(void *args)      { DBVHPerfBoxCasts(NULL, NULL, args, 0); }
static void DBVHPerfBoxCastStepRun(void *args)  { DBVHPerfBoxCasts(NULL, NULL, args, 1); }

static void DBVHPerfBoxCastFreeKind(void *args, const u32 mover_step)
{
    u64 nodes = 0;
    u64 leaves = 0;
    DBVHPerfBoxCasts(&nodes, &leaves, args, mover_step);
    const f64 nodes_per_cast = (f64) nodes / (f64) DBVH_PERF_COUNT;
    const f64 leaves_per_cast = (f64) leaves / (f64) DBVH_PERF_COUNT;
    fprintf(stdout, "\t\tcast: %.2f nodes and %.2f leaves popped per cast\n", nodes_per_cast, leaves_per_cast);
    DBVHPerfQueryFree(args);
}

static void DBVHPerfBoxCastFree(void *args)     { DBVHPerfBoxCastFreeKind(args, 0); }
static void DBVHPerfBoxCastStepFree(void *args) { DBVHPerfBoxCastFreeKind(args, 1); }

/*
The ray cast's parts, each alone, on the tree and the casts of "BVH ray cast, scene order, one round + top
rebuild". What every cast does is recorded once: the pushes before its first pop and after each pop, the nodes
and the leaves it tests. A row replays one part for every cast; the tester's size is the cast count, so its
cycles/B are cycles per cast.
    setup: the ray, BVHRayCastInit and the arena record around a cast, the cast rows' checksum
    queue: the cast's pushes and pops with their (id, t), in the cast's order: on MQ, and on the same heap
        written as loops in this file (called through pointers, or inlined)
    small queues: the same replay on an unsorted array scanned for its minimum (scalar, or
        4 lanes at a time over the used blocks or every block) and on a sorted array. Ties
        may pop other ids, so they are checked against the popped priorities.
    whole cast inlined: the cast with BVHCastTestAndPushChildren inlined, on each queue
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
typedef struct BVHCastInfo BVHPerfRayCastInitAsIsCall(struct arena *mem, const struct BVH *bvh, const struct ray *ray);
typedef void    BVHPerfRayCastInitInPlaceCall(struct arena *mem, struct BVHCastInfo *info, const struct BVH *bvh, const struct ray *ray);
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
    u32f32 *                    small_tuples;   /* the unsorted and the sorted array */
    f32 *                       small_t;        /* SIMD queues: t, +inf past count */
    u32 *                       small_id;
    u32                         small_capacity; /* queue_max rounded up to 4 */
    u64                         pop_t_checksum; /* the casts' popped priorities */
    u64                         sink;           /* small queues: popped ids; setups: root keys */
    BVHPerfRayCastInitAsIsCall *    init_as_is;
    BVHPerfRayCastInitInPlaceCall * init_in_place;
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

/* every cast as DBVHPerfRayCastRun runs it; record: what it does goes into in's arrays (sized by a call without) */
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
    u64 pop_t_checksum = 0;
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
            const union { f32 f; u32 u; } popped = { .f = tuple.f };
            pop_t_checksum += popped.u ^ pop;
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
            u32 hit = entered & node->flags & BVH_SLOTS_ALLOCATED_MASK;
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
    in->pop_t_checksum = pop_t_checksum;
}

/*
Plan A6: BVHRayCastInit as the engine's unity build compiles it (RayAabb and the root test
inlined), as a copy in this file (as is: structs returned by value), and the same copy
filling the caller's structs in place. Both are called through in's pointers.
*/
static ds_ForceInline struct rayAabb BVHPerfRayAabbAsIs(const struct ray *ray)
{
    const struct rayAabb ray_aabb =
    {
        .origin = { .min = ray->origin, .max = ray->origin },
        .inv_dir = V3(1.0f / ray->dir.x, 1.0f / ray->dir.y, 1.0f / ray->dir.z),
        .sign = V3U32(F32SignBit(ray->dir.x), F32SignBit(ray->dir.y), F32SignBit(ray->dir.z)),
    };
    return ray_aabb;
}

static ds_ForceInline void BVHPerfRayAabbInPlace(struct rayAabb *ray_aabb, const struct ray *ray)
{
    ray_aabb->origin.min = ray->origin;
    ray_aabb->origin.max = ray->origin;
    ray_aabb->inv_dir = V3(1.0f / ray->dir.x, 1.0f / ray->dir.y, 1.0f / ray->dir.z);
    ray_aabb->sign = V3U32(F32SignBit(ray->dir.x), F32SignBit(ray->dir.y), F32SignBit(ray->dir.z));
}

static ds_ForceInline f32 BVHPerfNodeRayCastParameter(const struct rayAabb *ray, const struct aabb *bbox)
{
    const intv t = BVHPerfIntervalScalarBody(ray, bbox);
    const f32 t_entry = F32Max(t.low, 0.0f);
    return (t_entry <= t.high)
        ? t_entry
        : F32_INFINITY;
}

static struct BVHCastInfo BVHPerfRayCastInitAsIs(struct arena *mem, const struct BVH *bvh, const struct ray *ray)
{
    struct BVHCastInfo info =
    {
        .hit = u32f32_inline(U32_MAX, F32_INFINITY),
        .ray = BVHPerfRayAabbAsIs(ray),
        .bvh = bvh,
    };

    if (bvh->leaf.count)
    {
        const struct aabb root_box = AABBWideUnion(&bvh->node.buf[BVH_ROOT].box);
        const f32 root_hit_param = BVHPerfNodeRayCastParameter(&info.ray, &root_box);
        if (root_hit_param < F32_INFINITY)
        {
            info.hit_queue = MQAllocAll(mem);
            MQPush(&info.hit_queue, BVH_ROOT, root_hit_param);
        }
    }

    return info;
}

static void BVHPerfRayCastInitInPlace(struct arena *mem, struct BVHCastInfo *info, const struct BVH *bvh, const struct ray *ray)
{
    info->hit = u32f32_inline(U32_MAX, F32_INFINITY);
    BVHPerfRayAabbInPlace(&info->ray, ray);
    info->hit_queue = (struct MQ) { 0 };
    info->bvh = bvh;

    if (bvh->leaf.count)
    {
        const struct aabb root_box = AABBWideUnion(&bvh->node.buf[BVH_ROOT].box);
        const f32 root_hit_param = BVHPerfNodeRayCastParameter(&info->ray, &root_box);
        if (root_hit_param < F32_INFINITY)
        {
            info->hit_queue = MQAllocAll(mem);
            MQPush(&info->hit_queue, BVH_ROOT, root_hit_param);
        }
    }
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
    in->init_as_is = &BVHPerfRayCastInitAsIs;
    in->init_in_place = &BVHPerfRayCastInitInPlace;

    in->small_capacity = (in->queue_max + 3) & ~(u32) 3;
    if (in->small_capacity == 0)
    {
        in->small_capacity = 4;
    }
    in->small_tuples = ds_Alloc((in->queue_max + 1)*sizeof(u32f32), DS_CACHE_LINE);
    in->small_t = ds_Alloc(in->small_capacity*sizeof(f32), DS_CACHE_LINE);
    in->small_id = ds_Alloc(in->small_capacity*sizeof(u32), DS_CACHE_LINE);
    for (u32 i = 0; i < in->small_capacity; ++i)
    {
        in->small_t[i] = F32_INFINITY;
        in->small_id[i] = 0;
    }
    return in;
}

static void BVHPerfCastPartsRunSetup(void *args)
{
    struct BVHPerfCastPartsInput *in = args;
    struct DBVHPerfQueryInput *q = in->q;
    u64 checksum = 0;
    u64 root = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct ray ray = DBVHPerfCastRay(q, k);
        ArenaPushRecord(&q->mem);
        const struct BVHCastInfo info = BVHRayCastInit(&q->mem, &q->wide, &ray);
        const union { f32 f; u32 u; } root_t = { .f = (info.hit_queue.count) ? info.hit_queue.element[0].f : 0.0f };
        ArenaPopRecord(&q->mem);

        const union { f32 f; u32 u; } t = { .f = info.hit.f };
        checksum += ((((u64) k) << 32) | t.u) * 0x9e3779b97f4a7c15 + info.hit_queue.count;
        root += root_t.u ^ k;
    }
    in->checksum = checksum;
    in->sink = root;
}

/* BVHPerfCastPartsRunSetup on a copy: in_place picks the one */
static ds_ForceInline void BVHPerfCastPartsSetupCopy(struct BVHPerfCastPartsInput *in, const u32 in_place)
{
    struct DBVHPerfQueryInput *q = in->q;
    u64 checksum = 0;
    u64 root = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct ray ray = DBVHPerfCastRay(q, k);
        ArenaPushRecord(&q->mem);
        struct BVHCastInfo info;
        if (in_place)
        {
            in->init_in_place(&q->mem, &info, &q->wide, &ray);
        }
        else
        {
            info = in->init_as_is(&q->mem, &q->wide, &ray);
        }
        const union { f32 f; u32 u; } root_t = { .f = (info.hit_queue.count) ? info.hit_queue.element[0].f : 0.0f };
        ArenaPopRecord(&q->mem);

        const union { f32 f; u32 u; } t = { .f = info.hit.f };
        checksum += ((((u64) k) << 32) | t.u) * 0x9e3779b97f4a7c15 + info.hit_queue.count;
        root += root_t.u ^ k;
    }
    in->checksum = checksum;
    in->sink = root;
}

static void BVHPerfCastPartsRunSetupAsIs(void *args)      { BVHPerfCastPartsSetupCopy(args, 0); }
static void BVHPerfCastPartsRunSetupInPlace(void *args)   { BVHPerfCastPartsSetupCopy(args, 1); }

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

enum BVHPerfQueue
{
    BVH_PERF_QUEUE_MQ,                  /* in->queue */
    BVH_PERF_QUEUE_HEAP,                /* in->heap, the walks as loops, inlined */
    BVH_PERF_QUEUE_UNSORTED_SCALAR,     /* small_tuples[]: pop scans for the minimum */
    BVH_PERF_QUEUE_UNSORTED_SIMD_USED,  /* small_t[], small_id[]: 4 lanes, used blocks */
    BVH_PERF_QUEUE_UNSORTED_SIMD_ALL,   /* small_t[], small_id[]: 4 lanes, all blocks */
    BVH_PERF_QUEUE_SORTED,              /* small_tuples[]: descending, pop takes the last */
};

static ds_ForceInline void BVHPerfQueueFlush(struct BVHPerfCastPartsInput *in, u32 *count, const u32 queue)
{
    *count = 0;
    if (queue == BVH_PERF_QUEUE_MQ)
    {
        MQFlush(&in->queue);
    }
    else if (queue == BVH_PERF_QUEUE_HEAP)
    {
        in->heap.count = 0;
    }
    else if (queue == BVH_PERF_QUEUE_UNSORTED_SIMD_USED || queue == BVH_PERF_QUEUE_UNSORTED_SIMD_ALL)
    {
        const f32w128 inf = F32W128Broadcast(F32_INFINITY);
        for (u32 b = 0; b < in->small_capacity / 4; ++b)
        {
            F32W128Store(in->small_t + 4*b, inf);
        }
    }
}

static ds_ForceInline void BVHPerfQueuePush(struct BVHPerfCastPartsInput *in, u32 *count, const u32 queue, const u32f32 tuple)
{
    const u32 n = *count;
    *count = n + 1;
    if (queue == BVH_PERF_QUEUE_MQ)
    {
        MQPush(&in->queue, tuple.u, tuple.f);
    }
    else if (queue == BVH_PERF_QUEUE_HEAP)
    {
        BVHPerfHeapPushBody(&in->heap, NULL, tuple.u, tuple.f);
    }
    else if (queue == BVH_PERF_QUEUE_UNSORTED_SCALAR)
    {
        in->small_tuples[n] = tuple;
    }
    else if (queue == BVH_PERF_QUEUE_SORTED)
    {
        u32 i = n;
        while (i && in->small_tuples[i - 1].f < tuple.f)
        {
            in->small_tuples[i] = in->small_tuples[i - 1];
            i -= 1;
        }
        in->small_tuples[i] = tuple;
    }
    else
    {
        in->small_t[n] = tuple.f;
        in->small_id[n] = tuple.u;
    }
}

static ds_ForceInline u32f32 BVHPerfQueuePop(struct BVHPerfCastPartsInput *in, u32 *count, const u32 queue)
{
    const u32 n = *count - 1;
    *count = n;
    if (queue == BVH_PERF_QUEUE_MQ)
    {
        return MQPop(&in->queue);
    }

    if (queue == BVH_PERF_QUEUE_HEAP)
    {
        return BVHPerfHeapPopBody(&in->heap, NULL);
    }

    if (queue == BVH_PERF_QUEUE_SORTED)
    {
        return in->small_tuples[n];
    }

    if (queue == BVH_PERF_QUEUE_UNSORTED_SCALAR)
    {
        u32 best = 0;
        for (u32 i = 1; i <= n; ++i)
        {
            if (in->small_tuples[i].f < in->small_tuples[best].f)
            {
                best = i;
            }
        }

        const u32f32 top = in->small_tuples[best];
        in->small_tuples[best] = in->small_tuples[n];
        return top;
    }

    /* n + 1 entries before the pop; the lanes past them hold +inf */
    u32 blocks = in->small_capacity / 4;
    if (queue == BVH_PERF_QUEUE_UNSORTED_SIMD_USED)
    {
        blocks = n / 4 + 1;
    }

    f32w128 low = F32W128Load(in->small_t);
    for (u32 b = 1; b < blocks; ++b)
    {
        low = F32W128Min(low, F32W128Load(in->small_t + 4*b));
    }

    const f32 t = F32W128ScalarMin(low);
    const f32w128 t_wide = F32W128Broadcast(t);
    u32 mask = 0;
    for (u32 b = 0; b < blocks; ++b)
    {
        mask |= F32W128SignBitMask(F32W128LessEqual(F32W128Load(in->small_t + 4*b), t_wide)) << (4*b);
    }

    const u32 best = Ctz32(mask);
    const u32f32 top = u32f32_inline(in->small_id[best], t);
    in->small_t[best] = in->small_t[n];
    in->small_id[best] = in->small_id[n];
    in->small_t[n] = F32_INFINITY;
    return top;
}

/* BVHPerfCastPartsRunQueueMQ on queue; the checksum is over the popped priorities */
static ds_ForceInline void BVHPerfCastPartsQueueReplay(struct BVHPerfCastPartsInput *in, const u32 queue)
{
    u64 checksum = 0;
    u64 sink = 0;
    u32 push = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        u32 count;
        BVHPerfQueueFlush(in, &count, queue);
        for (u32 j = 0; j < in->root_pushes[k]; ++j)
        {
            BVHPerfQueuePush(in, &count, queue, in->push[push]);
            push += 1;
        }

        for (u32 pop = in->pop_first[k]; pop < in->pop_first[k + 1]; ++pop)
        {
            const u32f32 tuple = BVHPerfQueuePop(in, &count, queue);
            const union { f32 f; u32 u; } t = { .f = tuple.f };
            checksum += t.u ^ pop;
            sink += tuple.u;
            for (u32 j = 0; j < in->pop_pushes[pop]; ++j)
            {
                BVHPerfQueuePush(in, &count, queue, in->push[push]);
                push += 1;
            }
        }
    }
    in->checksum = checksum;
    in->sink = sink;
}

/* DBVHPerfRayCastRun with the node test inlined, on queue; the checksum is the casts' */
static ds_ForceInline void BVHPerfCastPartsWhole(struct BVHPerfCastPartsInput *in, const u32 queue)
{
    struct DBVHPerfQueryInput *q = in->q;
    u64 checksum = 0;
    for (u32 k = 0; k < DBVH_PERF_COUNT; ++k)
    {
        const struct ray ray = DBVHPerfCastRay(q, k);
        ArenaPushRecord(&q->mem);
        struct BVHCastInfo info = BVHRayCastInit(&q->mem, &q->wide, &ray);
        u32 count;
        BVHPerfQueueFlush(in, &count, queue);
        if (info.hit_queue.count)
        {
            BVHPerfQueuePush(in, &count, queue, info.hit_queue.element[0]);
        }

        while (count)
        {
            const u32f32 tuple = BVHPerfQueuePop(in, &count, queue);
            if (info.hit.f < tuple.f)
            {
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
            u32 hit = entered & node->flags & BVH_SLOTS_ALLOCATED_MASK;
            while (hit)
            {
                const u32 slot = Ctz32(hit);
                hit &= hit - 1;

                if (distance[slot] < F32_INFINITY)
                {
                    BVHPerfQueuePush(in, &count, queue, u32f32_inline(node->child[slot], distance[slot]));
                }
            }
        }
        ArenaPopRecord(&q->mem);

        const union { f32 f; u32 u; } t = { .f = info.hit.f };
        checksum += ((((u64) k) << 32) | t.u) * 0x9e3779b97f4a7c15;
    }
    in->checksum = checksum;
}

static void BVHPerfCastPartsRunQueueUnsortedScalar(void *args)      { BVHPerfCastPartsQueueReplay(args, BVH_PERF_QUEUE_UNSORTED_SCALAR); }
static void BVHPerfCastPartsRunQueueUnsortedSimdUsed(void *args)    { BVHPerfCastPartsQueueReplay(args, BVH_PERF_QUEUE_UNSORTED_SIMD_USED); }
static void BVHPerfCastPartsRunQueueUnsortedSimdAll(void *args)     { BVHPerfCastPartsQueueReplay(args, BVH_PERF_QUEUE_UNSORTED_SIMD_ALL); }
static void BVHPerfCastPartsRunQueueSorted(void *args)              { BVHPerfCastPartsQueueReplay(args, BVH_PERF_QUEUE_SORTED); }

static void BVHPerfCastPartsRunWholeMQ(void *args)                  { BVHPerfCastPartsWhole(args, BVH_PERF_QUEUE_MQ); }
static void BVHPerfCastPartsRunWholeHeap(void *args)                { BVHPerfCastPartsWhole(args, BVH_PERF_QUEUE_HEAP); }
static void BVHPerfCastPartsRunWholeUnsortedScalar(void *args)      { BVHPerfCastPartsWhole(args, BVH_PERF_QUEUE_UNSORTED_SCALAR); }
static void BVHPerfCastPartsRunWholeUnsortedSimdUsed(void *args)    { BVHPerfCastPartsWhole(args, BVH_PERF_QUEUE_UNSORTED_SIMD_USED); }
static void BVHPerfCastPartsRunWholeUnsortedSimdAll(void *args)     { BVHPerfCastPartsWhole(args, BVH_PERF_QUEUE_UNSORTED_SIMD_ALL); }
static void BVHPerfCastPartsRunWholeSorted(void *args)              { BVHPerfCastPartsWhole(args, BVH_PERF_QUEUE_SORTED); }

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
            u32 hit = entered & node->flags & BVH_SLOTS_ALLOCATED_MASK;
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
    /* the SIMD queues' pop mask holds 32 lanes */
    ok &= (in->small_capacity <= 32);
    BVHPerfCastPartsRunQueueUnsortedScalar(in);
    ok &= (in->checksum == in->pop_t_checksum);
    BVHPerfCastPartsRunQueueUnsortedSimdUsed(in);
    ok &= (in->checksum == in->pop_t_checksum);
    BVHPerfCastPartsRunQueueUnsortedSimdAll(in);
    ok &= (in->checksum == in->pop_t_checksum);
    BVHPerfCastPartsRunQueueSorted(in);
    ok &= (in->checksum == in->pop_t_checksum);
    for (u32 queue = BVH_PERF_QUEUE_MQ; queue <= BVH_PERF_QUEUE_SORTED; ++queue)
    {
        BVHPerfCastPartsWhole(in, queue);
        ok &= (in->checksum == in->cast_checksum);
    }
    BVHPerfCastPartsRunLeafTests(in);
    ok &= (in->checksum == in->cast_checksum);
    BVHPerfCastPartsRunSetup(in);
    const u64 setup_checksum = in->checksum;
    const u64 setup_root = in->sink;
    BVHPerfCastPartsRunSetupAsIs(in);
    ok &= (in->checksum == setup_checksum && in->sink == setup_root);
    BVHPerfCastPartsRunSetupInPlace(in);
    ok &= (in->checksum == setup_checksum && in->sink == setup_root);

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
    ds_Free(in->small_tuples);
    ds_Free(in->small_t);
    ds_Free(in->small_id);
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
    { .id = "BVHInsert, scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRun, .test_init = &DBVHPerfInitScene, .test_reset = &DBVHPerfReset, .test_free = &DBVHPerfFree },
    { .id = "BVHInsert, shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRun, .test_init = &DBVHPerfInitShuffled, .test_reset = &DBVHPerfReset, .test_free = &DBVHPerfFree },
    { .id = "BVHRemove + BVHInsert, pool order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfMoveRun, .test_init = &DBVHPerfInitMove, .test_reset = &DBVHPerfMoveReset, .test_free = &DBVHPerfFree },
    { .id = "BVHRemove + BVHInsert, shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfMoveRun, .test_init = &DBVHPerfInitMoveShuffled, .test_reset = &DBVHPerfMoveReset, .test_free = &DBVHPerfFree },
    { .id = "BVHReinsertGreedy, pool order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfReinsertRun, .test_init = &DBVHPerfInitMove, .test_reset = &DBVHPerfMoveReset, .test_free = &DBVHPerfFree },
    { .id = "BVHReinsertGreedy, shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfReinsertRun, .test_init = &DBVHPerfInitMoveShuffled, .test_reset = &DBVHPerfMoveReset, .test_free = &DBVHPerfFree },
    { .id = "BVHQuery, inserted in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted in scene order, rebuilt whole", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitWholeScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted in scene order, queries shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitSceneRandom, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted in scene order, moved", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitSceneMoved, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted shuffled, moved", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitShuffledMoved, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, nothing met", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitNothing, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted in scene order, moved", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitSceneMoved, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted shuffled, moved", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitShuffledMoved, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted in scene order, one rebuild round", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitRebuiltScene, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted shuffled, one rebuild round", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitRebuiltShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "BVHQuery, inserted shuffled, 8 rebuild rounds", .size = DBVH_PERF_COUNT, .test = &DBVHPerfQueryRun, .test_init = &DBVHPerfQueryInitRebuilt8Shuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVHQueryOnGreaterBody, inserted shuffled, one rebuild round", .size = DBVH_PERF_COUNT, .test = &DBVHPerfGreaterBodyRun, .test_init = &DBVHPerfQueryInitRebuiltShuffled, .test_reset = &DBVHPerfQueryReset, .test_free = &DBVHPerfQueryFree },
    { .id = "DBVH rebuild round, after the inserts in scene order", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRebuildRun, .test_init = &DBVHPerfQueryInitScene, .test_reset = &DBVHPerfRebuildResetInserted, .test_free = &DBVHPerfRebuildFree },
    { .id = "DBVH rebuild round, after the inserts shuffled", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRebuildRun, .test_init = &DBVHPerfQueryInitShuffled, .test_reset = &DBVHPerfRebuildResetInserted, .test_free = &DBVHPerfRebuildFree },
    { .id = "DBVH rebuild round, steady", .size = DBVH_PERF_COUNT, .test = &DBVHPerfRebuildRun, .test_init = &DBVHPerfQueryInitShuffled, .test_reset = &DBVHPerfRebuildResetMoved, .test_free = &DBVHPerfRebuildFree },
    { .id = "BVH subtree rebuild, trees of 5 leaves", .size = 4095, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit5, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 6 leaves", .size = 4092, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit6, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 8 leaves", .size = 4096, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit8, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 12 leaves", .size = 4092, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit12, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 16 leaves", .size = 4096, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit16, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 24 leaves", .size = 4080, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit24, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 32 leaves", .size = 4096, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit32, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 48 leaves", .size = 4080, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit48, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 64 leaves", .size = 4096, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit64, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 128 leaves", .size = 4096, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit128, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 256 leaves", .size = 4096, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit256, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 512 leaves", .size = 4096, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit512, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 1024 leaves", .size = 4096, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit1024, .test_free = &BVHPerfSizesFree },
    { .id = "BVH subtree rebuild, trees of 4096 leaves", .size = 4096, .test = &BVHPerfSizesRun, .test_init = &BVHPerfSizesInit4096, .test_free = &BVHPerfSizesFree },
    { .id = "rebuild parts, engine, 2 trees of 512 leaves", .size = 1024, .test = &BVHPerfPartsEngineRun, .test_init = &BVHPerfPartsInitWhole, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, copy, 2 trees of 512 leaves", .size = 1024, .test = &BVHPerfPartsCopyRun, .test_init = &BVHPerfPartsInitWhole, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, gather, 2 trees of 512 leaves", .size = 1024, .test = &BVHPerfPartsGatherRun, .test_init = &BVHPerfPartsInitWhole, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 5-8 leaves, set-up", .size = 104, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit0Setup, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 5-8 leaves, + binning", .size = 104, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit0Binning, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 5-8 leaves, + split", .size = 104, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit0Split, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 5-8 leaves, + child boxes", .size = 104, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit0Children, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 5-8 leaves, + partition", .size = 104, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit0Partition, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 5-8 leaves, + slots", .size = 104, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit0Slots, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 5-8 leaves, + small nodes", .size = 104, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit0Small, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 9-16 leaves, set-up", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit1Setup, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 9-16 leaves, + binning", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit1Binning, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 9-16 leaves, + split", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit1Split, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 9-16 leaves, + child boxes", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit1Children, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 9-16 leaves, + partition", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit1Partition, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 9-16 leaves, + slots", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit1Slots, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 9-16 leaves, + small nodes", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit1Small, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 17-64 leaves, set-up", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit2Setup, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 17-64 leaves, + binning", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit2Binning, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 17-64 leaves, + split", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit2Split, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 17-64 leaves, + child boxes", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit2Children, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 17-64 leaves, + partition", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit2Partition, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 17-64 leaves, + slots", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit2Slots, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 17-64 leaves, + small nodes", .size = 32, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit2Small, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 65-512 leaves, set-up", .size = 10, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit3Setup, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 65-512 leaves, + binning", .size = 10, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit3Binning, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 65-512 leaves, + split", .size = 10, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit3Split, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 65-512 leaves, + child boxes", .size = 10, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit3Children, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 65-512 leaves, + partition", .size = 10, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit3Partition, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 65-512 leaves, + slots", .size = 10, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit3Slots, .test_free = &BVHPerfPartsFree },
    { .id = "rebuild parts, 65-512 leaves, + small nodes", .size = 10, .test = &BVHPerfPartsRun, .test_init = &BVHPerfPartsInit3Small, .test_free = &BVHPerfPartsFree },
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
        .id = "BVH ray cast, inserted in scene order",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitScene,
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
        .id = "BVH ray cast, inserted in scene order, again",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfRayCastRun,
        .test_init = &DBVHPerfQueryInitScene,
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
        .id = "BVH box cast, scene order, one round + top rebuild",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfBoxCastRun,
        .test_init = &DBVHPerfQueryInitMaintainedScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfBoxCastFree,
    },
    {
        .id = "BVH box cast, scene order, 4 rounds + top rebuilds",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfBoxCastRun,
        .test_init = &DBVHPerfQueryInitMaintained4Scene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfBoxCastFree,
    },
    {
        .id = "BVH box cast, scene order, rebuilt whole",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfBoxCastRun,
        .test_init = &DBVHPerfQueryInitWholeScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfBoxCastFree,
    },
    {
        .id = "BVH box cast, mover step, scene order, one round + top rebuild",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfBoxCastStepRun,
        .test_init = &DBVHPerfQueryInitMaintainedScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfBoxCastStepFree,
    },
    {
        .id = "BVH box cast, mover step, scene order, 4 rounds + top rebuilds",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfBoxCastStepRun,
        .test_init = &DBVHPerfQueryInitMaintained4Scene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfBoxCastStepFree,
    },
    {
        .id = "BVH box cast, mover step, scene order, rebuilt whole",
        .size = DBVH_PERF_COUNT,
        .test = &DBVHPerfBoxCastStepRun,
        .test_init = &DBVHPerfQueryInitWholeScene,
        .test_reset = &DBVHPerfQueryReset,
        .test_free = &DBVHPerfBoxCastStepFree,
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
        .id = "cast parts, queue, unsorted array, scalar scan",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunQueueUnsortedScalar,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, queue, unsorted array, 4-lane scan of the used blocks",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunQueueUnsortedSimdUsed,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, queue, unsorted array, 4-lane scan of every block",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunQueueUnsortedSimdAll,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, queue, sorted array, insertion",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunQueueSorted,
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
        .id = "cast parts, whole cast inlined, MQ",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunWholeMQ,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, whole cast inlined, the heap as loops",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunWholeHeap,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, whole cast inlined, unsorted array, scalar scan",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunWholeUnsortedScalar,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, whole cast inlined, unsorted array, 4-lane scan of the used blocks",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunWholeUnsortedSimdUsed,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, whole cast inlined, unsorted array, 4-lane scan of every block",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunWholeUnsortedSimdAll,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, whole cast inlined, sorted array, insertion",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunWholeSorted,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, queue, unsorted array, scalar scan, again",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunQueueUnsortedScalar,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "cast parts, whole cast inlined, MQ, again",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunWholeMQ,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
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
    {
        .id = "A6, setup, engine",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunSetup,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "A6, setup, copy as is",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunSetupAsIs,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "A6, setup, copy filled in place",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunSetupInPlace,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "A7, AABBWideRayCastInterval, engine, 256 boxes, one ray",
        .size = 256,
        .test = &BVHPerfIntervalRunWide,
        .test_init = &BVHPerfIntervalInitL1,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "A7, interval copy as is, 256 boxes, one ray",
        .size = 256,
        .test = &BVHPerfIntervalRunWideCall,
        .test_init = &BVHPerfIntervalInitL1AsIs,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "A7, interval copy, constants loaded, 256 boxes, one ray",
        .size = 256,
        .test = &BVHPerfIntervalRunWideCall,
        .test_init = &BVHPerfIntervalInitL1ConstantsLoaded,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "A7, interval copy as is, 256 boxes, 64 rays",
        .size = 256,
        .test = &BVHPerfIntervalRunWideCall,
        .test_init = &BVHPerfIntervalInitManyRaysAsIs,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "A7, interval copy, constants loaded, 256 boxes, 64 rays",
        .size = 256,
        .test = &BVHPerfIntervalRunWideCall,
        .test_init = &BVHPerfIntervalInitManyRaysConstantsLoaded,
        .test_free = &BVHPerfIntervalFree,
    },
    {
        .id = "A6, setup, copy as is, again",
        .size = DBVH_PERF_COUNT,
        .test = &BVHPerfCastPartsRunSetupAsIs,
        .test_init = &BVHPerfCastPartsInit,
        .test_free = &BVHPerfCastPartsFree,
    },
    {
        .id = "A7, interval copy as is, 256 boxes, one ray, again",
        .size = 256,
        .test = &BVHPerfIntervalRunWideCall,
        .test_init = &BVHPerfIntervalInitL1AsIs,
        .test_free = &BVHPerfIntervalFree,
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
