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

#include "ds_dynamics.h"
#include "ds_collision.h"
#include "ds_float.h"
#include "ds_vector.h"
#include "ds_matrix.h"

u32 c_SphereTest(const struct c_Shape *s0, const ds_TransformWorld *t0, const struct c_Shape *s1, const ds_TransformWorld *t1)
{
    ds_Assert(s0->type == C_SHAPE_SPHERE && s1->type == C_SHAPE_SPHERE);
    const f32 r_sum = s0->sphere.radius + s1->sphere.radius;
    const v3 delta = V3F64Demote(V3F64Sub(t1->position, t0->position));
    return V3LengthSquared(delta) <= r_sum*r_sum;
}

u32 c_CapsuleSphereTest(const struct c_Shape *s0, const ds_TransformWorld *t0, const struct c_Shape *s1, const ds_TransformWorld *t1)
{
    ds_Assert(s0->type == C_SHAPE_CAPSULE);
    ds_Assert(s1->type == C_SHAPE_SPHERE);

    const struct capsule *cap = &s0->capsule;
    const f32 r_sum = cap->radius + s1->sphere.radius;
    const v3 axis = QUnitRotate(t0->rotation, V3(0.0f, cap->half_height, 0.0f));
    const struct segment seg = Segment(axis, V3Negate(axis));
    const v3 p = V3F64Demote(V3F64Sub(t1->position, t0->position));

    v3 c;
    return SegmentPointDistanceSquared(&c, &seg, p) <= r_sum*r_sum;
}

u32 c_CapsuleTest(const struct c_Shape *s0, const ds_TransformWorld *t0, const struct c_Shape *s1, const ds_TransformWorld *t1)
{
    ds_Assert(s0->type == C_SHAPE_CAPSULE);
    ds_Assert(s1->type == C_SHAPE_CAPSULE);

    const f32 r_sum = s0->capsule.radius + s1->capsule.radius;
    const v3 axis0 = QUnitRotate(t0->rotation, V3(0.0f, s0->capsule.half_height, 0.0f));
    const v3 axis1 = QUnitRotate(t1->rotation, V3(0.0f, s1->capsule.half_height, 0.0f));
    const v3 p1 = V3F64Demote(V3F64Sub(t1->position, t0->position));
    const struct segment seg0 = Segment(axis0, V3Negate(axis0));
    const struct segment seg1 = Segment(V3Add(p1, axis1), V3Sub(p1, axis1));

    v3 q0, q1;
    return SegmentDistanceSquared(&q0, &q1, &seg0, &seg1) <= r_sum*r_sum;
}

u32 c_HullSphereTest(const struct c_Shape *s0, const ds_TransformWorld *t0, const struct c_Shape *s1, const ds_TransformWorld *t1)
{
    ds_Assert(s0->type == C_SHAPE_CONVEX_HULL);
    ds_Assert(s1->type == C_SHAPE_SPHERE);

    struct GJKVertexSet vset0, vset1;
    GJKVertexSetHull(&vset0, &s0->hull);
    GJKVertexSetSphere(&vset1, &s1->sphere);

    v3f64 c0, c1;
    v3 n;
    struct GJKCache cache;
    return GJKWorld(&c0, &c1, &n, &cache, NULL, &vset0, t0, &vset1, t1, 0.0f) == 0.0f;
}

u32 c_HullCapsuleTest(const struct c_Shape *s0, const ds_TransformWorld *t0, const struct c_Shape *s1, const ds_TransformWorld *t1)
{
    ds_Assert(s0->type == C_SHAPE_CONVEX_HULL);
    ds_Assert(s1->type == C_SHAPE_CAPSULE);

    struct GJKVertexSet vset0, vset1;
    GJKVertexSetHull(&vset0, &s0->hull);
    GJKVertexSetCapsule(&vset1, &s1->capsule);

    v3f64 c0, c1;
    v3 n;
    struct GJKCache cache;
    return GJKWorld(&c0, &c1, &n, &cache, NULL, &vset0, t0, &vset1, t1, 0.0f) == 0.0f;
}

u32 c_HullTest(const struct c_Shape *s0, const ds_TransformWorld *t0, const struct c_Shape *s1, const ds_TransformWorld *t1)
{
    ds_Assert(s0->type == C_SHAPE_CONVEX_HULL);
    ds_Assert(s1->type == C_SHAPE_CONVEX_HULL);

    struct GJKVertexSet vset0, vset1;
    GJKVertexSetHull(&vset0, &s0->hull);
    GJKVertexSetHull(&vset1, &s1->hull);

    v3f64 c0, c1;
    v3 n;
    struct GJKCache cache;
    return GJKWorld(&c0, &c1, &n, &cache, NULL, &vset0, t0, &vset1, t1, 0.0f) == 0.0f;
}

struct c_MeshTestHelper
{
    const struct mesh * mesh;
    m3                  rot_inv;
    v3                  pos;
    struct aabb         local;
    ds_Array(u32)       tri;
};

static void c_MeshTestInit(struct arena *mem, struct c_MeshTestHelper *helper, const struct mesh *mesh, const ds_TransformWorld *t_mesh, const ds_TransformWorld *t_convex, const struct aabb *local)
{
    /* x_mesh = rot x_convex + pos */
    const ds_Transform convex_to_mesh = ds_TransformWorldRelative(t_mesh, t_convex);
    const m3 rot = M3QUnit(convex_to_mesh.rotation);
    helper->mesh = mesh;
    helper->rot_inv = M3QUnit(QConj(convex_to_mesh.rotation));
    helper->pos = convex_to_mesh.position;
    helper->local = *local;

    /* the local box in mesh space: center rot c + pos, half widths |rot| e */
    const v3 center = V3Add(M3V3Mul(rot, V3Scale(V3Add(local->min, local->max), 0.5f)), helper->pos);
    const v3 half = M3V3Mul(M3Abs(rot), V3Scale(V3Sub(local->max, local->min), 0.5f));
    const struct aabb bbox = { .min = V3Sub(center, half), .max = V3Add(center, half) };
    helper->tri = BVHQuery(mem, &mesh->bvh, &bbox, 0, 0, 0);
}

static u32 c_MeshSetAndTestTriangle(v3 tri[3], const struct c_MeshTestHelper *helper, const u32 tri_index)
{
    const u32 *v = helper->mesh->tri[tri_index].buf;
    for (u32 i = 0; i < 3; ++i)
    {
        tri[i] = M3V3Mul(helper->rot_inv, V3Sub(helper->mesh->v[v[i]], helper->pos));
    }

    const struct aabb tri_bbox =
    {
        .min = V3Min(V3Min(tri[0], tri[1]), tri[2]),
        .max = V3Max(V3Max(tri[0], tri[1]), tri[2]),
    };
    return AabbTest(&tri_bbox, &helper->local);
}

u32 c_MeshSphereTest(const struct c_Shape *s0, const ds_TransformWorld *t0, const struct c_Shape *s1, const ds_TransformWorld *t1)
{
    ds_Assert(s0->type == C_SHAPE_TRI_MESH && s1->type == C_SHAPE_SPHERE);
    const f32 r = s1->sphere.radius;
    const struct aabb local = { .min = V3(-r, -r, -r), .max = V3(r, r, r) };

    struct arena *tmp = ArenaPushScratch();
    struct c_MeshTestHelper helper;
    c_MeshTestInit(tmp, &helper, &s0->mesh, t0, t1, &local);

    u32 overlap = 0;
    for (u32 candidate = 0; candidate < helper.tri.length && !overlap; ++candidate)
    {
        v3 tri[3];
        if (!c_MeshSetAndTestTriangle(tri, &helper, helper.tri.buf[candidate]))
        {
            continue;
        }

        f32 w[3];
        const enum voronoi region = TriOriginVoronoi(w, tri[0], tri[1], tri[2]);
        ds_AssertString(region != VORONOI_INVALID, "mesh triangle without area or NaN input");
        const v3 c = V3Add(V3Add(V3Scale(tri[0], w[0]), V3Scale(tri[1], w[1])), V3Scale(tri[2], w[2]));
        overlap = V3LengthSquared(c) <= r*r;
    }
    ArenaPopScratch();
    return overlap;
}

u32 c_MeshCapsuleTest(const struct c_Shape *s0, const ds_TransformWorld *t0, const struct c_Shape *s1, const ds_TransformWorld *t1)
{
    ds_Assert(s0->type == C_SHAPE_TRI_MESH && s1->type == C_SHAPE_CAPSULE);
    const f32 r = s1->capsule.radius;
    const f32 half_height = s1->capsule.half_height;
    const f32 h = half_height + r;
    const struct aabb local = { .min = V3(-r, -h, -r), .max = V3(r, h, r) };
    const struct segment core = Segment(V3(0.0f, half_height, 0.0f), V3(0.0f, -half_height, 0.0f));

    struct arena *tmp = ArenaPushScratch();
    struct c_MeshTestHelper helper;
    c_MeshTestInit(tmp, &helper, &s0->mesh, t0, t1, &local);

    u32 overlap = 0;
    for (u32 candidate = 0; candidate < helper.tri.length && !overlap; ++candidate)
    {
        v3 tri[3];
        if (!c_MeshSetAndTestTriangle(tri, &helper, helper.tri.buf[candidate]))
        {
            continue;
        }

        f32 w[3], s;
        const enum voronoi region = TriSegmentVoronoi(w, &s, tri[0], tri[1], tri[2], core.p[0], core.p[1]);
        ds_AssertString(region != VORONOI_INVALID, "TriSegmentVoronoi: NaN input or distances beyond f32");
        const v3 c_t = V3Add(V3Add(V3Scale(tri[0], w[0]), V3Scale(tri[1], w[1])), V3Scale(tri[2], w[2]));
        const v3 c_s = SegmentBc(&core, s);
        overlap = V3DistanceSquared(c_t, c_s) <= r*r;
    }
    ArenaPopScratch();
    return overlap;
}

u32 c_MeshHullTest(const struct c_Shape *s0, const ds_TransformWorld *t0, const struct c_Shape *s1, const ds_TransformWorld *t1)
{
    ds_Assert(s0->type == C_SHAPE_TRI_MESH && s1->type == C_SHAPE_CONVEX_HULL);
    struct GJKVertexSet vset_hull;
    GJKVertexSetHull(&vset_hull, &s1->hull);
    const ds_Transform t_identity = ds_TransformIdentity();

    struct arena *tmp = ArenaPushScratch();
    struct c_MeshTestHelper helper;
    c_MeshTestInit(tmp, &helper, &s0->mesh, t0, t1, &s1->hull.bbox);

    u32 overlap = 0;
    for (u32 candidate = 0; candidate < helper.tri.length && !overlap; ++candidate)
    {
        v3 tri[3];
        if (!c_MeshSetAndTestTriangle(tri, &helper, helper.tri.buf[candidate]))
        {
            continue;
        }

        struct GJKVertexSet vset_tri;
        GJKVertexSetTriangle(&vset_tri, tri);
        v3 c0, c1, n;
        struct GJKCache cache;
        overlap = GJK(&c0, &c1, &n, &cache, NULL, &vset_hull, &vset_tri, &t_identity, 0.0f) == 0.0f;
    }
    ArenaPopScratch();
    return overlap;
}
