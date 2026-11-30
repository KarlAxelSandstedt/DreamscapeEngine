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
ds_geometry.h
=============
Geometric primitives (rays, segments, planes, axis-aligned boxes, triangle meshes, convex polyhedra as a dcel) and
the small computations on them that collision, the BVH and the renderer share. Included by ds_math.h.

    Frames      f32, in whichever frame the caller works in; sphere, capsule and dcel are given in their own
                local frame. f64 only where a ray or box is placed in the world (struct rayWorld,
                AabbTranslateOutward).
    Lengths     directions (segment and ray dir, a plane's normal_direction) keep their length unless a name says
                Unit or Normalized; a parameter t counts in units of dir.
    Degenerate  preconditions are asserted in debug only; ...TryCompute reports failure (returns 0, zero output).

Sections: primitives, ray, segment, plane, AABB, tri_mesh, triangle, dcel; inline definitions at the bottom, in
the same order. Source: src/math/common/ds_geometry.c. Queries between shapes and the hull builder (DcelConvexHull)
are in ds_collision.h; Voronoi regions of points, segments and triangles in ds_voronoi.h.
*/

#ifndef __DS_GEOMETRY_H__
#define __DS_GEOMETRY_H__

#ifdef __cplusplus
extern "C" { 
#endif

#include "ds_allocator.h"
#include "ds_math.h"
#include "ds_simd.h"
#include "ds_voronoi.h"

/****************** GEOMETRIC PRIMITIVES ******************/

/*
 * aabb: geometrical primitive; axis aligned bounding box, the points p with min <= p <= max. Stored as bounds so
 * that boxes built from points, and unions, are exact (no rounding from a center/half width round trip). The
 * functions here take and return boxes with min <= max on every axis.
 */
struct aabb 
{
	v3 min;
	v3 max;
};

struct AABBWide
{
	f32 min_x[4];
	f32 min_y[4];
	f32 min_z[4];
	f32 max_x[4];
	f32 max_y[4];
	f32 max_z[4];
};

/*
 * plane: the points x with dot(n, x) = signed_distance, where n is the stored normal (16 B).
 *
 * normal / normal_direction: the same storage under two names; code reads .normal when the plane is known to
 * be normalized (|n| = 1) and .normal_direction when it may have any length > 0. Plane and PlaneCcwTriangle keep
 * the given direction's length, PlaneNormalized and PlaneNormalize make it 1.
 *
 * signed_distance: dot(n, p) for any point p on the plane. For a unit normal it is the plane's signed
 * distance from the origin (signed_distance * normal is the point of the plane closest to the origin); for a
 * direction of any length it is that distance times |n|.
 *
 * Point distances follow the same rule: PlanePointSignedDistance = dot(n, x) - signed_distance is the true
 * signed distance times |n| (exact distance only for a unit normal). Functions that need 1/|n|^2 compute it
 * (PlanePointProjection).
 */
struct plane 
{
    union
    {
	    v3 normal;
	    v3 normal_direction;
    };
    f32 signed_distance;
};

/*
 * ray: geometrical primitive. dir is not normalized; a ray parameter t names the point origin + t*dir, so t is
 * measured in units of |dir|.
 */
struct ray
{
	v3 origin;
	v3 dir;
};

/* ray in world space: f64 origin (precise far from the origin), f32 direction */
struct rayWorld
{
	v3f64   origin;
	v3      dir;
};

/*
 * segment: geometrical primitive; the directed segment p[0] -> p[1]. dir = p[1] - p[0] (not normalized) must hold:
 * build segments with Segment() (or copy one), never by writing the fields one by one.
 */
struct segment
{
	v3 p[2];
	v3 dir;
};

/* sphere: geometrical primitive, centered at its frame's origin; radius > 0 */
struct sphere
{
	f32 radius;
};

/*
 * capsule: geometrical primitive; the points within radius of the segment from (0, -half_height, 0) to
 * (0, half_height, 0) in its frame. half_height > 0, radius > 0.
 */
struct capsule
{
	f32 half_height;
	f32 radius;
};

/*********************************** ray ************************************/

/* Return the ray origin + t dir. Precondition: |dir|^2 > 0 (asserted) */
static ds_ForceInline struct ray Ray(const v3 origin, const v3 dir);

/********************************* segment **********************************/

/*
 * A segment's parameter t names the point p0 (1 - t) + p1 t (SegmentBc). Point segments (p0 == p1) are valid
 * input to every function here, unless a precondition says otherwise.
 */

/* Return the segment p0 -> p1 (dir = p1 - p0) */
static ds_ForceInline struct segment Segment(const v3 p0, const v3 p1);
/* Return p0 (1 - t) + p1 t; exactly p0 at t = 0 and p1 at t = 1 */
static ds_ForceInline v3 SegmentBc(const struct segment *s, const f32 t);
/* Return the capsule's core segment, transformed by t: from (0, half_height, 0) to (0, -half_height, 0) */
static ds_ForceInline struct segment SegmentCapsuleTransform(const struct capsule *cap, const ds_Transform *t);
/* Set t1, t2 in [0, 1] to the parameters of a closest pair of points of s1 and s2 */
void		    SegmentClosestParameter(f32 *t1, f32 *t2, const struct segment *s1, const struct segment *s2);
/* Return the squared distance between s1 and s2; set c1, c2 to a closest pair of points on s1, s2 */
static ds_ForceInline f32 SegmentDistanceSquared(v3 *c1, v3 *c2, const struct segment *s1, const struct segment *s2);
/*
 * Closest points of the lines through s1 and s2, s1.p0 + t1 s1.dir and s2.p0 + t2 s2.dir: set t1, t2 (always) and
 * return 1 if both lie in [0, 1] (the lines' closest points lie within the segments), else 0. Precondition: the
 * segments are not parallel, |s1.dir x s2.dir|^2 > 0 (callers' parallel tests guarantee it; asserted in debug).
 */
static ds_ForceInline u32 SegmentLineClosestParameterCheck(f32 *t1, f32 *t2, const struct segment *s1, const struct segment *s2);
/* Return the parameter t in [0, 1] of the point of s closest to p (a point segment: 1, the same point as 0) */
static ds_ForceInline f32 SegmentPointClosestBcParameter(const struct segment *s, const v3 p);
/* Return the squared distance between s and p; set c to the point of s closest to p */
static ds_ForceInline f32 SegmentPointDistanceSquared(v3 *c, const struct segment *s, const v3 p);
/* Return the parameter t of p projected onto the line through s (any real t). Precondition: |s.dir|^2 > 0 (asserted) */
static ds_ForceInline f32 SegmentPointProjectedBcParameter(const struct segment *s, const v3 p);
/*
 * One side of a polygon clip: shrink [*t_min, *t_max] to the parameters of s on the inner side of the plane through
 * the edge p0 -> p1 of a polygon CCW about n (any length > 0), the points x with ((p1 - p0) x n).(x - p0) <= 0
 * (inclusive). Return 0, range unchanged, if s lies strictly outside; otherwise 1. A zero-length edge clips nothing.
 * Every t written is in [0, 1]. Over several sides the range can become empty (*t_min > *t_max): the caller checks
 * it after the last side.
 */
static ds_ForceInline u32 SegmentEdgeSideClip(f32 *t_min, f32 *t_max, const struct segment *s, const v3 p0, const v3 p1, const v3 n);

/********************************** plane ***********************************/

/* Return the plane through p with normal direction n (its length kept) */
static ds_ForceInline struct plane Plane(const v3 n, const v3 p);
/* Return the plane through p with unit normal n / |n|. Precondition: 0 < |n|^2 < inf (asserted) */
static ds_ForceInline struct plane PlaneNormalized(const v3 n, const v3 p);
/*
 * Return the plane of the CCW triangle abc, normal direction (b - a) x (c - a) (|n| = twice the area). Precondition:
 * TriCcwNormalDirectionTryCompute succeeds on abc (asserted; release: the zero normal).
 */
static ds_ForceInline struct plane PlaneCcwTriangle(const v3 a, const v3 b, const v3 c);
/*
 * Normalize the plane's normal direction and rescale signed_distance by the same factor. Precondition:
 * 0 < |n|^2 < inf (asserted)
 */
static ds_ForceInline void PlaneNormalize(struct plane *pl);
/*
 * Return pl moved by the rigid transform x -> rot x + pos (rot a rotation matrix). Keeps |n|, so unit planes stay
 * unit. Not for scaling or shearing maps: their normals transform by the inverse transpose.
 */
static ds_ForceInline struct plane PlaneTransform(const struct plane *pl, const m3 rot, const v3 pos);
/* Return the signed distance of p from pl times |n|: positive in front of pl (the side n points to) */
static ds_ForceInline f32 PlanePointSignedDistance(const struct plane *pl, const v3 p);
/* Return the distance of p from pl times |n| (|PlanePointSignedDistance|) */
static ds_ForceInline f32 PlanePointDistance(const struct plane *pl, const v3 p);
/* Return 1 if p is strictly in front of pl (positive signed distance), otherwise 0 */
static ds_ForceInline u32 PlanePointInfrontCheck(const struct plane *pl, const v3 p);
/* Return 1 if p is strictly behind pl (negative signed distance), otherwise 0 */
static ds_ForceInline u32 PlanePointBehindCheck(const struct plane *pl, const v3 p);
/*
 * Set proj to the projection of p onto pl and return t = PlanePointSignedDistance / |n|^2, the signed distance
 * measured in multiples of n = pl->normal_direction: proj = p - t n. For a unit normal t is the signed distance.
 * Precondition: 0 < |n|^2 < inf (asserted)
 */
static ds_ForceInline f32 PlanePointProjection(v3 *proj, const struct plane *pl, const v3 p);
/*
 * Return t such that s.p0 + t*s.dir lies on the plane: t = d0 / (d0 - d1), from the end points' signed distances.
 * End points strictly on opposite sides give t in [0, 1]. Parallel to the plane (d0 == d1): F32_INFINITY, or 0 if
 * the segment lies in the plane.
 */
static ds_ForceInline f32 PlaneSegmentClipParameter(const struct plane *pl, const struct segment *s);
/* Return 1 if the segment touches or crosses the plane (its end points are not strictly on one side), otherwise 0 */
static ds_ForceInline u32 PlaneSegmentTest(const struct plane *pl, const struct segment *s);

/********************************** AABB ************************************/

/*
 * Bbox* build boxes and return them by value; Aabb* query or translate them. Boxes are closed: they contain their
 * boundary, and boxes that touch intersect.
 */

/* Return the smallest box containing a and b */
static ds_ForceInline struct aabb BboxUnion(const struct aabb a, const struct aabb b);
/* Return the smallest box containing a and the point p */
static ds_ForceInline struct aabb BboxPointUnion(const struct aabb a, const v3 p);
/* Return the bounding box of the triangle p0 p1 p2 */
static ds_ForceInline struct aabb BboxTriangle(const v3 p0, const v3 p1, const v3 p2);
/* Return the bounding box of the segment */
static ds_ForceInline struct aabb BboxSegment(const struct segment *s);
/* Return the bounding box of p[0 .. count); count == 0: the zero box at the origin */
struct aabb	BboxVertexSet(const v3 *p, const u32 count);
/*
 * Return a box that contains R x for every x in box (R = rotation): conservative, it covers this computation's
 * rounding, so it bounds any shape bounded by box, rotated by R.
 */
static ds_ForceInline struct aabb BboxRotate(const struct aabb box, const m3 rotation);
/* dst = local translated by origin (f64), rounded outward to f32: dst contains the f64 box at any distance */
static ds_ForceInline void AabbTranslateOutward(struct aabb *dst, const struct aabb *local, const v3f64 origin);
/* Return 1 if a and b intersect (touching included), otherwise 0 */
static ds_ForceInline u32 AabbTest(const struct aabb *a, const struct aabb *b);
/* Return 1 if a contains b, otherwise 0 */
static ds_ForceInline u32 AabbContains(const struct aabb *a, const struct aabb *b);
/* Return 1 if a, extended by margin on every side, contains b, otherwise 0 */
static ds_ForceInline u32 AabbContainsMargin(const struct aabb *a, const struct aabb *b, const f32 margin);
/* Return the axis with the largest side length (ties: the lowest axis) */
static ds_ForceInline u32 AabbMaxAxis(const struct aabb a);

static ds_ForceInline void AABBWideSet(struct AABBWide *wide, const u32 lane, const struct aabb *box);
static ds_ForceInline void AABBWideClear(struct AABBWide *wide, const u32 lane);
static ds_ForceInline struct aabb AABBWideGet(const struct AABBWide *wide, const u32 lane);
static ds_ForceInline struct aabb AABBWideUnion(const struct AABBWide *wide);
static ds_ForceInline void AABBWideArea(f32 area[4], const struct AABBWide *wide);
static ds_ForceInline void AABBWideUnionArea(f32 area[4], const struct AABBWide *wide, const struct aabb *box);
static ds_ForceInline void AABBWideGrowth(f32 growth[4], const struct AABBWide *wide, const struct aabb *box);
static ds_ForceInline u32 AABBWideTest(const struct AABBWide *wide, const struct aabb *box);

/********************************* triangle *********************************/

/*
 * Return 1 and the normal direction of the CCW triangle p0 p1 p2 in *dir (|dir| = twice the area). Return 0 and
 * *dir = 0 if the computed |dir|^2 is 0 or not finite: coincident points, collinear ones (rounding may leave them a
 * tiny normal instead), or an area beyond the f32 range.
 */
static ds_ForceInline u32 TriCcwNormalDirectionTryCompute(v3 *dir, const v3 p0, const v3 p1, const v3 p2);
/* Return 1 and the unit normal of the CCW triangle p0 p1 p2 in *normal; 0 and *normal = 0 where the above returns 0 */
static ds_ForceInline u32 TriCcwNormalTryCompute(v3 *normal, const v3 p0, const v3 p1, const v3 p2);

/********************************** dcel ************************************/

/*
 * dcel: a convex polyhedron as a doubly-connected edge list. Face fi's half edges are e[f[fi].first .. first + count),
 * in order: each edge's successor is the next index (the last one's is first), and the face is CCW about its outward
 * normal plane[fi].normal. e[ei].twin is the opposite half edge, on the neighbouring face: it starts where e[ei] ends.
 * c_Shape hulls are closed and convex (c_Shape preconditions); the triangle stub is a flat hull with two faces.
 *
 * DcelBox and the stubs share their topology (e, f) with every other box or stub: static tables, read-only through the
 * const pointers. The box stub's v and plane are static too; never write them.
 */
struct dcelFace
{
	u32 first;	/* first half edge */
	u32 count;	/* edge count */
};

struct dcelEdge
{
	u32 origin;	/* vertex index origin */
	u32 twin; 	/* twin half edge */
	u32 face_ccw; 	/* face to the left of half edge */
};

struct dcel
{
	const struct dcelFace *f;	/* f[i]: face i's half edges e[first .. first + count) */
	struct plane *  plane;	/* plane[i] = face i's plane: unit normal pointing out of the hull (DcelPlanesTryCompute) */
	struct aabb     bbox;   /* local bounding box of v (DcelBboxCompute) */
	const struct dcelEdge *e;
	v3 *	v;
	u32 f_count;
	u32 e_count;
	u32 v_count;
};

/* Return the empty dcel (no vertices, edges or faces) */
static ds_ForceInline struct dcel DcelEmpty(void);
/*
 * Return the triangle stub: two faces (front 0-1-2, back 0-2-1) without vertices, planes or box. The caller sets
 * v (3 vertices), plane (2 planes, e.g. through DcelPlanesTryCompute) and bbox (DcelBboxCompute; flat).
 */
struct dcel     DcelTriStub(void);
/* Return the box stub: the unit cube centered at the origin, planes and box included (static memory, read-only) */
struct dcel 	DcelBoxStub(void);
/*
 * Return the box with half widths hw, its vertices and planes pushed on mem (topology shared). Precondition: hw > 0
 * on every axis. Otherwise, or if the planes can't be computed (hw beyond the f32 range): asserts in debug; in release
 * logs a warning and returns DcelBoxStub().
 */
struct dcel 	DcelBox(struct arena *mem, const v3 hw);

/*
 * Compute h->plane[0 .. f_count) (memory set by the caller): each face's unit outward normal (its edges run CCW about
 * it) and the plane through the average of its vertices. Return 1 if every face has a nonzero, finite area vector,
 * otherwise 0; the planes of the faces without one are left unwritten.
 */
u32             DcelPlanesTryCompute(struct dcel *h);
/* Set h->bbox to the bounding box of h->v (no vertices: the zero box, as BboxVertexSet) */
static ds_ForceInline void DcelBboxCompute(struct dcel *h);

/*
 * Return the index of the face whose outward unit normal has the largest dot product with dir (the face most
 * facing dir). dir need not be unit. Ties go to the lowest index; dir == 0 returns 0. Precondition: f_count > 0, planes
 * computed.
 */
u32             DcelSupportFace(const struct dcel *h, const v3 dir);

/*
 * Clip s (in the hull's frame) to the side planes of face fi (planes through its edges, orthogonal to the face).
 * Return 1 and the clipped part in clip (not projected onto the face), or 0 if nothing of s lies within the
 * face's sides (clip unwritten). A degenerate s (p[0] == p[1]) gives 0 or itself. Precondition: plane[fi] computed.
 */
u32         	DcelFaceSegmentClip(struct segment *clip, const struct dcel *h, const u32 fi, const struct segment *s);

/* Return the direction of half edge ei: its end (the twin's origin) minus its origin */
static ds_ForceInline v3 DcelEdgeDirection(const struct dcel *h, const u32 ei);
/* Return the unit direction of half edge ei. Precondition: the edge has a nonzero length (asserted) */
static ds_ForceInline v3 DcelEdgeUnitDirection(const struct dcel *h, const u32 ei);

/*
 * Debug: assert (ds_Assert) the layout described above: the faces' edge ranges partition e, every edge's face_ccw
 * is its face, twins pair up and run opposite, indices are in range, and faces have at least 3 edges. Does nothing
 * without DS_DEBUG.
 */
void 		DcelAssertTopology(const struct dcel *h);
/* Debug: print h's vertices and faces to stderr */
void 		DcelPrint(const struct dcel *h);

/****************************** ray: inline definitions *******************************/

static ds_ForceInline struct ray Ray(const v3 origin, const v3 dir)
{
	ds_Assert(V3Dot(dir, dir) > 0.0f);
	const struct ray r = { .origin = origin, .dir = dir };
	return r;
}

/****************************** segment: inline definitions *******************************/

static ds_ForceInline struct segment Segment(const v3 p0, const v3 p1)
{
	const struct segment s = { .p = { p0, p1 }, .dir = V3Sub(p1, p0) };
	return s;
}

static ds_ForceInline v3 SegmentBc(const struct segment *s, const f32 t)
{
	return V3Interpolate(s->p[1], s->p[0], t);
}

static ds_ForceInline struct segment SegmentCapsuleTransform(const struct capsule *cap, const ds_Transform *t)
{
	const v3 p = QUnitRotate(t->rotation, V3(0.0f, cap->half_height, 0.0f));
	return Segment(V3Add(p, t->position), V3Add(V3Negate(p), t->position));
}

static ds_ForceInline f32 SegmentDistanceSquared(v3 *c1, v3 *c2, const struct segment *s1, const struct segment *s2)
{
	f32 t1, t2;
	SegmentClosestParameter(&t1, &t2, s1, s2);
	*c1 = SegmentBc(s1, t1);
	*c2 = SegmentBc(s2, t2);
	return V3DistanceSquared(*c1, *c2);
}

static ds_ForceInline u32 SegmentLineClosestParameterCheck(f32 *t1, f32 *t2, const struct segment *s1, const struct segment *s2)
{
	/*
	 * Lines s1.p0 + t1 d1, s2.p0 + t2 d2, r = s2.p0 - s1.p0, n = d1 x d2: the closest pair has
	 *
	 *	t1 = (r x d2) . n / |n|^2,  t2 = (r x d1) . n / |n|^2
	 *
	 * (Lagrange's identity turns the dot product forms into these); the cross products keep the relative error
	 * near eps / sin(angle) where the dot forms cancel to eps / sin^2(angle).
	 */
	const v3 r = V3Sub(s2->p[0], s1->p[0]);
	const v3 n = V3Cross(s1->dir, s2->dir);
	const f32 den = V3Dot(n, n);
	ds_Assert(den > 0.0f);

	*t1 = V3Dot(V3Cross(r, s2->dir), n) / den;
	*t2 = V3Dot(V3Cross(r, s1->dir), n) / den;
	return (0.0f <= *t1 && *t1 <= 1.0f && 0.0f <= *t2 && *t2 <= 1.0f);
}

static ds_ForceInline f32 SegmentPointClosestBcParameter(const struct segment *s, const v3 p)
{
	/* the weight of p1; a point segment gives VORONOI_V1 (t = 1, the same point); VORONOI_INVALID (rounding): p0 */
	f32 w[2];
	return (SegmentVoronoi(w, s->p[0], s->p[1], p) == VORONOI_INVALID)
		? 0.0f
		: w[1];
}

static ds_ForceInline f32 SegmentPointDistanceSquared(v3 *c, const struct segment *s, const v3 p)
{
	*c = SegmentBc(s, SegmentPointClosestBcParameter(s, p));
	return V3DistanceSquared(*c, p);
}

static ds_ForceInline f32 SegmentPointProjectedBcParameter(const struct segment *s, const v3 p)
{
	f32 bc[2], divisor;
	SegmentBCUnnormalized(bc, &divisor, s->p[0], s->p[1], p);
	ds_Assert(divisor > 0.0f);
	return bc[1] / divisor;
}

static ds_ForceInline u32 SegmentEdgeSideClip(f32 *t_min, f32 *t_max, const struct segment *s, const v3 p0, const v3 p1, const v3 n)
{
	/*
	 * m = (p1 - p0) x n is the side plane's outward normal, left unnormalized: the signs and t = d0 / (d0 - d1)
	 * don't depend on |m| (m = 0: d0 = d1 = 0, nothing clipped). Distances are taken from p0 to keep the products
	 * small. A crossing divides only where the end points' signs differ, so t is in [0, 1].
	 */
	const v3 m = V3Cross(V3Sub(p1, p0), n);
	const f32 d0 = V3Dot(m, V3Sub(s->p[0], p0));
	const f32 d1 = V3Dot(m, V3Sub(s->p[1], p0));
	if (0.0f < d0 && 0.0f < d1)
	{
		return 0;
	}
	else if (0.0f < d0)
	{
		*t_min = F32Max(*t_min, d0 / (d0 - d1));
	}
	else if (0.0f < d1)
	{
		*t_max = F32Min(*t_max, d0 / (d0 - d1));
	}
	return 1;
}

/****************************** plane: inline definitions *******************************/

static ds_ForceInline struct plane Plane(const v3 n, const v3 p)
{
	struct plane pl;
	pl.normal_direction = n;
	pl.signed_distance = V3Dot(n, p);
	return pl;
}

static ds_ForceInline struct plane PlaneNormalized(const v3 n, const v3 p)
{
	const f32 len_sq = V3Dot(n, n);
	ds_Assert(0.0f < len_sq && len_sq < F32_INFINITY);
	struct plane pl;
	pl.normal = V3Scale(n, 1.0f / F32Sqrt(len_sq));
	pl.signed_distance = V3Dot(pl.normal, p);
	return pl;
}

static ds_ForceInline struct plane PlaneCcwTriangle(const v3 a, const v3 b, const v3 c)
{
	v3 n;
	const u32 valid = TriCcwNormalDirectionTryCompute(&n, a, b, c);
	ds_Assert(valid);
	return Plane(n, a);
}

static ds_ForceInline void PlaneNormalize(struct plane *pl)
{
	const f32 len_sq = V3Dot(pl->normal_direction, pl->normal_direction);
	ds_Assert(0.0f < len_sq && len_sq < F32_INFINITY);
	const f32 inv_len = 1.0f / F32Sqrt(len_sq);
	pl->normal = V3Scale(pl->normal_direction, inv_len);
	pl->signed_distance *= inv_len;
}

static ds_ForceInline struct plane PlaneTransform(const struct plane *pl, const m3 rot, const v3 pos)
{
	/*
	 * A point x on pl (dot(n, x) = d) moves to rot x + pos. With n' = rot n, rotations keep dot products:
	 *      dot(n', rot x + pos) = dot(n, x) + dot(n', pos) = d + dot(n', pos)
	 */
	struct plane moved;
	moved.normal_direction = M3V3Mul(rot, pl->normal_direction);
	moved.signed_distance = pl->signed_distance + V3Dot(moved.normal_direction, pos);
	return moved;
}

static ds_ForceInline f32 PlanePointSignedDistance(const struct plane *pl, const v3 p)
{
	return V3Dot(pl->normal_direction, p) - pl->signed_distance;
}

static ds_ForceInline f32 PlanePointDistance(const struct plane *pl, const v3 p)
{
	return F32Abs(PlanePointSignedDistance(pl, p));
}

static ds_ForceInline u32 PlanePointInfrontCheck(const struct plane *pl, const v3 p)
{
	return (PlanePointSignedDistance(pl, p) > 0.0f);
}

static ds_ForceInline u32 PlanePointBehindCheck(const struct plane *pl, const v3 p)
{
	return (PlanePointSignedDistance(pl, p) < 0.0f);
}

static ds_ForceInline f32 PlanePointProjection(v3 *proj, const struct plane *pl, const v3 p)
{
	const f32 len_sq = V3Dot(pl->normal_direction, pl->normal_direction);
	ds_Assert(0.0f < len_sq && len_sq < F32_INFINITY);
	const f32 n_units = PlanePointSignedDistance(pl, p) / len_sq;
	*proj = V3AddScaled(p, pl->normal_direction, -n_units);
	return n_units;
}

static ds_ForceInline f32 PlaneSegmentClipParameter(const struct plane *pl, const struct segment *s)
{
	const f32 d0 = PlanePointSignedDistance(pl, s->p[0]);
	const f32 d1 = PlanePointSignedDistance(pl, s->p[1]);
	if (d0 == d1)
	{
		return (d0 == 0.0f) ? 0.0f : F32_INFINITY;
	}
	return d0 / (d0 - d1);
}

static ds_ForceInline u32 PlaneSegmentTest(const struct plane *pl, const struct segment *s)
{
	const f32 d0 = PlanePointSignedDistance(pl, s->p[0]);
	const f32 d1 = PlanePointSignedDistance(pl, s->p[1]);
	return !((0.0f < d0 && 0.0f < d1) || (d0 < 0.0f && d1 < 0.0f));
}

/****************************** AABB: inline definitions *******************************/

static ds_ForceInline struct aabb BboxUnion(const struct aabb a, const struct aabb b)
{
	const struct aabb bbox = { .min = V3Min(a.min, b.min), .max = V3Max(a.max, b.max) };
	return bbox;
}

static ds_ForceInline struct aabb BboxPointUnion(const struct aabb a, const v3 p)
{
	const struct aabb bbox = { .min = V3Min(a.min, p), .max = V3Max(a.max, p) };
	return bbox;
}

static ds_ForceInline struct aabb BboxTriangle(const v3 p0, const v3 p1, const v3 p2)
{
	const struct aabb bbox = { .min = V3Min(V3Min(p0, p1), p2), .max = V3Max(V3Max(p0, p1), p2) };
	return bbox;
}

static ds_ForceInline struct aabb BboxSegment(const struct segment *s)
{
	const struct aabb bbox = { .min = V3Min(s->p[0], s->p[1]), .max = V3Max(s->p[0], s->p[1]) };
	return bbox;
}

static ds_ForceInline struct aabb BboxRotate(const struct aabb box, const m3 rotation)
{
	/*
	 * box = {c + h*s : s in [-1, 1]^3}; rotated, {R c + R (h*s)}: half widths |R| h around R c (|R| entrywise).
	 * With u = eps/2, the roundings of c, h and the 3-term dot products move each component by less than about
	 * 4u (|R| (|c| + h))_k; the slack is 16u of that, which also covers the last two roundings.
	 */
	const v3 x = V3Abs(V3(rotation.a11, rotation.a12, rotation.a13));
	const v3 y = V3Abs(V3(rotation.a21, rotation.a22, rotation.a23));
	const v3 z = V3Abs(V3(rotation.a31, rotation.a32, rotation.a33));

	const v3 c = V3Scale(V3Add(box.min, box.max), 0.5f);
	const v3 h = V3Scale(V3Sub(box.max, box.min), 0.5f);
	const v3 a = V3Add(V3Abs(c), h);
	const v3 hw = V3(V3Dot(x, h), V3Dot(y, h), V3Dot(z, h));
	const v3 slack = V3Scale(V3(V3Dot(x, a), V3Dot(y, a), V3Dot(z, a)), 8.0f * F32_EPSILON);
	const v3 r = V3Add(hw, slack);
	const v3 c_rotated = M3V3Mul(rotation, c);
	const struct aabb rotated = { .min = V3Sub(c_rotated, r), .max = V3Add(c_rotated, r) };
	return rotated;
}

static ds_ForceInline void AabbTranslateOutward(struct aabb *dst, const struct aabb *local, const v3f64 origin)
{
	dst->min = V3F64DemoteDownwards(V3F64Add(origin, V3Promote(local->min)));
	dst->max = V3F64DemoteUpwards(V3F64Add(origin, V3Promote(local->max)));
}

static ds_ForceInline u32 AabbTest(const struct aabb *a, const struct aabb *b)
{
	if (b->min.x > a->max.x || a->min.x > b->max.x) { return 0; }
	if (b->min.y > a->max.y || a->min.y > b->max.y) { return 0; }
	if (b->min.z > a->max.z || a->min.z > b->max.z) { return 0; }

	return 1;
}

static ds_ForceInline u32 AabbContains(const struct aabb *a, const struct aabb *b)
{
	if (b->min.x < a->min.x) { return 0; }
	if (b->min.y < a->min.y) { return 0; }
	if (b->min.z < a->min.z) { return 0; }

	if (b->max.x > a->max.x) { return 0; }
	if (b->max.y > a->max.y) { return 0; }
	if (b->max.z > a->max.z) { return 0; }

	return 1;
}

static ds_ForceInline u32 AabbContainsMargin(const struct aabb *a, const struct aabb *b, const f32 margin)
{
	if (b->min.x < a->min.x - margin) { return 0; }
	if (b->min.y < a->min.y - margin) { return 0; }
	if (b->min.z < a->min.z - margin) { return 0; }

	if (b->max.x > a->max.x + margin) { return 0; }
	if (b->max.y > a->max.y + margin) { return 0; }
	if (b->max.z > a->max.z + margin) { return 0; }

	return 1;
}

static ds_ForceInline u32 AabbMaxAxis(const struct aabb a)
{
	const v3 size = V3Sub(a.max, a.min);
	u32 axis = 0;
	if (size.x < size.y)
	{
		axis = 1;
	}

	if (size.buf[axis] < size.z)
	{
		axis = 2;
	}

	return axis;
}

static ds_ForceInline void AABBWideSet(struct AABBWide *wide, const u32 lane, const struct aabb *box)
{
	wide->min_x[lane] = box->min.x;
	wide->min_y[lane] = box->min.y;
	wide->min_z[lane] = box->min.z;
	wide->max_x[lane] = box->max.x;
	wide->max_y[lane] = box->max.y;
	wide->max_z[lane] = box->max.z;
}

static ds_ForceInline void AABBWideClear(struct AABBWide *wide, const u32 lane)
{
	wide->min_x[lane] = F32_INFINITY;
	wide->min_y[lane] = F32_INFINITY;
	wide->min_z[lane] = F32_INFINITY;
	wide->max_x[lane] = -F32_INFINITY;
	wide->max_y[lane] = -F32_INFINITY;
	wide->max_z[lane] = -F32_INFINITY;
}

static ds_ForceInline struct aabb AABBWideGet(const struct AABBWide *wide, const u32 lane)
{
	const struct aabb box =
	{
		.min = V3(wide->min_x[lane], wide->min_y[lane], wide->min_z[lane]),
		.max = V3(wide->max_x[lane], wide->max_y[lane], wide->max_z[lane]),
	};
	return box;
}

static ds_ForceInline struct aabb AABBWideUnion(const struct AABBWide *wide)
{
	const f32 min_x = F32W128ScalarMin(F32W128Load(wide->min_x));
	const f32 min_y = F32W128ScalarMin(F32W128Load(wide->min_y));
	const f32 min_z = F32W128ScalarMin(F32W128Load(wide->min_z));
	const f32 max_x = F32W128ScalarMax(F32W128Load(wide->max_x));
	const f32 max_y = F32W128ScalarMax(F32W128Load(wide->max_y));
	const f32 max_z = F32W128ScalarMax(F32W128Load(wide->max_z));
	const struct aabb box =
	{
		.min = V3(min_x, min_y, min_z),
		.max = V3(max_x, max_y, max_z),
	};
	return box;
}

static ds_ForceInline void AABBWideArea(f32 area[4], const struct AABBWide *wide)
{
	const f32w128 size_x = F32W128Sub(F32W128Load(wide->max_x), F32W128Load(wide->min_x));
	const f32w128 size_y = F32W128Sub(F32W128Load(wide->max_y), F32W128Load(wide->min_y));
	const f32w128 size_z = F32W128Sub(F32W128Load(wide->max_z), F32W128Load(wide->min_z));
	const f32w128 half = F32W128Add(F32W128Mul(size_x, F32W128Add(size_y, size_z)), F32W128Mul(size_y, size_z));
	F32W128Store(area, F32W128Add(half, half));
}

static ds_ForceInline void AABBWideUnionArea(f32 area[4], const struct AABBWide *wide, const struct aabb *box)
{
	const f32w128 min_x = F32W128Min(F32W128Load(wide->min_x), F32W128Broadcast(box->min.x));
	const f32w128 min_y = F32W128Min(F32W128Load(wide->min_y), F32W128Broadcast(box->min.y));
	const f32w128 min_z = F32W128Min(F32W128Load(wide->min_z), F32W128Broadcast(box->min.z));
	const f32w128 max_x = F32W128Max(F32W128Load(wide->max_x), F32W128Broadcast(box->max.x));
	const f32w128 max_y = F32W128Max(F32W128Load(wide->max_y), F32W128Broadcast(box->max.y));
	const f32w128 max_z = F32W128Max(F32W128Load(wide->max_z), F32W128Broadcast(box->max.z));
	const f32w128 size_x = F32W128Sub(max_x, min_x);
	const f32w128 size_y = F32W128Sub(max_y, min_y);
	const f32w128 size_z = F32W128Sub(max_z, min_z);
	const f32w128 half = F32W128Add(F32W128Mul(size_x, F32W128Add(size_y, size_z)), F32W128Mul(size_y, size_z));
	F32W128Store(area, F32W128Add(half, half));
}

static ds_ForceInline void AABBWideGrowth(f32 growth[4], const struct AABBWide *wide, const struct aabb *box)
{
	const f32w128 min_x = F32W128Load(wide->min_x);
	const f32w128 min_y = F32W128Load(wide->min_y);
	const f32w128 min_z = F32W128Load(wide->min_z);
	const f32w128 max_x = F32W128Load(wide->max_x);
	const f32w128 max_y = F32W128Load(wide->max_y);
	const f32w128 max_z = F32W128Load(wide->max_z);
	const f32w128 size_x = F32W128Sub(max_x, min_x);
	const f32w128 size_y = F32W128Sub(max_y, min_y);
	const f32w128 size_z = F32W128Sub(max_z, min_z);
	const f32w128 half = F32W128Add(F32W128Mul(size_x, F32W128Add(size_y, size_z)), F32W128Mul(size_y, size_z));
	const f32w128 union_x = F32W128Sub(F32W128Max(max_x, F32W128Broadcast(box->max.x)), F32W128Min(min_x, F32W128Broadcast(box->min.x)));
	const f32w128 union_y = F32W128Sub(F32W128Max(max_y, F32W128Broadcast(box->max.y)), F32W128Min(min_y, F32W128Broadcast(box->min.y)));
	const f32w128 union_z = F32W128Sub(F32W128Max(max_z, F32W128Broadcast(box->max.z)), F32W128Min(min_z, F32W128Broadcast(box->min.z)));
	const f32w128 union_half = F32W128Add(F32W128Mul(union_x, F32W128Add(union_y, union_z)), F32W128Mul(union_y, union_z));
	F32W128Store(growth, F32W128Sub(F32W128Add(union_half, union_half), F32W128Add(half, half)));
}

static ds_ForceInline u32 AABBWideTest(const struct AABBWide *wide, const struct aabb *box)
{
	f32w128 hit = F32W128LessEqual(F32W128Load(wide->min_x), F32W128Broadcast(box->max.x));
	hit = F32W128And(hit, F32W128LessEqual(F32W128Broadcast(box->min.x), F32W128Load(wide->max_x)));
	hit = F32W128And(hit, F32W128LessEqual(F32W128Load(wide->min_y), F32W128Broadcast(box->max.y)));
	hit = F32W128And(hit, F32W128LessEqual(F32W128Broadcast(box->min.y), F32W128Load(wide->max_y)));
	hit = F32W128And(hit, F32W128LessEqual(F32W128Load(wide->min_z), F32W128Broadcast(box->max.z)));
	hit = F32W128And(hit, F32W128LessEqual(F32W128Broadcast(box->min.z), F32W128Load(wide->max_z)));

	return F32W128SignBitMask(hit);
}

/****************************** tri_mesh: inline definitions *******************************/

/****************************** triangle: inline definitions *******************************/

static ds_ForceInline u32 TriCcwNormalDirectionTryCompute(v3 *dir, const v3 p0, const v3 p1, const v3 p2)
{
	/*
	 * The cross product of the two shortest edges, at the vertex opposite the longest edge: the same vector in
	 * exact arithmetic at every vertex, the smallest rounding error in f32 (it scales with the two edges' lengths).
	 */
	const v3 e0 = V3Sub(p1, p0);
	const v3 e1 = V3Sub(p2, p1);
	const v3 e2 = V3Sub(p0, p2);
	const f32 l0 = V3Dot(e0, e0);
	const f32 l1 = V3Dot(e1, e1);
	const f32 l2 = V3Dot(e2, e2);
	v3 n;
	if (l1 <= l0 && l2 <= l0)
	{
		n = V3Cross(e2, V3Negate(e1));	/* p0p1 longest: (p0 - p2) x (p1 - p2) */
	}
	else if (l2 <= l1)
	{
		n = V3Cross(e0, V3Negate(e2));	/* p1p2 longest: (p1 - p0) x (p2 - p0) */
	}
	else
	{
		n = V3Cross(e1, V3Negate(e0));	/* p2p0 longest: (p2 - p1) x (p0 - p1) */
	}

	const f32 len_sq = V3Dot(n, n);
	ds_Assert(len_sq == len_sq);
	const u32 valid = (0.0f < len_sq && len_sq < F32_INFINITY);
	*dir = (valid) ? n : V3Zero();
	return valid;
}

static ds_ForceInline u32 TriCcwNormalTryCompute(v3 *normal, const v3 p0, const v3 p1, const v3 p2)
{
	v3 dir;
	if (!TriCcwNormalDirectionTryCompute(&dir, p0, p1, p2))
	{
		*normal = V3Zero();
		return 0;
	}

	*normal = V3Scale(dir, 1.0f / F32Sqrt(V3Dot(dir, dir)));
	return 1;
}

/****************************** dcel: inline definitions *******************************/

static ds_ForceInline struct dcel DcelEmpty(void)
{
	const struct dcel h = { 0 };
	return h;
}

static ds_ForceInline void DcelBboxCompute(struct dcel *h)
{
	h->bbox = BboxVertexSet(h->v, h->v_count);
}

static ds_ForceInline v3 DcelEdgeDirection(const struct dcel *h, const u32 ei)
{
	const struct dcelEdge *e = h->e + ei;
	return V3Sub(h->v[h->e[e->twin].origin], h->v[e->origin]);
}

static ds_ForceInline v3 DcelEdgeUnitDirection(const struct dcel *h, const u32 ei)
{
	const v3 dir = DcelEdgeDirection(h, ei);
	const f32 len_sq = V3Dot(dir, dir);
	ds_Assert(0.0f < len_sq && len_sq < F32_INFINITY);
	return V3Scale(dir, 1.0f / F32Sqrt(len_sq));
}

#ifdef __cplusplus
} 
#endif

#endif
