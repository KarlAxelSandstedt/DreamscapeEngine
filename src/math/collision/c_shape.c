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


/********************************** Collision Shape Mass Properties **********************************/

#define VOL	    0 
#define T_X 	1
#define T_Y 	2
#define T_Z 	3
#define T_XX	4
#define T_YY	5
#define T_ZZ	6
#define T_XY	7
#define T_YZ	8
#define T_ZX	9
	    
static u32 Comb(const u32 o, const u32 u)
{
	ds_Assert(u <= o);

	u32 v1 = 1;
	u32 v2 = 1;
	u32 rep = (u <= o-u) ? u : o-u;

	for (u32 i = 0; i < rep; ++i)
	{
		v1 *= (o-i);
		v2 *= (i+1);
	}

	ds_Assert(v1 % v2 == 0);

	return v1 / v2;
}

/* x^n by multiplication: one rounding per product, the same bits on every platform (F32Pow is the C library's) */
static f32 PowU(const f32 x, const u32 n)
{
	f32 r = 1.0f;
	for (u32 i = 0; i < n; ++i)
	{
		r *= x;
	}
	return r;
}

static f32 StaticsLineIntegrals(const v2 p0, const v2 p1, const v2 p2, const u32 p, const u32 q, const v3 int_scalars)
{
       ds_Assert(p <= 4 && q <= 4);

       f32 sum = 0.0f;
       for (u32 i = 0; i <= p; ++i)
       {
               for (u32 j = 0; j <= q; ++j)
               {
                       sum += int_scalars.x * Comb(p, i) * Comb(q, j) * PowU(p1.x, i) * PowU(p0.x, (p-i)) * PowU(p1.y, j) * PowU(p0.y, (q-j)) / Comb(p+q, i+j);
                       sum += int_scalars.y * Comb(p, i) * Comb(q, j) * PowU(p2.x, i) * PowU(p1.x, (p-i)) * PowU(p2.y, j) * PowU(p1.y, (q-j)) / Comb(p+q, i+j);
                       sum += int_scalars.z * Comb(p, i) * Comb(q, j) * PowU(p0.x, i) * PowU(p2.x, (p-i)) * PowU(p0.y, j) * PowU(p2.y, (q-j)) / Comb(p+q, i+j);
               }
       }

       return sum / (p+q+1);
}

/*
 *  alpha beta gamma CCW
 */ 
static void StaticsCalculateFaceIntegrals(f32 integrals[10], const struct c_Shape *shape, const u32 fi, const v3 origin)
{
	f32 P_1   = 0.0f;
	f32 P_a   = 0.0f;
	f32 P_aa  = 0.0f;
	f32 P_aaa = 0.0f;
	f32 P_b   = 0.0f;
	f32 P_bb  = 0.0f;
	f32 P_bbb = 0.0f;
	f32 P_ab  = 0.0f;
	f32 P_aab = 0.0f;
	f32 P_abb = 0.0f;

	const v3 *v = shape->hull.v;
	const struct dcelFace *f = shape->hull.f + fi;
	/*
	 * the face's plane n.x + d = 0, as stored (from all of its vertices: accurate where its first triangle is thin),
	 * with the vertices taken relative to origin: n.(x - origin) + (d + n.origin) = 0
	 */
	const v3 n = shape->hull.plane[fi].normal;
	const f32 d = -shape->hull.plane[fi].signed_distance + V3Dot(n, origin);

	u32 max_index = 0;
	if (n.buf[max_index]*n.buf[max_index] < n.y*n.y) { max_index = 1; }
	if (n.buf[max_index]*n.buf[max_index] < n.z*n.z) { max_index = 2; }

	/* maxized normal direction determines projected surface integral axes (we maximse the projected surface area) */
	
	const u32 a_i = (1+max_index) % 3;
	const u32 b_i = (2+max_index) % 3;
	const u32 y_i = max_index % 3;

	//Vec3Set(n, n[a_i], n[b_i], n[y_i]);

	const f32 n_sign = F32Sign(n.buf[y_i]);	/* the largest component of a unit normal: never a signed zero */

	const u32 tri_count = f->count - 2;
	for (u32 i = 0; i < tri_count; ++i)
	{
		const struct dcelEdge *e0 = shape->hull.e + f->first;
		const struct dcelEdge *e1 = shape->hull.e + f->first + 1 + i;
		const struct dcelEdge *e2 = shape->hull.e + f->first + 2 + i;

		const v2 p0 = V2(v[e0->origin].buf[a_i] - origin.buf[a_i], v[e0->origin].buf[b_i] - origin.buf[b_i]);
		const v2 p1 = V2(v[e1->origin].buf[a_i] - origin.buf[a_i], v[e1->origin].buf[b_i] - origin.buf[b_i]);
		const v2 p2 = V2(v[e2->origin].buf[a_i] - origin.buf[a_i], v[e2->origin].buf[b_i] - origin.buf[b_i]);
		
		const v3 delta_a = V3(p1.x - p0.x,
				      p2.x - p1.x,
				      p0.x - p2.x);
		
		const v3 delta_b = V3(p1.y - p0.y,
				      p2.y - p1.y,
				      p0.y - p2.y);

		/* simplify cross product of v1-v0, v2-v0 to get this */
		P_1   += ((p0.x + p1.x)*delta_b.x + (p1.x + p2.x)*delta_b.y + (p0.x + p2.x)*delta_b.z) / 2.0f;
		P_a   +=  StaticsLineIntegrals(p0, p1, p2, 2, 0, delta_b);
		P_aa  +=  StaticsLineIntegrals(p0, p1, p2, 3, 0, delta_b);
		P_aaa +=  StaticsLineIntegrals(p0, p1, p2, 4, 0, delta_b);
		P_b   += -StaticsLineIntegrals(p0, p1, p2, 0, 2, delta_a);
		P_bb  += -StaticsLineIntegrals(p0, p1, p2, 0, 3, delta_a);
		P_bbb += -StaticsLineIntegrals(p0, p1, p2, 0, 4, delta_a);
		P_ab  +=  StaticsLineIntegrals(p0, p1, p2, 2, 1, delta_b);
		P_aab +=  StaticsLineIntegrals(p0, p1, p2, 3, 1, delta_b);
		P_abb += -StaticsLineIntegrals(p0, p1, p2, 1, 3, delta_a);	/* int a b^2 dA = -1/3 oint a b^3 da (Green) */
	}

	P_1   *= n_sign;
	P_a   *= (n_sign / 2.0f); 
	P_aa  *= (n_sign / 3.0f); 
	P_aaa *= (n_sign / 4.0f); 
	P_b   *= (n_sign / 2.0f); 
	P_bb  *= (n_sign / 3.0f); 
	P_bbb *= (n_sign / 4.0f); 
	P_ab  *= (n_sign / 2.0f); 
	P_aab *= (n_sign / 3.0f); 
	P_abb *= (n_sign / 3.0f); 

	const f32 a_y_div = n_sign / n.buf[y_i];
	const f32 n_y_div = 1.0f / n.buf[y_i];

	/* surface integrals */
	const f32 S_a 	= a_y_div * P_a;
	const f32 S_aa 	= a_y_div * P_aa;
	const f32 S_aaa = a_y_div * P_aaa;
	const f32 S_aab = a_y_div * P_aab;
	const f32 S_b 	= a_y_div * P_b;
	const f32 S_bb 	= a_y_div * P_bb;
	const f32 S_bbb = a_y_div * P_bbb;
	const f32 S_bby = -a_y_div * n_y_div * (n.buf[a_i]*P_abb + n.buf[b_i]*P_bbb + d*P_bb);
	const f32 S_y 	= -a_y_div * n_y_div * (n.buf[a_i]*P_a + n.buf[b_i]*P_b + d*P_1);
	const f32 S_yy 	= a_y_div * n_y_div * n_y_div * (n.buf[a_i]*n.buf[a_i]*P_aa + 2.0f*n.buf[a_i]*n.buf[b_i]*P_ab + n.buf[b_i]*n.buf[b_i]*P_bb 
			+ 2.0f*d*n.buf[a_i]*P_a + 2.0f*d*n.buf[b_i]*P_b + d*d*P_1);	
	const f32 S_yyy = -a_y_div * n_y_div * n_y_div * n_y_div * (n.buf[a_i]*n.buf[a_i]*n.buf[a_i]*P_aaa + 3.0f*n.buf[a_i]*n.buf[a_i]*n.buf[b_i]*P_aab
			+ 3.0f*n.buf[a_i]*n.buf[b_i]*n.buf[b_i]*P_abb + n.buf[b_i]*n.buf[b_i]*n.buf[b_i]*P_bbb + 3.0f*d*n.buf[a_i]*n.buf[a_i]*P_aa 
			+ 6.0f*d*n.buf[a_i]*n.buf[b_i]*P_ab + 3.0f*d*n.buf[b_i]*n.buf[b_i]*P_bb + 3.0f*d*d*n.buf[a_i]*P_a
		       	+ 3.0f*d*d*n.buf[b_i]*P_b + d*d*d*P_1);
	const f32 S_yya = a_y_div * n_y_div * n_y_div * (n.buf[a_i]*n.buf[a_i]*P_aaa + 2.0f*n.buf[a_i]*n.buf[b_i]*P_aab + n.buf[b_i]*n.buf[b_i]*P_abb 
			+ 2.0f*d*n.buf[a_i]*P_aa + 2.0f*d*n.buf[b_i]*P_ab + d*d*P_a);	

	if (max_index == 2)
	{
		integrals[VOL] += S_a * n.x;
	}
	else if (max_index == 1)
	{
		integrals[VOL] += S_b * n.x;
	}
	else
	{
		integrals[VOL] += S_y * n.x;
	}

	integrals[T_X + a_i] += S_aa * n.buf[a_i] / 2.0f;
	integrals[T_X + b_i] += S_bb * n.buf[b_i] / 2.0f;
	integrals[T_X + y_i] += S_yy * n.buf[y_i] / 2.0f;

	integrals[T_XX + a_i] += S_aaa * n.buf[a_i] / 3.0f;
	integrals[T_XX + b_i] += S_bbb * n.buf[b_i] / 3.0f;
	integrals[T_XX + y_i] += S_yyy * n.buf[y_i] / 3.0f;

	integrals[T_XY + a_i] += S_aab * n.buf[a_i] / 2.0f;
	integrals[T_XY + b_i] += S_bby * n.buf[b_i] / 2.0f;
	integrals[T_XY + y_i] += S_yya * n.buf[y_i] / 2.0f;
}

/* the longest side of the shape's local bounding box (0 for a mesh: static only) */
static f32 c_ShapeExtent(const struct c_Shape *shape)
{
	if (shape->type == C_SHAPE_CONVEX_HULL)
	{
		v3 min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
		v3 max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
		for (u32 i = 0; i < shape->hull.v_count; ++i)
		{
			min = V3Min(min, shape->hull.v[i]);
			max = V3Max(max, shape->hull.v[i]);
		}
		const v3 side = V3Sub(max, min);
		return F32Max(F32Max(side.x, side.y), side.z);
	}
	else if (shape->type == C_SHAPE_SPHERE)
	{
		return 2.0f * shape->sphere.radius;
	}
	else if (shape->type == C_SHAPE_CAPSULE)
	{
		return 2.0f * (shape->capsule.half_height + shape->capsule.radius);
	}

	return 0.0f;
}

void c_ShapeUpdateMassProperties(struct c_Shape *shape)
{
	ds_Assert(shape->type != C_SHAPE_TRI_MESH);

	f32 I_xx = 0.0f;
	f32 I_yy = 0.0f;
	f32 I_zz = 0.0f;
	f32 I_xy = 0.0f;
	f32 I_xz = 0.0f;
	f32 I_yz = 0.0f;
	v3 com = V3Zero();

	if (shape->type == C_SHAPE_CONVEX_HULL)
	{
		/*
		 * integrate about the hull's box center: the tensor about the center of mass is the difference of the
		 * integrals and V com^2, which cancels badly for a hull far from its local origin
		 */
		const v3 origin = V3Scale(V3Add(shape->hull.bbox.min, shape->hull.bbox.max), 0.5f);
		f32 integrals[10] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f }; 
		for (u32 fi = 0; fi < shape->hull.f_count; ++fi)
		{
			StaticsCalculateFaceIntegrals(integrals, shape, fi, origin);
		}

		shape->volume = integrals[VOL];
		if (!(shape->volume > 0.0f))
		{
			Log(T_SYSTEM, S_ERROR, "convex hull without volume (%u faces, volume %g): mass properties of a unit sphere", shape->hull.f_count, shape->volume);
			shape->volume = 4.0f * F32_PI / 3.0f;
			shape->center_of_mass = V3Zero();
			shape->com_inscribed_sphere_radius = 1.0f;
			f32 bounding_sphere_radius = 0.0f;
			for (u32 vi = 0; vi < shape->hull.v_count; ++vi)
			{
				bounding_sphere_radius = F32Max(bounding_sphere_radius, V3Length(shape->hull.v[vi]));
			}
			shape->com_bounding_sphere_radius = bounding_sphere_radius;
			shape->inertia_tensor = M3Scale(M3Identity(), 2.0f * shape->volume / 5.0f);
			return;
		}

		/* center of mass */
		com = V3(integrals[T_X] / shape->volume,
			 integrals[T_Y] / shape->volume,
			 integrals[T_Z] / shape->volume);
		shape->center_of_mass = V3Add(com, origin);	/* the tensor below is about com either way */

		/* the center of mass is inside: its distance to the surface is its distance to the nearest face plane */
		f32 surface_distance = F32_INFINITY;
		for (u32 fi = 0; fi < shape->hull.f_count; ++fi)
		{
			surface_distance = F32Min(surface_distance, -PlanePointSignedDistance(shape->hull.plane + fi, shape->center_of_mass));
		}
		shape->com_inscribed_sphere_radius = surface_distance;

		f32 bounding_sphere_radius = 0.0f;
		for (u32 vi = 0; vi < shape->hull.v_count; ++vi)
		{
			bounding_sphere_radius = F32Max(bounding_sphere_radius, V3Length(V3Sub(shape->hull.v[vi], shape->center_of_mass)));
		}
		shape->com_bounding_sphere_radius = bounding_sphere_radius;

		I_xx = integrals[T_YY] + integrals[T_ZZ] - shape->volume*(com.y*com.y + com.z*com.z);
		I_yy = integrals[T_XX] + integrals[T_ZZ] - shape->volume*(com.x*com.x + com.z*com.z);
		I_zz = integrals[T_XX] + integrals[T_YY] - shape->volume*(com.x*com.x + com.y*com.y);
		I_xy = integrals[T_XY] - shape->volume*com.x*com.y;
		I_xz = integrals[T_ZX] - shape->volume*com.x*com.z;
		I_yz = integrals[T_YZ] - shape->volume*com.y*com.z;
		shape->inertia_tensor = M3(I_xx, -I_xy, -I_xz,
			       		 	 -I_xy,  I_yy, -I_yz,
						 -I_xz, -I_yz, I_zz);
	}
	else if (shape->type == C_SHAPE_SPHERE)
	{
		shape->center_of_mass = V3Zero();
		shape->com_inscribed_sphere_radius = shape->sphere.radius;
		shape->com_bounding_sphere_radius = shape->sphere.radius;
		const f32 r = shape->sphere.radius;
		const f32 rr = r*r;
		const f32 rrr = rr*r;
		shape->volume =  4.0f * F32_PI * rrr / 3.0f;
		I_xx = 2.0f * shape->volume * rr / 5.0f;
		I_yy = I_xx;
		I_zz = I_xx;
		I_xy = 0.0f;
		I_yz = 0.0f;
		I_xz = 0.0f;

		shape->inertia_tensor = M3(I_xx, -I_xy, -I_xz,
			       		 	 -I_xy,  I_yy, -I_yz,
						 -I_xz, -I_yz, I_zz);
	}
	else if (shape->type == C_SHAPE_CAPSULE)
	{
		shape->center_of_mass = V3Zero();
		shape->com_inscribed_sphere_radius = shape->capsule.radius;
		shape->com_bounding_sphere_radius = shape->capsule.half_height + shape->capsule.radius;
		const f32 r = shape->capsule.radius;
		const f32 h = shape->capsule.half_height;
		shape->volume = 4.0f * F32_PI * r*r*r / 3.0f + 2.0f * h * F32_PI * r*r;

		/*
		 * cylinder of mass m_c = 2 pi r^2 h about its center, and two hemispheres of mass m_h = 2/3 pi r^3 each,
		 * centroid 3r/8 beyond the cylinder's end (parallel axis from the sphere center: 2/5 m_h r^2 + m_h (3hr/4 + h^2))
		 */
		const f32 m_c = 2.0f * F32_PI * r*r * h;
		const f32 m_h = 2.0f * F32_PI * r*r*r / 3.0f;
		const f32 I_xx_up = m_c * (r*r / 4.0f + h*h / 3.0f) + 2.0f * m_h * (2.0f * r*r / 5.0f + h*h + 3.0f * h*r / 4.0f);
		const f32 I_zz_up = I_xx_up;
		const f32 I_yy_up = m_c * r*r / 2.0f + 2.0f * m_h * 2.0f * r*r / 5.0f;

		const f32 I_xy_up = 0;
		const f32 I_yz_up = 0;
		const f32 I_xz_up = 0;

		/* Derive */
		shape->inertia_tensor = M3(I_xx_up, -I_xy_up, -I_xz_up,
			       		 	 -I_xy_up,  I_yy_up, -I_yz_up,
						 -I_xz_up, -I_yz_up,  I_zz_up);
	}
}

struct aabb c_ShapeBbox(const struct c_Shape *shape, const ds_Transform *transform)
{
	v3 min = V3(F32_INFINITY, F32_INFINITY, F32_INFINITY);
	v3 max = V3(-F32_INFINITY, -F32_INFINITY, -F32_INFINITY);
	const m3 rot = M3QUnit(transform->rotation);

	if (shape->type == C_SHAPE_CONVEX_HULL)
	{
		const struct aabb bbox = BboxRotate(shape->hull.bbox, rot);
		min = bbox.min;
		max = bbox.max;
	}
	else if (shape->type == C_SHAPE_SPHERE)
	{
		const f32 r = shape->sphere.radius;
		min = V3(-r, -r, -r);
		max = V3(r, r, r);
	}
	else if (shape->type == C_SHAPE_CAPSULE)
	{
		const v3 v = M3V3Mul(rot, V3(0.0f, shape->capsule.half_height, 0.0f));
		max = V3AddConstant(V3Abs(v), shape->capsule.radius);
		min = V3Negate(max);
	}
	else if (shape->type == C_SHAPE_TRI_MESH)
	{
		const struct BVHOldNode *node = shape->mesh.bvh.pool.buf;
		const struct aabb bbox = BboxRotate(node[shape->mesh.bvh.bt.root].bbox, rot);
		min = bbox.min;
		max = bbox.max;
	}

	const struct aabb bbox = { .min = V3Add(min, transform->position), .max = V3Add(max, transform->position) };
	return bbox;
}

/* free what the slot owns: its block and the renderer's mesh (ds_Free takes NULL) */
static void c_ShapeSlotFree(const struct c_Shape *shape)
{
    ds_Free(shape->mem);
    ds_Free(shape->render_mesh);
    ds_Free(shape->render_bvh);
}

void c_ShapeDBAlloc(struct arena *mem, struct c_ShapeDB *db, const u32 length, const u32 growable)
{
    ds_SDBAlloc(mem, db->sdb, length, growable);
    struct c_Shape *stub = db->sdb.pool.buf + SDB_STUB;
    stub->mem = NULL;
    stub->render_mesh = NULL;
    stub->render_bvh = NULL;
    stub->type = C_SHAPE_CONVEX_HULL;
    stub->hull = DcelBoxStub();
    stub->max_bounding_box_side_length = c_ShapeExtent(stub);
    c_ShapeUpdateMassProperties(stub);
}

void c_ShapeDBDealloc(struct c_ShapeDB *db)
{
    for (u32 i = 0; i < db->sdb.pool.count_max; ++i)
    {
        const struct c_Shape *shape = db->sdb.pool.buf + i;
        if (ds_PoolSlotAllocated(shape))
        {
            c_ShapeSlotFree(shape);
        }
    }
    ds_SDBDealloc(db->sdb);
}

static struct slot c_ShapeDBStubSlot(const struct c_ShapeDB *db)
{
    return (struct slot) { .address = db->sdb.pool.buf + SDB_STUB, .index = SDB_STUB };
}

/* the bytes a size-byte piece adds at offset: the arena pads to its alignment before a push, never after */
static u64 c_ShapeBlockOffset(const u64 offset, const u64 size)
{
    ds_Assert(size);
    return PowerOfTwoMultipleCeil(offset, DEFAULT_MEMORY_ALIGNMENT) - offset + size;
}

/* exact bytes of the slot's block: the id, the geometry arrays and a mesh's BVH pool, in c_ShapeCopy's order */
static u64 c_ShapeBlockSizeRequired(const utf8 id, const struct c_Shape *src)
{
    u64 size = 0;
    size += c_ShapeBlockOffset(size, id.size);
    switch (src->type)
    {
        case C_SHAPE_CONVEX_HULL:
        {
            const struct dcel *h = &src->hull;
            size += c_ShapeBlockOffset(size, h->f_count*sizeof(struct dcelFace));
            size += c_ShapeBlockOffset(size, h->e_count*sizeof(struct dcelEdge));
            size += c_ShapeBlockOffset(size, h->v_count*sizeof(v3));
            size += c_ShapeBlockOffset(size, h->f_count*sizeof(struct plane));
        } break;

        case C_SHAPE_TRI_MESH:
        {
            const struct mesh *mesh = &src->mesh;
            size += c_ShapeBlockOffset(size, mesh->v_count*sizeof(v3));
            size += c_ShapeBlockOffset(size, mesh->tri_count*sizeof(v3u32));
            size += c_ShapeBlockOffset(size, mesh->tri_count*sizeof(u32));
            size += PowerOfTwoMultipleCeil(size, DS_CACHE_LINE) - size + ((u64) mesh->bvh.pool.length + 1)*sizeof(struct BVHOldNode);
        } break;

        default: break;
    }
    return size;
}

static void c_ShapeCopy(struct arena *block, struct c_Shape *shape, const struct c_Shape *src)
{
    shape->type = src->type;
    switch (src->type)
    {
        case C_SHAPE_SPHERE:    { shape->sphere = src->sphere; } break;
        case C_SHAPE_CAPSULE:   { shape->capsule = src->capsule; } break;

        case C_SHAPE_CONVEX_HULL:
        {
            const struct dcel *s = &src->hull;
            shape->hull = *s;
            shape->hull.f = ArenaPushMemcpy(block, s->f, s->f_count*sizeof(struct dcelFace));
            shape->hull.e = ArenaPushMemcpy(block, s->e, s->e_count*sizeof(struct dcelEdge));
            shape->hull.v = ArenaPushMemcpy(block, s->v, s->v_count*sizeof(v3));
            shape->hull.plane = ArenaPushMemcpy(block, s->plane, s->f_count*sizeof(struct plane));
        } break;

        case C_SHAPE_TRI_MESH:
        {
            /* a built BVH has no holes: slot i of the copy is slot i of the source (unused slots are poisoned) */
            const struct mesh *s = &src->mesh;
            ds_Assert(s->bvh.pool.count == s->bvh.pool.count_max);

            shape->mesh = *s;
            shape->mesh.v = ArenaPushMemcpy(block, s->v, s->v_count*sizeof(v3));
            shape->mesh.tri = ArenaPushMemcpy(block, s->tri, s->tri_count*sizeof(v3u32));
            shape->mesh.leaf_tri = ArenaPushMemcpy(block, s->leaf_tri, s->tri_count*sizeof(u32));
            ds_PoolAlloc(block, shape->mesh.bvh.pool, s->bvh.pool.length, NOT_GROWABLE);
            for (u32 i = 0; i < s->bvh.pool.count_max; ++i)
            {
                const struct slot node = ds_PoolAdd(shape->mesh.bvh.pool);
                ds_Assert(node.index == i);
                memcpy(node.address, s->bvh.pool.buf + i, sizeof(struct BVHOldNode));
            }
        } break;

        default: { ds_Assert(0); } break;
    }
}

/* 1 if the shape is storable; 0 with a warning for a convex shape without volume or a mesh without its memory */
static u32 c_ShapeValidate(const utf8 id, const struct c_Shape *src)
{
    const char *err_str = NULL;
    switch (src->type)
    {
        case C_SHAPE_SPHERE:
        {
            if (!(src->sphere.radius > 0.0f)) { err_str = "sphere radius not positive"; }
        } break;

        case C_SHAPE_CAPSULE:
        {
            if (!(src->capsule.radius > 0.0f)) { err_str = "capsule radius not positive"; }
            else if (!(src->capsule.half_height >= 0.0f)) { err_str = "capsule half height negative"; }
        } break;

        case C_SHAPE_CONVEX_HULL:
        {
            const struct dcel *h = &src->hull;
            if (h->v_count < 4 || h->f_count < 4 || h->e_count < 12) { err_str = "hull with fewer vertices, faces or half edges than a tetrahedron"; }
            else if (!h->v || !h->f || !h->e || !h->plane) { err_str = "hull without its arrays"; }
        } break;

        case C_SHAPE_TRI_MESH:
        {
            const struct mesh *m = &src->mesh;
            if (!m->tri_count) { err_str = "mesh without triangles"; }
            else if (!m->v || !m->tri || !m->leaf_tri || !m->bvh.pool.buf) { err_str = "mesh without its arrays"; }
        } break;

        default: { err_str = "unknown shape type"; } break;
    }

    if (err_str)
    {
        Log(T_PHYSICS, S_WARNING, "shape database: \"%k\" rejected, %s, the stub is returned", &id, err_str);
    }
    return err_str == NULL;
}

struct slot c_ShapeDBAdd(struct c_ShapeDB *db, const utf8 id, const struct c_Shape *src)
{
    if (!id.len)
    {
        LogString(T_PHYSICS, S_WARNING, "shape database: empty id, the stub is returned");
        return c_ShapeDBStubSlot(db);
    }

    if (id.size > C_SHAPE_ID_SIZE)
    {
        Log(T_PHYSICS, S_WARNING, "shape database: id longer than %u bytes, the stub is returned", C_SHAPE_ID_SIZE);
        return c_ShapeDBStubSlot(db);
    }

    if (ds_SDBLookup(db->sdb, id).index != SDB_STUB)
    {
        Log(T_PHYSICS, S_WARNING, "shape database: \"%k\" exists, the stub is returned", &id);
        return c_ShapeDBStubSlot(db);
    }

    if (!c_ShapeValidate(id, src))
    {
        return c_ShapeDBStubSlot(db);
    }

    /* the block, carved by a heap arena; only its base is kept */
    struct arena block = ArenaAlloc(NULL, c_ShapeBlockSizeRequired(id, src));
    void *base = block.stack_ptr;
    if (!base)
    {
        Log(T_PHYSICS, S_WARNING, "shape database: out of memory, \"%k\" not added, the stub is returned", &id);
        return c_ShapeDBStubSlot(db);
    }

    const struct slot slot = ds_SDBAddAlias(db->sdb, Utf8Copy(&block, id));
    if (slot.index == U32_MAX)
    {
        ds_Free(base);
        Log(T_PHYSICS, S_WARNING, "shape database: full, \"%k\" not added, the stub is returned", &id);
        return c_ShapeDBStubSlot(db);
    }

    struct c_Shape *shape = slot.address;
    shape->mem = base;
    shape->render_mesh = NULL;
    shape->render_bvh = NULL;
    c_ShapeCopy(&block, shape, src);
    ds_Assert(block.mem_left == 0);
    shape->max_bounding_box_side_length = c_ShapeExtent(shape);
    if (src->type != C_SHAPE_TRI_MESH)
    {
        c_ShapeUpdateMassProperties(shape);
    }
    return slot;
}

u32 c_ShapeDBRemove(struct c_ShapeDB *db, const utf8 id)
{
    const struct slot slot = ds_SDBLookup(db->sdb, id);
    const struct c_Shape copy = *(const struct c_Shape *) slot.address;
    if (slot.index == SDB_STUB || !ds_SDBRemove(db->sdb, id))
    {
        return 0;
    }
    c_ShapeSlotFree(&copy);
    return 1;
}

void c_ShapeDBForceRemove(struct c_ShapeDB *db, const utf8 id)
{
    const struct slot slot = ds_SDBLookup(db->sdb, id);
    if (slot.index != SDB_STUB)
    {
        const struct c_Shape copy = *(const struct c_Shape *) slot.address;
        ds_SDBForceRemove(db->sdb, id);
        c_ShapeSlotFree(&copy);
    }
}

struct slot c_ShapeDBLookup(const struct c_ShapeDB *db, const utf8 id)
{
    return ds_SDBLookup(db->sdb, id);
}

struct slot c_ShapeDBReference(struct c_ShapeDB *db, const utf8 id)
{
    return ds_SDBReference(db->sdb, id);
}

void c_ShapeDBDereference(struct c_ShapeDB *db, const u32 handle)
{
    ds_SDBDereference(db->sdb, handle);
}
