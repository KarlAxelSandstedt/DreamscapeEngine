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

#include "r_local.h"
#include "ds_collision.h"


static f32 stub_vertices[] =
{
		 0.5f, -0.5f, -0.5f, 0.0f, 0.0f, -1.0f, 
		-0.5f, -0.5f, -0.5f, 0.0f, 0.0f, -1.0f,
		-0.5f,  0.5f, -0.5f, 0.0f, 0.0f, -1.0f,
		 0.5f,  0.5f, -0.5f, 0.0f, 0.0f, -1.0f,
		-0.5f, -0.5f,  0.5f, 0.0f, 0.0f,  1.0f,
		 0.5f, -0.5f,  0.5f, 0.0f, 0.0f,  1.0f,
		 0.5f,  0.5f,  0.5f, 0.0f, 0.0f,  1.0f,
		-0.5f,  0.5f,  0.5f, 0.0f, 0.0f,  1.0f,

		 0.5f, -0.5f, -0.5f, 0.0f, -1.0f, 0.0f, 
		-0.5f, -0.5f, -0.5f, 0.0f, -1.0f, 0.0f,
		-0.5f,  0.5f, -0.5f, 0.0f,  1.0f, 0.0f,
		 0.5f,  0.5f, -0.5f, 0.0f,  1.0f, 0.0f,
		-0.5f, -0.5f,  0.5f, 0.0f, -1.0f, 0.0f,
		 0.5f, -0.5f,  0.5f, 0.0f, -1.0f, 0.0f,
		 0.5f,  0.5f,  0.5f, 0.0f,  1.0f, 0.0f,
		-0.5f,  0.5f,  0.5f, 0.0f,  1.0f, 0.0f,

		 0.5f, -0.5f, -0.5f,  1.0f, 0.0f, 0.0f, 
		-0.5f, -0.5f, -0.5f, -1.0f, 0.0f, 0.0f,
		-0.5f,  0.5f, -0.5f, -1.0f, 0.0f, 0.0f,
		 0.5f,  0.5f, -0.5f,  1.0f, 0.0f, 0.0f,
		-0.5f, -0.5f,  0.5f, -1.0f, 0.0f, 0.0f,
		 0.5f, -0.5f,  0.5f,  1.0f, 0.0f, 0.0f,
		 0.5f,  0.5f,  0.5f,  1.0f, 0.0f, 0.0f,
		-0.5f,  0.5f,  0.5f, -1.0f, 0.0f, 0.0f,
};

static u32 stub_indices[] = 
{
	0, 1, 2, 0, 2, 3,
	6, 7, 4, 6, 4, 5,
	8 + 3, 8 + 2, 8 + 7, 8 + 3, 8 + 7, 8 + 6,
	8 + 5, 8 + 4, 8 + 1, 8 + 5, 8 + 1, 8 + 0,
	16 + 5, 16 + 0, 16 + 3, 16 + 5, 16 + 3, 16 + 6,
	16 + 1, 16 + 4, 16 + 7, 16 + 1, 16 + 7, 16 + 2,
};

/* the 12 edges of the unit box as lines, position and magenta color per vertex (L_COLOR layout) */
static f32 stub_color_vertices[] =
{
	 -0.5f,  -0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,  -0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,  -0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,   0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,  -0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,  -0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,  -0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,   0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,  -0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,  -0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,   0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,   0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,   0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,   0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	 -0.5f,   0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,   0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,  -0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,  -0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,  -0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,   0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,  -0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,   0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,   0.5f,  -0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
	  0.5f,   0.5f,   0.5f,  1.0f, 0.0f, 1.0f, 1.0f,
};

void r_MeshStubColorBox(struct r_Mesh *mesh)
{
	mesh->index_count = 0;
	mesh->index_data = NULL;
	mesh->index_max_used = 0;
	mesh->vertex_count = sizeof(stub_color_vertices) / (7*sizeof(f32));
	mesh->vertex_data = stub_color_vertices;
	mesh->local_stride = 7*sizeof(f32);
}

void r_MeshStubBox(struct r_Mesh *mesh_stub)
{
	mesh_stub->index_max_used = 16 + 7;
	mesh_stub->index_count = sizeof(stub_indices) / sizeof(stub_indices[0]); 
	mesh_stub->index_data = stub_indices;
	mesh_stub->vertex_count = sizeof(stub_vertices) / (6*sizeof(f32));	/* position and normal per vertex */
	mesh_stub->vertex_data = stub_vertices;
	mesh_stub->local_stride = 6*sizeof(f32);
}

static void r_InternalMeshSphere(u32 *b_i, u8 *vertex_data, u32 *index_data, const f32 radius, const v3 translation, const u32 refinement)
{
	const u32 points_per_strip = 2 * refinement;
	const u32 num_strips = refinement;
	const f32 inc_angle = F32_PI / refinement;

	v3 vertex = V3Add(V3(0.0f, radius, 0.0f), translation);
	v3 n = V3(0.0f, 1.0f, 0.0f);

	u64 offset = 0;
	const u64 p_offset = 0;
	/* const u64 c_offset = sizeof(v3); */
	const u64 n_offset = sizeof(v3) /* + sizeof(v4)*/;

	memcpy(vertex_data + offset + p_offset, &vertex, sizeof(v3));
	/* memcpy(vertex_data + offset + c_offset, &color, sizeof(v4)); */
	memcpy(vertex_data + offset + n_offset, &n, sizeof(v3));
	offset += sizeof(v3) /* + sizeof(v4) */ + sizeof(v3);

	for (u32 i = 1; i < num_strips; ++i)
	{
		const f32 k = inc_angle * i;
		for (u32 j = 0; j < points_per_strip; ++j)
		{
			const f32 t = inc_angle * j;
			vertex = V3Scale(V3Normalize(V3(F32Cos(t), 0.0f, -F32Sin(t))), F32Sin(k));
			vertex.y = F32Cos(k);
			n = V3Normalize(vertex);
			vertex = V3Add(V3Scale(vertex, radius), translation);

			memcpy(vertex_data + offset + p_offset, &vertex, sizeof(v3));
			//memcpy(vertex_data + offset + c_offset, &color, sizeof(v4));
			memcpy(vertex_data + offset + n_offset, &n, sizeof(v3));
			offset += sizeof(v3) /*+ sizeof(v4)*/ + sizeof(v3);
		}
	}

	vertex = V3Add(V3(0.0f, -radius, 0.0f), translation);
	n = V3(0.0f, -1.0f, 0.0f);
	memcpy(vertex_data + offset + p_offset, &vertex, sizeof(v3));
	//memcpy(vertex_data + offset + c_offset, &color, sizeof(v4));
	memcpy(vertex_data + offset + n_offset, &n, sizeof(v3));
	offset += sizeof(v3) /*+ sizeof(v4) */ + sizeof(v3);

	*b_i = 0;	
	u32 k = 0;

	for (u32 i = 0; i < points_per_strip; ++i)
	{
		index_data[k++] = *b_i + 1 + ((i + 1) % points_per_strip);
		index_data[k++] = *b_i;
		index_data[k++] = *b_i + i + 1;
	}

	*b_i += 1;
	for (u32 i = 1; i < (num_strips-1); ++i)
	{
		*b_i += points_per_strip;
		for (u32 j = 0; j < points_per_strip; ++j)
		{
			index_data[k++] = *b_i + ((j + 1) % points_per_strip);
			index_data[k++] = *b_i + j - points_per_strip;
			index_data[k++] = *b_i + j;
			index_data[k++] = *b_i + ((j + 1) % points_per_strip);
			index_data[k++] = *b_i + ((j + 1) % points_per_strip) - points_per_strip;
			index_data[k++] = *b_i + j - points_per_strip;
		}
	}

	for (u32 i = 0; i < points_per_strip; ++i)
	{
		index_data[k++] = *b_i + points_per_strip;
		index_data[k++] = *b_i + ((i + 1) % points_per_strip);
		index_data[k++] = *b_i + i;
	}

	*b_i += points_per_strip;
}

/* const_circle_points - number of vertices on single circle of sphere */
void r_MeshSphere(struct arena *mem, struct r_Mesh *mesh, const f32 radius, const u32 refinement)
{
	ds_Assert(refinement >= 3);

	const u32 points_per_strip = 2 * refinement;
	const u32 num_strips = refinement;
	const f32 inc_angle = F32_PI / refinement;

	const u32 vertex_count = 2 + (num_strips - 1) * points_per_strip;
	const u64 vertex_size = sizeof(v3) + /*sizeof(v4) */+ sizeof(v3);
	u8 *vertex_data = ArenaPush(mem, vertex_count * vertex_size);

	const u32 index_count = 2 * 3 * points_per_strip + (num_strips-1-1) * points_per_strip * 6;
	u32 *index_data = ArenaPush(mem, index_count * sizeof(u32));

	u32 max_used = 0;
	const v3 translation = V3Zero();
	r_InternalMeshSphere(&max_used, vertex_data, index_data, radius, translation, refinement);

	mesh->index_max_used = max_used;
	mesh->index_count = index_count;
	mesh->index_data = index_data;
	mesh->vertex_count = vertex_count;
	mesh->vertex_data = (void *) vertex_data;
	mesh->local_stride = vertex_size;
}

void r_MeshCapsule(struct arena *mem, struct r_Mesh *mesh, const f32 half_height, const f32 radius, const u32 refinement)
{
	ds_Assert(refinement >= 2);
	ds_Assert(half_height > 0.0f && radius > 0.0f);

	/*
	 * r_MeshSphere's rings split at the equator: the upper hemisphere moved up by half_height, the lower one down, and
	 * the cylinder between the two equator rings. Rings run from the top pole down (refinement per hemisphere, the
	 * last upper and the first lower one on the equator); the normals are the sphere's, radial on the cylinder.
	 */
	const u32 points_per_ring = 2 * refinement;
	const u32 ring_count = 2 * refinement;
	const f32 polar_step = F32_PI / (2.0f * refinement);
	const f32 azimuth_step = F32_PI / refinement;

	const u32 vertex_count = 2 + ring_count * points_per_ring;
	const u64 vertex_size = sizeof(v3) + sizeof(v3);
	u8 *vertex_data = ArenaPush(mem, vertex_count * vertex_size);

	const u32 index_count = 2 * 3 * points_per_ring + (ring_count - 1) * points_per_ring * 6;
	u32 *index_data = ArenaPush(mem, index_count * sizeof(u32));

	u64 offset = 0;
	v3 vertex = V3(0.0f, half_height + radius, 0.0f);
	v3 n = V3(0.0f, 1.0f, 0.0f);
	memcpy(vertex_data + offset, &vertex, sizeof(v3));
	memcpy(vertex_data + offset + sizeof(v3), &n, sizeof(v3));
	offset += vertex_size;

	for (u32 i = 0; i < ring_count; ++i)
	{
		const u32 upper = (i < refinement);
		const f32 polar = polar_step * ((upper) ? i + 1 : i);
		const f32 y = (upper) ? half_height : -half_height;
		for (u32 j = 0; j < points_per_ring; ++j)
		{
			const f32 t = azimuth_step * j;
			n = V3(F32Sin(polar) * F32Cos(t), F32Cos(polar), -F32Sin(polar) * F32Sin(t));
			vertex = V3Add(V3Scale(n, radius), V3(0.0f, y, 0.0f));
			memcpy(vertex_data + offset, &vertex, sizeof(v3));
			memcpy(vertex_data + offset + sizeof(v3), &n, sizeof(v3));
			offset += vertex_size;
		}
	}

	vertex = V3(0.0f, -half_height - radius, 0.0f);
	n = V3(0.0f, -1.0f, 0.0f);
	memcpy(vertex_data + offset, &vertex, sizeof(v3));
	memcpy(vertex_data + offset + sizeof(v3), &n, sizeof(v3));

	/* r_InternalMeshSphere's triangles: the top fan, a band of quads between consecutive rings, the bottom fan */
	u32 k = 0;
	for (u32 i = 0; i < points_per_ring; ++i)
	{
		index_data[k++] = 1 + ((i + 1) % points_per_ring);
		index_data[k++] = 0;
		index_data[k++] = 1 + i;
	}

	u32 ring = 1;
	for (u32 i = 1; i < ring_count; ++i)
	{
		ring += points_per_ring;
		for (u32 j = 0; j < points_per_ring; ++j)
		{
			index_data[k++] = ring + ((j + 1) % points_per_ring);
			index_data[k++] = ring + j - points_per_ring;
			index_data[k++] = ring + j;
			index_data[k++] = ring + ((j + 1) % points_per_ring);
			index_data[k++] = ring + ((j + 1) % points_per_ring) - points_per_ring;
			index_data[k++] = ring + j - points_per_ring;
		}
	}

	for (u32 i = 0; i < points_per_ring; ++i)
	{
		index_data[k++] = ring + points_per_ring;
		index_data[k++] = ring + ((i + 1) % points_per_ring);
		index_data[k++] = ring + i;
	}
	ds_Assert(k == index_count);

	mesh->index_max_used = vertex_count - 1;
	mesh->index_count = index_count;
	mesh->index_data = index_data;
	mesh->vertex_count = vertex_count;
	mesh->vertex_data = (void *) vertex_data;
	mesh->local_stride = vertex_size;
}

void r_MeshHull(struct arena *mem, struct r_Mesh *mesh, const struct dcel *hull)
{
	mesh->vertex_data = mem->stack_ptr;
	mesh->vertex_count = 0;
	mesh->local_stride = sizeof(v3) + sizeof(v3);

	for (u32 fi = 0; fi < hull->f_count; ++fi)
	{
		const struct dcelFace *f = hull->f + fi;
		const struct dcelEdge *e0 = hull->e + f->first;
		const struct dcelEdge *e1 = hull->e + f->first + 1;
		const struct dcelEdge *e2 = hull->e + f->first + 2;
		const v3 normal = hull->plane[fi].normal;

		const v3 p0 = hull->v[e0->origin]; 
		const v3 p1 = hull->v[e1->origin];
		v3 p2 = hull->v[e2->origin];

		ArenaPushPackedMemcpy(mem, &p0, sizeof(v3));
		//ArenaPushPackedMemcpy(mem, &color, sizeof(v4));
		ArenaPushPackedMemcpy(mem, &normal, sizeof(v3));
		ArenaPushPackedMemcpy(mem, &p1, sizeof(v3));
		//ArenaPushPackedMemcpy(mem, &color, sizeof(v4));
		ArenaPushPackedMemcpy(mem, &normal, sizeof(v3));
		ArenaPushPackedMemcpy(mem, &p2, sizeof(v3));
		//ArenaPushPackedMemcpy(mem, &color, sizeof(v4));
		ArenaPushPackedMemcpy(mem, &normal, sizeof(v3));
		mesh->vertex_count += 3;

		const u32 tri_count = f->count - 2;
		for (u32 ti = 1; ti < tri_count; ++ti)
		{
			mesh->vertex_count += 1;
			e2 = hull->e + f->first + ti + 2;
                	p2 = hull->v[e2->origin];

			ArenaPushPackedMemcpy(mem, &p2, sizeof(v3));
			//ArenaPushPackedMemcpy(mem, &color, sizeof(v4));
			ArenaPushPackedMemcpy(mem, &normal, sizeof(v3));
		}
	}

	mesh->index_data = (u32 *) mem->stack_ptr;
	mesh->index_count = 0;
	u32 m_i = 0;
	for (u32 fi = 0; fi < hull->f_count; ++fi)
	{
		u32 indices[3] = { m_i + 0, m_i + 1, m_i + 2 };
		u32 offset = 3;
		ArenaPushPackedMemcpy(mem, indices, sizeof(indices));
		mesh->index_count += 3;

		const struct dcelFace *f = hull->f + fi;
		const u32 tri_count = f->count - 2;
		for (u32 ti = 1; ti < tri_count; ++ti)
		{
			indices[0] = m_i;
			indices[1] = m_i + ti + 1;
			indices[2] = m_i + ti + 2;

			ArenaPushPackedMemcpy(mem, indices, sizeof(indices));
			offset += 1;
			mesh->index_count += 3;
		}

		ds_Assert((u64) m_i + offset <= U32_MAX);
		m_i += offset;
	}

	mesh->index_max_used = m_i - 1;
}

void r_MeshTriMesh(struct arena *mem, struct r_Mesh *mesh, const struct mesh *tri_mesh)
{
	mesh->vertex_count = 3*tri_mesh->tri_count;
	mesh->vertex_data = mem->stack_ptr;
	mesh->index_count = 0;
	mesh->index_data = NULL;
	mesh->local_stride = sizeof(v3) /* + sizeof(v4) */ + sizeof(v3);

	for (u32 t = 0; t < tri_mesh->tri_count; ++t)
	{
		/* a degenerate triangle gets the zero normal (drawn unlit) */
		v3 normal;
		TriCcwNormalTryCompute(&normal, tri_mesh->v[tri_mesh->tri[t].buf[0]], tri_mesh->v[tri_mesh->tri[t].buf[1]], tri_mesh->v[tri_mesh->tri[t].buf[2]]);

		ArenaPushPackedMemcpy(mem, &tri_mesh->v[tri_mesh->tri[t].buf[0]], sizeof(v3));
		//ArenaPushPackedMemcpy(mem, &color, sizeof(v4));
		ArenaPushPackedMemcpy(mem, &normal, sizeof(v3));
		ArenaPushPackedMemcpy(mem, &tri_mesh->v[tri_mesh->tri[t].buf[1]], sizeof(v3));
		//ArenaPushPackedMemcpy(mem, &color, sizeof(v4));
		ArenaPushPackedMemcpy(mem, &normal, sizeof(v3));
		ArenaPushPackedMemcpy(mem, &tri_mesh->v[tri_mesh->tri[t].buf[2]], sizeof(v3));
		//ArenaPushPackedMemcpy(mem, &color, sizeof(v4));
		ArenaPushPackedMemcpy(mem, &normal, sizeof(v3));
	}

	mesh->index_max_used = 0;
	//mesh->index_max_used = mesh->index_count-1;
}

struct r_Mesh *r_MeshShape(struct c_Shape *shape, const u32 refinement)
{
	if (shape->render_mesh)
	{
		return shape->render_mesh;
	}

	struct arena *tmp = ArenaPushScratch();
	struct r_Mesh built = { .id = Utf8Empty() };
	switch (shape->type)
	{
		case C_SHAPE_SPHERE:        { r_MeshSphere(tmp, &built, shape->sphere.radius, refinement); } break;
		case C_SHAPE_CAPSULE:       { r_MeshCapsule(tmp, &built, shape->capsule.half_height, shape->capsule.radius, refinement); } break;
		case C_SHAPE_CONVEX_HULL:   { r_MeshHull(tmp, &built, &shape->hull); } break;
		case C_SHAPE_TRI_MESH:      { r_MeshTriMesh(tmp, &built, &shape->mesh); } break;
		default:                    { ds_Assert(0); } break;
	}

	/* one block: the mesh, its vertex data, its index data */
	const u64 vertex_bytes = (u64) built.vertex_count * built.local_stride;
	const u64 index_bytes = (u64) built.index_count * sizeof(u32);
	const u64 mesh_offset = 0;
	const u64 vertex_offset = sizeof(struct r_Mesh);
	const u64 index_offset = vertex_offset + PowerOfTwoMultipleCeil(vertex_bytes, 8);
	u8 *block = ds_Alloc(index_offset + index_bytes, DEFAULT_MEMORY_ALIGNMENT);
	if (block)
	{
		struct r_Mesh *mesh = (struct r_Mesh *) (block + mesh_offset);
		*mesh = built;
		mesh->vertex_data = block + vertex_offset;
		mesh->index_data = (index_bytes) ? (u32 *) (block + index_offset) : NULL;
		memcpy(mesh->vertex_data, built.vertex_data, vertex_bytes);
		memcpy(block + index_offset, built.index_data, index_bytes);
		shape->render_mesh = mesh;
	}
	else
	{
		Log(T_RENDERER, S_ERROR, "shape %k: no memory for its render mesh (%lu B)", &shape->id, index_offset + index_bytes);
	}
	ArenaPopScratch();
	return shape->render_mesh;
}

struct r_Mesh *r_MeshShapeBvh(struct c_Shape *shape)
{
	if (shape->render_bvh || shape->type != C_SHAPE_TRI_MESH)
	{
		return shape->render_bvh;
	}

	const struct BVH *bvh = &shape->mesh.bvh;
	if (!bvh->leaf.count)
	{
		return NULL;
	}

	/* the root's box and a box per used slot; a node other than the root holds two children or more: at most 2*leaf.count + 1 boxes */
	const u32 box_max = 2*bvh->leaf.count + 1;

	/* one block: the mesh, 8 corners per box (position, zero normal), 12 edges per box as index pairs */
	const u64 vertex_bytes = (u64) box_max * 8 * L_PROXY3D_STRIDE;
	const u64 index_bytes = (u64) box_max * 24 * sizeof(u32);
	const u64 vertex_offset = sizeof(struct r_Mesh);
	const u64 index_offset = vertex_offset + PowerOfTwoMultipleCeil(vertex_bytes, 8);
	u8 *block = ds_Alloc(index_offset + index_bytes, DEFAULT_MEMORY_ALIGNMENT);
	if (!block)
	{
		Log(T_RENDERER, S_ERROR, "shape %k: no memory for its BVH lines (%lu B)", &shape->id, index_offset + index_bytes);
		return NULL;
	}

	struct r_Mesh *mesh = (struct r_Mesh *) block;
	*mesh = (struct r_Mesh) { .id = Utf8Empty(), .local_stride = L_PROXY3D_STRIDE };
	mesh->vertex_data = block + vertex_offset;
	mesh->index_data = (u32 *) (block + index_offset);

	const v3 zero = V3Zero();
	const struct BVHNode *nodes = bvh->node.buf;
	u8 *vertex = mesh->vertex_data;
	u32 *index = mesh->index_data;
	u32 base = 0;

	const struct aabb root_box = AABBWideUnion(&nodes[BVH_ROOT].box);
	for (u32 c = 0; c < 8; ++c)
	{
		const v3 corner = V3((c & 1) ? root_box.max.x : root_box.min.x,
		                     (c & 2) ? root_box.max.y : root_box.min.y,
		                     (c & 4) ? root_box.max.z : root_box.min.z);
		memcpy(vertex + L_PROXY3D_POSITION_OFFSET, &corner, sizeof(v3));
		memcpy(vertex + L_PROXY3D_NORMAL_OFFSET, &zero, sizeof(v3));
		vertex += L_PROXY3D_STRIDE;
	}
	for (u32 c = 0; c < 8; ++c)
	{
		for (u32 bit = 1; bit < 8; bit <<= 1)
		{
			if (!(c & bit))
			{
				*index++ = base + c;
				*index++ = base + (c | bit);
			}
		}
	}
	base += 8;

	u32 at = BVH_ROOT;
	u32 slot = 0;
	for (;;)
	{
		const struct BVHNode *node = nodes + at;
		if (slot == 4)
		{
			if (at == BVH_ROOT)
			{
				break;
			}

			slot = ((node->flags & BVH_PARENT_SLOT_MASK) >> BVH_PARENT_SLOT_SHIFT) + 1;
			at = node->parent;
			continue;
		}

		const u32 child = node->child[slot];
		if (child == U32_MAX)
		{
			slot += 1;
			continue;
		}

		const struct aabb box = AABBWideGet(&node->box, slot);

		/* corner c has bit 0 for x, 1 for y, 2 for z at the max */
		for (u32 c = 0; c < 8; ++c)
		{
			const v3 corner = V3((c & 1) ? box.max.x : box.min.x,
			                     (c & 2) ? box.max.y : box.min.y,
			                     (c & 4) ? box.max.z : box.min.z);
			memcpy(vertex + L_PROXY3D_POSITION_OFFSET, &corner, sizeof(v3));
			memcpy(vertex + L_PROXY3D_NORMAL_OFFSET, &zero, sizeof(v3));
			vertex += L_PROXY3D_STRIDE;
		}
		for (u32 c = 0; c < 8; ++c)
		{
			for (u32 bit = 1; bit < 8; bit <<= 1)
			{
				if (!(c & bit))
				{
					*index++ = base + c;
					*index++ = base + (c | bit);
				}
			}
		}
		base += 8;

		if (child & BVH_LEAF)
		{
			slot += 1;
		}
		else
		{
			at = child;
			slot = 0;
		}
	}
	ds_Assert(base <= 8 * box_max);
	mesh->vertex_count = base;
	mesh->index_count = 3 * base;
	shape->render_bvh = mesh;
	return mesh;
}
