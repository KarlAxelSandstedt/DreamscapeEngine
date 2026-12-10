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

#include "ds_float.h"
#include "ds_vector.h"
#include "ds_quaternion.h"
#include "ds_matrix.h"


ds_BodyId ds_BodyAdd(struct ds_Dynamics *pipeline, const struct ds_BodyPrefab *prefab, const ds_TransformWorld *world, const u64 external_id)
{
    const u32 old_max = pipeline->body_pool.count_max;
	const struct slot body_slot = ds_PoolAdd(pipeline->body_pool);
	struct ds_Body *body = body_slot.address;
    if (pipeline->body_external_pool.count <= body_slot.index)
    {
        ds_CPoolPushBatch(pipeline->body_external_pool, body_slot.index + 1 - pipeline->body_external_pool.count);
    }

    if (old_max != pipeline->body_pool.count_max)
    {
        body->generation = 0;
    }
    body->generation = (body->generation + 1) & DS_ID_GENERATION_MAX;
    const ds_BodyId id = ds_BodyIdInit(body_slot.index, body->generation);
	PhysicsEventBodyNew(pipeline, id);

    if (pipeline->body_usage_set.bit_count <= body_slot.index)
    {
        ds_BitSetIncreaseSize(&pipeline->body_usage_set, pipeline->body_usage_set.bit_count << 1, 0);
    }
    ds_BitSetSet(&pipeline->body_usage_set, body_slot.index, 1);

    if (pipeline->cgraph.color[CG_DYNAMIC_COLOR_FIRST].body_bitset.bit_count <= body_slot.index)
    {
        ds_CGraphIncreaseSize(pipeline);
    }

    DLLFlush(body->joint_list);
    DLLFlush(body->shape_list);

	pipeline->body_external_pool.buf[body_slot.index] = (struct ds_External) { .id = external_id };

	ds_Assert(prefab->motion == DS_MOTION_STATIC || prefab->motion == DS_MOTION_DYNAMIC || prefab->motion == DS_MOTION_KINEMATIC);
	body->pool_flags = prefab->motion;

	body->low_velocity_time = 0.0f;

    struct ds_BodySim *sim;
	if (!ds_BodyStaticCheck(body))
	{
        struct ds_SolverSet *active_set = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE; 
        const struct slot sim_slot = ds_CPoolPush(active_set->body_sim_pool);
        const struct slot compute_slot = ds_CPoolPush(active_set->body_compute_pool);

        body->set = SOLVER_SET_ACTIVE;
        body->sim = sim_slot.index;

        sim = sim_slot.address;
        sim->flags = body->pool_flags;

        struct ds_BodyCompute *compute = compute_slot.address;
        compute->flags = body->pool_flags;
	    compute->linear_velocity = V3Zero();
	    compute->angular_velocity = V3Zero();

	    const struct slot island_slot = ds_IslandAlloc(pipeline, SOLVER_SET_ACTIVE);
	    struct ds_Island *island = island_slot.address;
	    body->island = island_slot.index;
	    DLLAppend(island->body_list, pipeline->body_pool.buf, body_slot.index, island_body);
	}
	else
	{
        struct ds_SolverSet *static_set = pipeline->solver_set_pool.buf + SOLVER_SET_STATIC; 
        const struct slot sim_slot = ds_CPoolPush(static_set->body_sim_pool);

        body->set = SOLVER_SET_STATIC;
        body->sim = sim_slot.index;
		body->island = POOL_NULL;

        sim = sim_slot.address;
        sim->flags = body->pool_flags;
	}

    sim->body = body_slot.index;
    sim->world = *world;
    /* no shapes yet: no mass, and no inertia either (for a moving body, ds_BodyUpdateMassProperties sets both from the shapes) */
    sim->inv_mass = 0.0f;
    sim->mass = 0.0f;
    ds_Assert(F32FiniteCheck(prefab->gravity_scale));
    sim->gravity_scale = prefab->gravity_scale;
    sim->local_center_of_mass = V3Zero();
    sim->local_inv_inertia = M3Scale(M3Identity(), 0.0f);
    /* a static sim's world inverse inertia is read by the joint prepare and never updated per tick */
    sim->world_inv_inertia = sim->local_inv_inertia;
    sim->min_extent = F32_MAX_POSITIVE_NORMAL;
    sim->max_extent = V3Zero();

	return id;
}

void ds_BodyRemove(struct arena *mem_tmp, struct ds_Dynamics *pipeline, const ds_BodyId id)
{
    /* a dead id (removed, its slot not reused) still matches the slot's id: the lookup also checks the slot is live */
    const u32 body_index = ds_BodyIdIndex(id);
	struct ds_Body *body = ds_BodyLookup(pipeline, id).address;
    if (!body)
    {
        return;
    }
    if (ds_BodyIdEqual(id, DS_BODY_MOUSE_ANCHOR_ID))
    {
        Log(T_PHYSICS, S_WARNING, "body remove rejected: body %u is the mouse joints' anchor", body_index);
        return;
    }
    ds_Assert(ds_BitSetGet(&pipeline->body_usage_set, body_index));

    ds_SolverSetWakeUp(pipeline, body->set);

	struct ds_Shape *shape_ptr;
	if (body->set != SOLVER_SET_STATIC)
	{
	    struct ds_Island *island = pipeline->island_pool.buf + body->island;
        ds_Assert(ds_PoolSlotAllocated(island));

        while (body->shape_list.count)
        {
			ds_ShapeRemove(pipeline, body, body->shape_list.first);
        }

        while (body->joint_list.count)
        {
            ds_JointRemoveEx(pipeline, body->joint_list.first);
        }

    	DLLRemove(island->body_list, pipeline->body_pool.buf, ds_BodyIdIndex(id), island_body); 
    	if (island->body_list.count == 0)
    	{
    		ds_Assert(island->body_list.first == DLL_SENTINEL);
    		ds_Assert(island->body_list.last == DLL_SENTINEL);
    		ds_IslandRemove(pipeline, body->island);
    	} 
	}       
	else
	{
        while (body->shape_list.count)
        {
			ds_ShapeRemove(pipeline, body, body->shape_list.first);
        }

        while (body->joint_list.count)
        {
            ds_JointRemoveEx(pipeline, body->joint_list.first);
        }
	}

    const u32 entity = (u32) pipeline->body_external_pool.buf[body_index].id;
    struct ds_SolverSet *set = pipeline->solver_set_pool.buf + body->set;
    ds_CPoolRemoveAndSwap(set->body_sim_pool, body->sim);
    if (body->sim < set->body_sim_pool.count)
    {
        const struct ds_BodySim *moved_sim = set->body_sim_pool.buf + body->sim;
        struct ds_Body *moved_body = pipeline->body_pool.buf + moved_sim->body;
        ds_Assert(moved_body->set == body->set);
        ds_Assert(moved_body->sim == set->body_sim_pool.count);
        moved_body->sim = body->sim;
    }

    if (body->set == SOLVER_SET_ACTIVE)
    {
        ds_CPoolRemoveAndSwap(set->body_compute_pool, body->sim);
    }
    ds_BitSetSet(&pipeline->body_usage_set, body_index, 0);
	ds_PoolRemove(pipeline->body_pool, body_index);
	PhysicsEventBodyRemoved(pipeline, entity);
}

struct slot ds_BodyLookup(const struct ds_Dynamics *pipeline, const ds_BodyId id)
{
    struct slot slot = { .address = NULL, .index = U32_MAX };
    /* the index is bounded before the slot is read: the null id, or an id from another pipeline, must not read past the pool */
    const u32 index = ds_BodyIdIndex(id);
    if (index < pipeline->body_pool.count_max)
    {
        struct ds_Body *body = pipeline->body_pool.buf + index;
        if (ds_PoolSlotAllocated(body) && ds_BodyIdEqual(ds_BodyIdInit(index, body->generation), id))
        {
            slot.address = body;
            slot.index = index;
        }
    }

    return slot;
}

void ds_BodyUpdateMassProperties(struct ds_Dynamics *pipeline, const ds_BodyId id)
{
	struct ds_Body *body = ds_BodyLookup(pipeline, id).address;
    if (body == NULL)
    {
        return;
    }

    struct ds_SolverSet *set = pipeline->solver_set_pool.buf + body->set;
    struct ds_BodySim *sim = set->body_sim_pool.buf + body->sim;
	ds_Assert(ds_PoolSlotAllocated(body));

	sim->mass = 0.0f;
    sim->inv_mass = 0.0f;
    sim->local_center_of_mass = V3Zero();
    sim->local_inv_inertia = M3(0.0f, 0.0f, 0.0f,
                                0.0f, 0.0f, 0.0f,
                                0.0f, 0.0f, 0.0f);
    sim->world_inv_inertia = sim->local_inv_inertia;
    sim->min_extent = F32_MAX_POSITIVE_NORMAL;
    sim->max_extent = V3Zero();

    if (ds_BodyStaticCheck(body))
    {
        return;
    }

    struct arena *tmp = ArenaPushScratch();

    /* kinematic bodies have no mass; sensors have density 0; no mass: center of mass at the body origin */
    struct ds_Shape *shape = NULL;
    u32 s = body->shape_list.first;
    if (ds_BodyDynamicCheck(body))
    {
        m3 body_inertia_tensor = M3(0.0f, 0.0f, 0.0f,
                        0.0f, 0.0f, 0.0f,
                        0.0f, 0.0f, 0.0f);

        const u32 shape_count = body->shape_list.count;
        f32 *mass = ArenaPush(tmp, shape_count*sizeof(f32));
        v3 *center_of_mass = ArenaPush(tmp, shape_count*sizeof(v3));
        m3 *inertia_tensor = ArenaPush(tmp, shape_count*sizeof(m3));

        for (u32 i = 0; i < shape_count; ++i)
        {
            shape = pipeline->shape_pool.buf + s;
            s = shape->body_shape.next;
            const struct c_Shape *cshape = c_ShapeDBShape(pipeline->external->cshape_db, shape->cshape_handle);

            mass[i] = shape->density * cshape->volume;
            sim->mass += mass[i];

            /* R, R^-1 */
            const m3 rot_local = M3QUnit(shape->t_local.rotation);
            const m3 rot_local_inv = M3Transpose(rot_local);

            /* center_of_mass_Shape[i] = R*shape_center_of_mass + pos */
            center_of_mass[i] = V3Add(M3V3Mul(rot_local, cshape->center_of_mass), shape->t_local.position);
            sim->local_center_of_mass = V3AddScaled(sim->local_center_of_mass, center_of_mass[i], mass[i]);

            /* I_Shape(i) = R * Shape_Inertia * R^-1 */
            const m3 shape_inertia = M3Scale(cshape->inertia_tensor, shape->density);
            inertia_tensor[i] = M3Mul(M3Mul(rot_local, shape_inertia), rot_local_inv);
        }

        if (sim->mass > 0.0f)
        {
            sim->inv_mass = 1.0f / sim->mass;
            sim->local_center_of_mass = V3Scale(sim->local_center_of_mass, sim->inv_mass);

            /*
             * d(i) = center_of_mass_Shape(i) - center_of_mass_Body
             * I_Body = sum { I_Shape(i) + mass_Shape(i) * (Identity*DOT(d(i),d(i) - OUTER(d(i),d(i)))) }
             */
            for (u32 i = 0; i < shape_count; ++i)
            {
                const v3 d = V3Sub(center_of_mass[i], sim->local_center_of_mass);

                const m3 tmp1 = M3Scale(M3Identity(), mass[i]*V3Dot(d, d));
                const m3 tmp2 = M3Scale(M3OuterProduct(d, d), mass[i]);

                body_inertia_tensor = M3Add(body_inertia_tensor, inertia_tensor[i]);
                body_inertia_tensor = M3Add(body_inertia_tensor, tmp1);
                body_inertia_tensor = M3Sub(body_inertia_tensor, tmp2);
            }
            /* positive mass gives a positive definite tensor; det <= 0 or NaN would make the inverse inf/NaN */
            const f32 det = M3Inverse(&sim->local_inv_inertia, body_inertia_tensor);
            ds_Assert(det > 0.0f);
        }
    }

    /*
     * min_extent: the smallest com_inscribed_sphere_radius of the shapes; 
     * max_extent: per axis, the largest |p - local_center_of_mass| over the
     *             shapes' points p (body frame)
     * sensors included, meshes left out; about the origin for a body without mass
     */
    s = body->shape_list.first;
    for (u32 k = 0; k < body->shape_list.count; ++k)
    {
        shape = pipeline->shape_pool.buf + s;
        s = shape->body_shape.next;
        if (shape->cshape_type == C_SHAPE_TRI_MESH)
        {
            continue;
        }

        const struct c_Shape *cshape = c_ShapeDBShape(pipeline->external->cshape_db, shape->cshape_handle);
        sim->min_extent = F32Min(sim->min_extent, cshape->com_inscribed_sphere_radius);

        if (cshape->type == C_SHAPE_SPHERE)
        {
            const v3 center = V3Sub(shape->t_local.position, sim->local_center_of_mass);
            const v3 max_extent = V3AddConstant(V3Abs(center), cshape->sphere.radius);
            sim->max_extent = V3Max(sim->max_extent, max_extent);
        }
        else if (cshape->type == C_SHAPE_CAPSULE)
        {
            const v3 center = V3Sub(shape->t_local.position, sim->local_center_of_mass);
            const v3 axis = QUnitRotate(shape->t_local.rotation, V3(0.0f, cshape->capsule.half_height, 0.0f));
            const v3 low_extent = V3Abs(V3Sub(center, axis));
            const v3 high_extent = V3Abs(V3Add(center, axis));
            const v3 max_extent = V3Max(high_extent, low_extent);
            sim->max_extent = V3Max(sim->max_extent, V3AddConstant(max_extent, cshape->capsule.radius));
        }
        else if (cshape->type == C_SHAPE_CONVEX_HULL)
        {
            for (u32 v = 0; v < cshape->hull.v_count; ++v)
            {
                const v3 p = V3Sub(V3Transform(cshape->hull.v[v], &shape->t_local), sim->local_center_of_mass);
                sim->max_extent = V3Max(sim->max_extent, V3Abs(p));
            }
        }
    }

    ArenaPopScratch();
}

void ds_BodyVelocitySet(struct ds_Dynamics *pipeline, const ds_BodyId id, const v3 linear_velocity, const v3 angular_velocity)
{
    struct ds_Body *body = ds_BodyLookup(pipeline, id).address;
    if (!body || ds_BodyStaticCheck(body))
    {
        return;
    }

    /* waking zeroes the velocities of what it wakes: wake first */
    if (V3Dot(linear_velocity, linear_velocity) != 0.0f || V3Dot(angular_velocity, angular_velocity) != 0.0f)
    {
        ds_SolverSetWakeUp(pipeline, body->set);
    }

    if (body->set == SOLVER_SET_ACTIVE)
    {
        struct ds_BodyCompute *compute = pipeline->solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.buf + body->sim;
        compute->linear_velocity = linear_velocity;
        compute->angular_velocity = angular_velocity;
    }
}

u32 ds_BodyPairMayCollide(const struct ds_Dynamics *pipeline, const u32 body_index0, const u32 body_index1)
{
    const u32 bi[2] = { body_index0, body_index1 };

    struct ds_Body *body[2] =
    {
	    pipeline->body_pool.buf + bi[0],
	    pipeline->body_pool.buf + bi[1],
    };

    const u32 l = (body[0]->joint_list.count <= body[1]->joint_list.count)
                ? 0
                : 1;

    u32 collide_connected = 1;
    i32 ji = body[l]->joint_list.first; 
    while (collide_connected && ji != DLL_SENTINEL)
    {
        const struct ds_Joint *joint = pipeline->joint_pool.buf + ji;

        if (joint->body[0] == bi[l])
        {
            ji = joint->edge_node[0].next;
            if (joint->body[1] == bi[1-l])
            {
                collide_connected &= joint->collide_connected;
            }
        }
        else
        {
            ji = joint->edge_node[1].next;
            if (joint->body[0] == bi[1-l])
            {
                collide_connected &= joint->collide_connected;
            }
        }
    }

    return collide_connected;
}
