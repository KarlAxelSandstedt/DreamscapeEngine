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
#include "ds_float.h"
#include "ds_vector.h"
#include "ds_quaternion.h"
#include "ds_matrix.h"

struct ds_SolverConfig *g_solver_config = NULL;

struct ds_SolverConfig ds_SolverConfigDerive(const struct ds_SolverConfig *pending)
{
    struct ds_SolverConfig config = *pending;

    config.pgs_iteration_count = U32Max(config.pgs_iteration_count, 1);
    config.ngs_iteration_count = U32Max(config.ngs_iteration_count, 1);
    config.warmup_solver = U32Min(config.warmup_solver, 1);
    /* any finite gravity; a non-finite component is 0 */
    config.gravity.x = (F32FiniteCheck(config.gravity.x)) ? config.gravity.x : 0.0f;
    config.gravity.y = (F32FiniteCheck(config.gravity.y)) ? config.gravity.y : 0.0f;
    config.gravity.z = (F32FiniteCheck(config.gravity.z)) ? config.gravity.z : 0.0f;
    config.baumgarte_constant = F32Clamp(config.baumgarte_constant, 0.0f, 1.0f);
    config.max_linear_correction = F32Clamp(config.max_linear_correction, 0.0f, F32MaxPositiveNormal());
    config.max_linear_velocity_magnitude = F32Clamp(config.max_linear_velocity_magnitude, 0.0f, F32MaxPositiveNormal());
    config.max_angular_velocity_magnitude = F32Clamp(config.max_angular_velocity_magnitude, 0.0f, F32MaxPositiveNormal());
    config.linear_dampening = F32Clamp(config.linear_dampening, 0.0f, F32MaxPositiveNormal());
    config.angular_dampening = F32Clamp(config.angular_dampening, 0.0f, F32MaxPositiveNormal());
    config.linear_slop = F32Clamp(config.linear_slop, F32MinPositiveNormal(), F32MaxPositiveNormal());
    config.restitution_threshold = F32Clamp(config.restitution_threshold, 0.0f, F32MaxPositiveNormal());
    config.sleep_enabled = U32Min(config.sleep_enabled, 1);
    config.sleep_time_threshold = F32Clamp(config.sleep_time_threshold, F32MinPositiveNormal(), F32MaxPositiveNormal());
    config.sleep_linear_velocity_sq_limit = F32Clamp(config.sleep_linear_velocity_sq_limit, F32MinPositiveNormal(), F32MaxPositiveNormal());
    config.sleep_angular_velocity_sq_limit = F32Clamp(config.sleep_angular_velocity_sq_limit, F32MinPositiveNormal(), F32MaxPositiveNormal());
    config.enable_continuous = U32Min(config.enable_continuous, 1);
    config.ccd_safe_advancement_factor = F32Clamp(config.ccd_safe_advancement_factor, 0.0f, 1.0f);

    /* a limit of 0 is no limit: the inverse 0 makes every speed ratio 0 (an infinite inverse froze moving bodies and made 0*inf NaN at rest) */
    config.max_linear_velocity_magnitude_inv = (0.0f == config.max_linear_velocity_magnitude)
                                             ? 0.0f
                                             : 1.0f / config.max_linear_velocity_magnitude;
    config.max_angular_velocity_magnitude_inv = (0.0f == config.max_angular_velocity_magnitude)
                                              ? 0.0f
                                              : 1.0f / config.max_angular_velocity_magnitude;
    config.speculative_distance = 4.0f*config.linear_slop;

    return config;
}

struct ds_SolverConfig ds_SolverConfigDefault(void)
{
    struct ds_SolverConfig config = { 0 };
    config.pgs_iteration_count = 8;
    config.ngs_iteration_count = 3;
    config.warmup_solver = 1;
    config.gravity = V3(0.0f, -GRAVITY_CONSTANT_DEFAULT, 0.0f);
    config.baumgarte_constant = 0.1f;
    config.max_linear_correction = 0.2f;
    config.max_linear_velocity_magnitude = 400.0f;
    config.max_angular_velocity_magnitude = 10.0f * F32_PI;
    config.linear_dampening = 0.1f;
    config.angular_dampening = 0.1f;
    config.linear_slop = 0.005f;
    config.restitution_threshold = 1.0f;
    config.sleep_enabled = 1;
    config.sleep_time_threshold = 0.5f;
    config.sleep_linear_velocity_sq_limit = 0.01f*0.01f;
    config.sleep_angular_velocity_sq_limit = 0.05f*0.05f;
    config.enable_continuous = 1;
    config.ccd_safe_advancement_factor = 0.5f;

    config = ds_SolverConfigDerive(&config);
    return config;
}

void ds_SolverConfigPush(struct ds_SolverConfig *config)
{
    g_solver_config = config;
}

void ds_SolverConfigPop(void)
{
    ds_Assert(g_solver_config);
    g_solver_config = NULL;
}

static ds_ThreadLocal struct ds_BodyCompute tl_static_bcomp = 
{
    .linear_velocity = { .x = 0.0f, .y = 0.0f, .z = 0.0f },
    .angular_velocity = { .x = 0.0f, .y = 0.0f, .z = 0.0f },
    .delta_position = { .x = 0.0f, .y = 0.0f, .z = 0.0f },
    .rotation = { .x = 0.0f, .y = 0.0f, .z = 0.0f, .w = 1.0f },
    .flags = 0,
};

static ds_ThreadLocal struct ds_BodySim tl_static_body_sim = 
{
    .body = 0,
    .flags = 0,
    .inv_mass = 0,
    .world.position = { .x = 0.0, .y = 0.0, .z = 0.0 },
    .world.rotation = { .x = 0.0f, .y = 0.0f, .z = 0.0f, .w = 1.0f },
    .local_center_of_mass = { .x = 0.0f, .y = 0.0f, .z = 0.0f },
    .world_center_of_mass = { .x = 0.0, .y = 0.0, .z = 0.0 },
    .local_inv_inertia = { .buf = { 0.0f } },
    .world_inv_inertia = { .buf = { 0.0f } },
};


void ds_BodyUpdateSolverDataRange(struct ds_Dynamics *pipeline, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;

    for (u32 i = low; i < high; ++i)
    {
        struct ds_BodySim *sim = active->body_sim_pool.buf + i;
        struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + i;

		/* setup inverted world inertia tensors and center of massses */
		const m3 rot = M3QUnit(sim->world.rotation);
		const m3 rot_inv = M3Transpose(rot);
        sim->world_inv_inertia = M3Mul(M3Mul(rot, sim->local_inv_inertia), rot_inv);

        bcomp->rotation = sim->world.rotation;
        sim->world_center_of_mass = ds_BodySimWorldCenterOfMass(sim);
        bcomp->delta_position = V3Zero();
    }

    ProfZoneEnd;
}

void ds_BodyIntegrateExternalForcesRange(struct ds_Dynamics *pipeline, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;

    /* Apply dampening:
	 *		dv/dt = -d*v
	 *	=>	d/dt[ve^(d*t)] = 0
	 *	=>	v(t) = v(0)*e^(-d*t)
	 *
	 *	approx e^(-d*t) = 1 - d*t + d^2*t^2 / 2! - ....
	 *	using Pade P^0_1 =>
	 *		1 - d*t = a0 / (1 + b1*t)
	 *		b0 = 1
	 *		a0 = c0 = 1
	 *		0 = a1 = c1 + c0*b1
	 *	=>	0 = b1 - d
	 *	=>
	 *		e^(-d*t) ~= P^0_1(t)
	 *			  =  a0 / (b0 + b1*t)
	 *			  =  1 / (1 + d*t)
	 */
	const f32 linear_damp = 1.0f / (1.0f + g_solver_config->linear_dampening * pipeline->timestep);
	const f32 angular_damp = 1.0f / (1.0f + g_solver_config->angular_dampening * pipeline->timestep);

    for (u32 i = low; i < high; ++i)
    {
        struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + i;
        if (bcomp->flags & DS_MOTION_KINEMATIC)
        {
            continue;
        }

        /* integrate new velocities using external forces; a body without mass gets no gravity */
        const struct ds_BodySim *sim = active->body_sim_pool.buf + i;
        const f32 gravity_scale = (sim->inv_mass > 0.0f) ? sim->gravity_scale : 0.0f;
        const v3 linear_velocity = V3AddScaled(bcomp->linear_velocity, g_solver_config->gravity, gravity_scale*pipeline->timestep);
		bcomp->linear_velocity = V3Scale(linear_velocity, linear_damp);
		bcomp->angular_velocity = V3Scale(bcomp->angular_velocity, angular_damp);
    }

    ProfZoneEnd;
}

void ds_BodyIntegrateVelocitiesRange(struct ds_Dynamics *pipeline, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;

    for (u32 i = low; i < high; ++i)
    {
        struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + i;

        /* velocities clamped to the configured maxima, stored, then integrated */
        v3 linear_velocity = bcomp->linear_velocity;
        v3 angular_velocity = bcomp->angular_velocity;
        if (!(bcomp->flags & DS_MOTION_KINEMATIC))
        {
            const f32 div_linear = V3Length(bcomp->linear_velocity) * g_solver_config->max_linear_velocity_magnitude_inv;
            const f32 div_angular = V3Length(bcomp->angular_velocity) * g_solver_config->max_angular_velocity_magnitude_inv;
            linear_velocity = V3Scale(bcomp->linear_velocity, 1.0f / F32Clamp(div_linear, 1.0f, F32_INFINITY));
            angular_velocity = V3Scale(bcomp->angular_velocity, 1.0f / F32Clamp(div_angular, 1.0f, F32_INFINITY));
            bcomp->linear_velocity = linear_velocity;
            bcomp->angular_velocity = angular_velocity;
        }

	    bcomp->delta_position = V3AddScaled(bcomp->delta_position, linear_velocity, pipeline->timestep);

        const q rotation = bcomp->rotation;
        const q a_vel_quat = Q(angular_velocity.x, angular_velocity.y, angular_velocity.z, 0.0f);
	    const q rot_delta = QScale(QMul(a_vel_quat, rotation), pipeline->timestep / 2.0f);
	    bcomp->rotation = QNormalize(QAdd(rotation, rot_delta));
    }

    ProfZoneEnd;
}

static u32 ds_BodyFastCheck(const struct ds_Dynamics *pipeline, const struct ds_BodySim *sim, const struct ds_BodyCompute *bcomp)
{
    /*
     * Fast-check discussion:
     *
     * We derive upper bound particle offset by upper bounding maximum extent vector
     * deltas. THis is done comparing direct upper bound of extent offset and positional
     * delta produced by upper-bounded velocities at extent.  
     *
     * If the upper bound produces a motion greater than the safe advancement, we return
     * fast moving.
     */

    const q R0 = sim->world.rotation;
    const q deltaR = QMul(bcomp->rotation, QConj(R0));

    /* 
     * Velocity upper bound: |v| + |w x r| <= |v| + max { |w x e_ijk| : ijk corner of extent box} 
     *                                     <= |v| + | (|wj|*|ek| + |wk|*|ej], ...) | 
     */
    const v3 e = sim->max_extent;
    const v3 w_local = V3Abs(QUnitRotate(QConj(R0), bcomp->angular_velocity));
    const v3 rotation_velocity = V3(w_local.y*e.z + w_local.z*e.y, w_local.z*e.x + w_local.x*e.z, w_local.x*e.y + w_local.y*e.x);
    const f32 max_velocity = V3Length(bcomp->linear_velocity) + V3Length(rotation_velocity);

    /* 
     * Max position delta upper bround:
     * For small angles theta, we have theta ~ sin(theta), so assuming a relative small
     * delta rotation, we get
     *
     *      deltaR_local  = deltaR.axis * sin(theta/2) 
     *                   ~= deltaR.axis * theta/2.
     * so 2*deltaR_local ~= deltaR viewed as a angular velocity (angular units per 
     *                      timestep, not per second!) that applies the whole 
     *                      deltaR_local rotation in 1.0f.
     *
     * Now, similarly to the rotation velocity, we upper bound the maximum offset 
     * produced by our rotation on any of the maximum extent corners.
     */
    const v3 deltaR_local = V3Abs(QUnitRotate(QConj(R0), V3(deltaR.x, deltaR.y, deltaR.z)));
    const v3 rotation_offset = V3(deltaR_local.y*e.z + deltaR_local.z*e.y, deltaR_local.z*e.x + deltaR_local.x*e.z, deltaR_local.x*e.y + deltaR_local.y*e.x);
    const f32 max_delta_position = V3Length(bcomp->delta_position) + 2.0f*V3Length(rotation_offset);

    const f32 max_motion = F32Max(max_delta_position, max_velocity*pipeline->timestep);
    return max_motion > g_solver_config->ccd_safe_advancement_factor*sim->min_extent;
}

ds_Array(ds_ShapeSweep) ds_BodyShapeSweeps(struct arena *mem, const struct ds_Dynamics *pipeline, const struct ds_BodySim *sim, const struct ds_BodyCompute *bcomp)
{
    const v3f64 anchor = sim->world_center_of_mass;                     
    const v3f64 com1 = V3F64Add(anchor, V3Promote(bcomp->delta_position));
    const ds_TransformWorld t0 = sim->world;
    const ds_TransformWorld t1 = 
    { 
        .rotation = bcomp->rotation, 
        .position = V3F64Sub(com1, V3Promote(QUnitRotate(bcomp->rotation, sim->local_center_of_mass))),
    };

    /* See ds_BodyFastCheck for details. */ 
    const q deltaR = QMul(QConj(t0.rotation), t1.rotation);
    const f32 rotation_chord = 2.0f*V3Length(V3(deltaR.x, deltaR.y, deltaR.z));

    const struct ds_Body *b = pipeline->body_pool.buf + sim->body;
    struct ds_ShapeSweep *buf = ArenaPush(mem, b->shape_list.count*sizeof(struct ds_ShapeSweep));
    if (!buf)
    {
        Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
        FatalCleanupAndExit();
    }

    ds_Array(ds_ShapeSweep) sweeps =
    {
        .buf = buf,
        .length = 0,
        .base = U32_MAX,
    };

    const struct ds_Shape *s = NULL;
    for (i32 i = b->shape_list.first; i != DLL_SENTINEL; i = s->body_shape.next)
    {
        s = pipeline->shape_pool.buf + i;
        /* NOTE: mesh sweeps not supported */
        if (s->cshape_type == C_SHAPE_TRI_MESH)
        {
            continue;
        }

        const struct c_Shape *cs = c_ShapeDBShape(pipeline->external->cshape_db, s->cshape_handle);

        /* motion upper-bound of any shape particle: */
        const v3 com_s0 = V3Sub(V3Transform(cs->center_of_mass, &s->t_local), sim->local_center_of_mass);
        const v3 wcom_s0 = QUnitRotate(t0.rotation, com_s0);
        const v3 wcom_s1 = V3Add(bcomp->delta_position, QUnitRotate(t1.rotation, com_s0));
        const v3 wcom_delta = V3Sub(wcom_s1, wcom_s0);
        const f32 max_motion = V3Length(wcom_delta) + rotation_chord*cs->com_bounding_sphere_radius;
        if (max_motion <= g_solver_config->ccd_safe_advancement_factor*cs->com_inscribed_sphere_radius)
        {
            continue;
        }

        struct ds_ShapeSweep *sweep = sweeps.buf + sweeps.length;
        ds_TimeOfImpactArgShape(&sweep->arg, cs, &s->t_local, &t0, &t1, sim->local_center_of_mass, anchor);

        const struct aabb box0 = ds_ShapeWorldBbox(pipeline, s);
        struct aabb box1;
        const ds_TransformWorld t_shape1 = ds_TransformWorldChild(&t1, &s->t_local);
        const ds_Transform rotation_only1 = { .rotation = t_shape1.rotation, .position = V3Zero() };

        const struct aabb local1 = c_ShapeBbox(cs, &rotation_only1);
        AabbTranslateOutward(&box1, &local1, t_shape1.position);

        sweep->bbox = BboxUnion(box0, box1);
        sweep->shape = (u32) i;
        sweeps.length += 1;
    }
    ArenaPopPacked(mem, sizeof(struct ds_ShapeSweep)*(b->shape_list.count - sweeps.length));

    return sweeps;
}

f32 ds_BodyCCDShapesVsStaticShapes(struct arena *tmp, struct ds_BodyCompute *bcomp, const struct ds_Dynamics *pipeline, const struct ds_BodySim *sim, const ds_Array(ds_ShapeSweep) sweeps)
{
    ProfZone;
    f32 toi = 1.0f;
    for (u32 k = 0; k < sweeps.length; ++k)
    {
        const struct ds_ShapeSweep *sweep = sweeps.buf + k;
        const struct ds_Shape *s = pipeline->shape_pool.buf + sweep->shape;
        if (ds_ShapeSensorCheck(s))
        {
            continue;
        }

        const struct BVHLeaf *leaf = pipeline->bvh[DS_MOTION_DYNAMIC].leaf.buf + s->proxy;
        const ds_Array(u32) query = BVHQuery(tmp, &pipeline->bvh[DS_MOTION_STATIC], &sweep->bbox, leaf->category, leaf->filter, leaf->group);
        for (u32 j = 0; j < query.length; ++j)
        {
            const struct ds_Shape *s_static = pipeline->shape_pool.buf + query.buf[j];
            if (!ds_BodyPairMayCollide(pipeline, s->body, s_static->body))
            {
                continue;
            }

            const struct c_Shape *cs_static = c_ShapeDBShape(pipeline->external->cshape_db, s_static->cshape_handle);
            const struct ds_Body *b_static = pipeline->body_pool.buf + s_static->body;
            const struct ds_BodySim *sim_static = pipeline->solver_set_pool.buf[b_static->set].body_sim_pool.buf + b_static->sim;

            //TODO(perf, future): time of impact against a fixed target, measured 13 % faster: agent_notes/future_patches.txt #18
            struct ds_TimeOfImpactArg arg_static;
            ds_TimeOfImpactArgShape(&arg_static, cs_static, &s_static->t_local, &sim_static->world, &sim_static->world, sim_static->local_center_of_mass, sim->world_center_of_mass);

            const f32 new_toi = (s_static->cshape_type == C_SHAPE_TRI_MESH)
                              ? ds_TimeOfImpactConcave(tmp, &arg_static, &sweep->arg, toi)
                              : ds_TimeOfImpactConvex(&arg_static, &sweep->arg, toi);

            if (0.0f < new_toi && new_toi < toi)
            {
                toi = new_toi;
            }
        }
    }

    if (toi < 1.0f)
    {
        const f32 gravity_scale = (sim->inv_mass > 0.0f) ? sim->gravity_scale : 0.0f;
        bcomp->delta_position = V3Scale(bcomp->delta_position, toi);
        bcomp->rotation = QNLerp(sim->world.rotation, bcomp->rotation, toi);
        bcomp->linear_velocity = V3AddScaled(bcomp->linear_velocity, g_solver_config->gravity, -(1.0f - toi)*gravity_scale*pipeline->timestep);
    }
    ProfZoneEnd;
    return toi;
}

ds_Array(ds_SensorHit) ds_BodyCCDShapesVsStaticSensors(struct arena *mem, struct arena *tmp, const struct ds_Dynamics *pipeline, const struct ds_BodySim *sim, const ds_Array(ds_ShapeSweep) sweeps, const f32 toi)
{
    ProfZone;
    struct memArray arr = ArenaPushAlignedAll(mem, sizeof(struct ds_SensorHit), sizeof(u32));
    ds_Array(ds_SensorHit) sensors_hit =
    {
        .buf = arr.addr,
        .length = 0,
        .base = U32_MAX,
    };

    /* from t = 0 on; jointed bodies included */
    for (u32 k = 0; k < sweeps.length; ++k)
    {
        const struct ds_ShapeSweep *sweep = sweeps.buf + k;
        const struct ds_Shape *s = pipeline->shape_pool.buf + sweep->shape;
        if (ds_ShapeSensorCheck(s))
        {
            continue;
        }

        const struct BVHLeaf *leaf = pipeline->bvh[ds_ShapeMotion(s)].leaf.buf + s->proxy;
        const ds_Array(u32) query = BVHQuery(tmp, &pipeline->static_sensor_bvh, &sweep->bbox, leaf->category, leaf->filter, leaf->group);
        for (u32 j = 0; j < query.length; ++j)
        {
            const struct ds_Shape *s_sensor = pipeline->shape_pool.buf + query.buf[j];
            const struct ds_SensorPairKey key = ds_SensorPairKeyInit(s_sensor->sensor, s->id.val);
            if (ds_SensorShapePairLookup(pipeline, key).index != U32_MAX)
            {
                continue;
            }

            const struct c_Shape *cs_sensor = c_ShapeDBShape(pipeline->external->cshape_db, s_sensor->cshape_handle);
            const struct ds_Body *b_sensor = pipeline->body_pool.buf + s_sensor->body;
            const struct ds_BodySim *sim_sensor = pipeline->solver_set_pool.buf[b_sensor->set].body_sim_pool.buf + b_sensor->sim;

            //TODO(perf, future): time of impact against a fixed target, measured 13 % faster: agent_notes/future_patches.txt #18
            struct ds_TimeOfImpactArg arg_sensor;
            ds_TimeOfImpactArgShape(&arg_sensor, cs_sensor, &s_sensor->t_local, &sim_sensor->world, &sim_sensor->world, sim_sensor->local_center_of_mass, sim->world_center_of_mass);

            /*
             * TODO: TOIShapeTest for sensors: the same sweeps with a touch test, not the contact target (a hull hits up
             * to 1.25 slop apart, a sphere or capsule misses overlaps under 0.75 slop); a mesh may stop at its first hit.
             */
            const f32 t = (s_sensor->cshape_type == C_SHAPE_TRI_MESH)
                        ? ds_TimeOfImpactConcave(tmp, &arg_sensor, &sweep->arg, toi)
                        : ds_TimeOfImpactConvex(&arg_sensor, &sweep->arg, toi);

            if (t < toi)
            {
                if (sensors_hit.length == arr.len)
                {
                    Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
                    FatalCleanupAndExit();
                }

                sensors_hit.buf[sensors_hit.length] = (struct ds_SensorHit) { .sensor = s_sensor->sensor, .shape = sweep->shape };
                sensors_hit.length += 1;
            }
        }
    }
    ArenaPopPacked(mem, sizeof(struct ds_SensorHit)*(arr.len - sensors_hit.length));

    ProfZoneEnd;
    return sensors_hit;
}

ds_Array(ds_SensorHit) ds_BodyCCDSensorsVsStaticShapes(struct arena *mem, struct arena *tmp, const struct ds_Dynamics *pipeline, const struct ds_BodySim *sim, const ds_Array(ds_ShapeSweep) sweeps, const f32 toi)
{
    ProfZone;
    struct memArray arr = ArenaPushAlignedAll(mem, sizeof(struct ds_SensorHit), sizeof(u32));
    ds_Array(ds_SensorHit) sensors_hit =
    {
        .buf = arr.addr,
        .length = 0,
        .base = U32_MAX,
    };

    /* from t = 0 on; jointed bodies included */
    for (u32 k = 0; k < sweeps.length; ++k)
    {
        const struct ds_ShapeSweep *sweep = sweeps.buf + k;
        const struct ds_Shape *s = pipeline->shape_pool.buf + sweep->shape;
        if (!ds_ShapeSensorCheck(s))
        {
            continue;
        }

        const struct BVHLeaf *leaf = pipeline->moving_sensor_bvh.leaf.buf + s->proxy;
        const ds_Array(u32) query = BVHQuery(tmp, &pipeline->bvh[DS_MOTION_STATIC], &sweep->bbox, 0, leaf->filter, 0);
        for (u32 j = 0; j < query.length; ++j)
        {
            const struct ds_Shape *s_static = pipeline->shape_pool.buf + query.buf[j];
            const struct ds_SensorPairKey key = ds_SensorPairKeyInit(s->sensor, s_static->id.val);
            if (ds_SensorShapePairLookup(pipeline, key).index != U32_MAX)
            {
                continue;
            }

            const struct c_Shape *cs_static = c_ShapeDBShape(pipeline->external->cshape_db, s_static->cshape_handle);
            const struct ds_Body *b_static = pipeline->body_pool.buf + s_static->body;
            const struct ds_BodySim *sim_static = pipeline->solver_set_pool.buf[b_static->set].body_sim_pool.buf + b_static->sim;

            struct ds_TimeOfImpactArg arg_static;
            ds_TimeOfImpactArgShape(&arg_static, cs_static, &s_static->t_local, &sim_static->world, &sim_static->world, sim_static->local_center_of_mass, sim->world_center_of_mass);

            /* TODO: TOIShapeTest, as in ds_BodyCCDShapesVsStaticSensors */
            const f32 t = (s_static->cshape_type == C_SHAPE_TRI_MESH)
                        ? ds_TimeOfImpactConcave(tmp, &arg_static, &sweep->arg, toi)
                        : ds_TimeOfImpactConvex(&arg_static, &sweep->arg, toi);

            if (t < toi)
            {
                if (sensors_hit.length == arr.len)
                {
                    Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
                    FatalCleanupAndExit();
                }

                sensors_hit.buf[sensors_hit.length] = (struct ds_SensorHit) { .sensor = s->sensor, .shape = query.buf[j] };
                sensors_hit.length += 1;
            }
        }
    }
    ArenaPopPacked(mem, sizeof(struct ds_SensorHit)*(arr.len - sensors_hit.length));

    ProfZoneEnd;
    return sensors_hit;
}

void ds_BodyUpdateOrientationRange(struct ds_Dynamics *pipeline, struct ds_ProxyRange *proxy_range, const u32 low, const u32 high)
{
    ProfZone; 

    struct arena *frame = pipeline->runtime.worker[ds_ThreadSelfIndex()].frame;
    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_Shape *shape = NULL;

    struct memArray arr = ArenaPushAlignedAll(frame, sizeof(struct ds_ProxyDirty), 8);
    proxy_range->count = 0;
    proxy_range->proxy = arr.addr;
    struct ds_ProxyDirty *dirty = proxy_range->proxy + 0;
    struct arena *hit_mem = ArenaPushScratch();
    ds_Array(ds_SensorHit) sensors_hit =
    {
        .buf = NULL,
        .length = 0,
        .base = U32_MAX,
    };

    for (u32 i = low; i < high; ++i)
    {
        struct ds_BodySim *sim = active->body_sim_pool.buf + i;
        struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + i;
        const struct ds_Body *body = pipeline->body_pool.buf + sim->body;

        sim->flags &= ~BODY_FLAG_FAST;
        if (g_solver_config->enable_continuous && ds_BodyFastCheck(pipeline, sim, bcomp))
        {
            sim->flags |= BODY_FLAG_FAST;
            struct arena *tmp = ArenaPushScratch();
            const ds_Array(ds_ShapeSweep) sweeps = ds_BodyShapeSweeps(tmp, pipeline, sim, bcomp);
            const f32 toi = (ds_BodyDynamicCheck(body))
                          ? ds_BodyCCDShapesVsStaticShapes(tmp, bcomp, pipeline, sim, sweeps)
                          : 1.0f;

            const ds_Array(ds_SensorHit) body_sensors_hit = ds_BodyCCDShapesVsStaticSensors(hit_mem, tmp, pipeline, sim, sweeps, toi);
            ds_Assert(sensors_hit.buf == NULL || body_sensors_hit.buf == sensors_hit.buf + sensors_hit.length);
            if (sensors_hit.buf == NULL)
            {
                sensors_hit.buf = body_sensors_hit.buf;
            }
            sensors_hit.length += body_sensors_hit.length;

            const ds_Array(ds_SensorHit) static_shapes_hit = ds_BodyCCDSensorsVsStaticShapes(hit_mem, tmp, pipeline, sim, sweeps, toi);
            ds_Assert(sensors_hit.buf == NULL || static_shapes_hit.buf == sensors_hit.buf + sensors_hit.length);
            if (sensors_hit.buf == NULL)
            {
                sensors_hit.buf = static_shapes_hit.buf;
            }
            sensors_hit.length += static_shapes_hit.length;
            ArenaPopScratch();
        }

        /* derive new world transform from updated angle and world center of mass */
        const q rotation = bcomp->rotation;
        const v3 rotated_local_center_of_mass = QUnitRotate(rotation, sim->local_center_of_mass);
        const v3f64 center_of_mass = V3F64Add(sim->world_center_of_mass, V3Promote(bcomp->delta_position));
        sim->world.position = V3F64Sub(center_of_mass, V3Promote(rotated_local_center_of_mass));
        sim->world.rotation = rotation;

        const struct BVH *bvh = pipeline->bvh + ds_BodyMotion(body);
        for (u32 j = body->shape_list.first; (i32) j != DLL_SENTINEL; j = shape->body_shape.next)
        {
            shape = pipeline->shape_pool.buf + j;
            const struct BVH *shape_bvh = ds_ShapeSensorCheck(shape) ? &pipeline->moving_sensor_bvh : bvh;

            dirty->bbox = ds_ShapeWorldBbox(pipeline, shape);
            dirty->bbox.min = V3AddConstant(dirty->bbox.min, -g_solver_config->speculative_distance);
            dirty->bbox.max = V3AddConstant(dirty->bbox.max, g_solver_config->speculative_distance);
            const struct aabb *proxy = &shape_bvh->leaf.buf[shape->proxy].bbox;
            
            if (!AabbContains(proxy, &dirty->bbox))
            {
                dirty->shape = j;
                dirty->bbox.min = V3AddConstant(dirty->bbox.min, -shape->margin);
                dirty->bbox.max = V3AddConstant(dirty->bbox.max, shape->margin);
                proxy_range->count += 1;
                dirty += 1;

                if (proxy_range->count >= arr.len)
                {
		            Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
		            FatalCleanupAndExit();
                }
            }
        }
    }

    ArenaPopPacked(frame, sizeof(struct ds_ProxyDirty)*(arr.len - proxy_range->count));
    proxy_range->sensors_hit = ds_ArrayCopy(frame, sensors_hit);
    ArenaPopScratch();

    if (pipeline->runtime.draw_config.draw_body_axes)
    {
        ds_BodyDrawRange(pipeline, low, high);
    }
     
    ProfZoneEnd;
}

void ds_ContactConstraintInitRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraph *cg = &pipeline->cgraph;
    struct arena *frame = pipeline->runtime.worker[ds_ThreadSelfIndex()].frame;

    struct ds_CGraphColor *color = cg->color + color_index;
    for (u32 ci = low; ci < high; ++ci)
	{			
        const struct ds_Contact *c = pipeline->contact_pool.buf + color->contact_pool.buf[ci];
        struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;

        const struct ds_Body *b[2] = { pipeline->body_pool.buf + c->body[0], pipeline->body_pool.buf + c->body[1] };
        const struct ds_Shape *s[2] = { pipeline->shape_pool.buf + c->key.shape[0], pipeline->shape_pool.buf + c->key.shape[1] };

        ccomp->body_sim[0] = !ds_BodyStaticCheck(b[0])
                ? b[0]->sim
                : ACTIVE_BODY_DUMMY_INDEX;
        ccomp->body_sim[1] = !ds_BodyStaticCheck(b[1])
                ? b[1]->sim
                : ACTIVE_BODY_DUMMY_INDEX;

        struct ds_BodySim *sim[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[1]),       
        };

        struct ds_BodyCompute *bcomp[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[1]),
        };

        const ds_Array(ds_SolverManifold) manifold = ds_SolverManifoldArray(pipeline, color->contact_pool.buf[ci]);
        const v3 com_offset = pipeline->contact_narrow_pool.buf[ color->contact_pool.buf[ci] ].com_offset;
        ccomp->cc_count = manifold.length;
        ccomp->cc = ArenaPushPacked(frame, ccomp->cc_count*sizeof(struct ds_ContactConstraint));
        if (!ccomp->cc)
        {
		    Log(T_SYSTEM, S_FATAL, "Out of memory in %s\n", __func__);
		    FatalCleanupAndExit();
        }

        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
            const struct ds_SolverManifold *m = manifold.buf + cci;

    	    struct ds_ContactConstraint *cc = ccomp->cc + cci;

		    cc->restitution = F32Max(s[0]->restitution, s[1]->restitution);
		    cc->friction = F32Sqrt(s[0]->friction*s[1]->friction);
            cc->normal = m->normal;
		    V3CreateBasis(&cc->tangent[0], &cc->tangent[1], cc->normal);

		    cc->ccp_count = m->point_count;
            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
		    {
		    	struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;
		    	ccp->normal_impulse = 0.0f;
		    	ccp->tangent_impulse[0] = 0.0f;
		    	ccp->tangent_impulse[1] = 0.0f;

		    	ccp->r[0] = m->anchor0[ccpi];
		    	ccp->r[1] = V3Sub(V3AddScaled(m->anchor0[ccpi], m->normal, -m->depth[ccpi]), com_offset);
                ccp->com_separation = V3Dot(com_offset, m->normal);

                const m3 inv_inertia0 = sim[0]->world_inv_inertia;
                const m3 inv_inertia1 = sim[1]->world_inv_inertia;

		    	v3 ccp_c = V3Cross(ccp->r[0], cc->normal);	/* (r1 x n) */
		    	v3 ccp_Ic = M3V3Mul(inv_inertia0, ccp_c);	/* Inw(I_1)(r1 x n) */
		    	ccp->normal_mass = sim[0]->inv_mass + V3Dot(ccp_Ic, ccp_c);

		    	v3 tmp1 = V3Cross(ccp->r[0], cc->tangent[0]);
		    	v3 tmp3 = V3Cross(ccp->r[0], cc->tangent[1]);
		    	v3 tmp2 = M3V3Mul(inv_inertia0, tmp1);
		    	v3 tmp4 = M3V3Mul(inv_inertia0, tmp3);
		    	ccp->tangent_mass[0] = sim[0]->inv_mass + V3Dot(tmp1, tmp2);
		    	ccp->tangent_mass[1] = sim[0]->inv_mass + V3Dot(tmp3, tmp4);

		    	ccp_c = V3Cross(ccp->r[1], cc->normal);
		    	ccp_Ic = M3V3Mul(inv_inertia1, ccp_c);
		    	ccp->normal_mass += sim[1]->inv_mass + V3Dot(ccp_Ic, ccp_c);

		    	tmp1 = V3Cross(ccp->r[1], cc->tangent[0]);
		    	tmp3 = V3Cross(ccp->r[1], cc->tangent[1]);
		    	tmp2 = M3V3Mul(inv_inertia1, tmp1);
		    	tmp4 = M3V3Mul(inv_inertia1, tmp3);
		    	ccp->tangent_mass[0] += sim[1]->inv_mass + V3Dot(tmp1, tmp2);
		    	ccp->tangent_mass[1] += sim[1]->inv_mass + V3Dot(tmp3, tmp4);

		    	ccp->normal_mass = 1.0f / ccp->normal_mass;
		    	ccp->tangent_mass[0] = 1.0f / ccp->tangent_mass[0];
		    	ccp->tangent_mass[1] = 1.0f / ccp->tangent_mass[1];

		    	/* TODO: This will run immediately again on the first iteration of the solver,
		    	 * could somehow remove it here, but would make stuff more complex than needed
		    	 * at this current point. */
		    	v3 relative_velocity = V3Sub(bcomp[1]->linear_velocity, bcomp[0]->linear_velocity);
		    	relative_velocity = V3Add(relative_velocity, V3Cross(bcomp[1]->angular_velocity, ccp->r[1]));
		    	relative_velocity = V3Sub(relative_velocity, V3Cross(bcomp[0]->angular_velocity, ccp->r[0]));
		    	const f32 separating_velocity = V3Dot(cc->normal, relative_velocity);

                /*
                 *  Constraint (Speculative and Orindary): 
                 *       approach_velocity*timestep <= distance
                 * <=>  -separating_velocity*timestep <= F32Max(0.0, -m->depth[ccpi])
                 * <=>   separating_velocity >= F32Max(0.0, m->depth[ccpi] / timestep)
                 */
                const f32 separating_velocity_lower_bound = F32Min(0.0f, m->depth[ccpi] / pipeline->timestep);
                const f32 restitution_lower_bound = separating_velocity_lower_bound - g_solver_config->restitution_threshold;
                ccp->velocity_bias = (cc->restitution > 0.0f && separating_velocity < restitution_lower_bound)
                                   ? -separating_velocity*cc->restitution
                                   : separating_velocity_lower_bound;
		    }
        }

        /*
         * Canonical slot: a static or kinematic body sits in slot 1, so the static and kinematic stages find the
         * dynamic body in slot 0 with body 0's signs. The swap flips the axes and exchanges the levers; the point
         * impulses are scalars along the axes, com_separation and velocity_bias are products of two flipped
         * factors, so all keep their values, and a body never changes its motion, so the form is the same every
         * tick (warm start cache).
         */
        if (ds_ContactMotion(c) != DS_MOTION_DYNAMIC && ds_ContactNonDynamicIndex(c) == 0)
        {
            const u32 body_sim0 = ccomp->body_sim[0];
            ccomp->body_sim[0] = ccomp->body_sim[1];
            ccomp->body_sim[1] = body_sim0;
            for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
            {
                struct ds_ContactConstraint *cc = ccomp->cc + cci;
                cc->normal = V3Negate(cc->normal);
                cc->tangent[0] = V3Negate(cc->tangent[0]);
                cc->tangent[1] = V3Negate(cc->tangent[1]);
                for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
                {
                    struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;
                    const v3 r0 = ccp->r[0];
                    ccp->r[0] = ccp->r[1];
                    ccp->r[1] = r0;
                }
            }
        }
	}
    
    ProfZoneEnd;
}

void ds_ContactConstraintWarmupRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraph *cg = &pipeline->cgraph;
    struct ds_CGraphColor *color = cg->color + color_index;
    for (u32 ci = low; ci < high; ++ci)
	{			
        struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;

        struct ds_BodySim *sim[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[1]),       
        };

        struct ds_BodyCompute *bcomp[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[1]),
        };

        /*
         * TODO(perf, agent_notes/future_patches.txt item 16): prepare could store the manifold pointer in ds_ContactCompute
         * for this lookup and the store's: -4 % on those stages (linux-laptop 2026-11-14), but the compute grows 24 -> 32 B
         * for every iteration pass (unmeasured). Retest on other hardware and scenes.
         */
        const ds_Array(ds_SolverManifold) manifold = ds_SolverManifoldArray(pipeline, color->contact_pool.buf[ci]);
        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
    	    struct ds_ContactConstraint *cc = ccomp->cc + cci;
            const struct ds_SolverManifold *m = manifold.buf + cci;
            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
            {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;
                const v3 old_tangent_impulse = m->tangent_impulse[ccpi];

                ccp->normal_impulse = m->normal_impulse[ccpi];
                const f32 impulse_bound = cc->friction * ccp->normal_impulse;
                ccp->tangent_impulse[0] = V3Dot(cc->tangent[0], old_tangent_impulse);
                ccp->tangent_impulse[1] = V3Dot(cc->tangent[1], old_tangent_impulse);
                ccp->tangent_impulse[0] = F32Clamp(ccp->tangent_impulse[0], -impulse_bound, impulse_bound);
                ccp->tangent_impulse[1] = F32Clamp(ccp->tangent_impulse[1], -impulse_bound, impulse_bound);

                v3 total_cached_impulse = V3Scale(cc->normal, ccp->normal_impulse);
                total_cached_impulse = V3AddScaled(total_cached_impulse, cc->tangent[0], ccp->tangent_impulse[0]);
                total_cached_impulse = V3AddScaled(total_cached_impulse, cc->tangent[1], ccp->tangent_impulse[1]);

                bcomp[0]->linear_velocity = V3AddScaled(bcomp[0]->linear_velocity, total_cached_impulse, -sim[0]->inv_mass);
                bcomp[1]->linear_velocity = V3AddScaled(bcomp[1]->linear_velocity, total_cached_impulse, sim[1]->inv_mass);

                const v3 delta_w0 = M3V3Mul(sim[0]->world_inv_inertia, V3Cross(ccp->r[0], total_cached_impulse));
                bcomp[0]->angular_velocity = V3Sub(bcomp[0]->angular_velocity, delta_w0);

                const v3 delta_w1 = M3V3Mul(sim[1]->world_inv_inertia, V3Cross(ccp->r[1], total_cached_impulse));
                bcomp[1]->angular_velocity = V3Add(bcomp[1]->angular_velocity, delta_w1);
            }
        }
    }

    ProfZoneEnd;
}

void ds_ContactConstraintWarmupNonDynamicRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraph *cg = &pipeline->cgraph;
    struct ds_CGraphColor *color = cg->color + color_index;
    for (u32 ci = low; ci < high; ++ci)
	{			
        struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;
        /* the static or kinematic body is slot 1 (prepare's canonical slot); the cached impulses move the dynamic body only */
        ds_Assert(ccomp->body_sim[0] != ACTIVE_BODY_DUMMY_INDEX);
        const struct ds_BodySim *sim = active->body_sim_pool.buf + ccomp->body_sim[0];
        struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + ccomp->body_sim[0];
        const f32 inv_mass = sim->inv_mass;
        const m3 inv_inertia = sim->world_inv_inertia;

        const ds_Array(ds_SolverManifold) manifold = ds_SolverManifoldArray(pipeline, color->contact_pool.buf[ci]);
        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
    	    struct ds_ContactConstraint *cc = ccomp->cc + cci;
            const struct ds_SolverManifold *m = manifold.buf + cci;
            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
            {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;
                const v3 old_tangent_impulse = m->tangent_impulse[ccpi];

                ccp->normal_impulse = m->normal_impulse[ccpi];
                const f32 impulse_bound = cc->friction * ccp->normal_impulse;
                ccp->tangent_impulse[0] = V3Dot(cc->tangent[0], old_tangent_impulse);
                ccp->tangent_impulse[1] = V3Dot(cc->tangent[1], old_tangent_impulse);
                ccp->tangent_impulse[0] = F32Clamp(ccp->tangent_impulse[0], -impulse_bound, impulse_bound);
                ccp->tangent_impulse[1] = F32Clamp(ccp->tangent_impulse[1], -impulse_bound, impulse_bound);

                v3 total_cached_impulse = V3Scale(cc->normal, ccp->normal_impulse);
                total_cached_impulse = V3AddScaled(total_cached_impulse, cc->tangent[0], ccp->tangent_impulse[0]);
                total_cached_impulse = V3AddScaled(total_cached_impulse, cc->tangent[1], ccp->tangent_impulse[1]);

                bcomp->linear_velocity = V3AddScaled(bcomp->linear_velocity, total_cached_impulse, -inv_mass);
                const v3 delta_w0 = M3V3Mul(inv_inertia, V3Cross(ccp->r[0], total_cached_impulse));
                bcomp->angular_velocity = V3Sub(bcomp->angular_velocity, delta_w0);
            }
        }
    }

    ProfZoneEnd;
}

void ds_ContactConstraintIterateRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 cc_low, const u32 cc_high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;

    for (u32 ci = cc_low; ci < cc_high; ++ci)
	{			
	    struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;

        struct ds_BodySim *sim[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[1]),       
        };

        struct ds_BodyCompute *bcomp[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[1]),
        };

		/* solve friction constraints first, since normal constraints are more important */
        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
            struct ds_ContactConstraint *cc = ccomp->cc + cci;
            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
		    {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;
		    	const f32 impulse_bound = cc->friction * ccp->normal_impulse;
		    	for (u32 k = 0; k < 2; ++k)
		    	{
		    	    /* Calculate separating velocity at point: JV */
		    	    v3 relative_velocity = V3Sub(bcomp[1]->linear_velocity, bcomp[0]->linear_velocity);
		    	    relative_velocity = V3Add(relative_velocity, V3Cross(bcomp[1]->angular_velocity, ccp->r[1]));
		    	    relative_velocity = V3Sub(relative_velocity, V3Cross(bcomp[0]->angular_velocity, ccp->r[0]));
		    	    const f32 separating_velocity = V3Dot(cc->tangent[k], relative_velocity);

		    	    /* update constraint point tangent impulse */
		    	    f32 delta_impulse = -ccp->tangent_mass[k] * separating_velocity;
		    	    const f32 old_impulse = ccp->tangent_impulse[k];
		    	    ccp->tangent_impulse[k] = F32Clamp(ccp->tangent_impulse[k] + delta_impulse, -impulse_bound, impulse_bound);
		    	    delta_impulse = ccp->tangent_impulse[k] - old_impulse;

		    	    /* update body velocities */
		    	    const v3 impulse = V3Scale(cc->tangent[k], delta_impulse);

		    	    const v3 delta_w0 = M3V3Mul(sim[0]->world_inv_inertia, V3Cross(ccp->r[0], impulse));
		    	    bcomp[0]->linear_velocity = V3AddScaled(bcomp[0]->linear_velocity, impulse, -sim[0]->inv_mass);
		    	    bcomp[0]->angular_velocity = V3Sub(bcomp[0]->angular_velocity, delta_w0);

		    	    const v3 delta_w1 = M3V3Mul(sim[1]->world_inv_inertia, V3Cross(ccp->r[1], impulse));
		    	    bcomp[1]->linear_velocity = V3AddScaled(bcomp[1]->linear_velocity, impulse, sim[1]->inv_mass);
		    	    bcomp[1]->angular_velocity = V3Add(bcomp[1]->angular_velocity, delta_w1);
                }
		    }

            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
		    {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;

		    	/* Calculate separating velocity at point: JV */
		    	v3 relative_velocity = V3Sub(bcomp[1]->linear_velocity, bcomp[0]->linear_velocity);
		    	relative_velocity = V3Add(relative_velocity, V3Cross(bcomp[1]->angular_velocity, ccp->r[1]));
		    	relative_velocity = V3Sub(relative_velocity, V3Cross(bcomp[0]->angular_velocity, ccp->r[0]));
		    	const f32 separating_velocity = V3Dot(cc->normal, relative_velocity);

		    	/* update constraint point normal impulse */
		    	f32 delta_impulse = ccp->normal_mass * (ccp->velocity_bias - separating_velocity);
		    	const f32 old_impulse = ccp->normal_impulse;
		    	ccp->normal_impulse = F32Max(0.0f, ccp->normal_impulse + delta_impulse);
		    	delta_impulse = ccp->normal_impulse - old_impulse;

		    	/* update body velocities */
		    	const v3 impulse = V3Scale(cc->normal, delta_impulse);

		    	const v3 delta_w0 = M3V3Mul(sim[0]->world_inv_inertia, V3Cross(ccp->r[0], impulse));
		    	bcomp[0]->linear_velocity = V3AddScaled(bcomp[0]->linear_velocity, impulse, -sim[0]->inv_mass);
		    	bcomp[0]->angular_velocity = V3Sub(bcomp[0]->angular_velocity, delta_w0);

		    	const v3 delta_w1 = M3V3Mul(sim[1]->world_inv_inertia, V3Cross(ccp->r[1], impulse));
		    	bcomp[1]->linear_velocity = V3AddScaled(bcomp[1]->linear_velocity, impulse, sim[1]->inv_mass);
		    	bcomp[1]->angular_velocity = V3Add(bcomp[1]->angular_velocity, delta_w1);
            }
        }
    }

    ProfZoneEnd;
}

void ds_ContactConstraintIterateStaticRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 cc_low, const u32 cc_high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;

    for (u32 ci = cc_low; ci < cc_high; ++ci)
    {
        struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;
        /* the static body is slot 1 (prepare's canonical slot); its terms are dropped */
        ds_Assert(ccomp->body_sim[0] != ACTIVE_BODY_DUMMY_INDEX && ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX);
        const struct ds_BodySim *sim = active->body_sim_pool.buf + ccomp->body_sim[0];
        struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + ccomp->body_sim[0];
        const f32 inv_mass = sim->inv_mass;
        const m3 inv_inertia = sim->world_inv_inertia;

        /* solve friction constraints first, since normal constraints are more important */
        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
            struct ds_ContactConstraint *cc = ccomp->cc + cci;
            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
            {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;
                const v3 r = ccp->r[0];
                const f32 impulse_bound = cc->friction * ccp->normal_impulse;
                for (u32 k = 0; k < 2; ++k)
                {
                    /* body 0's row: the relative velocity is -(v0 + w0 x r0), the sign taken on the scalar */
                    const v3 velocity = V3Add(bcomp->linear_velocity, V3Cross(bcomp->angular_velocity, r));
                    const f32 separating_velocity = -V3Dot(cc->tangent[k], velocity);

                    f32 delta_impulse = -ccp->tangent_mass[k] * separating_velocity;
                    const f32 old_impulse = ccp->tangent_impulse[k];
                    ccp->tangent_impulse[k] = F32Clamp(ccp->tangent_impulse[k] + delta_impulse, -impulse_bound, impulse_bound);
                    delta_impulse = ccp->tangent_impulse[k] - old_impulse;

                    const v3 impulse = V3Scale(cc->tangent[k], delta_impulse);
                    bcomp->linear_velocity = V3AddScaled(bcomp->linear_velocity, impulse, -inv_mass);
                    bcomp->angular_velocity = V3Sub(bcomp->angular_velocity, M3V3Mul(inv_inertia, V3Cross(r, impulse)));
                }
            }

            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
            {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;
                const v3 r = ccp->r[0];
                const v3 velocity = V3Add(bcomp->linear_velocity, V3Cross(bcomp->angular_velocity, r));
                const f32 separating_velocity = -V3Dot(cc->normal, velocity);

                f32 delta_impulse = ccp->normal_mass * (ccp->velocity_bias - separating_velocity);
                const f32 old_impulse = ccp->normal_impulse;
                ccp->normal_impulse = F32Max(0.0f, ccp->normal_impulse + delta_impulse);
                delta_impulse = ccp->normal_impulse - old_impulse;

                const v3 impulse = V3Scale(cc->normal, delta_impulse);
                bcomp->linear_velocity = V3AddScaled(bcomp->linear_velocity, impulse, -inv_mass);
                bcomp->angular_velocity = V3Sub(bcomp->angular_velocity, M3V3Mul(inv_inertia, V3Cross(r, impulse)));
            }
        }
    }

    ProfZoneEnd;
}

void ds_ContactConstraintIterateKinematicRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 cc_low, const u32 cc_high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;

    for (u32 ci = cc_low; ci < cc_high; ++ci)
    {
        struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;
        /* the kinematic body is slot 1 (prepare's canonical slot); its velocity is read, only the dynamic body is written */
        ds_Assert(ccomp->body_sim[0] != ACTIVE_BODY_DUMMY_INDEX && ccomp->body_sim[1] != ACTIVE_BODY_DUMMY_INDEX);
        const struct ds_BodySim *sim = active->body_sim_pool.buf + ccomp->body_sim[0];
        struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + ccomp->body_sim[0];
        const struct ds_BodyCompute *kinematic = active->body_compute_pool.buf + ccomp->body_sim[1];
        const f32 inv_mass = sim->inv_mass;
        const m3 inv_inertia = sim->world_inv_inertia;

        /* solve friction constraints first, since normal constraints are more important */
        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
            struct ds_ContactConstraint *cc = ccomp->cc + cci;
            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
            {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;
                const f32 impulse_bound = cc->friction * ccp->normal_impulse;
                for (u32 k = 0; k < 2; ++k)
                {
                    v3 relative_velocity = V3Sub(kinematic->linear_velocity, bcomp->linear_velocity);
                    relative_velocity = V3Add(relative_velocity, V3Cross(kinematic->angular_velocity, ccp->r[1]));
                    relative_velocity = V3Sub(relative_velocity, V3Cross(bcomp->angular_velocity, ccp->r[0]));
                    const f32 separating_velocity = V3Dot(cc->tangent[k], relative_velocity);

                    f32 delta_impulse = -ccp->tangent_mass[k] * separating_velocity;
                    const f32 old_impulse = ccp->tangent_impulse[k];
                    ccp->tangent_impulse[k] = F32Clamp(ccp->tangent_impulse[k] + delta_impulse, -impulse_bound, impulse_bound);
                    delta_impulse = ccp->tangent_impulse[k] - old_impulse;

                    const v3 impulse = V3Scale(cc->tangent[k], delta_impulse);
                    const v3 delta_w0 = M3V3Mul(inv_inertia, V3Cross(ccp->r[0], impulse));
                    bcomp->linear_velocity = V3AddScaled(bcomp->linear_velocity, impulse, -inv_mass);
                    bcomp->angular_velocity = V3Sub(bcomp->angular_velocity, delta_w0);
                }
            }

            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
            {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;

                v3 relative_velocity = V3Sub(kinematic->linear_velocity, bcomp->linear_velocity);
                relative_velocity = V3Add(relative_velocity, V3Cross(kinematic->angular_velocity, ccp->r[1]));
                relative_velocity = V3Sub(relative_velocity, V3Cross(bcomp->angular_velocity, ccp->r[0]));
                const f32 separating_velocity = V3Dot(cc->normal, relative_velocity);

                f32 delta_impulse = ccp->normal_mass * (ccp->velocity_bias - separating_velocity);
                const f32 old_impulse = ccp->normal_impulse;
                ccp->normal_impulse = F32Max(0.0f, ccp->normal_impulse + delta_impulse);
                delta_impulse = ccp->normal_impulse - old_impulse;

                const v3 impulse = V3Scale(cc->normal, delta_impulse);
                const v3 delta_w0 = M3V3Mul(inv_inertia, V3Cross(ccp->r[0], impulse));
                bcomp->linear_velocity = V3AddScaled(bcomp->linear_velocity, impulse, -inv_mass);
                bcomp->angular_velocity = V3Sub(bcomp->angular_velocity, delta_w0);
            }
        }
    }

    ProfZoneEnd;
}

void ds_PositionConstraintInitAndCacheImpulsesRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraph *cg = &pipeline->cgraph;
    struct ds_CGraphColor *color = cg->color + color_index;
    struct arena *frame = pipeline->runtime.worker[ds_ThreadSelfIndex()].frame;

    /* the levers leave world axes below */
    if (pipeline->runtime.draw_config.draw_constraint_points || pipeline->runtime.draw_config.draw_contact_forces)
    {
        ds_ContactDrawRange(pipeline, color_index, low, high);
    }

    for (u32 ci = low; ci < high; ++ci)
    {			
        struct ds_Contact *c = pipeline->contact_pool.buf + color->contact_pool.buf[ci];
        struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;
        struct ds_BodySim *sim[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[1]),       
        };

        struct ds_BodyCompute *bcomp[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[1]),
        };

        const ds_Array(ds_SolverManifold) manifold = ds_SolverManifoldArray(pipeline, color->contact_pool.buf[ci]);
        ds_Assert(manifold.length == ccomp->cc_count);
        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
            struct ds_ContactConstraint *cc = ccomp->cc + cci;
            struct ds_SolverManifold *pm = manifold.buf + cci;


            /*
             * The levers are world vectors of the step's start rotation R_s: r = R_s r_b. The position solver
             * stores the body vector r_b = R_s^T r and rotates it by the current rotation, which starts at the
             * integrated one R_e, so its levers move with the step's rotation (converting with R_e^T instead
             * would give back r unrotated).
             */
            const q sim_inv_rotation[2] =
            {
                QConj(sim[0]->world.rotation),
                QConj(sim[1]->world.rotation),
            };
		    for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
		    {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;
                ccp->r[0] = QUnitRotate(sim_inv_rotation[0], ccp->r[0]);
                ccp->r[1] = QUnitRotate(sim_inv_rotation[1], ccp->r[1]);

                pm->normal_impulse[ccpi] = ccp->normal_impulse;
                pm->tangent_impulse[ccpi] = V3AddScaled(V3Scale(cc->tangent[0], ccp->tangent_impulse[0]), cc->tangent[1], ccp->tangent_impulse[1]);
            }
        }
    }

    ProfZoneEnd;
} 

/*
 * Joint stages. Each resolves the two bodies the way the contact stages do: a static body maps to
 * ACTIVE_BODY_DUMMY_INDEX and the thread-local zero-mass sims; a kinematic body 1 is its real, shared slot. Every
 * joint type stores into body 1 only when it is dynamic. The per-type work is the switch; a type with no
 * case yet is skipped.
 */
void ds_JointConstraintInitRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;
    for (u32 ji = low; ji < high; ++ji)
    {
        struct ds_JointSim *jsim = color->joint_sim_pool.buf + ji;
        const struct ds_Joint *joint = pipeline->joint_pool.buf + jsim->joint;
        const struct ds_Body *b[2] = { pipeline->body_pool.buf + joint->body[0], pipeline->body_pool.buf + joint->body[1] };

        /* canonical slot (ds_JointAdd): a static body is body 1 */
        ds_Assert(ds_BodyDynamicCheck(b[0]));
        jsim->body_sim[0] = b[0]->sim;
        jsim->body_sim[1] = ds_JointStaticCheck(joint) ? ACTIVE_BODY_DUMMY_INDEX : b[1]->sim;

        /*
         * The real sims, a static body's from the static set: the prepare needs its pose, which the dummy lacks.
         * Static sims carry zero inverse mass and inertia, so the mass terms read the same as from the dummy. The
         * later stages take the dummies (zero velocity write sink), as the contact stages do.
         */
        struct ds_BodySim *bsim[2] =
        {
            pipeline->solver_set_pool.buf[b[0]->set].body_sim_pool.buf + b[0]->sim,
            pipeline->solver_set_pool.buf[b[1]->set].body_sim_pool.buf + b[1]->sim,
        };

        struct ds_BodyCompute *bcomp[2] =
        {
            active->body_compute_pool.buf + jsim->body_sim[0],
            ((jsim->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + jsim->body_sim[1]),
        };

        switch (jsim->type)
        {
            case DS_JOINT_TYPE_DISTANCE:
            {
                ds_DistanceJointConstraintInit(jsim, bcomp, bsim, pipeline->timestep);
            } break;

            case DS_JOINT_TYPE_MOUSE:
            {
                ds_MouseJointConstraintInit(jsim, bcomp, bsim, pipeline->timestep);
            } break;

            default:
            {
            } break;
        }
    }

    ProfZoneEnd;
}

void ds_JointConstraintWarmupRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;
    for (u32 ji = low; ji < high; ++ji)
    {
        struct ds_JointSim *jsim = color->joint_sim_pool.buf + ji;

        struct ds_BodySim *bsim[2] =
        {
            ((jsim->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + jsim->body_sim[0]),
            ((jsim->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + jsim->body_sim[1]),
        };

        struct ds_BodyCompute *bcomp[2] =
        {
            ((jsim->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + jsim->body_sim[0]),
            ((jsim->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + jsim->body_sim[1]),
        };

        switch (jsim->type)
        {
            case DS_JOINT_TYPE_DISTANCE:
            {
                ds_DistanceJointConstraintWarmup(jsim, bcomp, bsim);
            } break;

            case DS_JOINT_TYPE_MOUSE:
            {
                ds_MouseJointConstraintWarmup(jsim, bcomp, bsim);
            } break;

            default:
            {
            } break;
        }
    }

    ProfZoneEnd;
}

void ds_JointConstraintIterateRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;
    for (u32 ji = low; ji < high; ++ji)
    {
        struct ds_JointSim *jsim = color->joint_sim_pool.buf + ji;

        struct ds_BodySim *bsim[2] =
        {
            ((jsim->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + jsim->body_sim[0]),
            ((jsim->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + jsim->body_sim[1]),
        };

        struct ds_BodyCompute *bcomp[2] =
        {
            ((jsim->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + jsim->body_sim[0]),
            ((jsim->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + jsim->body_sim[1]),
        };

        switch (jsim->type)
        {
            case DS_JOINT_TYPE_DISTANCE:
            {
                ds_DistanceJointConstraintIterate(jsim, bcomp, bsim);
            } break;

            case DS_JOINT_TYPE_MOUSE:
            {
                ds_MouseJointConstraintIterate(jsim, bcomp, bsim);
            } break;

            default:
            {
            } break;
        }
    }

    ProfZoneEnd;
}

void ds_JointPositionConstraintIterateRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;
    for (u32 ji = low; ji < high; ++ji)
    {
        struct ds_JointSim *jsim = color->joint_sim_pool.buf + ji;

        struct ds_BodySim *bsim[2] =
        {
            ((jsim->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + jsim->body_sim[0]),
            ((jsim->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + jsim->body_sim[1]),
        };

        struct ds_BodyCompute *bcomp[2] =
        {
            ((jsim->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + jsim->body_sim[0]),
            ((jsim->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + jsim->body_sim[1]),
        };

        switch (jsim->type)
        {
            case DS_JOINT_TYPE_DISTANCE:
            {
                ds_DistanceJointPositionConstraintIterate(jsim, bcomp, bsim);
            } break;

            default:
            {
            } break;
        }
    }

    ProfZoneEnd;
}

void ds_PositionConstraintIterateRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{    
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;

    for (u32 ci = low; ci < high; ++ci)
	{			
	    struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;

        struct ds_BodySim *sim[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_body_sim : active->body_sim_pool.buf + ccomp->body_sim[1]),       
        };

        struct ds_BodyCompute *bcomp[2] =
        {
            ((ccomp->body_sim[0] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[0]),
            ((ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX) ? &tl_static_bcomp : active->body_compute_pool.buf + ccomp->body_sim[1]),
        };

        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
            struct ds_ContactConstraint *cc = ccomp->cc + cci;
            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
	        {
	        	struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;

		        const m3 rot0 = M3QUnit(bcomp[0]->rotation);
		        const m3 inv_inertia0 = M3Mul(M3Mul(rot0, sim[0]->local_inv_inertia), M3Transpose(rot0));
		        sim[0]->world_inv_inertia = inv_inertia0;

		        const m3 rot1 = M3QUnit(bcomp[1]->rotation);
		        const m3 inv_inertia1 = M3Mul(M3Mul(rot1, sim[1]->local_inv_inertia), M3Transpose(rot1));
		        sim[1]->world_inv_inertia = inv_inertia1;

                const v3 r0 = QUnitRotate(bcomp[0]->rotation, ccp->r[0]);
                const v3 r1 = QUnitRotate(bcomp[1]->rotation, ccp->r[1]);

		    	const v3 rn0 = V3Cross(r0, cc->normal);
		    	const v3 rn1 = V3Cross(r1, cc->normal);

                /* inverse effective mass? */
                const f32 K = sim[0]->inv_mass + sim[1]->inv_mass + V3Dot(M3V3Mul(inv_inertia0, rn0), rn0) + V3Dot(M3V3Mul(inv_inertia1, rn1), rn1);

                /* constraint */
                /*
                 * p_i = com_i + r_i with com_i = com_i(step start) + delta_position_i:
                 *      distance = dot(p1 - p0, n)
                 *               = com_separation + dot((delta_position_1 - delta_position_0) + (r1 - r0), n)
                 */
                const v3 delta = V3Add(V3Sub(bcomp[1]->delta_position, bcomp[0]->delta_position), V3Sub(r1, r0));
                const f32 distance = ccp->com_separation + V3Dot(delta, cc->normal);
                const f32 biased_slop_distance = g_solver_config->baumgarte_constant * (distance + g_solver_config->linear_slop);

                const f32 C = F32Clamp(biased_slop_distance, -g_solver_config->max_linear_correction, 0.0f);

                /* one body is dynamic with mass, so K >= its inv_mass > 0 */
                ds_Assert(K > 0.0f);
                const f32 impulse = -C/K;

                const v3 impulse_vector = V3Scale(cc->normal, impulse);
                bcomp[0]->delta_position = V3AddScaled(bcomp[0]->delta_position, impulse_vector, -sim[0]->inv_mass);
                bcomp[1]->delta_position = V3AddScaled(bcomp[1]->delta_position, impulse_vector,  sim[1]->inv_mass);
                /* flipped cross for correct sign! */
                /* instantaneous torque, assume delta_t = 1 */
                const v3 w0 = M3V3Mul(inv_inertia0, V3Cross(impulse_vector, r0));
                /* Taylor expansion for sin, cos around 0 yields following approximation */
                const q quat_angle0 = Q(w0.x/2.0f, w0.y/2.0f, w0.z/2.0f, 1.0f);
                bcomp[0]->rotation = QNormalize(QMul(quat_angle0, bcomp[0]->rotation));

                const v3 w1 = M3V3Mul(inv_inertia1, V3Cross(r1, impulse_vector));
                const q quat_angle1 = Q(w1.x/2.0f, w1.y/2.0f, w1.z/2.0f, 1.0f);
                bcomp[1]->rotation = QNormalize(QMul(quat_angle1, bcomp[1]->rotation));
            }
        }
    }

    ProfZoneEnd;
}

void ds_PositionConstraintIterateStaticRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;

    for (u32 ci = low; ci < high; ++ci)
    {
        struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;
        /* the static body is slot 1 (prepare's canonical slot); its lever stays as stored, it does not rotate */
        ds_Assert(ccomp->body_sim[0] != ACTIVE_BODY_DUMMY_INDEX && ccomp->body_sim[1] == ACTIVE_BODY_DUMMY_INDEX);
        struct ds_BodySim *sim = active->body_sim_pool.buf + ccomp->body_sim[0];
        struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + ccomp->body_sim[0];
        const f32 inv_mass = sim->inv_mass;

        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
            struct ds_ContactConstraint *cc = ccomp->cc + cci;
            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
            {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;

                const m3 rot = M3QUnit(bcomp->rotation);
                const m3 inv_inertia = M3Mul(M3Mul(rot, sim->local_inv_inertia), M3Transpose(rot));
                sim->world_inv_inertia = inv_inertia;

                const v3 r0 = QUnitRotate(bcomp->rotation, ccp->r[0]);
                const v3 r1 = ccp->r[1];
                const v3 rn0 = V3Cross(r0, cc->normal);
                const f32 K = inv_mass + V3Dot(M3V3Mul(inv_inertia, rn0), rn0);

                /* distance = com_separation + dot((r1 - r0) - delta_position_0, n): body 1 does not move */
                const v3 delta = V3Sub(V3Sub(r1, r0), bcomp->delta_position);
                const f32 distance = ccp->com_separation + V3Dot(delta, cc->normal);
                const f32 biased_slop_distance = g_solver_config->baumgarte_constant * (distance + g_solver_config->linear_slop);

                const f32 C = F32Clamp(biased_slop_distance, -g_solver_config->max_linear_correction, 0.0f);

                /* one body is dynamic with mass, so K >= its inv_mass > 0 */
                ds_Assert(K > 0.0f);
                const f32 impulse = -C/K;

                const v3 impulse_vector = V3Scale(cc->normal, impulse);
                bcomp->delta_position = V3AddScaled(bcomp->delta_position, impulse_vector, -inv_mass);
                /* flipped cross for body 0's sign; instantaneous torque, assume delta_t = 1; small angle quaternion */
                const v3 w0 = M3V3Mul(inv_inertia, V3Cross(impulse_vector, r0));
                const q quat_angle0 = Q(w0.x/2.0f, w0.y/2.0f, w0.z/2.0f, 1.0f);
                bcomp->rotation = QNormalize(QMul(quat_angle0, bcomp->rotation));
            }
        }
    }

    ProfZoneEnd;
}

void ds_PositionConstraintIterateKinematicRange(struct ds_Dynamics *pipeline, const u32 color_index, const u32 low, const u32 high)
{
    ProfZone;

    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    struct ds_CGraphColor *color = pipeline->cgraph.color + color_index;

    for (u32 ci = low; ci < high; ++ci)
    {
        struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + ci;
        /* the kinematic body is slot 1 (prepare's canonical slot); its integrated pose is read, only the dynamic body is written */
        ds_Assert(ccomp->body_sim[0] != ACTIVE_BODY_DUMMY_INDEX && ccomp->body_sim[1] != ACTIVE_BODY_DUMMY_INDEX);
        struct ds_BodySim *sim = active->body_sim_pool.buf + ccomp->body_sim[0];
        struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + ccomp->body_sim[0];
        const struct ds_BodyCompute *kinematic = active->body_compute_pool.buf + ccomp->body_sim[1];
        const f32 inv_mass = sim->inv_mass;

        for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
        {
            struct ds_ContactConstraint *cc = ccomp->cc + cci;
            for (u32 ccpi = 0; ccpi < cc->ccp_count; ++ccpi)
            {
                struct ds_ContactConstraintPoint *ccp = cc->ccp + ccpi;

                const m3 rot = M3QUnit(bcomp->rotation);
                const m3 inv_inertia = M3Mul(M3Mul(rot, sim->local_inv_inertia), M3Transpose(rot));
                sim->world_inv_inertia = inv_inertia;

                const v3 r0 = QUnitRotate(bcomp->rotation, ccp->r[0]);
                const v3 r1 = QUnitRotate(kinematic->rotation, ccp->r[1]);
                const v3 rn0 = V3Cross(r0, cc->normal);
                const f32 K = inv_mass + V3Dot(M3V3Mul(inv_inertia, rn0), rn0);

                /* distance = com_separation + dot((delta_position_1 - delta_position_0) + (r1 - r0), n) */
                const v3 delta = V3Add(V3Sub(kinematic->delta_position, bcomp->delta_position), V3Sub(r1, r0));
                const f32 distance = ccp->com_separation + V3Dot(delta, cc->normal);
                const f32 biased_slop_distance = g_solver_config->baumgarte_constant * (distance + g_solver_config->linear_slop);

                const f32 C = F32Clamp(biased_slop_distance, -g_solver_config->max_linear_correction, 0.0f);

                /* the dynamic body has mass, so K >= its inv_mass > 0 */
                ds_Assert(K > 0.0f);
                const f32 impulse = -C/K;

                const v3 impulse_vector = V3Scale(cc->normal, impulse);
                bcomp->delta_position = V3AddScaled(bcomp->delta_position, impulse_vector, -inv_mass);
                /* flipped cross for body 0's sign; instantaneous torque, assume delta_t = 1; small angle quaternion */
                const v3 w0 = M3V3Mul(inv_inertia, V3Cross(impulse_vector, r0));
                const q quat_angle0 = Q(w0.x/2.0f, w0.y/2.0f, w0.z/2.0f, 1.0f);
                bcomp->rotation = QNormalize(QMul(quat_angle0, bcomp->rotation));
            }
        }
    }

    ProfZoneEnd;
}
