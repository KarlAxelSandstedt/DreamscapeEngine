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

#ifndef __DS_DYNAMICS_H__
#define __DS_DYNAMICS_H__

#ifdef __cplusplus
extern "C" { 
#endif

#include "ds_allocator.h"
#include "ds_math.h"
#include "ds_list.h"
#include "ds_collision.h"
#include "ds_hash_map.h"
#include "ds_bitset.h"
#include "ds_job.h"
#include "ds_renderer.h"

//TODO 
struct ds_Dynamics;
struct ds_Body;
struct ds_Island;
struct ds_ProxyRange;

/*
ds_NumericsConfig
==================
ds_NumericsConfig stores configurable values to be used in numerical calculations.
*/

#define DS_UNIT_M	1.0f
#define DS_UNIT_DM	0.1f
#define DS_UNIT_CM	0.01f
#define DS_UNIT_MM	0.001f

struct ds_NumericsConfig
{
    /* Max s_SatCache count per contact (Applies to mesh contacts in which we cache triangle ops)  */
    u32 cache_count_max;

    /*
     * Capsule vs capsule: maximum degrees between the two cores for a two-point (side by side) manifold.
     * Derived: tan^2 of the angle; the cores are parallel iff |e_xz|^2 < tan_sq * e_y^2 (e = core 1's axis in
     * capsule 0's frame, core 0 along y).
     */
    f32 capsule_parallel_max_degrees;
    f32 capsule_parallel_tan_sq;

    /*
     * Hull vs capsule (shallow): maximum degrees between the GJK normal and the reference face's normal for
     * clipping the core to that face (two points). Derived: cos of the angle; aligned iff n_face . n > cos.
     */
    f32 face_parallel_max_degrees;
    f32 face_parallel_cos;

    /*
     * Edge-edge SAT queries (hull-capsule, hull-hull, hull-triangle): maximum degrees between two edges (hull
     * edges, a capsule core, triangle edges) for them to count as parallel and be skipped (their cross product is
     * noise).
     * Derived: sin^2 of the angle; parallel iff |d1 x d2|^2 < sin_sq * |d1|^2 |d2|^2.
     */
    f32 edge_parallel_max_degrees;
    f32 edge_parallel_sin_sq;

    /*
     * SAT face vs edge choice (hull-capsule, hull-hull, hull-triangle): the edge contact replaces the face
     * contact only if it separates more by this margin (m). Biases towards the face (two points, stable normal)
     * so rounding can't flip the choice every tick. Absolute (Box3D: linear slop, 0.005 m).
     */
    f32 sat_face_bias;

    /*
     * SAT cache (sat_CacheTryReuse): a cached contact is rebuilt from its features and reused while its depth moved by
     * less than this (m) since the last tick (Box3D: linear slop). A cached separating axis is reused while it
     * separates.
     */
    f32 sat_cache_tolerance;

    /* Max GJK iterations (support point evaluations) per distance query; at least 1 */
    u32 gjk_max_iterations;

    u32 geometric_mover_max_iterations;
    f32 geometric_mover_tolerance;
    u32 geometric_mover_solver_iterations;

    u32 toi_max_iterations;
    u32 toi_root_max_iterations;

    f32 proxy_margin_min;
    f32 proxy_margin_scale;
};
extern struct ds_NumericsConfig *g_numerics_config;

/* Return default config */
struct ds_NumericsConfig    ds_NumericsConfigDefault(void);
/* Return a valid and derived config from the provided config. */
struct ds_NumericsConfig    ds_NumericsConfigDerive(const struct ds_NumericsConfig *config);
/* Set global config. */
void                        ds_NumericsConfigPush(struct ds_NumericsConfig *config);
/* Clear global config. */
void                        ds_NumericsConfigPop(void);
/* Return the required size in bits when serializing the config (bit-packed). */
u64                         ds_NumericsConfigSerializeBitPackedSize(const struct ds_NumericsConfig *config);
/* Serialize the config bit-packed. WARNING: Assumes config fits in the stream. */
void                        ds_NumericsConfigSerializeBitPacked(struct SS *ss, const struct ds_NumericsConfig *config);
/* Returns 1 on success. On failure return 0 (bad stream, another version; config zeroed) and reset the stream position. */
u32                         ds_NumericsConfigTryDeserializeBitPacked(struct SS *ss, struct ds_NumericsConfig *config);


/*
ds_DynamicsProfile
==================
The tick's timings, ns: the frame and each of its five phases (start, end, duration), filled by ds_DynamicsTick.
*/

struct ds_DynamicsProfile
{
    /* Simulation frame timings (ns) */
    u64 ns_frame_start;           
    u64 ns_frame_end;           
    u64 ns_frame_duration;           

    /* Broadphase timings (ns) */
    u64 ns_broadphase_start;
    u64 ns_broadphase_end;
    u64 ns_broadphase_duration; 

    /* Narrowphase timings (ns) */
    u64 ns_narrowphase_start;
    u64 ns_narrowphase_end;
    u64 ns_narrowphase_duration;

    /* Solverphase timings (ns) */
    u64 ns_solverphase_start;             
    u64 ns_solverphase_end;               
    u64 ns_solverphase_duration;          

    /* DBVH rebuilding / updating timings (ns) */
    u64 ns_rebuildphase_start;    
    u64 ns_rebuildphase_end;    
    u64 ns_rebuildphase_duration;    

    /* Contact removal timings (ns) */
    u64 ns_removalphase_start;    
    u64 ns_removalphase_end;    
    u64 ns_removalphase_duration;    
};

/* print the frame's duration and each phase's duration and share of it, in ms, to file */
void    ds_DynamicsProfilePrint(FILE *file, const struct ds_DynamicsProfile *profile);

/*
ds_Id
=====
Opaque generation-based handles for user-facing structures. Two layouts in 64 bits:
    ds_Id   (bits 48..63 generation, 32..47 unused, 0..31 index): ds_ShapeId, ds_BodyId, ds_IslandId, ds_JointId,
            and ds_Id itself (the editor's nodes)
    ds_IdF  (frequent: bits 32..63 generation, 0..31 index), for slots that are removed and reused often:
            ds_ContactId
Every handle type T has the same functions, generated by DS_DEFINE_ID:
    TInit(index, generation)        the handle; the generation must fit the layout (asserted)
    TIndex(id), TGeneration(id)
    TNull()                         the null handle (every bit set); TNullCheck(id): 1 if id is null
    TEqual(a, b)                    1 if the handles are the same
    TNextGeneration(id)             the same index, generation + 1 (wraps to 0 at the layout's width, silently)
*/

#define DS_ID_GENERATION_SHIFT      48
#define DS_ID_GENERATION_MAX        0xffffu
#define DS_IDF_GENERATION_SHIFT     32
#define DS_IDF_GENERATION_MAX       0xffffffffu

#define DS_DEFINE_ID(T, GENERATION_SHIFT, GENERATION_MAX)                                                         \
typedef struct T { u64 val; } T;                                                                                  \
static ds_ForceInline T T##Init(const u32 index, const u32 generation)                                            \
{                                                                                                                 \
    ds_Assert(generation <= GENERATION_MAX);                                                                      \
    return (T) { (((u64) generation) << GENERATION_SHIFT) | (u64) index };                                        \
}                                                                                                                 \
static ds_ForceInline u32 T##Index(const T id)              { return (u32) id.val; }                              \
static ds_ForceInline u32 T##Generation(const T id)         { return (u32) (id.val >> GENERATION_SHIFT); }        \
static ds_ForceInline T T##Null(void)                       { return (T) { U64_MAX }; }                           \
static ds_ForceInline u32 T##NullCheck(const T id)          { return id.val == U64_MAX; }                         \
static ds_ForceInline u32 T##Equal(const T a, const T b)    { return a.val == b.val; }                            \
static ds_ForceInline T T##NextGeneration(const T id)       { return (T) { id.val + (((u64) 1) << GENERATION_SHIFT) }; }

DS_DEFINE_ID(ds_Id,         DS_ID_GENERATION_SHIFT,  DS_ID_GENERATION_MAX)
DS_DEFINE_ID(ds_IdF,        DS_IDF_GENERATION_SHIFT, DS_IDF_GENERATION_MAX)
DS_DEFINE_ID(ds_ShapeId,    DS_ID_GENERATION_SHIFT,  DS_ID_GENERATION_MAX)
DS_DEFINE_ID(ds_BodyId,     DS_ID_GENERATION_SHIFT,  DS_ID_GENERATION_MAX)
DS_DEFINE_ID(ds_IslandId,   DS_ID_GENERATION_SHIFT,  DS_ID_GENERATION_MAX)
DS_DEFINE_ID(ds_JointId,    DS_ID_GENERATION_SHIFT,  DS_ID_GENERATION_MAX)
DS_DEFINE_ID(ds_ContactId,  DS_IDF_GENERATION_SHIFT, DS_IDF_GENERATION_MAX)

/*
Motion
======
Whether a body is static, dynamic or kinematic: bits 0-1 of the flags of a body (and of its sim and compute), of a
shape (its body's motion), of a contact and of a joint. A contact or joint has the motion of its least mobile body:
static if one body is static, kinematic if one is kinematic, dynamic if both are. ds_Dynamics.bvh is indexed by it.
*/
#define DS_MOTION_STATIC        ((u32) 0)
#define DS_MOTION_DYNAMIC       ((u32) 1)
#define DS_MOTION_KINEMATIC     ((u32) 2)
#define DS_MOTION_MASK          ((u32) 3)
/* bit 2 of the same flags: a mesh shape, a contact with a mesh shape; reserved in bodies and joints */
#define DS_CONCAVE              ((u32) 1 << 2)

/*
ds_External
===========
*/
#define DS_EXTERNAL_ID_NULL     U64_MAX

struct ds_External
{
    u64     id;
};
DEFINE_CPOOL_STRUCT(ds_External);

/*
ds_ShapeAuxilliary
==================
*/
struct ds_ShapeAuxilliary
{
    struct ds_External      external;
};
DEFINE_CPOOL_STRUCT(ds_ShapeAuxilliary);

/*
ds_Shape
========
ds_Shapes are convex building blocks for constructing a ds_Body. The structure
describes the volume's physical properties and its orientation within the local
frame of the body. A non-convex ds_Body can be constructed by using multiple 
ds_Shapes.


::: Internals :::
When a user wishes to add a shape to a body, we will be working in some arbitrary 
space. For example, If we are working within blender and constructing our rigid
body by placing and rotating a set of shapes. Then, our arbitrary space is the one 
within blender. When we place this body within our world, we expect each sequence 
of transformation of the shape to be	

	Shape => Local Rotate => Local Offset	(Orientation within body frame)
	      => Body Rotate  => Body Offset	(Orientation within world space)

Now, if at runtime we wish to add an additional shape to the body, we still expect
the transform we supply with the shape to refer to this arbitrary space (unless we
have updated to a new arbitrary space at some point, which would have entailed 
updating the body's position and mass properties, and recalculating the local 
transforms of all of its shapes). For this to work, we must allow the local frame
of the body to be arbitrary; it is up to the user to update the local frame if he
or she so wishes. Hence, we cannot assume the local frame of the body to always
have the center of mass as its origin. Thus, in addition to storing the local-to-world
transform, ds_Body must also store its center of mass:

	ds_Body
	{
		(...)
		ds_Transform	transform;	    // Local frame to World transform
		v3              center_of_mass;	
	}
*/

/* bits 0-1: the motion (DS_MOTION_MASK); bit 2: DS_CONCAVE */
#define DS_SHAPE_SENSOR                 ((u32) 1 << 3)
#define DS_SENSOR_EMIT_SHAPE_OVERLAP    ((u32) 1 << 5)
#define DS_SENSOR_EMIT_BODY_OVERLAP     ((u32) 1 << 6)

/* category bit: sensors do not detect the shape */
#define DS_CATEGORY_SENSOR_UNDETECTABLE ((u32) 1 << 4)

#define ds_ShapeMotion(b)	    ((b)->pool_flags & DS_MOTION_MASK)
#define ds_ShapeStaticCheck(b)	(ds_ShapeMotion(b) == DS_MOTION_STATIC)
#define ds_ShapeDynamicCheck(b)	((b)->pool_flags & DS_MOTION_DYNAMIC)
#define ds_ShapeKinematicCheck(b)	((b)->pool_flags & DS_MOTION_KINEMATIC)
#define ds_ShapeSensorCheck(b)	((b)->pool_flags & DS_SHAPE_SENSOR)
#define ds_ShapeConcaveCheck(b)	((b)->pool_flags & DS_CONCAVE)

struct ds_Shape
{
    u32             pool_flags;         /* its body's motion, DS_CONCAVE and its prefab's flags */
    struct DLLNode body_shape;
    u32             sensor;             /* DS_SHAPE_SENSOR: its ds_Sensor, else POOL_NULL   */

    ds_ShapeId      id;                 /* Generational identifier                          */
	u32 			body;		        /* ds_Body owner of node 			                */
	u32			    proxy;		        /* BVH index; a sensor's in its sensor BVH          */
    struct DLL   contact_list;       /* list of the shape's contacts                     */

	enum c_ShapeType cshape_type;	    /* collisionShape type 				                */
	u32			    cshape_handle;	    /* handle to referenced collisionShape 		        */

	f32			    density;	        /* kg/m^3					                        */
	f32 			restitution;        /* Range [0.0, 1.0] : bounciness  		            */
	f32 			friction;	        /* Range [0.0, 1.0] : bound tangent impulses to 
						                   mix(s1->friction, s2->friction)*(normal impuse)  */
	f32		        margin;		        /* bouding box margin for dynamic BVH proxies 	    */

	ds_Transform	t_local;	        /* local body frame transform 			            */
};
DEFINE_POOL(ds_Shape);

/*
ds_ShapePrefab  
==============
ds_ShapePrefabs are ds_Shape blueprints. When adding a ds_Shape, you will most likely
use the same set of parameters for multiple shapes. This warrants the use of a 
ds_ShapePrefab which stores a common set of parameters, and can be referenced using
a utf8 identifier.
*/

#define PREFAB_BUFSIZE  32

struct ds_ShapePrefab
{
    SDB_NODE;
    u32     pool_flags;         /* the shape's flags above the motion bits, and its
						           ds_Sensor's if DS_SHAPE_SENSOR is set            */

	u32	    cshape;	            /* referenced collisionShape handle  		        */
	f32		density;	        /* kg/m^3					                        */
	f32 	restitution;	    /* Range [0.0, 1.0] : bounciness  		            */
	f32 	friction;	        /* Range [0.0, 1.0] : bound tangent impulses to 
						           mix(s1->friction, s2->friction)*(normal impuse)  */

    /* TODO: why here... Currently each shape <-> mesh, so for 
     * simplicity in led, we store the mesh reference in prefab. */
    u32 render_mesh;
};
DEFINE_SDB(ds_ShapePrefab);

/*
ds_ShapePrefabInstance
======================
ds_ShapePrefabInstances are helpers for constructing ds_BodyPrefabs. Since a
body may contain multiple shapes, the ds_BodyPrefab struct contains a list of
ds_ShapePrefabInstances. Each instance contains an identifier local to the
ds_BodyPrefab, a local transform, and a reference to the instanced ds_Shape.
*/
struct ds_ShapePrefabInstance
{
    u32              pool_flags;
    struct DLLNode   body_shape;
    utf8                id;         /* local identifier within a body    */
    u32                 shape_prefab;
	ds_Transform	    t_local;	/* local body frame transform        */
    u32                 category;   /* see BVHQuery                      */
    u32                 filter;     /* see BVHQuery                      */
    i32                 group;      /* see BVHQuery                      */
};
DEFINE_POOL(ds_ShapePrefabInstance);

/*
 * Add a shape of prefab to body; return its id, or the null id for a missing body, a mesh on a dynamic body,
 * or a dynamic body with a density that is not finite and positive. A dynamic shape wakes its body, a static
 * shape the dynamic bodies it overlaps. category (no DS_CONCAVE), filter, group: see BVHQuery; a sensor uses
 * only filter, has no mass and wakes nobody.
 */
ds_ShapeId  ds_ShapeAdd(struct ds_Dynamics *pipeline, const struct ds_ShapePrefab *prefab, const ds_Transform *t, const ds_BodyId body, const u32 category, const u32 filter, const i32 group, const u64 external_id);
/* 
 * INTERNAL: Remove the specified shape of body and update the island database and contact database state; a
 * sensor shape's ds_Sensor and pairs go with it. The body's mass properties are not updated.
 */
void        ds_ShapeRemove(struct ds_Dynamics *pipeline, struct ds_Body *body, const u32 shape_index);
/*
 * Lookup the specified shape and return it if found. Otherwise return (NULL, POOL_NULL).
 */
struct slot ds_ShapeLookup(const struct ds_Dynamics *pipeline, const ds_ShapeId id);
/*
 * Calculate the world transform of the shape.
 */
void        ds_ShapeWorldTransform(ds_TransformWorld *t, const struct ds_Dynamics *pipeline, const struct ds_Shape *shape);
/* 
 * Calculate the world bounding box of the shape, taking into account the shape and its body's Transform. 
 * f32, rounded outward from the f64 position: it contains the shape at any distance from the origin.
 */
struct aabb ds_ShapeWorldBbox(const struct ds_Dynamics *pipeline, const struct ds_Shape *shape);
/*
 * The pair queries below read the pipeline's numerics config through the globals ds_DynamicsConfigPush sets (the
 * host pushes its pipeline; ds_SimTick pushes its simulation's for the frame).
 */
/* 
 * Test for intersection between shapes. returns 1 if intersecting, else 0 
 */
u32	        ds_ShapeTest(const struct ds_Dynamics *pipeline, const struct ds_Shape *s0, const struct ds_Shape *s1);
/* 
 * Return, if no intersection was found, the distance between shapes s0 and s1 and their respective
 * closest points c0 and c1. If the shapes are intersecting, return 0.0f. 
 */
f32 	    ds_ShapeDistance(v3f64 *c0, v3f64 *c1, const struct ds_Dynamics *pipeline, const struct ds_Shape *s0, const struct ds_Shape *s1);
/*
Contact pipeline
----------------
TODO: move/cleanup (central notes on the narrowphase -> solver contract during the contact refactor).

Pair order (the narrowphase computes in the frame of the first shape):
    convex pairs    the more complex shape first: hull > capsule > sphere; equal types: the contact key's
                    order (lower shape index first).
    mesh pairs      (mesh, convex), computed in the convex shape's frame. Mesh vs mesh is not supported.

Reference: the solver form's reference is the contact key's shape[0], whose body is the solver's body 0
(ds_Contact.body[0]). Contacts between the same two bodies may therefore have opposite normals.

Assumptions:
    caches          SAT and GJK caches belong to the ordered pair (first -> second shape), so the pair order
                    must stay the same between frames. TODO: cached normals in the local frame or in world.
    static meshes   mesh pair manifolds are local to the convex shape, so the mesh-side anchor is ~ the
                    distance to the mesh's origin; harmless only because the mesh body has 0 inverse mass.
    mesh extent     mesh contacts carry a surface error of ~eps*d (d = distance from the mesh's origin; 0.06 mm
                    at 1 km, 1.2 mm at 10 km) that no frame choice removes: chunk large meshes.
*/

/*
 * The pipeline's contact entry: the pair's contact local to one shape (convex pairs: the more complex shape,
 * c_*Contact; mesh pairs: the convex shape, c_MeshContact), converted to the solver form (ds_SolverManifold).
 */
void        ds_ShapeContact(struct arena *frame, struct ds_Dynamics *pipeline, const u32 contact_index);
/*
 * Return the smallest t >= 0 at which ray.origin + t*ray.dir is on the shape's surface (the first surface hit,
 * two-sided, see ds_collision.h), or F32_INFINITY. The ray is in world space. Precondition: |ray->dir|^2 > 0
 * (asserted).
 */
f32 	    ds_ShapeRayCastParameter(const struct ds_Dynamics *pipeline, const struct ds_Shape *shape, const struct rayWorld *ray);


/*
ds_SensorShapePair
==================
*/
struct ds_SensorShapePair
{
    u64             ns_overlap_start;
    ds_ShapeId      shape;
    u32             pool_flags;
    u32             generation;
    u32             sensor;
    u32             body_pair;
    struct DLLNode  body_shape_pair;
    struct DLLNode  sensor_shape_pair;
};
DEFINE_POOL(ds_SensorShapePair);

/*
ds_SensorBodyPair
=================
*/
struct ds_SensorBodyPair
{
    u64             ns_overlap_start;
    ds_BodyId       body;
    u32             pool_flags;
    u32             generation;
    u32             sensor;
    struct DLL      shape_pair_list;
    struct DLLNode  sensor_body_pair;
};
DEFINE_POOL(ds_SensorBodyPair);

/*
ds_Sensor
=========
*/
struct ds_Sensor
{
    u64             ns_overlap_start;

    /*
     * Explicitly or implicitly set by users; controls state mangement flow of
     * sensor and what events is generated by it.
     */
    u32             pool_flags;

    u32             shape;

    struct DLL      body_pair_list;
    struct DLL      shape_pair_list;
};
DEFINE_POOL(ds_Sensor);

/*
ds_SensorData
=============
*/
struct ds_SensorData
{
    union
    {
        ds_ShapeId  shape;
        ds_BodyId   body;
    };
    u64             external_id;
    u64             ns_overlap_start;
    u64             ns_overlap;
};
DEFINE_ARRAY_STRUCT(ds_SensorData);

/*
 * General, fetch everything helpers ( external id, start_time, delta_time, ...): the bodies (shapes) that
 * overlapped sensor at the last ds_SensorPhase and still exist, pushed on mem in the order their overlaps
 * began. ns_sim is the current simulation time (frames_completed * ns_tick, or a time between two ticks),
 * never earlier than the last ds_SensorPhase: ns_overlap is ns_sim - ns_overlap_start. Empty if sensor is no
 * live sensor shape or mem is full. A pass-through (begun and ended in one tick) is never listed: only its events
 * show it.
 */
ds_Array(ds_SensorData) ds_SensorFetchBodyData(struct arena *mem, const struct ds_Dynamics *pipeline, const ds_ShapeId sensor, const u64 ns_sim);
ds_Array(ds_SensorData) ds_SensorFetchShapeData(struct arena *mem, const struct ds_Dynamics *pipeline, const ds_ShapeId sensor, const u64 ns_sim);
/* 
 * Fast, intrusive; user can write specialized routine for costly
 * scenarios, he/she just have to traverse the sensor by him/herself. 
 */
struct slot             ds_SensorLookup(const struct ds_Dynamics *pipeline, const ds_ShapeId sensor);

/* INTERNAL */
struct ds_SensorPairKey
{
    u64     visitor;    /* the visitor's id: a ds_ShapeId's or a ds_BodyId's val */
    u32     sensor;     /* the sensor's pool index */
};

/* Return the key of (sensor pool index, visitor id) */
struct ds_SensorPairKey ds_SensorPairKeyInit(const u32 sensor, const u64 visitor);
/* Return a 32-bit hash of the key */
u32                     ds_SensorPairKeyHash(const struct ds_SensorPairKey key);

/*
 * Update the sensor pairs and push their events. First the tick's continuous hits become pairs (enable_continuous:
 * fast shapes of dynamic and kinematic bodies passing static sensors, fast sensors of such bodies passing static
 * shapes; dynamic over the step up to its time of impact, kinematic over the whole step); then the overlaps at the
 * end poses are searched, and pairs not found again end. A hit that overlaps nothing at its end pose begins and
 * ends in the same tick. Not swept: moving shapes against moving sensors, meshes of kinematic bodies.
 */
void                    ds_SensorPhase(struct ds_Dynamics *pipeline);
struct slot             ds_SensorShapePairLookup(const struct ds_Dynamics *pipeline, const struct ds_SensorPairKey key);
struct slot             ds_SensorShapePairAdd(struct ds_Dynamics *pipeline, const u32 sensor_index, const u32 shape_index);
void                    ds_SensorShapePairRemove(struct ds_Dynamics *pipeline, const u32 shape_pair_index);
struct slot             ds_SensorBodyPairLookup(const struct ds_Dynamics *pipeline, const struct ds_SensorPairKey key);
struct slot             ds_SensorBodyPairAdd(struct ds_Dynamics *pipeline, const u32 sensor_index, const u32 body_index);
void                    ds_SensorBodyPairRemove(struct ds_Dynamics *pipeline, const u32 body_pair_index);

/*
rigid_body_prefab
=================
Defines a common set of rigid body properties for easy rigid body building.
*/
struct ds_BodyPrefab
{
    SDB_NODE;
    u32 pool_flags;

    struct DLL   shape_list;         /* shape prefab instance list */
	u32	            motion;	            /* DS_MOTION_STATIC, DS_MOTION_DYNAMIC or DS_MOTION_KINEMATIC */
    f32             gravity_scale;

    //TODO pre-compute...?
	//f32 	        mass;			    /* total body mass */
	//mat3 	        inv_inertia_tensor;
};
DEFINE_SDB(ds_BodyPrefab);

/*
ds_Body
=======
A ds_Body is either a set of convex shapes, or an instance of a general tri-mesh. The body
essentially stores connectivity data, with its simulation state stored in ds_BodySim and 
ds_BodyCompute. 

    :: Every ds_Body has sim index which links (<->) it to its simulation state in the set
       the body belongs to.

    :: If the body is in the active set, the sim index also index the body's Compute state, which
       stores velocities.
*/

/* bits 0-1: the motion (DS_MOTION_MASK); bit 2: reserved (DS_CONCAVE) */
#define BODY_FLAG_FAST_BIT       3
#define BODY_FLAG_FAST			((u32) 1 << BODY_FLAG_FAST_BIT)        /* sim only, set per step: the body needs CCD */

#define ds_BodyMotion(b)	    ((b)->pool_flags & DS_MOTION_MASK)
#define ds_BodyStaticCheck(b)	(ds_BodyMotion(b) == DS_MOTION_STATIC)
#define ds_BodyDynamicCheck(b)	((b)->pool_flags & DS_MOTION_DYNAMIC)
#define ds_BodyKinematicCheck(b)	((b)->pool_flags & DS_MOTION_KINEMATIC)
#define ds_BodySimDynamicCheck(b)	((b)->flags & DS_MOTION_DYNAMIC)        /* b a ds_BodySim: its flags hold the body's motion */

struct ds_Body
{
	u32 pool_flags;
	struct DLLNode island_body;	            /* island body_list node                                */

    u32             generation;                 /* the id's generation: ds_BodyIdInit(index, generation) */
	u32		        island;                     /* island the body belongs to (if it is non-static)     */

    u32             set;                        /* ds_SolverSet index                                   */
    u32             sim;                        /* ds_SolverSet data index                              */ 
	f32 		    low_velocity_time;	        /* Current uninterrupted time body has been in a low 
                                                   velocity state                                       */

    struct DLL   joint_list;                 /* list of ds_Joint's attached to the body. Each joint is
                                                   shared with one other body. */

	struct DLL   shape_list;		            /* list of convex shapes constructing the rigid body 	*/
};
DEFINE_POOL(ds_Body);


/*
ds_BodySim
==========
Rigid body frame simulation state.
*/
struct ds_BodySim
{
    u32             body;                       /* RigidBody index                                      */
    u32             flags;
    f32             inv_mass;                   /* Inverse mass                                         */
	f32 		    mass;			            /* total body mass                                      */
    f32             gravity_scale;
	ds_TransformWorld world;	                /* local body frame to world transform. Rotation is 
                                                   about the local origin (not center of mass!)         */
	v3		        local_center_of_mass;	    /* local body frame center of mass                      */
	v3f64	        world_center_of_mass;	    /* world center of mass at the step's start; the solver
                                                   moves it by ds_BodyCompute.delta_position            */
	m3 		        local_inv_inertia;          /* local inertia tensor                                 */
	m3 		        world_inv_inertia;          /* world inertia tensor                                 */
    f32             min_extent;                 /* min distance between shape center of mass
                                                   to shape surface, taken as a minimum over
                                                   all shapes of body */
    v3              max_extent;                 /* absolute maximum extent per axis, taken 
                                                   from local_center_of_mass to any off the
                                                   body's shape surfaces */
};
DEFINE_CPOOL_STRUCT(ds_BodySim);

/* Return the world center of mass of the sim's pose: world.position + R*local_center_of_mass, summed in f64. */
static inline v3f64 ds_BodySimWorldCenterOfMass(const struct ds_BodySim *sim)
{
    return V3F64Add(sim->world.position, V3Promote(QUnitRotate(sim->world.rotation, sim->local_center_of_mass)));
}


/*
ds_BodyCompute
==============
Active rigid body velocity and other computational data used in the solver
*/
struct ds_Align(DS_CACHE_LINE) ds_BodyCompute
{
	v3 		        linear_velocity;        /* linear velocity of body */
	v3 		        angular_velocity;       /* angular velocity of body (about local center of mass,
                                               not local origin!)                                   */
    v3              delta_position;         /* center of mass displacement since the step's start */
    q               rotation;
    u32             flags;
};
DEFINE_CPOOL_STRUCT(ds_BodyCompute);

/*
 * The mouse joints' anchor: a static body without shapes at a fixed index, added by ds_DynamicsAlloc and
 * ds_DynamicsFlush and restored with the body pool by a snapshot. It takes no part in collision; its only
 * purpose is to be the second body of every mouse joint. It cannot be removed.
 */
#define DS_BODY_MOUSE_ANCHOR_ID ds_BodyIdInit(0,1)

/* Add a new rigid body with the prefab properties, and return its unique identifier. */
ds_BodyId  ds_BodyAdd(struct ds_Dynamics *pipeline, const struct ds_BodyPrefab *prefab, const ds_TransformWorld *t_world, const u64 external_id);
/* Free the given body */
void            ds_BodyRemove(struct arena *mem_tmp, struct ds_Dynamics *pipeline, const ds_BodyId id);
/* Lookup the given body and return it. If it does not exist, return (NULL, POOL_NULL). */
struct slot	    ds_BodyLookup(const struct ds_Dynamics *pipeline, const ds_BodyId id);
/*
 * Process the body's shape list and set its internal mass properties accordingly. A sensor has no mass but counts
 * in the extents; a static body keeps ds_BodyAdd's values.
 */
void		    ds_BodyUpdateMassProperties(struct ds_Dynamics *pipeline, const ds_BodyId id);
/* Set the body's velocities; a non-zero velocity wakes the body's island first. A static body is left as it is. */
void            ds_BodyVelocitySet(struct ds_Dynamics *pipeline, const ds_BodyId id, const v3 linear_velocity, const v3 angular_velocity);

/* Internal: Return 1 if the bodies may collide, 0 otherwise. */
u32             ds_BodyPairMayCollide(const struct ds_Dynamics *pipeline, const u32 body_index0, const u32 body_index1);
/* Internal: Refresh and update rigid body simulation and compute/solver data in range [low, high) before solving */
void            ds_BodyUpdateSolverDataRange(struct ds_Dynamics *pipeline, const u32 low, const u32 high);
void            ds_BodyIntegrateExternalForcesRange(struct ds_Dynamics *pipeline, const u32 low, const u32 high);
/* Internal: Integrate body velocites in range [low, high) */
void            ds_BodyIntegrateVelocitiesRange(struct ds_Dynamics *pipeline, const u32 low, const u32 high);
/* Internal: Update orientation of active bodies in range [low, high) */
void            ds_BodyUpdateOrientationRange(struct ds_Dynamics *pipeline, struct ds_ProxyRange *proxy_range, const u32 low, const u32 high);


/*
ds_SolverManifold
=================
A contact manifold in the solver's form: ds_ShapeContact converts the narrowphase's local manifolds
(c_*Contact, c_MeshContact) into the contact's ds_ContactNarrow, kept across ticks with the impulses
the warm start reads (world tangent impulses, normal impulses; tri: mesh triangle). Body 0 is the body of the contact key's
shape[0] (the reference), body 1 the body of shape[1]. Every vector is f32 in world axes, and none is a world
position: points are offsets from a body's center of mass.

    normal          unit, from body 0 to body 1
    anchor0[i]      contact point i on body 0's surface, relative to body 0's center of mass
    depth[i]        penetration depth of point i, negative depth being a speculative contact
                    point; the deepest point's about >= -speculative_distance, the others may
                    lie further.  body 1's deepest (separated: closest) point is
                    anchor0[i] - depth[i]*normal
    id[i]           point i's c_PointId: the warm start matches points by it

Body 1's anchors follow from ds_ContactNarrow.com_offset (com1 - com0, world axes):

    anchor1[i] = anchor0[i] - com_offset - depth[i]*normal      (relative to body 1's center of mass)
*/
struct ds_SolverManifold
{
    v3      anchor0[4];     /* contact points on body 0's surface, relative to body 0's center of mass */
    f32     depth[4];       /* penetration depths (< 0: separated; max about >= -speculative_distance) */
    v3      normal;         /* unit, from body 0 to body 1                                            */
    u32     point_count;
    c_PointId id[4];        /* point ids                                                              */
    v3      tangent_impulse[4];
    f32     normal_impulse[4];
    u32     tri;
};
DEFINE_ARRAY_STRUCT(ds_SolverManifold);
DEFINE_TSLAB(ds_SolverManifold);


enum ds_SolverManifoldType
{
    SOLVER_MANIFOLD_INTERNAL,   /* Buffer stores 1 manifold locally                 */
    SOLVER_MANIFOLD_EXTERNAL,   /* Buffer stores >= 2 manifolds in slab allocator   */
};

struct ds_ContactNarrow
{
    enum ds_SolverManifoldType          type;
    u32                                 count;  /* Manifold count in buffer */
    union
    {
        struct ds_ConvexCache           convex;
        struct ds_ConcaveCache          concave;
    } cache;
    v3                                  com_offset;     /* com1 - com0 (world axes, f32 from an f64 subtraction) */
    union
    {
        struct ds_SolverManifold        manifold;
        ds_Array(ds_SolverManifold)     manifold_array;
    };
};
DEFINE_CPOOL_STRUCT(ds_ContactNarrow);

static ds_ForceInline ds_Array(ds_SolverManifold) ds_SolverManifoldArray(const struct ds_Dynamics *pipeline, const u32 contact);

/*
ds_ContactKey
=============
The key is defined by the canonical form (s0,s1), where s0 < s1 and is used to lookup a contact
between shapes s0, s1.
*/
struct ds_ContactKey
{
    u32 shape[2];       /* Canonical ordering: s[0] < s[1] */
};

/* Return the Canonical key of (shape0, shape1) */
struct ds_ContactKey    ds_ContactKeyCanonical(const u32 shape0, const u32 shape1);
/* Return a 32-bit hash of the key */
u32                     ds_ContactKeyHash(const struct ds_ContactKey key);
/* Return 1 if the two keys are equivalent, otherwise return  0. */
u32                     ds_ContactKeyEquivalence(const struct ds_ContactKey key0, const struct ds_ContactKey key1);
/* Validate contact state */
void		            ds_ContactValidateAll(const struct ds_Dynamics *pipeline);


/*
ds_Contact
==========
Every touching and non-touching contact is a persistent ds_Contact. The structure stores general
connectivity data and where to find its simulation/compute data. Its narrowphase cache and solver
manifolds (contact_narrow_pool, same index) stay with it in every state.

    :: Every non-touching contact has a link (<->) in the active set (the disabled set if both bodies
       are static or sleeping), no compute data and no island.

    :: All contacts in an awake island are stored in the constraint graph with a link (<->) and
       compute data.

    :: All contacts in a sleeping island name the island's sleeping set (contact->set), without a
       link (<->) or compute data.
*/
/* bits 0-1: the motion (DS_MOTION_MASK); bit 2: DS_CONCAVE, one of its shapes is a mesh */
#define DS_CONTACT_NON_DYNAMIC_INDEX_BIT    3
#define DS_CONTACT_NON_DYNAMIC_INDEX        ((u32) 1 << DS_CONTACT_NON_DYNAMIC_INDEX_BIT)   /* Key index of the body that is not
                                                                                               dynamic. Applicable only if the
                                                                                               motion is not DS_MOTION_DYNAMIC. */
#define DS_CONTACT_PARTIAL_SLEEPING         ((u32) 1 << 4)      /* (body 0 static or sleeping) XOR
                                                                   (body 1 static or sleeping)       */

#define ds_ContactMotion(c)             ((c)->pool_flags & DS_MOTION_MASK)
#define ds_ContactStaticCheck(c)        (ds_ContactMotion(c) == DS_MOTION_STATIC)
#define ds_ContactNonDynamicIndex(c)    (((c)->pool_flags & DS_CONTACT_NON_DYNAMIC_INDEX) >> DS_CONTACT_NON_DYNAMIC_INDEX_BIT)
#define ds_ContactConcaveCheck(c)       ((c)->pool_flags & DS_CONCAVE)
#define ds_ContactConvexCheck(c)        (!ds_ContactConcaveCheck(c))
#define ds_ContactPartialSleepingCheck(c) ((c)->pool_flags & DS_CONTACT_PARTIAL_SLEEPING)

struct ds_Contact
{
    u32                         pool_flags;         /* DS_CONTACT_ bits                         */
    u32                         generation;         /* generation of its ds_ContactId           */
    struct ds_ContactKey        key;                /* shape pair key                           */
    u32                         body[2];            /* body of key.shape[i]                     */
    
    u16                         color;              /* Index of contact's color (mesh triangle
                                                       contacts are treated as a single 
                                                       constraint!)                             */
    u32                         island;             /* Index of contact's island                */
    u32                         set;                /* Index of contact's set                   */
    u32                         compute;            /* Index of contact's set OR color data     */

    struct DLLNode              island_contact;     /* island->contact_list node                */
    struct DLLNode              shape_contact[2];   /* [i] is part of shape i's contact list    */
};
DEFINE_POOL(ds_Contact);

/*
 * Add the contact with the given unique key and return its slot; neither shape is a sensor. If the shapes'
 * bodies may not collide (ds_BodyPairMayCollide), nothing is added and the empty slot (U32_MAX, NULL) is
 * returned.
 */
struct slot ds_ContactTryAdd(struct ds_Dynamics *pipeline, const struct ds_ContactKey key);
/* 
 * Internal: Remove contact at the given index and update pipeline state. increments island
 * constraint counter if 1 (and if applicable), otherwise must be 0. 
 */
void 	    ds_ContactRemove(struct ds_Dynamics *pipeline, const u32 contact_index, const u32 increment_constraint_remove_counter);
/* 
 * Return the contact associated with the given id. If no such contact is found, return (U32_MAX, NULL) 
 */
struct slot ds_ContactLookup(const struct ds_Dynamics *pipeline, const ds_ContactId id);
/* 
 * Return the contact with the given key. If no such contact is found, return (U32_MAX, NULL) 
 */
struct slot ds_ContactKeyLookup(const struct ds_Dynamics *pipeline, const struct ds_ContactKey key);

/* Internal: Return 1 if contact shape bvh nodes still overlap, otherwise return 0. */
u32         ds_ContactCheckBVHOverlap(const struct ds_Dynamics *pipeline, const u32 contact);
/* Internal: Promote contact from non-touching active set to color in constraint graph */
void        ds_ContactPromote(struct ds_Dynamics *pipeline, const u32 contact);
/* Internal: Demote contact to non-touching active set from color in constraint graph */
void        ds_ContactDemote(struct ds_Dynamics *pipeline, const u32 contact);
/* Internal: Wakeup contact from sleeping set */
void        ds_ContactWakeUp(struct ds_Dynamics *pipeline, const u32 contact);
/* Internal: Put contact to sleep in sleeping set */
void        ds_ContactSleep(struct ds_Dynamics *pipeline, const u32 contact, const u32 set);
struct ds_ContactCompute;


/*
ds_ContactCompute
=================
Contact constraint data between two shapes. Note that mesh contacts may store multiuple constraints and caches.
*/
struct ds_ContactCompute
{
    struct ds_ContactConstraint *       cc;
    u32                                 cc_count;
    u32                                 body_sim[2];    /* body->sim values of the two bodies in contact   */
};
DEFINE_CPOOL_STRUCT(ds_ContactCompute);

/*
ds_BreakageOption
=================
A joint's strength: the joint is reported breaking every tick its force or torque exceeds a threshold.
*/

struct ds_BreakageOption
{
    f32     force_threshold;    /* Newton */
    f32     torque_threshold;   /* Newton metres */
};

/* negative thresholds become 0 */
static ds_ForceInline struct ds_BreakageOption ds_BreakageOption(const f32 force_threshold, const f32 torque_threshold);
/* unbreakable (F32_INFINITY) */
static ds_ForceInline struct ds_BreakageOption ds_BreakageOptionNone(void);

/*
ds_DistanceJoint
================
Keeps the distance between the two joint frames' origins inside range, and with the spring enabled also pulls
it towards target. The range is always enforced; the configuration names are temporary:
    rigid:          range = [d, d]: the distance is held at d exactly, forces in both directions.
    range:          low < high: no force inside [low, high]; at a bound the joint pushes back like a contact.
                    target is unused.
    spring:         range = [linear_slop, JOINT_LENGTH_MAX] and enable_spring: the distance oscillates about target;
                    hertz = oscillations per second, damping_ratio = how fast the oscillation dies out (0 never,
                    1 settles without overshoot). The spring prefabs disable the spring for hertz <= 0 and use
                    0 for a negative damping_ratio, with a warning; the add asserts both, and clamps hertz to
                    the pipeline's spring_hertz_max with a warning.
    range spring:   the spring inside a finite range: soft about target, but never outside [low, high]
                    (a suspension with end stops).
*/

struct ds_DistanceJoint
{
    /* Config */ 
    f32     target;             /* Target distance                                      */
    intv    range;              /* Allowed distance [low, high]                         */
    u32     enable_spring;      /* Enable spring behaviour                              */
    f32     hertz;              /* Oscillation speed                                    */
    f32     damping_ratio;      /* Damping speed, 
                                   = 0.0f => oscillates forever,
                                   < 1.0f => oscillate about target, each swing smaller
                                   = 1.0f => returns to target, no overshoot 
                                   > 1.0f => returns to target, but creeps in slower    */

    /* Per-tick solver data */
    v3      n;                  /* Normal direction: joint frame 0 -> joint frame 1;
                                   kept from the previous tick within linear_slop       */
    f32     distance;           /* distance between joint frame 0 and joint frame 1     */
	f32	    normal_mass;	    /* 1.0f / row(J,i)*Inv(M)*J^T                           */
    f32     soft_mass;          /* 1.0f / (1.0f / normal_mass + gamma), the spring row's
                                   mass: the softer the spring, the less of a velocity
                                   error one impulse removes                            */
    f32     target_mass;        /* mass of the row toward target: normal_mass (rigid),
                                   soft_mass (spring), 0 (free range: no such row)     */
    f32     gamma;              /* 1.0f / (h*(c + h*k)): velocity per unit of accumulated
                                   impulse the spring row feeds back (0.0f: rigid)      */
    f32     bias_velocity;      /* beta*(distance - target), beta = k / (c + h*k): the
                                   velocity the spring row wants to add this tick       */
    f32     allowed_separation_velocity_min;    /* <= 0: reaches range.low at the end of the tick       */
    f32     allowed_separation_velocity_max;    /* >= 0: reaches range.high at the end of the tick      */

    /* Per-iteration solver data, warm started from the previous tick */
    f32     impulse;            /* Cached Rigid/Spring impulse                          */
    f32     impulse_low;        /* Cached Range low impulse                             */
    f32     impulse_high;       /* Cached Range high impulse                            */
};

/* WARNING: fill only through the ds_DistanceJointPrefab* constructors below; a hand-filled prefab is asserted at add, not checked */
struct ds_DistanceJointPrefab
{
    u32     collide_connected;  
    f32     target;             
    intv    range;              
    u32     enable_spring;      
    f32     hertz;              
    f32     damping_ratio;      
    struct ds_BreakageOption breakage;
};

/* 
 * Return a distance prefab that enforces the given distance. A distance below linear_slop is
 * raised to it.
 */
void    ds_DistanceJointPrefab(struct ds_DistanceJointPrefab *prefab, const f32 distance, const struct ds_BreakageOption breakage);
/*
 * Return a distance prefab that enforces the given allowed distance range. The range must
 * be within [linear_slop, JOINT_LENGTH_MAX], and is clamped against it.
 */
void    ds_DistanceJointPrefabRange(struct ds_DistanceJointPrefab *prefab, const intv range, const struct ds_BreakageOption breakage);
/*
 * Return a distance prefab that enforces the given distance with spring behaviour. A distance
 * below linear_slop is raised to it.
 *
 * hertz: Gives the oscillations per second. hertz <= 0 disables the spring. The add enforces
 *          
 *          hertz <= physics_ticks_per_second / 4.0f.
 *
 * damping_ratio: damping behaviour of the velocity; a negative value becomes 0.
 *
 *          = 0.0f => oscillates forever,
 *          < 1.0f => oscillate about target, each swing smaller
 *          = 1.0f => returns to target, no overshoot 
 *          > 1.0f => returns to target, but creeps in slower
 */
void    ds_DistanceJointPrefabSpring(struct ds_DistanceJointPrefab *prefab, const f32 distance, const f32 hertz, const f32 damping_ratio, const struct ds_BreakageOption breakage);
/*
 * Return a distance prefab that enforces the given allowed distance range, with spring
 * behaviour towards the range's middle point. The range is clamped as in
 * ds_DistanceJointPrefabRange, the spring as in ds_DistanceJointPrefabSpring.
 */
void    ds_DistanceJointPrefabRangeSpring(struct ds_DistanceJointPrefab *prefab, const intv range, const f32 hertz, const f32 damping_ratio, const struct ds_BreakageOption breakage);

/*
ds_MouseJoint
=============
Drags a dynamic body by one of its points: the joint frame's origin is pulled to a world target, as if held by
a hand. Move the target every frame (ds_MouseJointTargetSet) and the body follows it, lagging a little.
    hertz, damping_ratio:   how tightly the body follows; as the distance joint spring, with the same hertz cap.
    max_force:              the hand's strength: a heavy body lags more, one too heavy to lift stays down.
    max_torque:             how fast the body stops spinning while held; 0 lets it spin freely.
*/
struct ds_MouseJoint
{
    /* Config */
    v3f64   target;             /* Target point (world)                                 */
    f32     hertz;              /* Oscillation speed                                    */
    f32     damping_ratio;      /* Damping speed, see ds_DistanceJoint                  */
    f32     max_force;          /* Largest pull force, Newton                           */
    f32     max_torque;         /* Largest spin braking torque, Newton metres (0.0f: none) */

    /* Per-tick solver data */
    m3      soft_mass;          /* Inv(J*Inv(M)*J^T + gamma*I), the three spring rows   */
    m3      gamma;              /* Inv(c + h*k) / h = Inv(NormalMass) / (h*omega*(2*zeta + h*omega)) */
    v3      bias_velocity;      /* beta*(joint frame 0 - target), beta = k / (c + h*k)  */
    m3      angular_mass;       /* Inv(world inverse inertia), the three braking rows   */
    f32     max_impulse;        /* h*max_force                                          */
    f32     max_angular_impulse;/* h*max_torque                                         */

    /* Per-iteration solver data, warm started from the previous tick */
    v3      impulse;            /* Cached spring impulse, |impulse| <= max_impulse      */
    v3      angular_impulse;    /* Cached braking impulse, bounded alike                */
};

/* WARNING: fill only through the ds_MouseJointPrefab* constructors below; a hand-filled prefab is asserted at add, not checked */
struct ds_MouseJointPrefab
{
    v3f64   target;             /* World point the grabbed point is pulled to           */
    f32     hertz;              /* Oscillation speed                                    */
    f32     damping_ratio;      /* Damping speed                                        */
    f32     max_force;          /* Largest pull force, Newton                           */
    f32     max_torque;         /* Largest spin braking torque, Newton metres (0: none) */
    struct ds_BreakageOption breakage;
};

/* 
 * Return a mouse prefab that pulls towards target with the given strength.
 *
 * hertz: Gives the oscillations per second. hertz <= 0 is replaced by 1. The add enforces
 *
 *          hertz <= physics_ticks_per_second / 4.0f.
 *
 * damping_ratio: damping behaviour of the velocity, see ds_DistanceJointPrefabSpring.
 * max_force: largest pull force in Newton.
 * max_torque: largest torque in Newton metres, braking the body's spin; 0 lets it spin freely.
 */
void    ds_MouseJointPrefab(struct ds_MouseJointPrefab *prefab, const v3f64 target, const f32 hertz, const f32 damping_ratio, const f32 max_force, const f32 max_torque, const struct ds_BreakageOption breakage);
/* 
 * Return a mouse prefab whose strength is scaled to the given dynamic body, so that every body
 * follows the target alike: 
 *          max_force = force_scale * weight, 
 *          max_torque = torque_scale * weight * radius of gyration. 
 *          hertz and damping_ratio as in ds_MouseJointPrefab.
 */
void    ds_MouseJointPrefabFromBody(struct ds_MouseJointPrefab *prefab, const struct ds_Dynamics *pipeline, const ds_BodyId body, const v3f64 target, const f32 hertz, const f32 damping_ratio, const f32 force_scale, const f32 torque_scale, const struct ds_BreakageOption breakage);
/* 
 * Move the joint's target. NO-OP if the joint no longer exists. 
 */
void    ds_MouseJointTargetSet(struct ds_Dynamics *pipeline, const ds_JointId id, const v3f64 target);
/* 
 * Set the joint's spring; hertz and damping_ratio as in ds_MouseJointPrefab. NO-OP if the joint no longer exists. 
 */
void    ds_MouseJointSpringSet(struct ds_Dynamics *pipeline, const ds_JointId id, const f32 hertz, const f32 damping_ratio);
/* 
 * Set the joint's largest pull force in Newton. NO-OP if the joint no longer exists. 
 */
void    ds_MouseJointStrengthSet(struct ds_Dynamics *pipeline, const ds_JointId id, const f32 max_force);
/* 
 * Set the joint's largest braking torque in Newton metres; 0 lets the body spin freely. NO-OP if the joint no longer exists. 
 */
void    ds_MouseJointFrictionSet(struct ds_Dynamics *pipeline, const ds_JointId id, const f32 max_torque);

/* ---------- Revolute Joints ---------- */

/*
 * TODO: we fix distance joints first, and handle more difficult joints later. Many decisions
 * goes here when setting up a reasonable API; 
 *  () Communicate clearly where angle/joint limits begin in the local joint space
 *  () what about world-space API? We create  stuff in world-space, so we need both good 
 *      visual representations as well as good APIs...
 * WARNING: fill only through ds_RevoluteJointPrefabDefault; a hand-filled prefab is not checked
 */
struct ds_RevoluteJointPrefab
{
    //TODO  Understand and implement later
    u32     enable_limit;
    intv    limit;    /* What units? */
    u32     enable_motor;
    f32     motor_speed;
    f32     motor_max_torque;
    struct ds_BreakageOption breakage;
};

//TODO docs 
void        ds_RevoluteJointPrefabDefault(struct ds_RevoluteJointPrefab *prefab, const struct ds_BreakageOption breakage);

/* ---------- Joints ---------- */

/*
 * Add a distance joint between b0 and b1, anchored at the origins of the given body-local frames. On success,
 * return the joint's id. On failure (a missing body, both anchors on one body, both bodies static, a dynamic
 * body without mass), return the null id. The prefab's hertz is clamped to the pipeline's spring_hertz_max. Anchors closer than
 * linear_slop get +x as the joint's first axis.
 */
ds_JointId ds_DistanceJointAdd(struct ds_Dynamics *pipeline, const struct ds_DistanceJointPrefab *prefab, const ds_BodyId b0, const ds_Transform *local_frame0, const ds_BodyId b1, const ds_Transform *local_frame1, const u64 external_id);
ds_JointId ds_RevoluteJointAdd(struct ds_Dynamics *pipeline, const struct ds_RevoluteJointPrefab *prefab, const ds_BodyId b0, const ds_Transform *local_frame0, const ds_BodyId b1, const ds_Transform *local_frame1, const u64 external_id);
/*
 * Add a mouse joint pulling body at local_frame's origin towards the prefab's target. On success, return the
 * joint's id. On failure (a missing body, body not dynamic or without mass), return the null id.
 */
ds_JointId ds_MouseJointAdd(struct ds_Dynamics *pipeline, const struct ds_MouseJointPrefab *prefab, const ds_BodyId body, const ds_Transform *local_frame, const u64 external_id);




/*
ds_Joint
========
Library API level representation of all joint types. A ds_Joint constrain two rigid bodies according to its type,
and should be viewed as data co-owned by the two bodies. Internally, it stores book-keeping data, while physics
related data is stored in the ds_JointSim struct. It, in addition to the ds_Contact struct, also represents an
edge in the constraint graph (ds_CGraph), 
*/

enum ds_JointType
{
    DS_JOINT_TYPE_NONE,
    DS_JOINT_TYPE_DISTANCE,
    DS_JOINT_TYPE_REVOLUTE,
    DS_JOINT_TYPE_MOUSE,
    DS_JOINT_TYPE_COUNT
};

/* bits 0-1: the motion (DS_MOTION_MASK), that of body[1]: ds_JointAdd puts a body that is not dynamic in slot 1 */
/* bit 2: reserved (DS_CONCAVE) */
#define ds_JointMotion(j)           ((j)->pool_flags & DS_MOTION_MASK)
#define ds_JointStaticCheck(j)      (ds_JointMotion(j) == DS_MOTION_STATIC)

struct ds_Joint
{
    u32                 pool_flags;            /* the joint's motion (DS_MOTION_MASK) */
    ds_JointId          id;                    /* generational identifier */
    enum ds_JointType   type;

    u32                 island;
    struct DLLNode   island_joint;

    u32                 body[2];        /* bodies sharing ownership of joint                                */
    struct DLLNode   edge_node[2];   /* Each body stores the joint its dll; b == body[i] => edge_node[i] 
                                           is part of body b's dll.                                         */

    u32         set;                    /* index to joint's set (SOLVER_SET_NULL while in the graph)        */
    u32         color;                  /* edge color (or CG_INVALID_COLOR)                                 */
    u32         sim;                    /* owned ds_JointSim. If color is a valid color, the JointSim is 
                                           found in the given color of the ds_CGraph. If
                                           color == CG_INVALID_COLOR, sim is an index into the joint's
                                           set->joint_sim_pool.                                             */
    
    u32         collide_connected;      /* Boolean: collide connected bodies                                */
};
DEFINE_POOL(ds_Joint);

/* 
 * INTERNAL: Setup a joint between bodies b0 and b1 with anchors defined by the input local_frames. On success, 
 * a valid ds_JointId is returned. On failure (a missing body, both ends on one body, both bodies static, a
 * dynamic body without mass), the null id is returned. Canonical slot: a static body becomes
 * body 1 (its frame with it), whatever the caller's order; joint->body[] and the sim's local_frame[] follow it.
 */
ds_JointId  ds_JointAdd(struct ds_Dynamics *pipeline, const enum ds_JointType type, const u32 collide_connected, const struct ds_BreakageOption breakage, const ds_BodyId b0, const ds_Transform *t0, const ds_BodyId b1, const ds_Transform *t1, const u64 external_id);
/*
 * Remove the specified joint corresponding to the id. If the joint no longer exist, the call becomes a NO-OP.
 */
void        ds_JointRemove(struct ds_Dynamics *pipeline, const ds_JointId id);
/* 
 * INTERNAL: Remove the specified joint and update the pipeline into a valid state.
 */
void        ds_JointRemoveEx(struct ds_Dynamics *pipeline, const u32 joint_index);
/* 
 * On success, return the joint corresponding to the id. If the wasn't found, return an empty slot (U32_MAX, NULL)
 */
struct slot ds_JointLookup(const struct ds_Dynamics *pipeline, const ds_JointId id);
/*
 * Enable collision between joint body-pair. NO-OP if invalid id or collision is already 
 * enabled.
 * NOTE: collision is only enabled when all joints agree; if one joint has collision
 *       disabled, collision stays disabled.
 */
void        ds_JointCollisionEnable(struct ds_Dynamics *pipeline, const ds_JointId id);
/*
 * Disable collision between joint body-pair. NO-OP if invalid id or collision is already
 * disabled.
 */
void        ds_JointCollisionDisable(struct ds_Dynamics *pipeline, const ds_JointId id);
/*
 * Validate every joint's bookkeeping: id, bodies, island, the set/colour sim back reference and the bodies'
 * joint lists.
 */
void        ds_JointValidateAll(const struct ds_Dynamics *pipeline);

/*
ds_JointSim
===========
ds_JointSim is a discriminating union storing all different types of physical joints. 
*/
struct ds_JointSim
{
    /* joint frame to body frame transform */
    ds_Transform        local_frame[2];
    f32                 force_threshold;    /* breaking force, Newton (F32_INFINITY: never) */
    f32                 torque_threshold;   /* breaking torque, Newton metres */
    
    u32                 joint;      /* index of general joint owning the struct */
    enum ds_JointType   type;
    u32                 body_sim[2];/* body->sim of the two bodies (ACTIVE_BODY_DUMMY_INDEX: static); set by
                                       the prepare stage each tick                                           */

    /* Per-tick solver data shared by every joint type, set by the prepare stage */
    v3                  r[2];       /* world levers from the bodies' centers of mass to their joint frames */
    v3                  com_diff;   /* COM1 - COM0                                                */
    union
    {
        struct ds_DistanceJoint distance;
        struct ds_MouseJoint    mouse;
    };
};
DEFINE_CPOOL_STRUCT(ds_JointSim);

/*
ds_SolverSet
============
A solver set holds the simulation state of a group of islands: the bodies' simulation state (ds_BodySim) and,
in the active set only, their solver state (ds_BodyCompute), the non-touching contacts' indices and the
joints' simulation state (ds_JointSim), in compact pools. The owners index them: body->sim,
contact->compute and joint->sim are slots in the pools of the set named by body->set, contact->set and
joint->set; island->set_island_index is the island's slot in its set's island_pool. A compact pool's removal
moves the last element into the hole, and the moved owner's slot is updated with it.

The fixed sets live on the heap with growable pools:
SOLVER_SET_DISABLED: non-touching contacts whose bodies are static or sleeping; reserved for disabled bodies.
SOLVER_SET_STATIC: the static bodies' simulation state; no compute state, no islands, no contacts.
SOLVER_SET_ACTIVE: every simulated island with its bodies' simulation and compute state. Its contacts are in
    the constraint graph's colours (contact->set is SOLVER_SET_NULL there); its contact_pool holds the
    non-touching contacts with an awake body.
SOLVER_SET_SLEEPING_FIRST and up: one set per sleeping island, created by ds_SolverSetSleep in one heap arena
    (mem) sized by ds_SolverSetSleepMemoryRequirement. Its touching contacts only name it (compute U32_MAX)
    and keep their ds_ContactNarrow; ds_SolverSetWakeUp moves them into the graph and frees the set for reuse.

Only the pipeline sleeps and wakes islands: at the end of SolveConstraints an island whose bodies have all
rested for sleep_time_threshold and that is not flagged for a split goes to sleep; a set wakes when one of its
bodies or contacts is removed, a shape is added to or onto one of its bodies (ds_ShapeAdd), a new contact
touches one of its bodies (ds_IslandMerge), or sleeping is disabled. While sleeping is disabled the bodies' rest
timers stay zero and no island is split or put to sleep.
*/

enum ds_SolverSetType
{
    SOLVER_SET_DISABLED,
    SOLVER_SET_STATIC,
    SOLVER_SET_ACTIVE,
    SOLVER_SET_SLEEPING_FIRST,
};
#define SOLVER_SET_NULL U32_MAX

#define ACTIVE_BODY_DUMMY_INDEX U32_MAX

struct ds_SolverSet
{
    u32                         pool_flags;

    /* a sleeping set's arena (mem_size 0 for the fixed sets) */
    struct arena                mem;

    /* Body simulation state */
    ds_CPool(ds_BodySim)        body_sim_pool;

    /* Body solver computation state (the active set only) */
    ds_CPool(ds_BodyCompute)    body_compute_pool;

    /* Contact indices: the active set's contacts not promoted into the constraint graph; the disabled set's parked contacts */
    ds_CPool(u32)               contact_pool;

    /* A sleeping or disabled set's joints, out of the constraint graph */
    ds_CPool(ds_JointSim)       joint_sim_pool;

    /* Islands in set */
    ds_CPool(u32)               island_pool;
};
DEFINE_POOL(ds_SolverSet);


/*
 * Allocate and set up a ds_SolverSet. The pools are allocated on mem_set (fixed size; the set keeps the arena
 * as its mem) or, with mem_set NULL, on the heap (growable). A pool with initial count 0 is left empty.
 */
struct slot ds_SolverSetAdd(struct arena *mem_set, struct ds_Dynamics *pipeline, const u32 initial_body_sim_count, const u32 initial_body_compute_count, const u32 initial_contact_count, const u32 initial_joint_count, const u32 initial_island_count);
/* Deallocate the given ds_SolverSet: its arena, or its heap pools */
void        ds_SolverSetRemove(struct ds_Dynamics *pipeline, const u32 index);
/* Empty the given ds_SolverSet's pools; their memory is kept */
void        ds_SolverSetFlush(struct ds_Dynamics *pipeline, const u32 index);
/*
 * Wake up the given sleeping ds_SolverSet: its contacts go back into the constraint graph; its bodies' disabled
 * contacts, its bodies (zero velocity, reset sleep timer) and islands into the active set; the set is removed.
 * A fixed set or SOLVER_SET_NULL: no-op.
 */
void        ds_SolverSetWakeUp(struct ds_Dynamics *pipeline, const u32 index);
/* Move the given active island into a new sleeping set. No-op while sleeping is disabled. */
void        ds_SolverSetSleep(struct ds_Dynamics *pipeline, const u32 island);
/* Return the arena size ds_SolverSetSleep needs for the given island */
u64         ds_SolverSetSleepMemoryRequirement(const struct ds_Dynamics *pipeline, const u32 island);
/* Debug validation for the given set */
void        ds_SolverSetValidate(const struct ds_Dynamics *pipeline, const u32 set_index);

/* Internal: Move the body's simulation state to the given set (assumes the body is not in it); into the active set with zero velocity */
void        ds_SolverSetMoveBody(struct ds_Dynamics *pipeline, const u32 body, const u32 set);
/* Internal: Move the non-touching contact between SOLVER_SET_ACTIVE and SOLVER_SET_DISABLED */
void        ds_SolverSetContactNonTouchingSetSwitch(struct ds_Dynamics *pipeline, const u32 contact);


/*
ds_Island
=========
If an island is not sleeping, it stores one or more connected components in the constraint graph. When all bodies
in the graph reaches low enough velocity, the island is split up, creating a sleeping island for each connected
component it stored. Sleeping islands are awoken again by having an external force (new contact or new joint)
act upon one of the island's bodies.
*/

struct ds_Island
{
    ds_IslandId     id;                         /* generational identifier */

    u32             pool_flags;
	u32             constraint_remove_count;    /* Constraints removed counter */
    u32             set;                        /* ds_SolverSet index */
    u32             set_island_index;           /* index into set.island_pool */

	struct DLL	    body_list;
	struct DLL	    contact_list;
    struct DLL      joint_list;

//TODO RMEOVE
	v4 color;
};
DEFINE_POOL(ds_Island);

/*  Return the island corresponding the id; If it doesn't exist, return (NULL, U32_MAX). */
struct slot ds_IslandLookup(struct ds_Dynamics *pipeline, const ds_IslandId id);
/* remove island resources from database */
void 		ds_IslandRemove(struct ds_Dynamics *pipeline, const u32 island);
/* Merge islands (Or simply update if new local contact) using new contact, and return expanded island index */
u32 		ds_IslandMerge(struct ds_Dynamics *pipeline, const u32 island_index0, const u32 island_index1);
/* Split island into its connected components, each a new island; one component: island kept, remove count cleared */
void 		ds_IslandSplit(struct ds_Dynamics *pipeline, const u32 island);
/* Debug printing of island */
void 		ds_IslandPrint(FILE *file, const struct ds_Dynamics *pipeline, const u32 island, const char *desc);
/* Check if the database appears to be valid */
void 		ds_IslandValidateAll(const struct ds_Dynamics *pipeline);


/*
ds_ContactConstraintPoint
=========================
Individual constraint point within a contact constraint.
*/
struct ds_ContactConstraintPoint 
{
    v3      r[2];               /* levers: body i's center of mass to its contact point (body 1: its deepest
                                   point). World axes from contact prep through the velocity phase; body
                                   axes from ds_PositionConstraintInitAndCacheImpulsesRange on (NGS rotates
                                   them by the current rotation)                                        */
    f32     com_separation;     /* dot(com1 - com0, n) at the step's start (ds_ContactNarrow.com_offset)*/
	f32 	normal_impulse;	    /* Normal impulse produced by the contact       */
	f32	    velocity_bias;	    /* scale of velocity_bias along contact normal  */
	f32	    normal_mass;	    /* 1.0f / row(J,i)*Inv(M)*J^T                   */
	f32	    tangent_mass[2];    /* 1.0f / row(J_tangent,i)*Inv(M)*J_tangent^T t */
	f32	    tangent_impulse[2]; /* the tangent impulses produced by the contact */
};


/*
ds_ContactConstraint 
====================
Each individual ds_Contact in the constraint graph may index its ds_ContactConstraint within
the contact's color. The ds_ContactConstraint stores all necessary data for the solver to solve
the contact's contact points.
*/

struct ds_ContactConstraint 
{
	u32 	ccp_count;	 /* Number of contact points in the manifold        */
	struct ds_ContactConstraintPoint ccp[4];

	/* contact base axes */
	v3 	normal;		/* Currently shared contact manifold normal between all point constraints */
	v3	tangent[2];	/* normalized friction directions of contact */

	f32	    restitution;	/* Range[0.0f, 1.0f] : higher => bouncy */
	f32	    friction;	/* TODO: friction = F32Max(b1->friction, b2->friction) */
	//f32	tangent_impulse_bound;	/* TODO: contact_friction * gravity_constant * point_mass */
};
DEFINE_CPOOL_STRUCT(ds_ContactConstraint);


/*
 * Initalize the given range [low, high) of ds_ContactConstraints in the constraint graph. Canonical slot: a static
 * body is put in slot 1 of the compute (body sims, levers and axes swapped), whatever the contact key's order.
 */
void 	ds_ContactConstraintInitRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* Warmup Range [low, high) of applicable ds_ContactConstraints for the given color in the constraint graph */
void 	ds_ContactConstraintWarmupRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* The same warmup for a static or kinematic colour (every contact has exactly one body that is not dynamic, in slot 1): only the dynamic body is read and written. Its results equal ds_ContactConstraintWarmupRange's. */
void 	ds_ContactConstraintWarmupNonDynamicRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* Compute a solver iteration over the given color for contact constraints */
void    ds_ContactConstraintIterateRange(struct ds_Dynamics *pipeline, const u32 color, const u32 cc_low, const u32 cc_high);
/*
 * The same iteration for a static colour (every contact has exactly one static body, in slot 1): the static
 * body's terms are dropped and only the dynamic body is read and written. Results equal
 * ds_ContactConstraintIterateRange's.
 */
void    ds_ContactConstraintIterateStaticRange(struct ds_Dynamics *pipeline, const u32 color, const u32 cc_low, const u32 cc_high);
/*
 * The same iteration for a kinematic colour (every contact has exactly one kinematic body, in slot 1): the
 * kinematic body's velocity is read and only the dynamic body is written, so the contacts of one kinematic body
 * run in parallel. The dynamic body's results equal ds_ContactConstraintIterateRange's.
 */
void    ds_ContactConstraintIterateKinematicRange(struct ds_Dynamics *pipeline, const u32 color, const u32 cc_low, const u32 cc_high);
/* Cache contact impulses and initialize position constraints in the range [low, high) for the given color */
void ds_PositionConstraintInitAndCacheImpulsesRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* Compute a solver iteration over the given color for position constraints in range [low, high) */
void ds_PositionConstraintIterateRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* The same iteration for a static colour (one static body per contact, in slot 1); results equal ds_PositionConstraintIterateRange's. */
void ds_PositionConstraintIterateStaticRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* The same iteration for a kinematic colour (one kinematic body per contact, in slot 1, read at its integrated pose); the dynamic body's results equal ds_PositionConstraintIterateRange's. */
void ds_PositionConstraintIterateKinematicRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);

/*
 * The joint stages, each over the range [low, high) of the colour's joint_sim_pool. A colour's joints and
 * contacts share no dynamic body, so within a colour they run in any order; across colours the chain orders them.
 * They may share a static or kinematic body (body 1), which no stage stores into: every joint type writes body 1
 * only when it is dynamic.
 */
/* Resolve the body sims and compute the per-tick solver data of the joints */
void    ds_JointConstraintInitRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* Apply the joints' cached impulses from the previous tick */
void    ds_JointConstraintWarmupRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* One velocity (PGS) iteration over the joints */
void    ds_JointConstraintIterateRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* One position (NGS) iteration over the joints */
void    ds_JointPositionConstraintIterateRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* Flag the joints whose reaction exceeds a threshold in the worker's joint_breaking_set; the last velocity iteration */
void    ds_JointBreakingCheckRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);

/*
 * The per-type procedures the stages above call for one joint: jsim is the joint's sim in its colour, bcomp[i]
 * and bsim[i] the two bodies' compute and simulation state (the static dummies for a static body); timestep is the
 * tick length in seconds (the range rows' speculative bias is a gap per tick).
 */
void    ds_DistanceJointConstraintInit(struct ds_JointSim *jsim, struct ds_BodyCompute *bcomp[2], struct ds_BodySim *bsim[2], const f32 timestep);
void    ds_DistanceJointConstraintWarmup(struct ds_JointSim *jsim, struct ds_BodyCompute *bcomp[2], struct ds_BodySim *bsim[2]);
void    ds_DistanceJointConstraintIterate(struct ds_JointSim *jsim, struct ds_BodyCompute *bcomp[2], struct ds_BodySim *bsim[2]);
void    ds_DistanceJointPositionConstraintIterate(struct ds_JointSim *jsim, struct ds_BodyCompute *bcomp[2], struct ds_BodySim *bsim[2]);
/* the mouse joint has no position pass */
void    ds_MouseJointConstraintInit(struct ds_JointSim *jsim, struct ds_BodyCompute *bcomp[2], struct ds_BodySim *bsim[2], const f32 timestep);
void    ds_MouseJointConstraintWarmup(struct ds_JointSim *jsim, struct ds_BodyCompute *bcomp[2], struct ds_BodySim *bsim[2]);
void    ds_MouseJointConstraintIterate(struct ds_JointSim *jsim, struct ds_BodyCompute *bcomp[2], struct ds_BodySim *bsim[2]);

/*
ds_SolverConfig
===============
Numerical parameters for solving islands. Derive clamps every value into its range and fills the derived ones.
*/

struct ds_SolverConfig
{
	u32 	pgs_iteration_count;	/* >= 1 : velocity solver iteration count */
	u32 	ngs_iteration_count;	/* >= 1 : position solver iteration count */
	u32 	warmup_solver;		/* bool : Should warmup solver when applicable */
	v3 	    gravity;		/* m/s^2, world frame */
	f32 	baumgarte_constant;  	/* [0, 1] : fraction of the penetration past linear_slop removed per position iteration */
    f32     max_linear_correction;           /* >= 0 : max linear correction (m) of a constraint per position iteration */
    f32     max_linear_velocity_magnitude;       /* >= 0 : the speed (m/s) a body's velocity is clamped to each step; 0: no limit */
    f32     max_linear_velocity_magnitude_inv;   /* Derived: 1 / max_linear_velocity_magnitude; 0: no limit */
    f32     max_angular_velocity_magnitude;      /* >= 0 : the rate (rad/s) a body's angular velocity is clamped to each step; 0: no limit */
    f32     max_angular_velocity_magnitude_inv;  /* Derived: 1 / max_angular_velocity_magnitude; 0: no limit */
	f32 	linear_dampening;	/* >= 0 : coefficient in diff. eq. dv/dt = -coeff*v */
	f32 	angular_dampening;	/* >= 0 : coefficient in diff. eq. dv/dt = -coeff*v */
	f32 	linear_slop;		/* > 0 : allowed penetration (m) before the position solver corrects */
	f32 	speculative_distance;	/* Derived: 4 * linear_slop: contact points are kept out to this separation (m) */
	f32 	restitution_threshold; 	/* >= 0 : restitution applies if separating_velocity < -threshold */

	u32 	sleep_enabled;		/* bool : enable sleeping of bodies  */
	f32 	sleep_time_threshold; /* > 0 : time (s) a body must have low velocity before it may fall asleep */
	f32 	sleep_linear_velocity_sq_limit; /* > 0 : maximum linear velocity squared of a body falling asleep */
	f32 	sleep_angular_velocity_sq_limit; /* > 0 : maximum angular velocity squared of a body falling asleep */

	u32 	enable_continuous;	/* bool : continuous collision of fast bodies against static shapes; their sensor hits too (ds_SensorPhase) */
	f32 	ccd_safe_advancement_factor; /* [0, 1] : a body is fast if a point may move further than this times its min_extent in a step */
};
extern struct ds_SolverConfig *g_solver_config;

/* Return default config */
struct ds_SolverConfig      ds_SolverConfigDefault(void);
/* Return a valid and derived config from the provided config. */
struct ds_SolverConfig      ds_SolverConfigDerive(const struct ds_SolverConfig *config);
/* Set global config. */
void                        ds_SolverConfigPush(struct ds_SolverConfig *config);
/* Clear global config. */
void                        ds_SolverConfigPop(void);
/* Return the required size in bits when serializing the config (bit-packed). */
u64                         ds_SolverConfigSerializeBitPackedSize(const struct ds_SolverConfig *config);
/* Serialize the config bit-packed. WARNING: Assumes config fits in the stream. */
void                        ds_SolverConfigSerializeBitPacked(struct SS *ss, const struct ds_SolverConfig *config);
/* Returns 1 on success. On failure return 0 (bad stream, another version; config zeroed) and reset the stream position. */
u32                         ds_SolverConfigTryDeserializeBitPacked(struct SS *ss, struct ds_SolverConfig *config);

/*
ds_CGraphColor
==============
ds_CGraphColor stores the solver data of the active constraints of one colour, tightly packed for the solver's
ranges: contact i of the colour is contact_pool[i] (its pipeline index) with its solver state in
contact_compute_pool[i]; contact->compute is i and contact->color the colour. body_bitset marks the dynamic
bodies with a constraint in the colour (unused for CG_SERIAL_COLOR).
*/
struct ds_CGraphColor
{
    struct ds_BitSet                body_bitset;
    ds_CPool(ds_ContactCompute)     contact_compute_pool;
    ds_CPool(u32)                   contact_pool;
    ds_CPool(ds_JointSim)           joint_sim_pool;
};



#define CG_COLOR_COUNT              28
#define CG_STATIC_COLOR_COUNT       4
#define CG_KINEMATIC_COLOR_COUNT    4
#define CG_DYNAMIC_COLOR_COUNT      (CG_COLOR_COUNT - CG_STATIC_COLOR_COUNT - CG_KINEMATIC_COLOR_COUNT - 1) 
#define CG_STATIC_COLOR_FIRST       0
#define CG_STATIC_COLOR_LAST        (CG_STATIC_COLOR_FIRST + CG_STATIC_COLOR_COUNT - 1)
#define CG_KINEMATIC_COLOR_FIRST    (CG_STATIC_COLOR_LAST + 1)
#define CG_KINEMATIC_COLOR_LAST     (CG_KINEMATIC_COLOR_FIRST + CG_KINEMATIC_COLOR_COUNT - 1)
#define CG_DYNAMIC_COLOR_FIRST      (CG_KINEMATIC_COLOR_LAST + 1)
#define CG_DYNAMIC_COLOR_LAST       (CG_DYNAMIC_COLOR_FIRST + CG_DYNAMIC_COLOR_COUNT - 1)
#define CG_SERIAL_COLOR             (CG_COLOR_COUNT-1) 
#define CG_INVALID_COLOR            CG_COLOR_COUNT


/*
ds_DynamicsMetrics
==================
Pipeline metrics data.
*/

struct ds_DynamicsMetrics
{
    u32 hull_call_count;            /* Number of calls to HullContact           */ 
    u32 hull_cache_probe_count;     /* Number of existing caches probed         */
    u32 hull_cache_eviction_count;  /* Number of evicted caches                 */

    u32 mesh_call_count;            /* Number of hull-mesh triangle tests       */
    u32 mesh_cache_probe_count;     /* Number of existing caches probed         */
    u32 mesh_cache_eviction_count;  /* Number of evicted caches                 */

    u32 warm_point_count;           /* constraint points with a cache to search     */
    u32 warm_match_id;              /* a cached point with the same id found        */
};

/* Flush statistics */
void    ds_DynamicsMetricsFlush(struct ds_DynamicsMetrics *metrics);
/* Add statistics */
void    ds_DynamicsMetricsAdd(struct ds_DynamicsMetrics *sum, const struct ds_DynamicsMetrics *metrics);
/* Print statistics */
void    ds_DynamicsMetricsPrint(FILE *file, const struct ds_DynamicsMetrics *metrics);


/*
ds_DynamicsDraw
===============
Debug records of a tick: one struct per worker (parallel pushes) and one in the pipeline (serial).
The structs are flushed at start of each physics tick.

Constraint points and forces are at the step's start pose, where the solver applied them; joint
segments and body axes at the end pose. The renderer scales forces by force_scale.
*/

/* Force (N) at a world point; the colour is the config's at the push */
struct ds_ForceDraw
{
    v3f64   origin;
    v3      force;
    v4      color;
};
DEFINE_CPOOL_STRUCT(ds_ForceDraw);

struct ds_DynamicsDraw
{
    ds_CPool(r_SegmentWorld)    segment;
    ds_CPool(r_PointWorld)      point;
    ds_CPool(ds_ForceDraw)      force;
};

/*
ds_DynamicsDrawConfig
=====================
Debug drawing configuration (per-pipeline). Derive clamps every value into its range: flags to 0/1, modes below
their count, lengths and sizes to >= 0, fractions and colour components to [0, 1].
*/

/* shape colouring; static bodies grey and opaque except in UNIFORM */
enum ds_ShapeColorMode
{
    DRAW_COLOR_UNIFORM = 0,         /* uniform color for all shapes */
    DRAW_COLOR_RANDOM,              /* hue hashed from the body index */
    DRAW_COLOR_ISLAND,              /* hue hashed from the island index */
    DRAW_COLOR_SLEEP,               /* green awake, red sleeping */
    DRAW_COLOR_BODY_TYPE,           /* kinematic blue, dynamic white */
    DRAW_COLOR_VELOCITY,            /* blue to red by linear kinetic energy, energy_max red */
    DRAW_COLOR_TOUCHING,            /* lit while in contact */
    DRAW_COLOR_FAST,                /* lit while fast (BODY_FLAG_FAST: needed CCD in the last step) */
    DRAW_COLOR_SENSOR,              /* lit while inside a sensor, static shapes too */
    DRAW_COLOR_MODE_COUNT
};

/* contact and joint points */
enum ds_PointColorMode
{
    DRAW_POINT_UNIFORM = 0,         /* uniform color for all points */
    DRAW_POINT_GRAPH_COLOR,         /* by the constraint graph colour */
    DRAW_POINT_COLOR_MODE_COUNT
};

#define DRAW_POINT_COLOR_COUNT  (CG_COLOR_COUNT + DRAW_POINT_COLOR_MODE_COUNT)

struct ds_DynamicsDrawConfig
{
    u32     draw_shapes;
    enum ds_ShapeColorMode shape_color_mode;
    u32     draw_dbvh;              /* the dynamic proxy tree, per frame */
    u32     draw_sbvh;              /* the static proxy tree, per frame */
    u32     draw_kbvh;              /* the kinematic proxy tree, per frame */
    u32     draw_bounds;            /* every shape's proxy box, per frame */
    u32     draw_mesh_bvh;          /* every tri mesh's BVH, built once per shape (c_Shape.render_bvh) */
    u32     draw_constraint_points; /* every manifold point (body 0's side) and joint anchor (r_PointWorld) */
    u32     draw_contact_forces;    /* per manifold point: the normal force and the two friction forces on body 0 (ds_ForceDraw) */
    u32     draw_joints;            /* the segment between a joint's anchors: a distance joint color_joint inside its range,
                                       blending to color_joint_error at joint_error_max metres outside it; a mouse joint
                                       anchor to target in color_mouse_joint */
    enum ds_PointColorMode point_color_mode;
    u32     draw_on_top;            /* points and segments through the scene (no depth test); else only where visible */
    u32     draw_body_axes;         /* every active body: its mass centre (point) and frame axes (x red, y green, z blue) */
    u32     draw_joint_forces;
    u32     draw_joint_breakage;    /* with draw_joints: the segment mixes from its colour to color_joint_break by the joint's
                                       force (torque) over its threshold; unbreakable joints keep their colour */

    f32     force_scale;            /* metres per newton */
    f32     point_size;             /* pixels; read at draw */
    f32     joint_error_max;        /* metres outside the range at which a distance joint is drawn fully color_joint_error */
    f32     axis_length;
    u32     refinement;             /* sphere and capsule meshes (r_MeshShape); read when a mesh is built */
    f32     energy_max;             /* DRAW_COLOR_VELOCITY: the linear kinetic energy (J) drawn fully red */
    f32     shape_alpha;            /* RANDOM and ISLAND: the dynamic shapes' alpha */
    f32     shape_saturation;       /* RANDOM and ISLAND: HSL saturation, 0 grey ... */
    f32     shape_lightness;        /* ... and lightness, 1/2 the pure hue, 1 white */

    v4      color_dbvh;
    v4      color_sbvh;
    v4      color_kbvh;
    v4      color_bounds;
    v4      color_mesh_bvh;
    v4      color_shape;            /* UNIFORM */
    v4      color_static;           /* static bodies in every mode but UNIFORM */
    v4      color_kinematic;        /* BODY_TYPE */
    v4      color_dynamic;
    v4      color_sleeping;         /* SLEEP */
    v4      color_awake;
    v4      color_velocity_low;     /* VELOCITY: at rest ... */
    v4      color_velocity_high;    /* ... and at energy_max */
    v4      color_touching;         /* TOUCHING */
    v4      color_not_touching;
    v4      color_fast;             /* FAST; the other dynamic bodies color_dynamic */
    v4      color_sensor;           /* sensor shapes, in every mode */
    v4      color_sensed;           /* SENSOR; the other dynamic bodies color_dynamic */
    v4      color_point[DRAW_POINT_COLOR_COUNT];    /* [constraint colour] under GRAPH_COLOR; else [CG_COLOR_COUNT + mode] */
    v4      color_contact_force;
    v4      color_friction_force;
    v4      color_joint_force;
    v4      color_joint;
    v4      color_mouse_joint;
    v4      color_joint_error;
    v4      color_joint_break;
    v4      color_mass_center;
};

/* Return default config (the editor's: shapes on, random colours, everything else off) */
struct ds_DynamicsDrawConfig    ds_DynamicsDrawConfigDefault(void);
/* Return a valid and derived config from the provided config. */
struct ds_DynamicsDrawConfig    ds_DynamicsDrawConfigDerive(const struct ds_DynamicsDrawConfig *config);
/* Return the required size when serializing the config. */
u64                             ds_DynamicsDrawConfigSerializeSize(const struct ds_DynamicsDrawConfig *config);
/* Serialize the config (aligned). WARNING: Assumes config fits in the stream. */
void                            ds_DynamicsDrawConfigSerialize(struct SS *ss, const struct ds_DynamicsDrawConfig *config);
/* Returns 1 on success. On failure return 0 (bad stream, another version; config zeroed) and reset the stream position. */
u32                             ds_DynamicsDrawConfigTryDeserialize(struct SS *ss, struct ds_DynamicsDrawConfig *config);

/*
ds_DynamicsConfig
=================
The pipeline's simulation parameters. Derive clamps every value into its range and derives the contained configs.
*/
struct ds_DynamicsConfig
{
    u32     initial_size;                       /* alloc-time : the pools' initial capacity, a power of two */

    struct ds_SolverConfig          solver;
    struct ds_NumericsConfig        numerics;
};
extern const struct ds_DynamicsConfig *g_dynamics_config;

/* Return default config */
struct ds_DynamicsConfig    ds_DynamicsConfigDefault(void);
/* Return a valid and derived config from the provided config. */
struct ds_DynamicsConfig    ds_DynamicsConfigDerive(const struct ds_DynamicsConfig *config);
/* Set global configs (config, solver, numerics, worker) from pipeline: required pushed by a tick, a config update and the pair queries. */
void                        ds_DynamicsConfigPush(struct ds_Dynamics *pipeline);
/* Clear global configs. */
void                        ds_DynamicsConfigPop(struct ds_Dynamics *pipeline);
/* Derive and apply pipeline's config_pending (alloc-time values kept; sleeping switched if changed). */
void                        ds_DynamicsConfigUpdatePending(struct ds_Dynamics *pipeline);
/* Return the required size in bits when serializing the config (bit-packed). */
u64                         ds_DynamicsConfigSerializeBitPackedSize(const struct ds_DynamicsConfig *config);
/* Serialize the config bit-packed. WARNING: Assumes config fits in the stream. */
void                        ds_DynamicsConfigSerializeBitPacked(struct SS *ss, const struct ds_DynamicsConfig *config);
/* Returns 1 on success. On failure return 0 (bad stream, another version; config zeroed) and reset the stream position. */
u32                         ds_DynamicsConfigTryDeserializeBitPacked(struct SS *ss, struct ds_DynamicsConfig *config);



/*
ds_DynamicsWorker
=================
Worker owned dynamics data. Core to the pipeline here is the worker's double-buffered frame memory. 
Many parts of the pipeline pushes cached data onto the frame. 
*/

struct ds_Align(DS_CACHE_LINE) ds_DynamicsWorker
{
    struct arena                frame_arr[2]; /* Double-buffered; Master thread switches arena on new frame */
    struct arena *              frame;
    
    struct ds_DynamicsMetrics   metrics;
    struct ds_DynamicsDraw      draw;         /* debug drawing from jobs; flushed each tick */
    struct ds_BitSet            joint_breaking_set; /* bit = joint index whose reaction exceeded a threshold this tick */
    struct ds_BitSet            contact_promote_demote_set;
};

/* indexed by workers using their thread indices (ds_ThreadSelfIndex()) */
extern struct ds_DynamicsWorker *g_dynamics_worker;


/*
ds_CGraph
=========
ds_CGraph is a persistent graph that models all constraints in the pipeline. Each implicit vertex
in the graph represents a rigid body, and  each edge between two bodies represents a constraint
from either a contact or a joint. Whenever a new constraint is added between two bodies, it is 
assigned a unique color from all the other constraints that shares bodies (vertices) with it. If
we have exhausted the available colors, we assign the constraint to the serial color. 

Now that we have every constraint colored, we may process all constraints with the same color in
parallel (except the serial color, solved in one range). For good information on this, see Erin Catto's
post "SIMD Matters". A static body never moves, so it takes no colour bit: static-dynamic constraints only
need colours distinct per dynamic body and get the static colours; dynamic-dynamic constraints get the
dynamic colours. A kinematic body moves, but the solver only reads it: kinematic-dynamic contacts get the
kinematic colours the same way, any number of them on one kinematic body in one colour.

Furthermore, in order to mitigate ghost collisions, static-dynamic constraints are processed first in each
solver iteration, by the static variants of the contact stages (ds_ContactConstraintIterateStaticRange,
ds_PositionConstraintIterateStaticRange: one static body per contact, its terms dropped). The kinematic colours
run the kinematic variants (ds_ContactConstraintIterateKinematicRange, ds_PositionConstraintIterateKinematicRange:
the kinematic body is read, never stored). Both groups warm up with ds_ContactConstraintWarmupNonDynamicRange,
which touches the dynamic body only. The solver runs the colours in index order:

    CG_STATIC_COLOR_FIRST .. CG_STATIC_COLOR_LAST => CG_KINEMATIC_COLOR_FIRST .. CG_KINEMATIC_COLOR_LAST
        => CG_DYNAMIC_COLOR_FIRST .. CG_DYNAMIC_COLOR_LAST => CG_SERIAL_COLOR
*/
struct ds_CGraph
{
    struct ds_CGraphColor color[CG_COLOR_COUNT];
};

/* Allocate and setup the pipeline's constraint graph */
void                    ds_CGraphAlloc(struct ds_Dynamics *pipeline, const u32 initial_count);
/* Deallocate the pipeline's constraint graph */
void                    ds_CGraphDealloc(struct ds_Dynamics *pipeline);
/* Flush the pipeline's constraint graph data */
void                    ds_CGraphFlush(struct ds_Dynamics *pipeline);
/* Validate the state of the pipeline's constraint graph */
void                    ds_CGraphValidate(const struct ds_Dynamics *pipeline);
/* Grow the constraint graph's body bit sets to the body pool's length. */
void                    ds_CGraphIncreaseSize(struct ds_Dynamics *pipeline);
/* Allocate and setup a new ds_JointSim */
struct ds_JointSim *    ds_CGraphJointAdd(struct ds_Dynamics *pipeline, struct ds_Joint *joint);
/* Deallocate a ds_JointSim */
void                    ds_CGraphJointRemove(struct ds_Dynamics *pipeline, struct ds_Joint *joint);
/* 
 * Add contact to constraint graph (And unset the contact set index WITHOUT removing it from the set).
 */
void                    ds_CGraphContactAdd(struct ds_Dynamics *pipeline, struct ds_Contact *contact);
/* Remove the contact from the constraint graph; the last contact of its colour takes its slot (compute index updated). */
void                    ds_CGraphContactRemove(struct ds_Dynamics *pipeline, struct ds_Contact *contact);


/*
ds_BroadJobPhase
=================
*/

enum ds_BroadJobType
{
    BROAD_JOB_SEED,
    BROAD_JOB_COUNT
};

struct ds_BroadJob
{
    u32 tmp;
};

struct ds_BroadJobPhase
{
    struct ds_JobPhase              phase;
    struct ds_BroadJob *            job;
    u32                             job_count;
    struct ds_ParallelForChain      pf;
    struct ds_Dynamics *            pipeline;
};

/*
 * The phases' dispatch functions (ds_JobDispatchFunction, ds_job.h): run the job of the phase g_scheduler->phase
 * points at and return the number of jobs it pushed minus 1 (U32_MAX for none). Set by ds_JobPhaseAlloc in the
 * pipeline's allocation; the scheduler calls them, nothing else does.
 */
u32 ds_BroadJobPhaseDispatch(const ds_JobId job);

/*
ds_NarrowJobPhase
=================
*/

enum ds_NarrowJobType
{
    NARROW_JOB_SEED,
    NARROW_JOB_COUNT
};

struct ds_NarrowJob
{
    u32 tmp;
};

struct ds_NarrowJobPhase
{
    struct ds_JobPhase              phase;
    struct ds_NarrowJob *           job;
    u32                             job_count;
    struct ds_ParallelForChain      pf[CG_COLOR_COUNT + 1];
    struct ds_Dynamics *            pipeline;
};

/* see ds_BroadJobPhaseDispatch */
u32 ds_NarrowJobPhaseDispatch(const ds_JobId job);


/*
ds_SolverJobPhase
=================
*/

enum ds_SolverJobType
{
    SOLVER_JOB_SEED,
    SOLVER_JOB_COUNT
};

struct ds_SolverJob 
{
    u32 tmp;
};

struct ds_ProxyDirty
{
    struct aabb bbox;
    u32         shape;
};

struct ds_ProxyQuery
{
    u32     count[3];       /* [motion of the bvh queried]: the shape's new pairs there */
    u32 *   query[3];
};
DEFINE_CPOOL_STRUCT(ds_ProxyQuery);

struct ds_SensorHit
{
    u32 sensor;
    u32 shape;
};
DEFINE_ARRAY_STRUCT(ds_SensorHit);

struct ds_ProxyRange
{
    u32                     count;
    struct ds_ProxyDirty *  proxy;
    ds_Array(ds_SensorHit)  sensors_hit;
};

struct ds_ShapeSweep
{
    struct ds_TimeOfImpactArg   arg;
    struct aabb                 bbox;
    u32                         shape;
};
DEFINE_ARRAY_STRUCT(ds_ShapeSweep);

struct ds_SolverJobPhase
{
    struct ds_JobPhase              phase;

	struct ds_Dynamics *   pipeline;

    struct ds_SolverJob *           job;
    u32                             job_count;

    struct ds_ParallelForChain      pf_body_update;
    struct ds_ParallelForChain      pf_contact_init;
    struct ds_ParallelForChain      pf_joint_init;
    struct ds_ParallelForChain      pf_external_forces;
    struct ds_ParallelForChain      pf_contact_warmup;
    struct ds_ParallelForChain      pf_joint_warmup;
    struct ds_ParallelForChain      pf_velocity_solve;      /* per iteration and colour: the colour's joints, then its contacts */
    struct ds_ParallelForChain      pf_integrate;
    struct ds_ParallelForChain      pf_cache_impulse_and_position_init;
    struct ds_ParallelForChain      pf_position_solve;      /* per iteration and colour: the colour's joints, then its contacts */

    struct ds_ParallelForChain      pf_orientation;
    struct ds_ProxyRange *          proxy_range;
};

/* see ds_BroadJobPhaseDispatch */
u32 ds_SolverJobPhaseDispatch(const ds_JobId job);

/*
ds_RemovalJobPhase
=================
*/

enum ds_RemovalJobType
{
    REMOVAL_JOB,
    REMOVAL_JOB_COUNT
};

struct ds_Align(DS_CACHE_LINE) ds_RemovalJob
{
    struct ds_BitSet    removal_set;
};

struct ds_RemovalJobPhase
{
    struct ds_JobPhase              phase;
    struct ds_RemovalJob *          job;
    u32                             job_count;
    struct ds_ParallelForChain      pf;
    struct ds_Dynamics *            pipeline;
};

/* see ds_BroadJobPhaseDispatch */
u32 ds_RemovalJobPhaseDispatch(const ds_JobId job);

/*
ds_SensorJobPhase
=================
*/

enum ds_SensorJobType
{
    SENSOR_JOB,
    SENSOR_JOB_COUNT
};

struct ds_SensorRange
{
    struct ds_SensorHit *   hit;
    u32                     count;
};

struct ds_Align(DS_CACHE_LINE) ds_SensorJob
{
    struct ds_BitSet    touched;
};

struct ds_SensorJobPhase
{
    struct ds_JobPhase              phase;
    struct ds_SensorJob *           job;
    u32                             job_count;
    struct ds_ParallelForChain      pf;
    struct ds_SensorRange *         range;
    struct ds_Dynamics *            pipeline;
};

/* see ds_BroadJobPhaseDispatch */
u32 ds_SensorJobPhaseDispatch(const ds_JobId job);

/*
ds_RebuildJobPhase
==================
*/

enum ds_RebuildJobType
{
    REBUILD_JOB,
    REBUILD_JOB_COUNT
};

struct ds_RebuildJobPhase
{
    struct ds_JobPhase              phase;
    struct ds_ParallelForChain      pf;
    struct BVH *                    bvh;
    ds_Array(u32)                   subtrees;
};

/* see ds_BroadJobPhaseDispatch */
u32 ds_RebuildJobPhaseDispatch(const ds_JobId job);


/*
=================================================================================================================
|						Physics Pipeline			  	      	    	|
=================================================================================================================
*/

#define UNIFORM_SIZE 256
#define GRAVITY_CONSTANT_DEFAULT 9.80665f
/* Longest joint length and range bound, meters; an "unbounded" range ends here (ds_DistanceJointClampRange) */
#define JOINT_LENGTH_MAX 1.0e5f
/*
 * Fewest ticks per spring oscillation: a joint's hertz is clamped to 1 / (JOINT_OSCILLATION_TICKS_MIN * timestep),
 * ds_Dynamics.spring_hertz_max, at add. Erin Catto, GDC 2011 "Soft Constraints": a spring needs at least 4 steps per oscillation, below that an
 * explicitly stepped spring blows up and a spring is indistinguishable from a rigid constraint anyway. The soft
 * row is implicit and does not blow up, but past that rate hertz no longer describes the motion.
 */
#define JOINT_OSCILLATION_TICKS_MIN 4.0f

#define PHYSICS_EVENT_ISLAND(pipeline, event_type, island_index)					        \
	{												                                        \
		struct ds_PhysicsEvent *__physics_debug_event = ds_PhysicsEventPush(pipeline);	\
		__physics_debug_event->type = event_type;						                    \
		__physics_debug_event->island = island_index;						                \
	}

#define	PhysicsEventBodyNew(pipeline, _body)		                                        \
	{												                                        \
		struct ds_PhysicsEvent *__physics_debug_event = ds_PhysicsEventPush(pipeline);	\
		__physics_debug_event->type = PHYSICS_EVENT_BODY_NEW;						        \
		__physics_debug_event->body = _body;						                        \
	}
#define	PhysicsEventBodyRemoved(pipeline, body_entity)                                      \
	{												                                        \
		struct ds_PhysicsEvent *__physics_debug_event = ds_PhysicsEventPush(pipeline);	\
		__physics_debug_event->type = PHYSICS_EVENT_BODY_REMOVED;						    \
		__physics_debug_event->entity = body_entity;						                \
	}
#define	PhysicsEventIslandAsleep(pipeline, island)	    PHYSICS_EVENT_ISLAND(pipeline, PHYSICS_EVENT_ISLAND_ASLEEP, island)
#define	PhysicsEventIslandAwake(pipeline, island)	    PHYSICS_EVENT_ISLAND(pipeline, PHYSICS_EVENT_ISLAND_AWAKE, island)
#define	PhysicsEventIslandNew(pipeline, island)		    PHYSICS_EVENT_ISLAND(pipeline, PHYSICS_EVENT_ISLAND_NEW, island)
#define PhysicsEventIslandExpanded(pipeline, island)    PHYSICS_EVENT_ISLAND(pipeline, PHYSICS_EVENT_ISLAND_EXPANDED, island)
#define PhysicsEventIslandRemoved(pipeline, island)         PHYSICS_EVENT_ISLAND(pipeline, PHYSICS_EVENT_ISLAND_REMOVED, island)
#define PhysicsEventJointBreaking(pipeline, _joint)                                         \
	{												                                        \
		struct ds_PhysicsEvent *__physics_debug_event = ds_PhysicsEventPush(pipeline);	\
		__physics_debug_event->type = PHYSICS_EVENT_JOINT_BREAKING;				            \
		__physics_debug_event->joint = _joint;				                                \
	}
#define PhysicsEventContactNew(pipeline, _contact)					                        \
	{												                                        \
		struct ds_PhysicsEvent *__physics_debug_event = ds_PhysicsEventPush(pipeline);	\
		__physics_debug_event->type = PHYSICS_EVENT_CONTACT_NEW;				            \
		__physics_debug_event->contact = _contact;				                            \
	}
#define PhysicsEventContactRemoved(pipeline, body0, shape0, body1, shape1)                  \
	{												                                        \
		struct ds_PhysicsEvent *__physics_debug_event = ds_PhysicsEventPush(pipeline);	\
		__physics_debug_event->type = PHYSICS_EVENT_CONTACT_REMOVED;				        \
		__physics_debug_event->contact_removed_bodies[0] = body0;				            \
		__physics_debug_event->contact_removed_bodies[1] = body1;				            \
		__physics_debug_event->contact_removed_shapes[0] = shape0;				            \
		__physics_debug_event->contact_removed_shapes[1] = shape1;				            \
	}

#define PHYSICS_EVENT_SENSOR(pipeline, event_type, visitor, _sensor, _visitor, _external, _visitor_external)  \
	{                                                                                       \
		struct ds_PhysicsEvent *__physics_debug_event = ds_PhysicsEventPush(pipeline);      \
		__physics_debug_event->type = event_type;                                           \
		__physics_debug_event->sensor_shape = _sensor;                                      \
		__physics_debug_event->visitor = _visitor;                                          \
		__physics_debug_event->sensor_external = _external;                                 \
		__physics_debug_event->sensor_visitor_external = _visitor_external;                 \
	}

#define PhysicsEventSensorShapeBegin(pipeline, sensor, shape, external, shape_external)     \
	PHYSICS_EVENT_SENSOR(pipeline, PHYSICS_EVENT_SENSOR_SHAPE_BEGIN, sensor_visitor_shape,  \
	                     sensor, shape, external, shape_external)
#define PhysicsEventSensorShapeEnd(pipeline, sensor, shape, external, shape_external)       \
	PHYSICS_EVENT_SENSOR(pipeline, PHYSICS_EVENT_SENSOR_SHAPE_END, sensor_visitor_shape,    \
	                     sensor, shape, external, shape_external)
#define PhysicsEventSensorBodyBegin(pipeline, sensor, body, external, body_external)        \
	PHYSICS_EVENT_SENSOR(pipeline, PHYSICS_EVENT_SENSOR_BODY_BEGIN, sensor_visitor_body,    \
	                     sensor, body, external, body_external)
#define PhysicsEventSensorBodyEnd(pipeline, sensor, body, external, body_external)          \
	PHYSICS_EVENT_SENSOR(pipeline, PHYSICS_EVENT_SENSOR_BODY_END, sensor_visitor_body,      \
	                     sensor, body, external, body_external)

enum ds_PhysicsEventType
{
	PHYSICS_EVENT_CONTACT_NEW,
	PHYSICS_EVENT_CONTACT_REMOVED,
	PHYSICS_EVENT_ISLAND_NEW,
	PHYSICS_EVENT_ISLAND_EXPANDED,
	PHYSICS_EVENT_ISLAND_REMOVED,
	PHYSICS_EVENT_ISLAND_AWAKE,
	PHYSICS_EVENT_ISLAND_ASLEEP,
	PHYSICS_EVENT_BODY_NEW,
	PHYSICS_EVENT_BODY_REMOVED,
	PHYSICS_EVENT_JOINT_BREAKING,   /* the joint's reaction exceeded a threshold this tick */
	PHYSICS_EVENT_SENSOR_SHAPE_BEGIN,
	PHYSICS_EVENT_SENSOR_SHAPE_END,
	PHYSICS_EVENT_SENSOR_BODY_BEGIN,
	PHYSICS_EVENT_SENSOR_BODY_END,
	PHYSICS_EVENT_COUNT
};

struct ds_PhysicsEvent
{
	u32         pool_flags;
    struct DLLNode   node;

	u64			ns;	/* time of event: the pipeline's own clock, frames_completed * ns_tick at the push */
	enum ds_PhysicsEventType type;
	union
	{
        u32                     entity;
		ds_IslandId             island;
		ds_BodyId          body;
        ds_ContactId            contact;
        ds_JointId              joint;
        
        struct 
        {
            ds_BodyId      contact_removed_bodies[2];
            ds_ShapeId          contact_removed_shapes[2];
        };

        struct
        {
            ds_ShapeId          sensor_shape;
            union
            {
                ds_ShapeId      sensor_visitor_shape;
                ds_BodyId       sensor_visitor_body;
            };
            u64                 sensor_external;
            u64                 sensor_visitor_external;
        };
	};
};
DEFINE_POOL(ds_PhysicsEvent);

enum rigidBodyColorMode
{
	RB_COLOR_MODE_BODY = 0,
	RB_COLOR_MODE_COLLISION,
	RB_COLOR_MODE_ISLAND,
	RB_COLOR_MODE_SLEEP,
	RB_COLOR_MODE_COUNT
};

/*
ds_DynamicsExternal
===================
Pointer to external (shared) dynamics data such as prefabs.
*/
struct ds_DynamicsExternal
{
    struct c_ShapeDB *      cshape_db;
    ds_SDB(ds_BodyPrefab) * body_prefab_db;
    ds_SDB(ds_ShapePrefab) *shape_prefab_db;
};

/*
ds_DynamicsRuntime
==================
State depending on the runtime config. Every ds_Dynamics owns a runtime; on ds_DynamicsTick,
mem_tick is set, a record pushed and popped on ds_DynamicsTick() entry and exit, respectively.
*/
struct ds_DynamicsRuntime
{
    struct ds_DynamicsWorker *      worker;
    u32                             worker_count;

    struct ds_BroadJobPhase *       broad_phase;
    struct ds_NarrowJobPhase *      narrow_phase;
    struct ds_SolverJobPhase *      solver_phase;
    struct ds_RemovalJobPhase *     removal_phase;
    struct ds_SensorJobPhase *      sensor_phase;
    struct ds_RebuildJobPhase *     rebuild_phase;

    struct ds_DynamicsDraw          draw;                   /* debug drawing: what the serial phases push */
    struct ds_DynamicsDrawConfig    draw_config;
    struct ds_DynamicsMetrics       metrics;

    struct ds_DynamicsProfile *     profile;                /* current profile          */
    struct ds_DynamicsProfile *     profile_buf;            /* profile buffer           */
    u64                             profile_length;         /* buffer length            */
    u64                             profile_next;           /* monotonically increasing */

    struct arena *                  mem_tick;
    u32                             heap_allocated;
};

/* Allocate runtime resources (Optional: on the arena). */
void    ds_DynamicsRuntimeAlloc(struct arena *mem, struct ds_DynamicsRuntime *runtime);
/* Deallocate runtime resources (NO-OP if allocated with arena) */
void    ds_DynamicsRuntimeDealloc(struct ds_DynamicsRuntime *runtime);


/*
ds_Dynamics
===========
TODO
*/
struct ds_Dynamics 
{
    struct ds_DynamicsRuntime       runtime;

    struct ds_DynamicsConfig        config;                 /* what the ticks read (g_dynamics_config while pushed) */
    struct ds_DynamicsConfig        config_pending;         /* the host's edits, buffered until ds_DynamicsConfigUpdatePending applies them */

	u64				                ns_tick;		        /* ns per game tick */
	u64 			                frames_completed;	    /* number of completed physics frames */ 

    f32                             timestep;

	const struct ds_DynamicsExternal *  external;           /* externally owned; constant during a tick */

	ds_Pool(ds_Body)              body_pool;
    ds_CPool(ds_External)           body_external_pool;     /* [body index]; an entry per slot of body_pool, only grows */
    struct ds_BitSet                body_usage_set;         /* Bodies in use */

	ds_Pool(ds_Shape)	            shape_pool;
    ds_CPool(ds_ShapeAuxilliary)    shape_auxilliary_pool;  /* [shape index]; an entry per slot of shape_pool, only grows */
    ds_Pool(ds_Sensor)              sensor_pool;            /* one per DS_SHAPE_SENSOR shape; added and removed with it */
    struct ds_BitSet                sensor_usage_set;       /* Sensors in use */
    ds_Pool(ds_SensorBodyPair)      sensor_body_pair_pool;
    struct ds_HashMap               sensor_body_pair_map;   /* (sensor index, visitor ds_BodyId) -> body pair */
    ds_Pool(ds_SensorShapePair)     sensor_shape_pair_pool;
    struct ds_HashMap               sensor_shape_pair_map;  /* (sensor index, visitor ds_ShapeId) -> shape pair */
    struct ds_BitSet                sensor_shape_pair_usage_set; /* Shape pairs in use */
    struct BVH                      bvh[3];                 /* [motion]: the bvh of the static, dynamic and kinematic shapes */
    struct BVHWalk                  dbvh_walk;              /* bvh[DS_MOTION_DYNAMIC]: where its subtree rebuilds go on */
    u32                             dbvh_top_rebuild_job;   /* bvh[DS_MOTION_DYNAMIC]: the global job rebuilding its top; U32_MAX: none */
    u32                             static_bvh_dirty;       /* a static shape was added or removed since bvh[DS_MOTION_STATIC]'s last rebuild */
    u32                             kinematic_bvh_dirty;    /* a kinematic shape was added, removed or re-inserted since bvh[DS_MOTION_KINEMATIC]'s last rebuild */
    struct BVH                      static_sensor_bvh;      /* the static sensors; leaf filter: the sensor search's */
    struct BVH                      moving_sensor_bvh;      /* the kinematic and dynamic sensors; leaf filter: the sensor search's */
    u32                             static_sensor_bvh_dirty; /* a static sensor was added or removed since static_sensor_bvh's last rebuild */
    u32                             moving_sensor_bvh_dirty; /* a moving sensor was added, removed or re-inserted since moving_sensor_bvh's last rebuild */

    struct ds_BitSet                shape_dirty_set;        /* the shapes whose proxy box changed since the last broadphase: they query for pairs, then the set is cleared */
    ds_CPool(ds_ProxyQuery)         dirty_shape_query;      /* per shape index: the broadphase's new pairs of the frame */

    ds_Pool(ds_Joint)             joint_pool;
    ds_CPool(ds_External)           joint_external_pool;    /* [joint index]; an entry per slot of joint_pool, only grows */

	ds_Pool(ds_PhysicsEvent)      event_pool;
	struct DLL		            event_list;

    struct ds_CGraph                cgraph;

    ds_Pool(ds_SolverSet)         solver_set_pool;        /* index 0,1,2 reserved for DISABLED,STATIC,ACTIVE sets */

    /* contact net list nodes are owned as follows:
	 *
	 *  contact->key.shape0 owns slot 0
	 *  contact->key.shape1 owns slot 1
	 *
	 * i.e. the smaller index owns slot 0 and the larger index owns slot 1.  */
    ds_Pool(ds_Contact)           contact_pool;   
    ds_CPool(ds_ContactNarrow)   contact_narrow_pool;
	struct ds_HashMap	            contact_map;		
    struct ds_BitSet                contact_usage_set;
    ds_TSlab(ds_TriCache)           tri_cache_slab;
    ds_TSlab(ds_SolverManifold)     manifold_slab;

    ds_IslandId                     island_to_split;            /* the island the next tick splits, chosen at the end of the solve (null: none) */
	ds_Pool(ds_Island)            island_pool;	    
    struct ds_BitSet                island_high_energy_set;   /* High energy islands per-frame. */

};

/**************** PHYISCS PIPELINE API ****************/

/* Allocate pipeline with default config. */
struct ds_Dynamics ds_DynamicsAllocDefault(const struct ds_DynamicsExternal *external, const u64 ns_tick);
/* Allocate pipeline with custom config. */
struct ds_Dynamics ds_DynamicsAlloc(const struct ds_DynamicsConfig *config, const struct ds_DynamicsExternal *external, const u64 ns_tick);
/* Deallocate pipeline resources. */
void 			ds_DynamicsDealloc(struct ds_Dynamics *pipeline);
/* Flush pipeline resources, and reset frame counter. */
void			ds_DynamicsFlush(struct ds_Dynamics *pipeline);
/* Simulate one frame of ns_tick. ds_DynamicsConfig must be pushed.  */
void 			ds_DynamicsTick(struct arena *tmp, struct ds_Dynamics *pipeline, const u64 ns_tick);
/* Hash bodies in order from low to high and return the final hash  */
u64             ds_DynamicsHash(const struct ds_Dynamics *pipeline);
/* Validate and ds_Assert internal state of physics pipeline */
void			ds_DynamicsValidate(const struct ds_Dynamics *pipeline);
/*
 * Return (shape index, t) of the ray's first hit among shapes whose category shares no bit with filter,
 * or (U32_MAX, F32_INFINITY) on no hit or a zero direction.
 */
u32f32 			ds_DynamicsRayCastParameter(const struct ds_Dynamics *pipeline, const struct rayWorld *ray, const u32 filter);
/*
 * Internal: switch sleeping on or off at once; switching off wakes every sleeping set and zeroes every body's rest
 * timer. Callers set config.solver.sleep_enabled instead; ds_DynamicsConfigUpdatePending applies it through these.
 */
void 			ds_DynamicsSleepEnable(struct ds_Dynamics *pipeline);
void 			ds_DynamicsSleepDisable(struct ds_Dynamics *pipeline);
/* Print resource usage */
void            ds_DynamicsPrintUsage(const struct ds_Dynamics *pipeline);

#ifdef DS_PHYSICS_DEBUG
#define PHYSICS_PIPELINE_VALIDATE(pipeline)	ds_DynamicsValidate(pipeline)
#else
#define PHYSICS_PIPELINE_VALIDATE(pipeline)
#endif

/*
ds_GeometricMover
=================
ds_GeometricMover is a capsule with a velocity and position. Calls to
ds_DynamicsGeometricMover update the capsule's position by iteratively
solving its overlap with rigid bodies and minimizing its distance to

    target = position + translation.

Any dynamic bodies the mover touches have an impulse applied to them
based on mover state and the mover's velocity is clipped against all
contact planes that is found.
*/
struct ds_GeometricMover
{
    v3f64           position;
    v3              velocity;
    struct capsule  capsule;
    u32             apply_impulse;
};

void ds_DynamicsGeometricMover(struct ds_Dynamics *dynamics, struct ds_GeometricMover *mover, const v3 translation);

/**************** PHYISCS PIPELINE INTERNAL API ****************/

/*
 * Internal: Return on mem a sweep of each fast shape and sensor of the body, meshes left out, from its pose to its
 * end pose (bcomp). An entry must not be copied: its arg may point into itself.
 */
ds_Array(ds_ShapeSweep) ds_BodyShapeSweeps(struct arena *mem, const struct ds_Dynamics *pipeline, const struct ds_BodySim *sim, const struct ds_BodyCompute *bcomp);
/*
 * Internal: Sweep the body's shape sweeps (sensors skipped) against the static shapes; cut its end pose (bcomp)
 * short at the time of impact and return it.
 */
f32             ds_BodyCCDShapesVsStaticShapes(struct arena *tmp, struct ds_BodyCompute *bcomp, const struct ds_Dynamics *pipeline, const struct ds_BodySim *sim, const ds_Array(ds_ShapeSweep) sweeps);
/*
 * Internal: Return on mem the static sensors the body's shape sweeps (sensors skipped) reach in [0, toi) and have
 * no pair with the shape yet, one (sensor, shape) per hit.
 */
ds_Array(ds_SensorHit) ds_BodyCCDShapesVsStaticSensors(struct arena *mem, struct arena *tmp, const struct ds_Dynamics *pipeline, const struct ds_BodySim *sim, const ds_Array(ds_ShapeSweep) sweeps, const f32 toi);
/*
 * Internal: Return on mem the static shapes the body's sensor sweeps reach in [0, toi) and have no pair with the
 * sensor yet, one (sensor, shape) per hit.
 */
ds_Array(ds_SensorHit) ds_BodyCCDSensorsVsStaticShapes(struct arena *mem, struct arena *tmp, const struct ds_Dynamics *pipeline, const struct ds_BodySim *sim, const ds_Array(ds_ShapeSweep) sweeps, const f32 toi);


/**************** ds_snapshot.c: serialization (platform-independent: little-endian field by field) ****************/

/* per type: the bytes the element takes, the element written, the element read */
u64             ds_BodySerializeSize(const struct ds_Body *body);
void            ds_BodySerialize(struct SS *ss, const struct ds_Body *body);
u32             ds_BodyTryDeserialize(struct SS *ss, struct ds_Body *body);
u64             ds_ExternalSerializeSize(const struct ds_External *external);
void            ds_ExternalSerialize(struct SS *ss, const struct ds_External *external);
u32             ds_ExternalTryDeserialize(struct SS *ss, struct ds_External *external);
u64             ds_ShapeAuxilliarySerializeSize(const struct ds_ShapeAuxilliary *auxilliary);
void            ds_ShapeAuxilliarySerialize(struct SS *ss, const struct ds_ShapeAuxilliary *auxilliary);
u32             ds_ShapeAuxilliaryTryDeserialize(struct SS *ss, struct ds_ShapeAuxilliary *auxilliary);
u64             ds_ShapeSerializeSize(const struct ds_Shape *shape);
void            ds_ShapeSerialize(struct SS *ss, const struct ds_Shape *shape);
u32             ds_ShapeTryDeserialize(struct SS *ss, struct ds_Shape *shape);
u64             ds_SensorSerializeSize(const struct ds_Sensor *sensor);
void            ds_SensorSerialize(struct SS *ss, const struct ds_Sensor *sensor);
u32             ds_SensorTryDeserialize(struct SS *ss, struct ds_Sensor *sensor);
u64             ds_SensorBodyPairSerializeSize(const struct ds_SensorBodyPair *pair);
void            ds_SensorBodyPairSerialize(struct SS *ss, const struct ds_SensorBodyPair *pair);
u32             ds_SensorBodyPairTryDeserialize(struct SS *ss, struct ds_SensorBodyPair *pair);
u64             ds_SensorShapePairSerializeSize(const struct ds_SensorShapePair *pair);
void            ds_SensorShapePairSerialize(struct SS *ss, const struct ds_SensorShapePair *pair);
u32             ds_SensorShapePairTryDeserialize(struct SS *ss, struct ds_SensorShapePair *pair);
u64             ds_JointSerializeSize(const struct ds_Joint *joint);
void            ds_JointSerialize(struct SS *ss, const struct ds_Joint *joint);
u32             ds_JointTryDeserialize(struct SS *ss, struct ds_Joint *joint);
u64             ds_PhysicsEventSerializeSize(const struct ds_PhysicsEvent *event);
void            ds_PhysicsEventSerialize(struct SS *ss, const struct ds_PhysicsEvent *event);
u32             ds_PhysicsEventTryDeserialize(struct SS *ss, struct ds_PhysicsEvent *event);
u64             ds_ContactSerializeSize(const struct ds_Contact *contact);
void            ds_ContactSerialize(struct SS *ss, const struct ds_Contact *contact);
u32             ds_ContactTryDeserialize(struct SS *ss, struct ds_Contact *contact);
u64             ds_IslandSerializeSize(const struct ds_Island *island);
void            ds_IslandSerialize(struct SS *ss, const struct ds_Island *island);
u32             ds_IslandTryDeserialize(struct SS *ss, struct ds_Island *island);
u64             ds_ProxyQuerySerializeSize(const struct ds_ProxyQuery *query);
void            ds_ProxyQuerySerialize(struct SS *ss, const struct ds_ProxyQuery *query);
u32             ds_ProxyQueryTryDeserialize(struct SS *ss, struct ds_ProxyQuery *query);
u64             ds_BodySimSerializeSize(const struct ds_BodySim *bsim);
void            ds_BodySimSerialize(struct SS *ss, const struct ds_BodySim *bsim);
u32             ds_BodySimTryDeserialize(struct SS *ss, struct ds_BodySim *bsim);
u64             ds_BodyComputeSerializeSize(const struct ds_BodyCompute *bcomp);
void            ds_BodyComputeSerialize(struct SS *ss, const struct ds_BodyCompute *bcomp);
u32             ds_BodyComputeTryDeserialize(struct SS *ss, struct ds_BodyCompute *bcomp);
u64             ds_ContactComputeSerializeSize(const struct ds_ContactCompute *compute);
void            ds_ContactComputeSerialize(struct SS *ss, const struct ds_ContactCompute *compute);
u32             ds_ContactComputeTryDeserialize(struct SS *ss, struct ds_ContactCompute *compute);
u64             ds_JointSimSerializeSize(const struct ds_JointSim *jsim);
void            ds_JointSimSerialize(struct SS *ss, const struct ds_JointSim *jsim);
u32             ds_JointSimTryDeserialize(struct SS *ss, struct ds_JointSim *jsim);
u64             ds_SolverManifoldSerializeSize(const struct ds_SolverManifold *manifold);
void            ds_SolverManifoldSerialize(struct SS *ss, const struct ds_SolverManifold *manifold);
u32             ds_SolverManifoldTryDeserialize(struct SS *ss, struct ds_SolverManifold *manifold);
/* Return the required size when serializing the set (memory, pools and its contacts' frame data). */
u64             ds_SolverSetSerializeSize(const struct ds_Dynamics *pipeline, const u32 set);
/* Serialize the set (aligned). WARNING: Assumes set fits in the stream. */
void            ds_SolverSetSerialize(struct SS *ss, const struct ds_Dynamics *pipeline, const u32 set);
/*
 * Deserialize into the allocated, zeroed set slot. The contact pool and the worker frames must already be
 * restored. Returns 1 on success and 0 on failure; on failure the slot is zeroed again.
 */
u32             ds_SolverSetTryDeserialize(struct SS *ss, struct ds_Dynamics *pipeline, const u32 set);
/* Return the required size when serializing the color (pools, body bitset and its contacts' frame data). */
u64             ds_CGraphColorSerializeSize(const struct ds_Dynamics *pipeline, const u32 color);
/* Serialize the color (aligned). WARNING: Assumes color fits in the stream. */
void            ds_CGraphColorSerialize(struct SS *ss, const struct ds_Dynamics *pipeline, const u32 color);
/* Deserialize the color. The contact pool and the worker frames must already be restored. Returns 1 on success and 0 on failure. */
u32             ds_CGraphColorTryDeserialize(struct SS *ss, struct ds_Dynamics *pipeline, const u32 color);
/* Return the required size when serializing the constraint graph. */
u64             ds_CGraphSerializeSize(const struct ds_Dynamics *pipeline);
/* Serialize the constraint graph (aligned). WARNING: Assumes graph fits in the stream. */
void            ds_CGraphSerialize(struct SS *ss, const struct ds_Dynamics *pipeline);
/* Deserialize the constraint graph. The contact pool and the worker frames must already be restored. Returns 1 on success and 0 on failure. */
u32             ds_CGraphTryDeserialize(struct SS *ss, struct ds_Dynamics *pipeline);
/* Return the required size when serializing the pipeline. */
u64             ds_DynamicsSerializeSize(const struct ds_Dynamics *pipeline);
/* Serialize the pipeline (aligned). WARNING: Assumes pipeline fits in the stream. */
void            ds_DynamicsSerialize(struct SS *ss, const struct ds_Dynamics *pipeline);
/*
 * Deserialize a pipeline from stream and allocate resources on the heap. (Optional: runtime allocated
 * on mem if != NULL). Return 1 on success, or 0 on failure. On failure, stream and mem is restored. 
 */
u32             ds_DynamicsTryDeserialize(struct arena *mem, struct SS *ss, struct ds_Dynamics *pipeline, const struct ds_DynamicsExternal *external);

/* push physics event into pipeline memory and return pointer to allocated event */
struct ds_PhysicsEvent *	ds_PhysicsEventPush(struct ds_Dynamics *pipeline);

/**************** ds_dynamics_draw.c: pushes into ds_DynamicsDraw ****************/

/* Internal: the colour's contacts [low, high): manifold points and the forces on body 0; from the cache stage, the levers still in world axes */
void                        ds_ContactDrawRange(struct ds_Dynamics *pipeline, const u32 color, const u32 low, const u32 high);
/* Internal: the active bodies [low, high): mass centre and frame axes; from the orientation stage */
void                        ds_BodyDrawRange(struct ds_Dynamics *pipeline, const u32 low, const u32 high);
/* Internal: after the solve: every awake joint's anchors, forces and segment; sims through the body, the sleep pass has run */
void                        ds_DynamicsDrawFrameEnd(struct ds_Dynamics *pipeline);

/**************** ds_ContactNarrow: inline definitions ****************/

static ds_ForceInline ds_Array(ds_SolverManifold) ds_SolverManifoldArray(const struct ds_Dynamics *pipeline, const u32 contact)
{
    struct ds_ContactNarrow *buffer = pipeline->contact_narrow_pool.buf + contact;
    return (ds_Array(ds_SolverManifold))
    {
        .buf = (buffer->type == SOLVER_MANIFOLD_INTERNAL) ? &buffer->manifold : buffer->manifold_array.buf,
        .length = buffer->count,
        .base = U32_MAX,
    };
}

/**************** ds_BreakageOption: inline definitions ****************/

static ds_ForceInline struct ds_BreakageOption ds_BreakageOption(const f32 force_threshold, const f32 torque_threshold)
{
    ds_Assert(force_threshold == force_threshold && torque_threshold == torque_threshold);
    return (struct ds_BreakageOption)
    {
        .force_threshold = F32Max(force_threshold, 0.0f),
        .torque_threshold = F32Max(torque_threshold, 0.0f),
    };
}

static ds_ForceInline struct ds_BreakageOption ds_BreakageOptionNone(void)
{
    return (struct ds_BreakageOption) { .force_threshold = F32_INFINITY, .torque_threshold = F32_INFINITY };
}

#ifdef __cplusplus
} 
#endif

#endif
