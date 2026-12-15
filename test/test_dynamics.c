#include "ds_test.h"
#include "ds_init.h"
#include "ds_dynamics.h"
#include "ds_vector.h"
#include "ds_quaternion.h"
#include "ds_collision.h"
#include "ds_geometry.h"
#include "ds_platform.h"

/* the ticks' scratch memory: one arena for every direct tick of the suite (a server's frame arena takes that role elsewhere) */
static struct arena *DynamicsTestTickArena(void)
{
    static struct arena tick = { 0 };
    if (!tick.stack_ptr)
    {
        tick = ArenaAlloc(NULL, 16*1024*1024);
    }
    return &tick;
}

static f32 DynamicsTestBodyMass(const struct ds_Dynamics *pipeline, const struct ds_Body *body)
{
    const struct ds_SolverSet *set = pipeline->solver_set_pool.buf + body->set;
    return set->body_sim_pool.buf[body->sim].mass;
}

/*
Dynamics tests
==============
Resting scenes built around several world origins (agent_notes/f64_positions.txt P7c). Sleeping is
disabled, so every body is solved every tick; once settled, nothing should move. Poses are measured
relative to the scene origin, in f64:

    sink    how far a body settled below its placement along the support normal: the resting
            penetration of the contacts below it (the solver steers towards linear_slop, 5 mm, per
            contact)
    drift   max |p(t) - p(s)| and max angle(q(t), q(s)) over the measured ticks, s = the first one
    jitter  max |p(t) - p(t - 1)| over the measured ticks

Checks, at every origin: sink, drift and jitter within their bounds, and the final relative poses within
DYNAMICS_TEST_ORIGIN_TOLERANCE (position) and DYNAMICS_TEST_ORIGIN_ANGLE (rotation) of those at origin 0:
the simulation must not depend on where the scene is. (With f32 world positions, the representable
positions alone were 1 mm apart at 10 km.)

The bounds come from measurements (2026-10-15, GCC, DS_DEBUG; worst over the origins):

    scene   sink        drift                   jitter      vs origin 0
    box     1.5 mm      1.1e-8 m, 2.2e-8 rad    2.0e-10 m   8.5e-10 m, 0 rad
    stack   4.8 mm      5.2e-4 m, 1.7e-4 rad    6.7e-5 m    2.4e-9 m, 0 rad
    slope   1.2 mm      3.6e-9 m, 2.5e-9 rad    2.0e-10 m   3.4e-9 m, 0 rad

The four-box stack still creeps after settling (the same at every origin): its bounds guard against
regressions, they are not a goal. Rounding the body positions to f32 after every step (as with f32
storage) fails all three: 1 mm off at 10 km, up to 6 cm (and a stack drifting 8 cm) at 100-1000 km.

Sleeping is switched through the pipeline's config (config.solver.sleep_enabled, then
ds_DynamicsConfigUpdatePending): a run switches it off after alloc.

Snapshot round trip (DynamicsSnapshotTest; agent_notes/physics_serialization_design.txt): a scene with seven
islands that fall asleep at different frames is snapshotted at several frames. Each snapshot must
    - be as large as ds_DynamicsSerializeSize predicts;
    - fail to restore from every truncated stream, leaving the stream position and the arena as they were;
    - restore twice, both copies equal to the original right away and after each of the next
      SNAPSHOT_TEST_COMPARE_TICKS ticks, ticked side by side (frame count, pool counts, dynamics hash, and
      every body's id, set, sim slot, island, sleep timer and pose, bit for bit);
    - re-serialize from a copy to the same size.
A lone box is removed before one check (pools with free slots), and the last check first wakes every sleeping
set in the original and in the copies. DynamicsSnapshotMeshTest runs the same checks, without the wake check, on
boxes dropped onto a relief terrain (mesh contacts): a copy's mesh contacts hold the original's triangle caches,
entry for entry (a separation entry's feature ids are not written, so they are not compared). A restore points the dynamics globals at the copy, so the test points
them back at the original (ds_DynamicsConfigPush) before calling into it outside a tick.

Kinematic bodies (DynamicsSnapshotKinematicTest): the checks of DynamicsSnapshotTest on a moving kinematic slab with
three riders, two boxes hanging from it by distance joints and a box dropped onto it; a resting kinematic slab
whose island (two boxes on it) falls asleep; a resting and a spinning kinematic box. Between checks the moving slab
is reversed and the resting one set moving (ds_BodyVelocitySet). Some snapshot must hold a contact and a joint in a
kinematic colour, and a sleeping set with a kinematic body and a box.

Lowered cache max (DynamicsSnapshotCacheMaxTest): boxes asleep on a flat terrain mesh, then cache_count_max lowered
below a sleeping mesh contact's triangle cache, which keeps its length (the max only bounds rebuilt caches). The
snapshot restores with no config pushed and with the original's pushed; both copies equal the original, also when
woken and ticked side by side, and the woken contacts' rebuilt caches hold at most the lowered max.

Solver sets (DynamicsSleepTest): a two-box stack and a lone box fall asleep into one set each (one island and the
bodies' simulation state without compute state in the set's arena, the contacts only naming the set; the active
set empty). Waking a fixed set or the null index does nothing. Removing the top box wakes the stack's
set (slot freed, the bottom box active with compute state and a reset sleep timer, the lone box still asleep);
the bottom box sleeps again into the freed slot; disabling sleeping wakes everything.

Parking (DynamicsParkingTest): a sleeping island's non-touching contacts whose other body is static or asleep sit
in the disabled set with the partial sleeping bit clear and return to the active set on a wake; a contact created
between two sleeping bodies starts there; a shape added to a sleeping body wakes it.

Sleep toggle (DynamicsSleepToggleTest): the parking scene asleep with two parked contacts. Switching sleeping off,
on a copy restored from a snapshot and on the original (one box awake with a partly run rest timer), wakes every
set, empties the disabled set and zeroes every rest timer. While off, an island
with removed constraints rests two seconds without a rest timer, a split or a sleep; switched back on, it is split
and its boxes sleep only once they have rested the threshold from zero.

Static shape add (DynamicsStaticShapeAddTest): a static wall added into a sleeping box, and into an awake resting
box, has its contact at once (active, the box awake) and touching after a tick.

Constraint graph (DynamicsGraphTest): a three-box row and a slab carrying nine boxes, more than the dynamic
colours. After a tick every contact is coloured and the invariants hold (GraphTestCheck: static colours hold
static-dynamic contacts, dynamic colours dynamic-dynamic ones, one contact per dynamic body and colour, a
colour's body bits mark exactly its dynamic bodies), the slab fills every dynamic colour and the rest of its
contacts are serial. Removing the slab clears its bits and keeps the rest coloured; once the small boxes
have landed on the ground, only the row's two contacts are in dynamic colours and none is serial.

Joints (DynamicsJointTest; the finished bookkeeping only, agent_notes/joint_design.txt has the rest): a
static-dynamic and a dynamic-dynamic joint found by id and not by a dead generation or the null id, in both
bodies' lists, coloured static and dynamic with their sims pointing back and the local frames copied; a removal
by id empties the lists, the colour and the lookup, a second one is a no-op; a reused slot gets a new
generation; a body's removal takes its joints. No tick runs with a joint alive.

Joints and islands (DynamicsJointIslandTest, sleeping on): three resting boxes in their own islands. A joint
merges two of them (the joint in the merged island's list), a second joint merges the third; removing the second
marks the island and the split, once it rests, keeps the still jointed pair together; removing the last joint
splits the pair. The jointed pair's set carries the joint (its sim in the set's pool, no colour); a joint
to the sleeping third box wakes both sets and merges; removing a sleeping jointed body takes its joints and
wakes the rest. Each step ticks under the debug validation.

Joint collision filter (DynamicsJointCollisionTest): a box stacked on a box. A joint with collide_connected = 0
removes their contact at once without counting a constraint removal, ds_BodyPairMayCollide says 0, and ticks do
not bring the contact back; a second joint with the flag 1 changes nothing (0 wins); removing the suppressing
joint dirties the shapes and the next tick recreates the contact; a joint with the flag 1 alone leaves the
contact in place. Ground contacts stay throughout.

Pendulum (DynamicsPendulumTest): a box on a rigid distance joint to a static pivot, both frames at the
centres of mass, released 0.1 rad off the vertical, 10 s of swing. The length holds to linear_slop, the bob
neither spins nor leaves the swing plane, the period from the interpolated zero crossings matches
2 pi sqrt(L / g) within 1 %, and the swing maxima decay as the solver's velocity damping predicts (sqrt of the
per-tick factor per tick) within 0.02.

Slack rope (DynamicsSlackRopeTest): a box 2 m below a static anchor on a range joint [1, 3] m, both frames at
the centres of mass, thrown upwards at 6 m/s. It stops at range.low, falls freely, stops at range.high and hangs
there. The distance follows the one-dimensional model (gravity and damping, then the separating velocity clamped
so a bound is reached exactly at the end of the tick) within 1 mm, both bounds are reached and never violated
beyond linear_slop, the box rests at range.high for the last second, and it neither spins nor drifts sideways.

Spring (DynamicsSpringTest, DynamicsRangeSpringTest): a box hanging from a static anchor on a spring joint,
frames at the centres of mass, released at the target. Every run is compared tick by tick with a one-dimensional
emulation of the solver along the vertical (gravity and damping, warm start, the target row and the two bound rows
over the velocity iterations, the position pass) within 0.1 mm. Spring, hertz 1, damping ratio 0.2: the period
from the first maxima matches 1 / (hertz sqrt(1 - zeta^2)) within 5 %, the maxima decrease, and the box settles
g / omega^2 below the target within 10 % (the implicit step rests slightly closer). Damping ratio 1: the distance
grows monotonically to the same rest, no overshoot. Range spring [1.5, 2.2] m at hertz 0.5: the spring's own rest
point lies 1 m below the target, beyond range.high, so the box comes to rest on range.high within linear_slop
and never passes it by more.

Coincident anchors (DynamicsCoincidentAnchorsTest): both anchors on one point give the joint no axis, and the
add gives it +x. A rigid joint of 2 m added there pushes its box out along +x in the first tick, by at least
half max_linear_correction (gravity alone would drop it straight down), and holds 2 m a second later. A spring
added there gets the same first push and then swings on the spring; five seconds later the box hangs below the
point between the target and the spring's rest plus the swing's stretch. A rigid joint of 2 m along +x whose box is then put on the anchor keeps +x as its axis: after one
tick the box has moved out along it, the length is back within 10 ticks and holds to 2 linear_slop through the
swing that follows, with no motion out of the plane.

Joint sleep (DynamicsJointSleepTest): three boxes hang still from a static pivot on rigid joints 1 m apart and
fall asleep as one island: the set holds the three joint sims, the joints leave the colours, and each cached
impulse is the tick's weight below it, (3 - i) m g h less the damping's share, within 2 %. Waking the set puts
the joints back in the colours with the same impulses, and the warm start keeps the chain within 0.1 mm for the
next 10 ticks. Asleep again, a joint to a fourth box wakes it and merges the islands (4 joints); the longer chain
sleeps with four impulses (4 - i) m g h. Removing the sleeping bottom joint wakes the chain: the fourth box falls
to the ground, the island splits, and both parts sleep, the chain at its length.

Mouse joint (DynamicsMouseJointTest, DynamicsMouseJointSleepTest): a box alone in the air, held at its centre by
a mouse joint (ds_MouseJointPrefabFromBody: critically damped, 100 weights of pull). At rest it hangs g / omega^2
below the target within 10 % (1 Hz and 4 Hz), straight down and unturned, the joint pulling the tick's weight
within 5 %. A target step of 1 m up moves it there with no descent and no sideways motion, 90 % of the way in
3.89 / omega within a quarter (37 ticks at 1 Hz, 9 at 4 Hz). A hand of half the weight cannot hold it: it falls
over 2 m in a second with the pull pinned at the cap; two weights lift it to the target less the sag. A box
spinning at 5 rad/s held with no braking keeps its spin but for the solver's damping within 2 %; braking of one
weight times the lever is at its cap on the first tick and stops it within a second. With sleep on, the held box
sleeps with its joint sim in the set, out of the colours; a target move wakes it at once and it follows 1 m to
the side within 1 cm; a strength set wakes it; removing the sleeping joint wakes it and it falls, and the setters
on the removed joint are NO-OPs.

Solver (DynamicsSlideTest, DynamicsBounceTest, DynamicsRestingBounceTest): a frictionless box on a 30 degree
slope slides for a second; its downhill speed matches the per-tick recurrence v = (v + g sin(a) dt) / (1 + d dt)
of the solver's gravity and damping within 1 % (the contacts cancel only the normal part), nothing across the
slope, no spin. A box dropped flat with restitution 1 leaves the ground with its impact speed (within the
tick's gravity), one with restitution 0 keeps less than 5 % of it. A box with restitution 1 resting on the
floor rises less than 1 mm in two seconds. DynamicsVelocityCapTest: a free box thrown at twice
max_linear_velocity_magnitude and spun at three times max_angular_velocity_magnitude ends the first tick with both
stored velocities at their caps, directions kept, having moved at most max_linear_velocity_magnitude per step.

Speculative contacts (DynamicsSpeculativeSphereTest): a sphere 1 cm above a static sphere, moving down at
5 m/s. With restitution 0 it ends the first tick touching (within 0.1 mm), arriving at the gap per tick
(0.6 m/s), then neither moves up (0.05 m/s) nor sinks beyond linear_slop for half a second. With restitution 1
it leaves at 5 m/s from the gap and never reaches the static sphere.
DynamicsSpeculativeHullTest: the same for a sphere, a capsule lying flat and a box 1 cm above a static box; the
capsules (two speculative points) and boxes (four) turn less than 1e-3 rad on the first tick, and with restitution 0
over the half second. DynamicsSpeculativeMeshTest: the same for a sphere, a flat capsule and a box (both across cell
boundaries) 1 cm above the mesh floor (DynamicsTestFloorAdd).

Pipeline (DynamicsFirstTickTest, DynamicsFlushTest): 101 bodies added to a pipeline of initial size 64, two of
the new ones joined before the first tick: the joint is coloured at once, and after one tick every contact is
too (the per-colour body bit sets grow as bodies are added). A flushed pipeline is empty, forgets a split it had flagged, and simulates a new scene whose islands reuse
the old slots and ids.

Numerics config (DynamicsNumericsConfigTest): the defaults' derived values against tan^2, cos and sin^2 of their
angles; out-of-range pending values clamped into the applied and the pending fields; the global set and cleared.
*/

#define DYNAMICS_TEST_SETTLE_TICKS      120     /* 2 s at 60 Hz */
#define DYNAMICS_TEST_MEASURE_TICKS     480
#define DYNAMICS_TEST_BOX_MAX           8

#define DYNAMICS_TEST_SINK_PER_CONTACT  0.005   /* m: linear_slop */
#define DYNAMICS_TEST_ORIGIN_TOLERANCE  1e-6    /* m */
#define DYNAMICS_TEST_ORIGIN_ANGLE      1e-6f   /* rad */

struct dynamics_TestBounds
{
    f64     drift;          /* m */
    f32     drift_angle;    /* rad */
    f64     jitter;         /* m */
};

/* resting bodies that should not move: about 100 times the measured values */
static const struct dynamics_TestBounds dynamics_test_bounds_rest = { .drift = 1e-6, .drift_angle = 1e-6f, .jitter = 1e-7 };
/* the four-box stack: about 4 times the measured creep */
static const struct dynamics_TestBounds dynamics_test_bounds_stack = { .drift = 2e-3, .drift_angle = 1e-3f, .jitter = 2e-4 };

struct dynamics_TestBox
{
    v3      position;   /* relative to the scene origin */
    q       rotation;
    v3      hw;
    u32     dynamic;
    f32     friction;
    f32     restitution;
};

struct dynamics_TestScene
{
    struct dynamics_TestBox box[DYNAMICS_TEST_BOX_MAX];
    u32                     box_count;
    v3                      support_normal;     /* sink is measured along it */
};

struct dynamics_TestResult
{
    v3f64   position[DYNAMICS_TEST_BOX_MAX];    /* final, relative to the scene origin */
    q       rotation[DYNAMICS_TEST_BOX_MAX];
    f64     sink[DYNAMICS_TEST_BOX_MAX];
    f64     drift_sq;                           /* maxima over the dynamic bodies */
    f32     drift_angle;
    f64     jitter_sq;
};

static const v3f64 dynamics_test_origin[] =
{
    { .x = 0.0,         .y = 0.0,       .z = 0.0 },
    { .x = 1e4,         .y = 1e4,       .z = 1e4 },
    { .x = 1e5,         .y = 1e5,       .z = 1e5 },
    { .x = 1e6,         .y = -1e6,      .z = 1e6 },
    { .x = -10000.5,    .y = 5000.25,   .z = -12345.678 },
};

static f64 DynamicsTestDistanceSquared(const v3f64 a, const v3f64 b)
{
    const v3f64 d = V3F64Sub(a, b);
    return d.x*d.x + d.y*d.y + d.z*d.z;
}

/* small angles: 2 |vector part of a^-1 b| */
static f32 DynamicsTestAngle(const q a, const q b)
{
    const q r = QMul(QConj(a), b);
    return 2.0f * V3Length(V3(r.x, r.y, r.z));
}

static ds_TransformWorld DynamicsTestPose(const struct ds_Dynamics *pipeline, const ds_BodyId id)
{
    const struct ds_Body *body = ds_BodyLookup(pipeline, id).address;
    const struct ds_SolverSet *set = pipeline->solver_set_pool.buf + body->set;
    return set->body_sim_pool.buf[body->sim].world;
}

/* Add box as a body with its own collision shape at origin + box->position; index is unique per cshape_db. */
static ds_BodyId DynamicsTestBoxAdd(struct arena *mem, struct ds_Dynamics *pipeline, struct c_ShapeDB *cshape_db, const struct dynamics_TestBox *box, const v3f64 origin, const u32 index)
{
    const utf8 id = Utf8Format(mem, "box%u", index);
    const struct c_Shape src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(mem, box->hw) };
    const struct slot slot = c_ShapeDBAdd(cshape_db, id, &src);

    const struct ds_BodyPrefab body_prefab = { .motion = (box->dynamic) ? DS_MOTION_DYNAMIC : DS_MOTION_STATIC, .gravity_scale = 1.0f };
    const ds_TransformWorld t_world = { .rotation = box->rotation, .position = V3F64Add(origin, V3Promote(box->position)) };
    const ds_BodyId body = ds_BodyAdd(pipeline, &body_prefab, &t_world, index);

    const struct ds_ShapePrefab shape_prefab =
    {
        .cshape = slot.index,
        .density = 1.0f,
        .restitution = box->restitution,
        .friction = box->friction,
    };
    const ds_Transform t_local = ds_TransformIdentity();
    ds_ShapeAdd(pipeline, &shape_prefab, &t_local, body, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    return body;
}

static void DynamicsTestRun(struct dynamics_TestResult *result, const struct dynamics_TestScene *scene, const v3f64 origin)
{
    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    ds_BodyId body[DYNAMICS_TEST_BOX_MAX];
    for (u32 i = 0; i < scene->box_count; ++i)
    {
        body[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene->box + i, origin, i);
    }

    ds_TransformWorld previous[DYNAMICS_TEST_BOX_MAX];
    ds_TransformWorld first[DYNAMICS_TEST_BOX_MAX];
    result->drift_sq = 0.0;
    result->drift_angle = 0.0f;
    result->jitter_sq = 0.0;
    for (u32 t = 0; t < DYNAMICS_TEST_SETTLE_TICKS + DYNAMICS_TEST_MEASURE_TICKS; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        ds_PoolFlush(pipeline.event_pool);
        DLLFlush(pipeline.event_list);

        if (t < DYNAMICS_TEST_SETTLE_TICKS)
        {
            continue;
        }

        for (u32 i = 0; i < scene->box_count; ++i)
        {
            const ds_TransformWorld pose = DynamicsTestPose(&pipeline, body[i]);
            if (t == DYNAMICS_TEST_SETTLE_TICKS)
            {
                first[i] = pose;
            }
            else if (scene->box[i].dynamic)
            {
                const f64 drift_sq = DynamicsTestDistanceSquared(pose.position, first[i].position);
                const f64 jitter_sq = DynamicsTestDistanceSquared(pose.position, previous[i].position);
                const f32 drift_angle = DynamicsTestAngle(first[i].rotation, pose.rotation);
                result->drift_sq = (result->drift_sq < drift_sq) ? drift_sq : result->drift_sq;
                result->jitter_sq = (result->jitter_sq < jitter_sq) ? jitter_sq : result->jitter_sq;
                result->drift_angle = F32Max(result->drift_angle, drift_angle);
            }
            previous[i] = pose;
        }
    }

    for (u32 i = 0; i < scene->box_count; ++i)
    {
        result->position[i] = V3F64Sub(previous[i].position, origin);
        result->rotation[i] = previous[i].rotation;
        const v3f64 settled = V3F64Sub(V3Promote(scene->box[i].position), result->position[i]);
        const v3 n = scene->support_normal;
        result->sink[i] = settled.x*n.x + settled.y*n.y + settled.z*n.z;
    }

    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);
    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    ds_SDBDealloc(prefab_db);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
}

/*
 * Run scene at every origin: each run's metrics within bounds (contacts_below[i]: contacts in body i's
 * load path, for its sink bound) and its final relative poses within the origin tolerances of origin 0's.
 */
static u32 DynamicsTestScene(const char *name, const struct dynamics_TestScene *scene, const u32 contacts_below[], const struct dynamics_TestBounds *bounds)
{
    struct dynamics_TestResult reference;
    const u32 origin_count = sizeof(dynamics_test_origin) / sizeof(dynamics_test_origin[0]);
    u32 success = 1;
    for (u32 o = 0; o < origin_count; ++o)
    {
        struct dynamics_TestResult result;
        DynamicsTestRun(&result, scene, dynamics_test_origin[o]);
        if (o == 0)
        {
            reference = result;
        }

        f64 sink_max = 0.0;
        f64 origin_sq = 0.0;
        f32 origin_angle = 0.0f;
        for (u32 i = 0; i < scene->box_count; ++i)
        {
            if (!scene->box[i].dynamic)
            {
                continue;
            }

            sink_max = (sink_max < result.sink[i]) ? result.sink[i] : sink_max;
            if (result.sink[i] < -DYNAMICS_TEST_SINK_PER_CONTACT || result.sink[i] > contacts_below[i] * DYNAMICS_TEST_SINK_PER_CONTACT)
            {
                success = 0;
            }

            const f64 d_sq = DynamicsTestDistanceSquared(result.position[i], reference.position[i]);
            const f32 d_angle = DynamicsTestAngle(reference.rotation[i], result.rotation[i]);
            origin_sq = (origin_sq < d_sq) ? d_sq : origin_sq;
            origin_angle = F32Max(origin_angle, d_angle);
        }

        if (result.drift_sq > bounds->drift*bounds->drift
            || result.drift_angle > bounds->drift_angle
            || result.jitter_sq > bounds->jitter*bounds->jitter
            || origin_sq > DYNAMICS_TEST_ORIGIN_TOLERANCE*DYNAMICS_TEST_ORIGIN_TOLERANCE
            || origin_angle > DYNAMICS_TEST_ORIGIN_ANGLE)
        {
            success = 0;
        }

        fprintf(stdout, "  %-6s origin (%.6g, %.6g, %.6g): sink max %.3e  drift %.3e m %.3e rad  jitter %.3e  vs origin 0: %.3e m %.3e rad\n",
            name, dynamics_test_origin[o].x, dynamics_test_origin[o].y, dynamics_test_origin[o].z,
            sink_max, F32Sqrt((f32) result.drift_sq), result.drift_angle, F32Sqrt((f32) result.jitter_sq),
            F32Sqrt((f32) origin_sq), origin_angle);
    }

    return success;
}

/* a box resting on a static floor */
static struct test_Output DynamicsRestingBoxTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct dynamics_TestScene scene = { .box_count = 2, .support_normal = V3(0.0f, 1.0f, 0.0f) };
    scene.box[0] = (struct dynamics_TestBox) { .position = V3(0.0f, -0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(5.0f, 0.5f, 5.0f), .dynamic = 0, .friction = 0.8f };
    scene.box[1] = (struct dynamics_TestBox) { .position = V3(0.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 1.0f };
    const u32 contacts_below[] = { 0, 1 };

    TEST_TRUE(DynamicsTestScene("box", &scene, contacts_below, &dynamics_test_bounds_rest));

	return output;
}

/* a stack of four boxes on a static floor */
static struct test_Output DynamicsRestingStackTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct dynamics_TestScene scene = { .box_count = 5, .support_normal = V3(0.0f, 1.0f, 0.0f) };
    scene.box[0] = (struct dynamics_TestBox) { .position = V3(0.0f, -0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(5.0f, 0.5f, 5.0f), .dynamic = 0, .friction = 0.8f };
    u32 contacts_below[5] = { 0 };
    for (u32 i = 1; i < scene.box_count; ++i)
    {
        scene.box[i] = (struct dynamics_TestBox) { .position = V3(0.0f, (f32) i - 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 1.0f };
        contacts_below[i] = i;
    }

    TEST_TRUE(DynamicsTestScene("stack", &scene, contacts_below, &dynamics_test_bounds_stack));

	return output;
}

/* a box held by static friction on a 15 degree slope (tan 15 deg ~ 0.27 < friction) */
static struct test_Output DynamicsRestingSlopeTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const q slope = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), 15.0f * F32_PI / 180.0f);
    const v3 n = QUnitRotate(slope, V3(0.0f, 1.0f, 0.0f));
    struct dynamics_TestScene scene = { .box_count = 2, .support_normal = n };
    /* the slope's top face passes through the scene origin */
    scene.box[0] = (struct dynamics_TestBox) { .position = V3Scale(n, -0.5f), .rotation = slope, .hw = V3(5.0f, 0.5f, 5.0f), .dynamic = 0, .friction = 0.8f };
    scene.box[1] = (struct dynamics_TestBox) { .position = V3Scale(n, 0.5f), .rotation = slope, .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 1.0f };
    const u32 contacts_below[] = { 0, 1 };

    TEST_TRUE(DynamicsTestScene("slope", &scene, contacts_below, &dynamics_test_bounds_rest));

	return output;
}

#define SNAPSHOT_TEST_BOX_MAX           32
#define SNAPSHOT_TEST_COPIES            2
#define SNAPSHOT_TEST_COMPARE_TICKS     30
#define SNAPSHOT_TEST_CUTS              32      /* truncations spread over the stream, besides the short ones */
#define SNAPSHOT_TEST_REMOVE_FRAME      120     /* the last box (a lone one) is removed before this check */

/* frames of the checks; each check ticks the original SNAPSHOT_TEST_COMPARE_TICKS frames */
static const u64 snapshot_test_frame[] = { 0, 30, 60, 90, 120, 180, 240, 300, 360 };

/* stream lengths within and just past the header */
static const u64 snapshot_test_cut_short[] = { 0, 1, 8, 16, 28, 36, 44, 64, 96, 128 };

/*
 * A static floor, a six-layer pyramid, a two-box stack, a tumbling box and four lone boxes: seven islands that
 * fall asleep at different frames. Returns the box count.
 */
static u32 SnapshotTestScene(struct dynamics_TestBox box[SNAPSHOT_TEST_BOX_MAX])
{
    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    u32 count = 0;
    box[count++] = (struct dynamics_TestBox) { .position = V3(0.0f, -0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(20.0f, 0.5f, 20.0f), .dynamic = 0, .friction = 0.8f };

    /* each box rests on the two below it, 5 cm gaps within a row */
    for (u32 layer = 0; layer < 6; ++layer)
    {
        const u32 row = 6 - layer;
        for (u32 j = 0; j < row; ++j)
        {
            const f32 x = 1.05f * ((f32) j - 0.5f * (f32) (row - 1));
            box[count++] = (struct dynamics_TestBox) { .position = V3(x, 0.5f + (f32) layer, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f };
        }
    }

    box[count++] = (struct dynamics_TestBox) { .position = V3(0.0f, 0.5f, 8.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f };
    box[count++] = (struct dynamics_TestBox) { .position = V3(0.0f, 1.5f, 8.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f };
    box[count++] = (struct dynamics_TestBox) { .position = V3(8.0f, 2.0f, 0.0f), .rotation = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), 0.5f), .hw = hw, .dynamic = 1, .friction = 0.8f };

    const f32 lone[4][2] = { { -8.0f, -8.0f }, { 8.0f, -8.0f }, { -8.0f, 8.0f }, { 8.0f, 8.0f } };
    for (u32 i = 0; i < 4; ++i)
    {
        box[count++] = (struct dynamics_TestBox) { .position = V3(lone[i][0], 0.55f, lone[i][1]), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f };
    }

    ds_Assert(count <= SNAPSHOT_TEST_BOX_MAX);
    return count;
}

static void SnapshotTestTick(struct ds_Dynamics *pipeline)
{
    ds_DynamicsConfigPush(pipeline);
    ds_DynamicsTick(DynamicsTestTickArena(), pipeline, NSEC_PER_SEC / 60);
    ds_PoolFlush(pipeline->event_pool);
    DLLFlush(pipeline->event_list);
}

static u32 SnapshotTestSleepingSetCount(const struct ds_Dynamics *pipeline)
{
    u32 count = 0;
    for (u32 i = SOLVER_SET_SLEEPING_FIRST; i < pipeline->solver_set_pool.count_max; ++i)
    {
        count += ds_PoolSlotAllocated(pipeline->solver_set_pool.buf + i);
    }
    return count;
}

/* Number of allocated contacts whose contact->set is the given set */
static u32 DynamicsTestSetContactCount(const struct ds_Dynamics *pipeline, const u32 set_index)
{
    u32 count = 0;
    for (u32 i = 0; i < pipeline->contact_pool.count_max; ++i)
    {
        const struct ds_Contact *c = pipeline->contact_pool.buf + i;
        count += (ds_PoolSlotAllocated(c) && c->set == set_index);
    }
    return count;
}

/* Wake every sleeping set in index order; returns how many there were. Leaves pipeline pushed. */
static u32 SnapshotTestWakeAll(struct ds_Dynamics *pipeline)
{
    ds_DynamicsConfigPush(pipeline);
    u32 count = 0;
    for (u32 i = SOLVER_SET_SLEEPING_FIRST; i < pipeline->solver_set_pool.count_max; ++i)
    {
        if (ds_PoolSlotAllocated(pipeline->solver_set_pool.buf + i))
        {
            ds_SolverSetWakeUp(pipeline, i);
            count += 1;
        }
    }
    return count;
}

/*
 * Bit for bit: frame count, pool counts, the dynamics hash, and every body's id, set, sim slot, island, sleep
 * timer and simulated pose.
 */
/* Whether two external pools hold the same entries */
static u32 SnapshotTestExternalEqual(const struct ds_External *a, const u32 a_count, const struct ds_External *b, const u32 b_count)
{
    if (a_count != b_count)
    {
        return 0;
    }

    for (u32 i = 0; i < a_count; ++i)
    {
        if (a[i].id != b[i].id)
        {
            return 0;
        }
    }

    return 1;
}

static u32 SnapshotTestEqual(const struct ds_Dynamics *a, const struct ds_Dynamics *b)
{
    if (a->frames_completed != b->frames_completed
        || a->body_pool.count_max != b->body_pool.count_max
        || a->body_pool.count != b->body_pool.count
        || a->shape_pool.count != b->shape_pool.count
        || a->contact_pool.count != b->contact_pool.count
        || a->contact_pool.count_max != b->contact_pool.count_max
        || a->island_pool.count != b->island_pool.count
        || a->solver_set_pool.count != b->solver_set_pool.count
        || a->shape_pool.count_max != b->shape_pool.count_max
        || a->joint_pool.count_max != b->joint_pool.count_max
        || a->island_pool.count_max != b->island_pool.count_max
        || ds_DynamicsHash(a) != ds_DynamicsHash(b))
    {
        return 0;
    }

    /* the ids, slot for slot: an add into a reused slot derives its id from what the freed slot kept */
    for (u32 i = 0; i < a->shape_pool.count_max; ++i)
    {
        const struct ds_Shape *shape_a = a->shape_pool.buf + i;
        const struct ds_Shape *shape_b = b->shape_pool.buf + i;
        if (ds_PoolSlotAllocated(shape_a) != ds_PoolSlotAllocated(shape_b))
        {
            return 0;
        }

        if (ds_PoolSlotAllocated(shape_a) && (!ds_ShapeIdEqual(shape_a->id, shape_b->id) || shape_a->pool_flags != shape_b->pool_flags || shape_a->sensor != shape_b->sensor))
        {
            return 0;
        }
    }

    if (a->sensor_pool.count_max != b->sensor_pool.count_max)
    {
        return 0;
    }

    for (u32 i = 0; i < a->sensor_pool.count_max; ++i)
    {
        const struct ds_Sensor *sensor_a = a->sensor_pool.buf + i;
        const struct ds_Sensor *sensor_b = b->sensor_pool.buf + i;
        if (ds_PoolSlotAllocated(sensor_a) != ds_PoolSlotAllocated(sensor_b))
        {
            return 0;
        }

        if (ds_PoolSlotAllocated(sensor_a) && (sensor_a->pool_flags != sensor_b->pool_flags || sensor_a->shape != sensor_b->shape || sensor_a->ns_overlap_start != sensor_b->ns_overlap_start || sensor_a->shape_pair_list.count != sensor_b->shape_pair_list.count || sensor_a->body_pair_list.count != sensor_b->body_pair_list.count))
        {
            return 0;
        }
    }

    if (a->sensor_shape_pair_pool.count_max != b->sensor_shape_pair_pool.count_max || a->sensor_body_pair_pool.count_max != b->sensor_body_pair_pool.count_max)
    {
        return 0;
    }

    for (u32 i = 0; i < a->sensor_shape_pair_pool.count_max; ++i)
    {
        const struct ds_SensorShapePair *pair_a = a->sensor_shape_pair_pool.buf + i;
        const struct ds_SensorShapePair *pair_b = b->sensor_shape_pair_pool.buf + i;
        if (ds_PoolSlotAllocated(pair_a) != ds_PoolSlotAllocated(pair_b))
        {
            return 0;
        }

        if (ds_PoolSlotAllocated(pair_a) && (pair_a->sensor != pair_b->sensor || !ds_ShapeIdEqual(pair_a->shape, pair_b->shape) || pair_a->body_pair != pair_b->body_pair || pair_a->generation != pair_b->generation || pair_a->ns_overlap_start != pair_b->ns_overlap_start))
        {
            return 0;
        }
    }

    for (u32 i = 0; i < a->sensor_body_pair_pool.count_max; ++i)
    {
        const struct ds_SensorBodyPair *pair_a = a->sensor_body_pair_pool.buf + i;
        const struct ds_SensorBodyPair *pair_b = b->sensor_body_pair_pool.buf + i;
        if (ds_PoolSlotAllocated(pair_a) != ds_PoolSlotAllocated(pair_b))
        {
            return 0;
        }

        if (ds_PoolSlotAllocated(pair_a) && (pair_a->sensor != pair_b->sensor || !ds_BodyIdEqual(pair_a->body, pair_b->body) || pair_a->generation != pair_b->generation || pair_a->ns_overlap_start != pair_b->ns_overlap_start || pair_a->shape_pair_list.count != pair_b->shape_pair_list.count))
        {
            return 0;
        }
    }

    for (u32 i = 0; i < a->joint_pool.count_max; ++i)
    {
        const struct ds_Joint *joint_a = a->joint_pool.buf + i;
        const struct ds_Joint *joint_b = b->joint_pool.buf + i;
        if (ds_PoolSlotAllocated(joint_a) != ds_PoolSlotAllocated(joint_b))
        {
            return 0;
        }

        if (ds_PoolSlotAllocated(joint_a) && !ds_JointIdEqual(joint_a->id, joint_b->id))
        {
            return 0;
        }
    }

    for (u32 i = 0; i < a->island_pool.count_max; ++i)
    {
        const struct ds_Island *island_a = a->island_pool.buf + i;
        const struct ds_Island *island_b = b->island_pool.buf + i;
        if (ds_PoolSlotAllocated(island_a) != ds_PoolSlotAllocated(island_b))
        {
            return 0;
        }

        if (ds_PoolSlotAllocated(island_a) && !ds_IslandIdEqual(island_a->id, island_b->id))
        {
            return 0;
        }
    }

    for (u32 i = 0; i < a->body_pool.count_max; ++i)
    {
        const struct ds_Body *body_a = a->body_pool.buf + i;
        const struct ds_Body *body_b = b->body_pool.buf + i;
        if (ds_PoolSlotAllocated(body_a) != ds_PoolSlotAllocated(body_b))
        {
            return 0;
        }
        if (!ds_PoolSlotAllocated(body_a))
        {
            continue;
        }

        if (body_a->generation != body_b->generation || body_a->set != body_b->set || body_a->sim != body_b->sim || body_a->island != body_b->island
            || memcmp(&body_a->low_velocity_time, &body_b->low_velocity_time, sizeof(f32)) != 0)
        {
            return 0;
        }

        const struct ds_BodySim *sim_a = a->solver_set_pool.buf[body_a->set].body_sim_pool.buf + body_a->sim;
        const struct ds_BodySim *sim_b = b->solver_set_pool.buf[body_b->set].body_sim_pool.buf + body_b->sim;
        if (memcmp(&sim_a->world.position, &sim_b->world.position, sizeof(v3f64)) != 0
            || memcmp(&sim_a->world.rotation, &sim_b->world.rotation, sizeof(q)) != 0
            || memcmp(&sim_a->world_center_of_mass, &sim_b->world_center_of_mass, sizeof(v3f64)) != 0)
        {
            return 0;
        }
    }

    if (!SnapshotTestExternalEqual(a->body_external_pool.buf, a->body_external_pool.count, b->body_external_pool.buf, b->body_external_pool.count))
    {
        return 0;
    }

    if (!SnapshotTestExternalEqual(a->joint_external_pool.buf, a->joint_external_pool.count, b->joint_external_pool.buf, b->joint_external_pool.count))
    {
        return 0;
    }

    if (a->shape_auxilliary_pool.count != b->shape_auxilliary_pool.count)
    {
        return 0;
    }

    for (u32 i = 0; i < a->shape_auxilliary_pool.count; ++i)
    {
        const struct ds_ShapeAuxilliary *auxilliary_a = a->shape_auxilliary_pool.buf + i;
        const struct ds_ShapeAuxilliary *auxilliary_b = b->shape_auxilliary_pool.buf + i;
        if (auxilliary_a->external.id != auxilliary_b->external.id)
        {
            return 0;
        }
    }

    /* the mesh contacts' triangle caches, entry for entry */
    for (u32 i = 0; i < a->contact_pool.count_max; ++i)
    {
        const struct ds_Contact *c_a = a->contact_pool.buf + i;
        const struct ds_Contact *c_b = b->contact_pool.buf + i;
        if (ds_PoolSlotAllocated(c_a) != ds_PoolSlotAllocated(c_b))
        {
            return 0;
        }

        if (ds_PoolSlotAllocated(c_a) && c_a->generation != c_b->generation)
        {
            return 0;
        }

        if (!ds_PoolSlotAllocated(c_a) || ds_ContactConvexCheck(c_a))
        {
            continue;
        }

        const struct ds_ConcaveCache *cache_a = &a->contact_narrow_pool.buf[i].cache.concave, *cache_b = &b->contact_narrow_pool.buf[i].cache.concave;
        if (cache_a->tri_count != cache_b->tri_count)
        {
            return 0;
        }
        for (u32 e = 0; e < cache_a->tri_count; ++e)
        {
            const struct ds_TriCache *ea = cache_a->tri.buf + e, *eb = cache_b->tri.buf + e;
            if (ea->tri != eb->tri || ea->sat.type != eb->sat.type
                || memcmp(&ea->sat.normal, &eb->sat.normal, sizeof(v3)) != 0 || memcmp(&ea->sat.depth, &eb->sat.depth, sizeof(f32)) != 0
                || (ea->sat.type != SAT_CACHE_SEPARATION && memcmp(ea->sat.feature, eb->sat.feature, sizeof(ea->sat.feature)) != 0))
            {
                return 0;
            }
        }
    }

    return 1;
}

/*
 * Snapshot original and check the round trip (file comment); with wake, every sleeping set is first woken in the
 * original and in each copy. Ticks the original SNAPSHOT_TEST_COMPARE_TICKS frames. Returns 1 if all checks pass,
 * else prints what failed.
 */
static u32 SnapshotTestCheck(struct arena *mem, struct ds_Dynamics *original, struct c_ShapeDB *cshape_db, const u32 wake)
{
    ArenaPushRecord(mem);
    u32 success = 1;
    const unsigned long long frame = original->frames_completed;
    const u32 sleeping = SnapshotTestSleepingSetCount(original);

    const u64 size = ds_DynamicsSerializeSize(original);
    struct SS snap = SSAlloc(mem, size);
    ds_DynamicsSerialize(&snap, original);
    if (snap.bit_index != 8*size)
    {
        fprintf(stdout, "    frame %llu: serialized %llu bits, predicted %llu\n", frame, (unsigned long long) snap.bit_index, (unsigned long long) (8*size));
        success = 0;
    }

    /* every truncated stream fails and leaves the stream position and the arena as they were */
    const u32 cut_short_count = sizeof(snapshot_test_cut_short) / sizeof(snapshot_test_cut_short[0]);
    u32 cut_count = 0;
    for (u32 k = 0; k < cut_short_count + SNAPSHOT_TEST_CUTS; ++k)
    {
        const u64 cut = (k < cut_short_count)
            ? snapshot_test_cut_short[k]
            : (size - 1) * (k - cut_short_count + 1) / SNAPSHOT_TEST_CUTS;
        if (cut >= size)
        {
            continue;
        }

        struct SS view = snap;
        view.bit_index = 0;
        view.bit_count = 8*cut;
        const u64 mem_left = mem->mem_left;
        struct ds_Dynamics copy;
        const u32 restored = ds_DynamicsTryDeserialize(mem, &view, &copy, original->external);
        if (restored)
        {
            ds_DynamicsDealloc(&copy);
        }
        if (restored || view.bit_index != 0 || mem->mem_left != mem_left)
        {
            fprintf(stdout, "    frame %llu: a stream cut at %llu of %llu bytes: restored %u, stream at bit %llu, arena %lld bytes off\n",
                frame, (unsigned long long) cut, (unsigned long long) size, restored, (unsigned long long) view.bit_index,
                (long long) (mem_left - mem->mem_left));
            success = 0;
        }
        cut_count += 1;
    }


    /* each copy equals the original as restored */
    struct ds_Dynamics copy[SNAPSHOT_TEST_COPIES];
    u32 copy_count = 0;
    for (u32 c = 0; c < SNAPSHOT_TEST_COPIES; ++c)
    {
        snap.bit_index = 0;
        if (!ds_DynamicsTryDeserialize(mem, &snap, copy + copy_count, original->external))
        {
            fprintf(stdout, "    frame %llu: restore %u failed\n", frame, c);
            success = 0;
            continue;
        }

        copy_count += 1;
        if (snap.bit_index != 8*size || !SnapshotTestEqual(copy + copy_count - 1, original))
        {
            fprintf(stdout, "    frame %llu: restore %u read %llu of %llu bits or differs from the original\n",
                frame, c, (unsigned long long) snap.bit_index, (unsigned long long) (8*size));
            success = 0;
        }
    }

    if (copy_count && ds_DynamicsSerializeSize(copy) != size)
    {
        fprintf(stdout, "    frame %llu: a copy serializes to %llu bytes, the original to %llu\n",
            frame, (unsigned long long) ds_DynamicsSerializeSize(copy), (unsigned long long) size);
        success = 0;
    }

    if (wake)
    {
        const u32 woken = SnapshotTestWakeAll(original);
        for (u32 c = 0; c < copy_count; ++c)
        {
            if (SnapshotTestWakeAll(copy + c) != woken)
            {
                fprintf(stdout, "    frame %llu: copy %u has another number of sleeping sets than the original (%u)\n", frame, c, woken);
                success = 0;
            }
        }
        if (woken == 0)
        {
            fprintf(stdout, "    frame %llu: no sleeping set to wake\n", frame);
            success = 0;
        }
    }

    /* side by side */
    u32 differs = 0;
    for (u32 t = 0; t < SNAPSHOT_TEST_COMPARE_TICKS; ++t)
    {
        SnapshotTestTick(original);
        for (u32 c = 0; c < copy_count; ++c)
        {
            SnapshotTestTick(copy + c);
            if (!differs && !SnapshotTestEqual(copy + c, original))
            {
                fprintf(stdout, "    frame %llu: copy %u differs from the original %u ticks after the restore\n", frame, c, t + 1);
                differs = 1;
                success = 0;
            }
        }
    }

    for (u32 c = 0; c < copy_count; ++c)
    {
        ds_DynamicsDealloc(copy + c);
    }
    ArenaPopRecord(mem);
    ds_DynamicsConfigPush(original);    /* the copies' wakes and ticks pushed their own (SnapshotTestWakeAll, SnapshotTestTick) */

    fprintf(stdout, "  snapshot frame %3llu%s: %7llu B, %2u sleeping sets; %u truncated streams rejected, %u copies over %u ticks: %s\n",
        frame, (wake) ? " (all woken)" : "", (unsigned long long) size, sleeping, cut_count, copy_count,
        SNAPSHOT_TEST_COMPARE_TICKS, (success) ? "equal" : "FAILED");
    return success;
}

static u32 SnapshotTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    struct dynamics_TestBox box[SNAPSHOT_TEST_BOX_MAX];
    const u32 box_count = SnapshotTestScene(box);
    ds_BodyId body[SNAPSHOT_TEST_BOX_MAX];
    for (u32 i = 0; i < box_count; ++i)
    {
        body[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, box + i, dynamics_test_origin[0], i);
    }

    /* the check after the last listed frame wakes every sleeping set */
    u32 success = 1;
    const u32 check_count = sizeof(snapshot_test_frame) / sizeof(snapshot_test_frame[0]);
    for (u32 k = 0; k <= check_count; ++k)
    {
        const u64 target = (k < check_count) ? snapshot_test_frame[k] : pipeline.frames_completed;
        while (pipeline.frames_completed < target)
        {
            SnapshotTestTick(&pipeline);
        }

        if (k < check_count && target == SNAPSHOT_TEST_REMOVE_FRAME)
        {
            ArenaPushRecord(&mem);
            ds_BodyRemove(&mem, &pipeline, body[box_count - 1]);
            ArenaPopRecord(&mem);
        }

        success &= SnapshotTestCheck(&mem, &pipeline, &cshape_db, k == check_count);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    ds_SDBDealloc(prefab_db);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* snapshot round trips of a scene with sleeping islands (file comment) */
static struct test_Output DynamicsSnapshotTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SnapshotTestRun());

	return output;
}

/* test/test_contact.c: a MC_GRID x MC_GRID cell triangle grid, relief in cells, optional rotation */
struct c_Shape McTerrain(struct arena *mem, const f32 cell, const f32 relief, const q *rotation);

#define SNAPSHOT_MESH_TEST_BOXES    3   /* per side */

/* a relief terrain on a static body, a grid of boxes dropped onto it; the checks of SnapshotTestRun without the wake check */
static u32 SnapshotMeshTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* mesh shapes sit at the body origin, unrotated */
    const f32 cell = 1.0f;
    const struct c_Shape terrain = McTerrain(&mem, cell, 0.05f, NULL);
    const struct slot slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("terrain"), &terrain);
    const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_STATIC };
    const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) };
    const ds_BodyId terrain_body = ds_BodyAdd(&pipeline, &body_prefab, &t_world, 0);
    const struct ds_ShapePrefab shape_prefab = { .cshape = slot.index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
    const ds_Transform t_local = ds_TransformIdentity();
    ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, terrain_body, 0, 0, 0, DS_EXTERNAL_ID_NULL);

    u32 index = 1;
    for (u32 i = 0; i < SNAPSHOT_MESH_TEST_BOXES; ++i)
    {
        for (u32 j = 0; j < SNAPSHOT_MESH_TEST_BOXES; ++j)
        {
            const struct dynamics_TestBox box = { .position = V3(3.0f + 3.0f*cell*(f32) i, 1.0f + 0.5f*(f32) j, 3.0f + 3.0f*cell*(f32) j), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1 };
            DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &box, dynamics_test_origin[0], index++);
        }
    }

    u32 success = 1;
    const u32 check_count = sizeof(snapshot_test_frame) / sizeof(snapshot_test_frame[0]);
    for (u32 k = 0; k < check_count; ++k)
    {
        while (pipeline.frames_completed < snapshot_test_frame[k])
        {
            SnapshotTestTick(&pipeline);
        }

        success &= SnapshotTestCheck(&mem, &pipeline, &cshape_db, 0);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    ds_SDBDealloc(prefab_db);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* snapshot round trips of boxes on a terrain mesh (file comment) */
static struct test_Output DynamicsSnapshotMeshTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SnapshotMeshTestRun());

	return output;
}

#define SNAPSHOT_KINEMATIC_TEST_REVERSE_FRAME    120     /* the moving slab is reversed before this check */
#define SNAPSHOT_KINEMATIC_TEST_MOVE_FRAME       180     /* the resting slab is set moving before this check */

/* kinematic bodies with riders, hanging boxes and a sleeping island (file comment); the checks of SnapshotTestRun */
static u32 SnapshotKinematicTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* 0: the moving slab, 1: the resting slab, 2: the resting box, 3: the spinning box */
    const v3 kinematic_position[4] = { V3(0.0f, 3.0f, 0.0f), V3(10.0f, 2.0f, 10.0f), V3(-10.0f, 2.0f, 10.0f), V3(-10.0f, 2.0f, -10.0f) };
    const v3 kinematic_hw[4] = { V3(2.0f, 0.25f, 2.0f), V3(2.0f, 0.25f, 2.0f), V3(0.5f, 0.5f, 0.5f), V3(0.5f, 0.5f, 0.5f) };
    ds_BodyId kinematic[4];
    for (u32 i = 0; i < 4; ++i)
    {
        const utf8 id = Utf8Format(&mem, "kinematic%u", i);
        const struct c_Shape src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, kinematic_hw[i]) };
        const struct slot slot = c_ShapeDBAdd(&cshape_db, id, &src);
        const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_KINEMATIC };
        const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64Add(dynamics_test_origin[0], V3Promote(kinematic_position[i])) };
        kinematic[i] = ds_BodyAdd(&pipeline, &body_prefab, &t_world, 100 + i);
        const struct ds_ShapePrefab shape_prefab = { .cshape = slot.index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
        const ds_Transform t_local = ds_TransformIdentity();
        ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, kinematic[i], 0, 0, 0, DS_EXTERNAL_ID_NULL);
    }

    /* 0: the floor; 1-3: riders on the moving slab; 4, 5: hanging 1 m under it; 6: dropped onto it; 7, 8: on the resting slab */
    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    const struct dynamics_TestBox box[9] =
    {
        { .position = V3(0.0f, -0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(20.0f, 0.5f, 20.0f), .dynamic = 0, .friction = 0.8f },
        { .position = V3(-1.2f, 3.76f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f },
        { .position = V3(1.2f, 3.76f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f },
        { .position = V3(0.0f, 3.76f, 1.3f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f },
        { .position = V3(-1.0f, 1.25f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f },
        { .position = V3(1.0f, 1.25f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f },
        { .position = V3(0.7f, 6.0f, -1.2f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f },
        { .position = V3(9.2f, 2.76f, 10.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f },
        { .position = V3(10.8f, 2.76f, 10.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.8f },
    };
    ds_BodyId body[9];
    for (u32 i = 0; i < 9; ++i)
    {
        body[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, box + i, dynamics_test_origin[0], i);
    }

    /* a rigid joint and a range from the moving slab's bottom face to the top faces of boxes 4 and 5 */
    struct ds_DistanceJointPrefab joint_prefab[2];
    ds_DistanceJointPrefab(joint_prefab + 0, 1.0f, ds_BreakageOptionNone());
    ds_DistanceJointPrefabRange(joint_prefab + 1, Intv(0.8f, 1.2f), ds_BreakageOptionNone());
    const ds_Transform box_anchor = { .rotation = QIdentity(), .position = V3(0.0f, 0.5f, 0.0f) };
    u32 success = 1;
    for (u32 i = 0; i < 2; ++i)
    {
        const ds_Transform slab_anchor = { .rotation = QIdentity(), .position = V3(-1.0f + 2.0f * (f32) i, -0.25f, 0.0f) };
        const ds_JointId joint = ds_DistanceJointAdd(&pipeline, joint_prefab + i, body[4 + i], &box_anchor, kinematic[0], &slab_anchor, DS_EXTERNAL_ID_NULL);
        success &= !ds_JointIdNullCheck(joint);
    }

    ds_BodyVelocitySet(&pipeline, kinematic[0], V3(1.0f, 0.0f, 0.0f), V3Zero());
    ds_BodyVelocitySet(&pipeline, kinematic[3], V3Zero(), V3(0.0f, 2.0f, 0.0f));

    /* the check after the last listed frame wakes every sleeping set */
    u32 held_contact = 0;
    u32 held_joint = 0;
    u32 held_sleeping = 0;
    const u32 check_count = sizeof(snapshot_test_frame) / sizeof(snapshot_test_frame[0]);
    for (u32 k = 0; k <= check_count; ++k)
    {
        const u64 target = (k < check_count) ? snapshot_test_frame[k] : pipeline.frames_completed;
        while (pipeline.frames_completed < target)
        {
            SnapshotTestTick(&pipeline);
        }

        if (k < check_count && target == SNAPSHOT_KINEMATIC_TEST_REVERSE_FRAME)
        {
            ds_BodyVelocitySet(&pipeline, kinematic[0], V3(-1.0f, 0.0f, 0.0f), V3Zero());
        }

        if (k < check_count && target == SNAPSHOT_KINEMATIC_TEST_MOVE_FRAME)
        {
            ds_BodyVelocitySet(&pipeline, kinematic[1], V3(0.0f, 0.0f, 1.0f), V3Zero());
        }

        /* what this snapshot holds */
        for (u32 i = 0; i < pipeline.contact_pool.count_max; ++i)
        {
            const struct ds_Contact *c = pipeline.contact_pool.buf + i;
            if (ds_PoolSlotAllocated(c) && ds_ContactMotion(c) == DS_MOTION_KINEMATIC && CG_KINEMATIC_COLOR_FIRST <= c->color && c->color <= CG_KINEMATIC_COLOR_LAST)
            {
                held_contact = 1;
            }
        }

        for (u32 i = 0; i < pipeline.joint_pool.count_max; ++i)
        {
            const struct ds_Joint *j = pipeline.joint_pool.buf + i;
            if (ds_PoolSlotAllocated(j) && ds_JointMotion(j) == DS_MOTION_KINEMATIC && CG_KINEMATIC_COLOR_FIRST <= j->color && j->color <= CG_KINEMATIC_COLOR_LAST)
            {
                held_joint = 1;
            }
        }

        const struct ds_Body *resting_slab = ds_BodyLookup(&pipeline, kinematic[1]).address;
        const struct ds_Body *resting_box = ds_BodyLookup(&pipeline, body[7]).address;
        if (resting_slab->set >= SOLVER_SET_SLEEPING_FIRST && resting_box->set == resting_slab->set)
        {
            held_sleeping = 1;
        }

        success &= SnapshotTestCheck(&mem, &pipeline, &cshape_db, k == check_count);
    }

    if (!held_contact || !held_joint || !held_sleeping)
    {
        fprintf(stdout, "    no snapshot held: a contact in a kinematic colour (%u), a joint in a kinematic colour (%u), a sleeping set with a kinematic body and a box (%u)\n", held_contact, held_joint, held_sleeping);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    ds_SDBDealloc(prefab_db);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* snapshot round trips of kinematic bodies (file comment) */
static struct test_Output DynamicsSnapshotKinematicTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SnapshotKinematicTestRun());

	return output;
}

#define EXTERNAL_TEST_BOXES     12
#define EXTERNAL_TEST_ENTITY    1000    /* box i's body is added with the id EXTERNAL_TEST_ENTITY + i */
#define EXTERNAL_TEST_SHAPE     2000    /* its shape with EXTERNAL_TEST_SHAPE + i */
#define EXTERNAL_TEST_JOINT     3000    /* the joint from box i to box i + 1 with EXTERNAL_TEST_JOINT + i */

/* Whether each side pool holds an entry for every slot its resource pool has handed out */
static u32 ExternalTestCounts(const struct ds_Dynamics *pipeline)
{
    return pipeline->body_external_pool.count == pipeline->body_pool.count_max && pipeline->shape_auxilliary_pool.count == pipeline->shape_pool.count_max && pipeline->joint_external_pool.count == pipeline->joint_pool.count_max;
}

/*
 * The external ids (ds_External; a shape's sits in its ds_ShapeAuxilliary): a row of boxes joined in a chain, in a
 * pipeline whose pools start at 2 slots so every pool grows. Checked: a body, a shape and a joint hold the id they
 * were added with (the mouse anchor DS_EXTERNAL_ID_NULL), the ids stay with their slots through pool growth and
 * ticks, each side pool holds an entry per slot of its resource pool after adds and removes, a reused slot takes
 * the new id, and a snapshot restores the ids (and the next add lands on the same slot in the original and in the
 * copy).
 */
static u32 DynamicsExternalTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_DynamicsConfig config = ds_DynamicsConfigDefault();
    config.initial_size = 2;
    struct ds_Dynamics pipeline = ds_DynamicsAlloc(&config, &external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    /* the mouse anchor is the first body */
    const u32 anchor = ds_BodyIdIndex(DS_BODY_MOUSE_ANCHOR_ID);
    if (pipeline.body_external_pool.buf[anchor].id != DS_EXTERNAL_ID_NULL)
    {
        fprintf(stdout, "    the mouse anchor's id is %llu\n", (unsigned long long) pipeline.body_external_pool.buf[anchor].id);
        success = 0;
    }

    /* the row: each body and shape is added with its id */
    const struct c_Shape src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const struct ds_ShapePrefab shape_prefab = { .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("external_box"), &src).index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
    const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const ds_Transform t_local = ds_TransformIdentity();
    ds_BodyId body[EXTERNAL_TEST_BOXES];
    u32 shape[EXTERNAL_TEST_BOXES];
    for (u32 i = 0; i < EXTERNAL_TEST_BOXES; ++i)
    {
        const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64Add(dynamics_test_origin[0], V3Promote(V3(3.0f * (f32) i, 1.0f, 0.0f))) };
        body[i] = ds_BodyAdd(&pipeline, &body_prefab, &t_world, EXTERNAL_TEST_ENTITY + i);
        shape[i] = ds_ShapeIdIndex(ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, body[i], 0, 0, 0, EXTERNAL_TEST_SHAPE + i));
        if (pipeline.body_external_pool.buf[ds_BodyIdIndex(body[i])].id != EXTERNAL_TEST_ENTITY + i || pipeline.shape_auxilliary_pool.buf[shape[i]].external.id != EXTERNAL_TEST_SHAPE + i)
        {
            fprintf(stdout, "    box %u: body id %llu, shape id %llu at add\n", i, (unsigned long long) pipeline.body_external_pool.buf[ds_BodyIdIndex(body[i])].id, (unsigned long long) pipeline.shape_auxilliary_pool.buf[shape[i]].external.id);
            success = 0;
        }
    }

    struct ds_DistanceJointPrefab joint_prefab;
    ds_DistanceJointPrefab(&joint_prefab, 3.0f, ds_BreakageOptionNone());
    const ds_Transform anchor_local = ds_TransformIdentity();
    ds_JointId joint[EXTERNAL_TEST_BOXES - 1];
    for (u32 i = 0; i + 1 < EXTERNAL_TEST_BOXES; ++i)
    {
        joint[i] = ds_DistanceJointAdd(&pipeline, &joint_prefab, body[i], &anchor_local, body[i + 1], &anchor_local, EXTERNAL_TEST_JOINT + i);
        const struct slot slot = ds_JointLookup(&pipeline, joint[i]);
        if (!slot.address || pipeline.joint_external_pool.buf[slot.index].id != EXTERNAL_TEST_JOINT + i)
        {
            fprintf(stdout, "    joint %u: not added, or it does not hold the id it was added with\n", i);
            success = 0;
        }
    }

    for (u32 t = 0; t < 4; ++t)
    {
        SnapshotTestTick(&pipeline);
    }

    /* the ids stayed with their slots while the pools grew and the pipeline ticked */
    for (u32 i = 0; i < EXTERNAL_TEST_BOXES; ++i)
    {
        u32 joint_ok = 1;
        if (i + 1 < EXTERNAL_TEST_BOXES)
        {
            const struct slot slot = ds_JointLookup(&pipeline, joint[i]);
            joint_ok = slot.address && pipeline.joint_external_pool.buf[slot.index].id == EXTERNAL_TEST_JOINT + i;
        }

        if (pipeline.body_external_pool.buf[ds_BodyIdIndex(body[i])].id != EXTERNAL_TEST_ENTITY + i || pipeline.shape_auxilliary_pool.buf[shape[i]].external.id != EXTERNAL_TEST_SHAPE + i || !joint_ok)
        {
            fprintf(stdout, "    box %u: an id changed after growth and ticks\n", i);
            success = 0;
        }
    }

    if (!ExternalTestCounts(&pipeline))
    {
        fprintf(stdout, "    a side pool does not hold an entry per slot after the adds\n");
        success = 0;
    }

    /* every third box goes, with its shape and its joints */
    u32 last_removed = 0;
    for (u32 i = 0; i < EXTERNAL_TEST_BOXES; i += 3)
    {
        ds_BodyRemove(&mem, &pipeline, body[i]);
        last_removed = i;
    }

    if (!ExternalTestCounts(&pipeline))
    {
        fprintf(stdout, "    a side pool does not hold an entry per slot after the removes\n");
        success = 0;
    }

    /* the next add reuses the slots removed last, and they take the new ids (the helper adds the shape without one) */
    const struct dynamics_TestBox reused = { .position = V3(0.0f, 5.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.8f };
    const ds_BodyId reused_body = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &reused, dynamics_test_origin[0], EXTERNAL_TEST_ENTITY + EXTERNAL_TEST_BOXES);
    const u32 reused_shape = ((const struct ds_Body *) ds_BodyLookup(&pipeline, reused_body).address)->shape_list.first;
    if (ds_BodyIdIndex(reused_body) != ds_BodyIdIndex(body[last_removed]) || reused_shape != shape[last_removed] || pipeline.body_external_pool.buf[ds_BodyIdIndex(reused_body)].id != EXTERNAL_TEST_ENTITY + EXTERNAL_TEST_BOXES || pipeline.shape_auxilliary_pool.buf[reused_shape].external.id != DS_EXTERNAL_ID_NULL)
    {
        fprintf(stdout, "    the reused slots: body %u (removed %u), shape %u (removed %u), body id %llu, shape id %llu\n", ds_BodyIdIndex(reused_body), ds_BodyIdIndex(body[last_removed]), reused_shape, shape[last_removed], (unsigned long long) pipeline.body_external_pool.buf[ds_BodyIdIndex(reused_body)].id, (unsigned long long) pipeline.shape_auxilliary_pool.buf[reused_shape].external.id);
        success = 0;
    }

    for (u32 t = 0; t < 4; ++t)
    {
        SnapshotTestTick(&pipeline);
    }

    /* the snapshot: ids, slots and free lists */
    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    if (!ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external))
    {
        fprintf(stdout, "    the snapshot did not restore\n");
        success = 0;
    }
    else
    {
        if (!SnapshotTestEqual(&copy, &pipeline) || !ExternalTestCounts(&copy))
        {
            fprintf(stdout, "    the restored copy differs from the original or a side pool does not hold an entry per slot\n");
            success = 0;
        }

        const struct dynamics_TestBox next = { .position = V3(0.0f, 9.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.8f };
        const ds_BodyId next_original = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &next, dynamics_test_origin[0], EXTERNAL_TEST_ENTITY + EXTERNAL_TEST_BOXES + 1);
        const ds_BodyId next_copy = DynamicsTestBoxAdd(&mem, &copy, &cshape_db, &next, dynamics_test_origin[0], EXTERNAL_TEST_ENTITY + EXTERNAL_TEST_BOXES + 2);
        const u32 counts_original = ExternalTestCounts(&pipeline);
        const u32 counts_copy = ExternalTestCounts(&copy);
        if (ds_BodyIdIndex(next_original) != ds_BodyIdIndex(next_copy) || !counts_original || !counts_copy)
        {
            fprintf(stdout, "    the add after the snapshot: slot %u in the original, %u in the copy; an entry per slot: original %u, copy %u\n", ds_BodyIdIndex(next_original), ds_BodyIdIndex(next_copy), counts_original, counts_copy);
            success = 0;
        }

        ds_DynamicsDealloc(&copy);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* the external ids beside the body, shape and joint pools (DynamicsExternalTestRun) */
static struct test_Output DynamicsExternalTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(DynamicsExternalTestRun());

	return output;
}

/* Add a dynamic box with collision shape cshape as entity at dynamics_test_origin[0] + position */
static ds_BodyId SnapshotReuseTestBoxAdd(struct ds_Dynamics *pipeline, const u32 cshape, const v3 position, const u32 entity)
{
    const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64Add(dynamics_test_origin[0], V3Promote(position)) };
    const ds_BodyId body = ds_BodyAdd(pipeline, &body_prefab, &t_world, entity);
    const struct ds_ShapePrefab shape_prefab = { .cshape = cshape, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
    const ds_Transform t_local = ds_TransformIdentity();
    ds_ShapeAdd(pipeline, &shape_prefab, &t_local, body, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    return body;
}

/*
 * Ids made in reused slots after a restore. An add into a reused slot derives its id from what the freed slot
 * kept (a body's and a contact's generation, a shape's, a joint's and an island's whole id), so the snapshot must
 * keep that for the free slots. Before the snapshot a body, its shape, a joint, a contact and two islands are
 * freed; after it the same adds are made in the original and in the restored copy, and every id made must be equal
 * and sit in a slot that was free in the snapshot.
 */
static u32 SnapshotReuseTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const u32 cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("reuse_box"), &src).index;

    /* a and the temporary box overlap (a contact, their islands merge); b and c are joined (their islands merge) */
    const v3 temporary_position = V3(0.6f, 1.0f, 0.0f);
    const ds_BodyId a = SnapshotReuseTestBoxAdd(&pipeline, cshape, V3(0.0f, 1.0f, 0.0f), 1);
    const ds_BodyId b = SnapshotReuseTestBoxAdd(&pipeline, cshape, V3(3.0f, 1.0f, 0.0f), 2);
    const ds_BodyId c = SnapshotReuseTestBoxAdd(&pipeline, cshape, V3(6.0f, 1.0f, 0.0f), 3);
    const ds_BodyId temporary = SnapshotReuseTestBoxAdd(&pipeline, cshape, temporary_position, 4);
    struct ds_DistanceJointPrefab joint_prefab;
    ds_DistanceJointPrefab(&joint_prefab, 3.0f, ds_BreakageOptionNone());
    const ds_Transform anchor_local = ds_TransformIdentity();
    const ds_JointId joint = ds_DistanceJointAdd(&pipeline, &joint_prefab, b, &anchor_local, c, &anchor_local, DS_EXTERNAL_ID_NULL);
    for (u32 t = 0; t < 2; ++t)
    {
        SnapshotTestTick(&pipeline);
    }

    /* what is freed: the temporary box with its shape and its contact, and the joint */
    const u32 shape_a = ((const struct ds_Body *) ds_BodyLookup(&pipeline, a).address)->shape_list.first;
    const u32 freed_body = ds_BodyIdIndex(temporary);
    const u32 freed_shape = ((const struct ds_Body *) ds_BodyLookup(&pipeline, temporary).address)->shape_list.first;
    const u32 freed_contact = ds_ContactKeyLookup(&pipeline, ds_ContactKeyCanonical(shape_a, freed_shape)).index;
    const u32 freed_joint = ds_JointLookup(&pipeline, joint).index;
    if (freed_contact == U32_MAX || freed_joint == U32_MAX)
    {
        fprintf(stdout, "    setup: no contact between a and the temporary box (%u) or no joint (%u)\n", freed_contact, freed_joint);
        success = 0;
    }

    ds_BodyRemove(&mem, &pipeline, temporary);
    ds_JointRemove(&pipeline, joint);
    const u32 island_count_max = pipeline.island_pool.count_max;
    u32 *island_free = ArenaPush(&mem, (island_count_max + 1)*sizeof(u32));
    u32 island_free_count = 0;
    for (u32 i = 0; i < island_count_max; ++i)
    {
        island_free[i] = !ds_PoolSlotAllocated(pipeline.island_pool.buf + i);
        island_free_count += island_free[i];
    }

    if (island_free_count == 0)
    {
        fprintf(stdout, "    setup: no island slot is free at the snapshot\n");
        success = 0;
    }

    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    if (!success || !ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external))
    {
        fprintf(stdout, "    the setup failed or the snapshot did not restore\n");
        ds_DynamicsConfigPop(&pipeline);
        ds_DynamicsDealloc(&pipeline);
        c_ShapeDBDealloc(&cshape_db);
        ArenaFree(&mem);
        return 0;
    }

    /* the same adds in both: a box where the temporary one was, then a joint from a to b */
    struct ds_Dynamics *world[2] = { &pipeline, &copy };
    ds_BodyId body_new[2];
    ds_ShapeId shape_new[2];
    ds_IslandId island_new[2];
    ds_JointId joint_new[2];
    u32 contact_new[2];
    u32 contact_generation[2];
    for (u32 w = 0; w < 2; ++w)
    {
        body_new[w] = SnapshotReuseTestBoxAdd(world[w], cshape, temporary_position, 5);
        const struct ds_Body *added = ds_BodyLookup(world[w], body_new[w]).address;
        shape_new[w] = world[w]->shape_pool.buf[added->shape_list.first].id;
        island_new[w] = world[w]->island_pool.buf[added->island].id;
        if (ds_BodyIdIndex(body_new[w]) != freed_body || (u32) added->shape_list.first != freed_shape || added->island >= island_count_max || !island_free[added->island])
        {
            fprintf(stdout, "    world %u: the new box is not in the freed slots: body %u (freed %u), shape %u (freed %u), island %u\n", w, ds_BodyIdIndex(body_new[w]), freed_body, added->shape_list.first, freed_shape, added->island);
            success = 0;
        }
    }

    fprintf(stdout, "    ids made in reused slots, index/generation, original | copy: body %u/%u | %u/%u, shape %u/%u | %u/%u, island %u/%u | %u/%u\n", ds_BodyIdIndex(body_new[0]), ds_BodyIdGeneration(body_new[0]), ds_BodyIdIndex(body_new[1]), ds_BodyIdGeneration(body_new[1]), ds_ShapeIdIndex(shape_new[0]), ds_ShapeIdGeneration(shape_new[0]), ds_ShapeIdIndex(shape_new[1]), ds_ShapeIdGeneration(shape_new[1]), ds_IslandIdIndex(island_new[0]), ds_IslandIdGeneration(island_new[0]), ds_IslandIdIndex(island_new[1]), ds_IslandIdGeneration(island_new[1]));
    if (!ds_BodyIdEqual(body_new[0], body_new[1]) || !ds_ShapeIdEqual(shape_new[0], shape_new[1]) || !ds_IslandIdEqual(island_new[0], island_new[1]))
    {
        success = 0;
    }

    /* the contact between a and the new box comes with the next ticks */
    for (u32 w = 0; w < 2; ++w)
    {
        for (u32 t = 0; t < 2; ++t)
        {
            SnapshotTestTick(world[w]);
        }

        const struct ds_Body *added = ds_BodyLookup(world[w], body_new[w]).address;
        const struct slot contact = ds_ContactKeyLookup(world[w], ds_ContactKeyCanonical(shape_a, added->shape_list.first));
        contact_new[w] = contact.index;
        contact_generation[w] = (contact.address) ? ((const struct ds_Contact *) contact.address)->generation : U32_MAX;
    }

    fprintf(stdout, "    contact made in a reused slot, index/generation, original | copy: %u/%u | %u/%u (freed %u)\n", contact_new[0], contact_generation[0], contact_new[1], contact_generation[1], freed_contact);
    if (contact_new[0] != freed_contact || contact_new[1] != freed_contact || contact_generation[0] != contact_generation[1])
    {
        success = 0;
    }

    for (u32 w = 0; w < 2; ++w)
    {
        ds_DynamicsConfigPush(world[w]);
        joint_new[w] = ds_DistanceJointAdd(world[w], &joint_prefab, a, &anchor_local, b, &anchor_local, DS_EXTERNAL_ID_NULL);
    }

    fprintf(stdout, "    joint made in a reused slot, index/generation, original | copy: %u/%u | %u/%u (freed %u)\n", ds_JointIdIndex(joint_new[0]), ds_JointIdGeneration(joint_new[0]), ds_JointIdIndex(joint_new[1]), ds_JointIdGeneration(joint_new[1]), freed_joint);
    if (ds_JointIdNullCheck(joint_new[0]) || ds_JointIdIndex(joint_new[0]) != freed_joint || !ds_JointIdEqual(joint_new[0], joint_new[1]))
    {
        success = 0;
    }

    if (!SnapshotTestEqual(&copy, &pipeline))
    {
        fprintf(stdout, "    the copy differs from the original after the same adds\n");
        success = 0;
    }

    ds_DynamicsDealloc(&copy);
    ds_DynamicsConfigPush(&pipeline);
    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* ids made in reused slots after a restore (SnapshotReuseTestRun) */
static struct test_Output DynamicsSnapshotReuseTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SnapshotReuseTestRun());

	return output;
}

#define SENSOR_TEST_FLAG_A  ((u32) 1 << 8)  /* prefab flags without a meaning yet */
#define SENSOR_TEST_FLAG_B  ((u32) 1 << 9)

/* Whether sensor is found by its shape's id and is that shape's sensor, both with flags (motion included), no pairs */
static u32 SensorTestCheck(const struct ds_Dynamics *pipeline, const ds_ShapeId sensor, const u32 flags)
{
    const struct slot slot = ds_SensorLookup(pipeline, sensor);
    const struct ds_Shape *shape = ds_ShapeLookup(pipeline, sensor).address;
    if (!slot.address || !shape || !ds_ShapeSensorCheck(shape) || shape->sensor != slot.index)
    {
        return 0;
    }

    const struct ds_Sensor *s = slot.address;
    return s->shape == ds_ShapeIdIndex(sensor) && s->pool_flags == flags && shape->pool_flags == flags && s->body_pair_list.count == 0 && s->shape_pair_list.count == 0;
}

/*
 * Sensors (ds_Sensor): a shape made from a prefab with DS_SHAPE_SENSOR gets a sensor that names the shape; the
 * shape and the sensor hold the prefab's flags above the body's motion; a solid shape gets none. ds_SensorLookup finds a sensor by its shape's id and
 * nothing for a solid shape, a dead id or the null id. Removing the body frees its sensors, the next sensor shape
 * reuses the freed slot and starts over, and a snapshot restores the sensors.
 */
static u32 SensorTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const u32 cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_box"), &src).index;
    const struct ds_ShapePrefab solid_prefab = { .cshape = cshape, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
    const ds_Transform t_local = ds_TransformIdentity();

    /* a static body and a dynamic body, each with a solid shape and a sensor shape */
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const struct ds_BodyPrefab dynamic_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const ds_TransformWorld t_static = { .rotation = QIdentity(), .position = V3F64Add(dynamics_test_origin[0], V3Promote(V3(0.0f, 0.0f, 0.0f))) };
    const ds_TransformWorld t_dynamic = { .rotation = QIdentity(), .position = V3F64Add(dynamics_test_origin[0], V3Promote(V3(5.0f, 3.0f, 0.0f))) };
    const struct ds_ShapePrefab sensor_prefab_static = { .cshape = cshape, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR | SENSOR_TEST_FLAG_A };
    const struct ds_ShapePrefab sensor_prefab_dynamic = { .cshape = cshape, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR | SENSOR_TEST_FLAG_B };
    const ds_BodyId body_static = ds_BodyAdd(&pipeline, &static_prefab, &t_static, 1);
    const ds_ShapeId solid_static = ds_ShapeAdd(&pipeline, &solid_prefab, &t_local, body_static, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    const ds_ShapeId sensor_static = ds_ShapeAdd(&pipeline, &sensor_prefab_static, &t_local, body_static, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    const ds_BodyId body_dynamic = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_dynamic, 2);
    const ds_ShapeId solid_dynamic = ds_ShapeAdd(&pipeline, &solid_prefab, &t_local, body_dynamic, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    const ds_ShapeId sensor_dynamic = ds_ShapeAdd(&pipeline, &sensor_prefab_dynamic, &t_local, body_dynamic, 0, 0, 0, DS_EXTERNAL_ID_NULL);

    const u32 flags_static = DS_MOTION_STATIC | DS_SHAPE_SENSOR | SENSOR_TEST_FLAG_A;
    const u32 flags_dynamic = DS_MOTION_DYNAMIC | DS_SHAPE_SENSOR | SENSOR_TEST_FLAG_B;
    const u32 flags_next = DS_MOTION_DYNAMIC | DS_SHAPE_SENSOR | SENSOR_TEST_FLAG_A | SENSOR_TEST_FLAG_B;
    const u32 found = SensorTestCheck(&pipeline, sensor_static, flags_static) && SensorTestCheck(&pipeline, sensor_dynamic, flags_dynamic);
    const u32 solid_none = ds_SensorLookup(&pipeline, solid_static).address == NULL && ds_SensorLookup(&pipeline, solid_dynamic).address == NULL && ds_SensorLookup(&pipeline, ds_ShapeIdNull()).address == NULL;
    const struct ds_Shape *solid = ds_ShapeLookup(&pipeline, solid_static).address;
    if (pipeline.sensor_pool.count != 2 || !found || !solid_none || ds_ShapeSensorCheck(solid) || solid->sensor != POOL_NULL)
    {
        fprintf(stdout, "    after the adds: %u sensors, sensors found %u, nothing for solid shapes and the null id %u, the solid shape's sensor %u\n", pipeline.sensor_pool.count, found, solid_none, solid->sensor);
        success = 0;
    }

    for (u32 t = 0; t < 2; ++t)
    {
        SnapshotTestTick(&pipeline);
    }

    /* the dynamic body goes: its sensor is freed and its id finds nothing */
    const u32 freed_sensor = ds_SensorLookup(&pipeline, sensor_dynamic).index;
    ds_BodyRemove(&mem, &pipeline, body_dynamic);
    if (pipeline.sensor_pool.count != 1 || ds_SensorLookup(&pipeline, sensor_dynamic).address != NULL || !SensorTestCheck(&pipeline, sensor_static, flags_static))
    {
        fprintf(stdout, "    after the removal: %u sensors, the dead id found %u\n", pipeline.sensor_pool.count, ds_SensorLookup(&pipeline, sensor_dynamic).address != NULL);
        success = 0;
    }

    /* the next sensor shape takes the freed slot and starts over */
    const struct ds_ShapePrefab sensor_prefab_next = { .cshape = cshape, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR | SENSOR_TEST_FLAG_A | SENSOR_TEST_FLAG_B };
    const ds_BodyId body_next = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_dynamic, 3);
    const ds_ShapeId sensor_next = ds_ShapeAdd(&pipeline, &sensor_prefab_next, &t_local, body_next, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    if (pipeline.sensor_pool.count != 2 || ds_SensorLookup(&pipeline, sensor_next).index != freed_sensor || !SensorTestCheck(&pipeline, sensor_next, flags_next))
    {
        fprintf(stdout, "    the reused slot: %u sensors, sensor %u (freed %u)\n", pipeline.sensor_pool.count, ds_SensorLookup(&pipeline, sensor_next).index, freed_sensor);
        success = 0;
    }

    for (u32 t = 0; t < 2; ++t)
    {
        SnapshotTestTick(&pipeline);
    }

    /* the snapshot keeps the sensors */
    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);
    const u64 written = snap.bit_index;
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    if (written != 8*size || !ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external))
    {
        fprintf(stdout, "    the snapshot wrote %llu of %llu bits or did not restore\n", (unsigned long long) written, (unsigned long long) (8*size));
        success = 0;
    }
    else
    {
        ds_DynamicsValidate(&copy);
        if (!SnapshotTestEqual(&copy, &pipeline) || copy.sensor_pool.count != 2 || !SensorTestCheck(&copy, sensor_static, flags_static) || !SensorTestCheck(&copy, sensor_next, flags_next) || ds_SensorLookup(&copy, sensor_dynamic).address != NULL)
        {
            fprintf(stdout, "    the restored copy: %u sensors, or a sensor differs from the original\n", copy.sensor_pool.count);
            success = 0;
        }

        ds_DynamicsDealloc(&copy);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* sensors are made and freed with their shapes and found by the shape's id (SensorTestRun) */
static struct test_Output DynamicsSensorTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorTestRun());

	return output;
}

/* Add a body of the given motion at dynamics_test_origin[0] + position with one box shape per local offset */
static ds_BodyId SensorPhaseTestBodyAdd(ds_ShapeId *shape, struct ds_Dynamics *pipeline, const u32 motion, const struct ds_ShapePrefab *prefab, const v3 position, const v3 *offset, const u32 offset_count, const u32 category)
{
    const struct ds_BodyPrefab body_prefab = { .motion = motion, .gravity_scale = 1.0f };
    const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64Add(dynamics_test_origin[0], V3Promote(position)) };
    const ds_BodyId body = ds_BodyAdd(pipeline, &body_prefab, &t_world, DS_EXTERNAL_ID_NULL);
    for (u32 i = 0; i < offset_count; ++i)
    {
        const ds_Transform t_local = { .rotation = QIdentity(), .position = offset[i] };
        shape[i] = ds_ShapeAdd(pipeline, prefab, &t_local, body, category, 0, 0, DS_EXTERNAL_ID_NULL);
    }

    return body;
}

/* the pairs after every tick of the run, as one number; the same at any worker count */
#define SENSOR_PHASE_TEST_DIGEST    0x4f36e9c131b8be23ull

/* Fold every shape pair and body pair in use, by slot, into digest */
static u64 SensorPhaseTestDigest(u64 digest, const struct ds_Dynamics *pipeline)
{
    for (u32 i = 0; i < pipeline->sensor_shape_pair_pool.count_max; ++i)
    {
        const struct ds_SensorShapePair *pair = pipeline->sensor_shape_pair_pool.buf + i;
        if (ds_PoolSlotAllocated(pair))
        {
            const u64 value[6] = { i, pair->sensor, pair->shape.val, pair->body_pair, pair->generation, pair->ns_overlap_start };
            for (u32 v = 0; v < 6; ++v)
            {
                digest = (digest ^ value[v]) * 0x100000001b3ull;
            }
        }
    }

    for (u32 i = 0; i < pipeline->sensor_body_pair_pool.count_max; ++i)
    {
        const struct ds_SensorBodyPair *pair = pipeline->sensor_body_pair_pool.buf + i;
        if (ds_PoolSlotAllocated(pair))
        {
            const u64 value[6] = { i, pair->sensor, pair->body.val, pair->shape_pair_list.count, pair->generation, pair->ns_overlap_start };
            for (u32 v = 0; v < 6; ++v)
            {
                digest = (digest ^ value[v]) * 0x100000001b3ull;
            }
        }
    }

    return digest;
}

static void SensorPhaseTestTickTo(u64 *digest, struct ds_Dynamics *pipeline, const u64 frame)
{
    while (pipeline->frames_completed < frame)
    {
        SnapshotTestTick(pipeline);
        *digest = SensorPhaseTestDigest(*digest, pipeline);
    }
}

/*
 * The sensor phase (ds_SensorPhase), with static and kinematic bodies. Two static sensor boxes of half width 1 on the x axis, 10 m apart in z; all visitors are boxes of
 * half width 0.5 moving along +x at 2 m/s (1/30 m per tick).
 *   lane 1: a static box and a static undetectable box inside the sensor; a kinematic body whose
 *           shapes at x -0.6 and +0.6 enter at ticks 93 and 57 and leave at 183 and 147.
 *   lane 2: a kinematic body whose shapes are 3 m apart and placed half a tick's travel off the sensor's faces, so
 *           that the front one is in and the back one out at tick 149, and the reverse at tick 150: they swap within
 *           one tick, with 1.67 cm to spare on either side.
 * Checked: only detectable shapes of other bodies get pairs; the pairs, their body pairs and their start times at
 * sampled ticks; a visitor removed between ticks and replaced in its slots is a new pair under its new id; the
 * body pair of lane 2 ends and a new one begins in the swap tick, and at no tick is there none (the phase removes
 * before it adds: the body pair empties with the leaving shape and the entering one starts another); a snapshot taken
 * before the entries gives the same pairs, tick for tick, in a restored copy (the pairs then made reuse the slots
 * freed by the replacement); removing a sensor removes its pairs; the pairs after every tick, folded into one
 * digest, are the same at any worker count.
 */
static u32 SensorPhaseTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;
    u64 digest = 0xcbf29ce484222325ull;

    const struct c_Shape zone_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(1.0f, 1.0f, 1.0f)) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const u32 zone_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("phase_zone"), &zone_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("phase_box"), &box_src).index;
    const struct ds_ShapePrefab zone_prefab = { .cshape = zone_cshape, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR };
    const struct ds_ShapePrefab detectable_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab plain_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const v3 centre = V3Zero();
    const v3 lane1_offset[2] = { V3(-0.6f, 0.0f, 0.0f), V3(0.6f, 0.0f, 0.0f) };
    const v3 lane2_offset[2] = { V3(1.5167f, 0.0f, 0.0f), V3(-1.4833f, 0.0f, 0.0f) };

    ds_ShapeId zone_shape[2];
    ds_ShapeId resident_shape;
    ds_ShapeId plain_shape;
    ds_ShapeId lane1_shape[2];
    ds_ShapeId lane2_shape[2];
    const ds_BodyId zone1 = SensorPhaseTestBodyAdd(zone_shape + 0, &pipeline, DS_MOTION_STATIC, &zone_prefab, V3(0.0f, 1.0f, 0.0f), &centre, 1, 0);
    SensorPhaseTestBodyAdd(zone_shape + 1, &pipeline, DS_MOTION_STATIC, &zone_prefab, V3(0.0f, 1.0f, 10.0f), &centre, 1, 0);
    ds_BodyId resident = SensorPhaseTestBodyAdd(&resident_shape, &pipeline, DS_MOTION_STATIC, &detectable_prefab, V3(0.0f, 1.0f, 0.0f), &centre, 1, 0);
    SensorPhaseTestBodyAdd(&plain_shape, &pipeline, DS_MOTION_STATIC, &plain_prefab, V3(0.0f, 1.0f, 0.3f), &centre, 1, DS_CATEGORY_SENSOR_UNDETECTABLE);
    const ds_BodyId lane1 = SensorPhaseTestBodyAdd(lane1_shape, &pipeline, DS_MOTION_KINEMATIC, &detectable_prefab, V3(-4.0f, 1.0f, 0.0f), lane1_offset, 2, 0);
    const ds_BodyId lane2 = SensorPhaseTestBodyAdd(lane2_shape, &pipeline, DS_MOTION_KINEMATIC, &detectable_prefab, V3(-5.0f, 1.0f, 10.0f), lane2_offset, 2, 0);
    ds_BodyVelocitySet(&pipeline, lane1, V3(2.0f, 0.0f, 0.0f), V3Zero());
    ds_BodyVelocitySet(&pipeline, lane2, V3(2.0f, 0.0f, 0.0f), V3Zero());
    const u32 sensor1 = ds_SensorLookup(&pipeline, zone_shape[0]).index;
    const u32 sensor2 = ds_SensorLookup(&pipeline, zone_shape[1]).index;
    const u64 ns_tick = pipeline.ns_tick;

    /* tick 5: the resident only, since the first tick; the undetectable box has no pair */
    SensorPhaseTestTickTo(&digest, &pipeline, 5);
    const struct ds_SensorPairKey resident_key = ds_SensorPairKeyInit(sensor1, resident_shape.val);
    const struct ds_SensorPairKey plain_key = ds_SensorPairKeyInit(sensor1, plain_shape.val);
    const struct ds_SensorShapePair *resident_pair = ds_SensorShapePairLookup(&pipeline, resident_key).address;
    const u32 plain_paired = ds_SensorShapePairLookup(&pipeline, plain_key).address != NULL;
    const u32 one_pair = pipeline.sensor_shape_pair_pool.count == 1 && pipeline.sensor_body_pair_pool.count == 1;
    if (!one_pair || !resident_pair || resident_pair->ns_overlap_start != ns_tick || plain_paired)
    {
        const u32 resident_paired = resident_pair != NULL;
        fprintf(stdout, "    tick 5: one shape and one body pair %u, the resident's %u\n", one_pair, resident_paired);
        fprintf(stdout, "    tick 5: the undetectable box has a pair %u\n", plain_paired);
        success = 0;
    }

    /* tick 20: the resident is removed and another body takes its slots; the next phase ends the old pair and makes a new one */
    SensorPhaseTestTickTo(&digest, &pipeline, 20);
    const ds_ShapeId removed_shape = resident_shape;
    ds_BodyRemove(&mem, &pipeline, resident);
    resident = SensorPhaseTestBodyAdd(&resident_shape, &pipeline, DS_MOTION_STATIC, &detectable_prefab, V3(0.0f, 1.0f, 0.0f), &centre, 1, 0);
    SensorPhaseTestTickTo(&digest, &pipeline, 21);
    resident_pair = ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, resident_shape.val)).address;
    if (ds_ShapeIdIndex(removed_shape) != ds_ShapeIdIndex(resident_shape) || ds_ShapeIdEqual(removed_shape, resident_shape) || ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, removed_shape.val)).address || !resident_pair || resident_pair->ns_overlap_start != 21*ns_tick || pipeline.sensor_shape_pair_pool.count != 1 || pipeline.sensor_body_pair_pool.count != 1)
    {
        fprintf(stdout, "    tick 21: the replaced visitor: shape slot %u then %u, a pair under the old id %u, under the new id %u, %u shape pairs, %u body pairs\n", ds_ShapeIdIndex(removed_shape), ds_ShapeIdIndex(resident_shape), ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, removed_shape.val)).address != NULL, resident_pair != NULL, pipeline.sensor_shape_pair_pool.count, pipeline.sensor_body_pair_pool.count);
        success = 0;
    }

    /* tick 50: a snapshot; the copy then makes the same pairs as the original, tick for tick */
    SensorPhaseTestTickTo(&digest, &pipeline, 50);
    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    if (!ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external))
    {
        fprintf(stdout, "    tick 50: the snapshot did not restore\n");
        success = 0;
    }
    else
    {
        u32 differs = (SnapshotTestEqual(&copy, &pipeline)) ? 0 : 50;
        while (pipeline.frames_completed < 75)
        {
            SnapshotTestTick(&pipeline);
            digest = SensorPhaseTestDigest(digest, &pipeline);
            SnapshotTestTick(&copy);
            if (!differs && !SnapshotTestEqual(&copy, &pipeline))
            {
                differs = (u32) pipeline.frames_completed;
            }
        }

        if (differs || copy.sensor_shape_pair_pool.count != 3 || copy.sensor_body_pair_pool.count != 3)
        {
            fprintf(stdout, "    the copy: differs from the original at tick %u (0: never), %u shape pairs and %u body pairs at tick 75\n", differs, copy.sensor_shape_pair_pool.count, copy.sensor_body_pair_pool.count);
            success = 0;
        }

        ds_DynamicsDealloc(&copy);
        ds_DynamicsConfigPush(&pipeline);
    }

    /* tick 75: the front shapes of both lanes are in */
    const struct slot lane2_first = ds_SensorBodyPairLookup(&pipeline, ds_SensorPairKeyInit(sensor2, lane2.val));
    const struct ds_SensorBodyPair lane2_body_pair = (lane2_first.address) ? *((const struct ds_SensorBodyPair *) lane2_first.address) : (struct ds_SensorBodyPair) { 0 };
    const u32 front_in = ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1_shape[1].val)).address && !ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1_shape[0].val)).address && ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor2, lane2_shape[0].val)).address && !ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor2, lane2_shape[1].val)).address;
    if (pipeline.sensor_shape_pair_pool.count != 3 || pipeline.sensor_body_pair_pool.count != 3 || !front_in || !lane2_first.address)
    {
        fprintf(stdout, "    tick 75: %u shape pairs, %u body pairs, the front shapes in and the back ones out %u, lane 2's body pair %u\n", pipeline.sensor_shape_pair_pool.count, pipeline.sensor_body_pair_pool.count, front_in, lane2_first.address != NULL);
        success = 0;
    }

    /* ticks 76 to 230: lane 2 has a body pair at every tick; it starts over once, in the tick its shapes swap */
    struct ds_SensorBodyPair lane2_current = lane2_body_pair;
    u32 lane2_missing = 0;
    u32 lane2_restart = 0;
    u32 lane2_restart_again = 0;
    u32 lane2_swapped = 0;
    u32 lane2_both = 0;
    u32 lane2_neither = 0;
    while (pipeline.frames_completed < 230)
    {
        SnapshotTestTick(&pipeline);
        digest = SensorPhaseTestDigest(digest, &pipeline);
        const struct slot now = ds_SensorBodyPairLookup(&pipeline, ds_SensorPairKeyInit(sensor2, lane2.val));
        const struct ds_SensorBodyPair *pair = now.address;
        if (!pair)
        {
            if (!lane2_missing)
            {
                lane2_missing = (u32) pipeline.frames_completed;
            }
        }
        else if (pair->generation != lane2_current.generation || pair->ns_overlap_start != lane2_current.ns_overlap_start)
        {
            if (!lane2_restart)
            {
                lane2_restart = (u32) pipeline.frames_completed;
            }
            else if (!lane2_restart_again)
            {
                lane2_restart_again = (u32) pipeline.frames_completed;
            }

            lane2_current = *pair;
        }

        const u32 front_pair = ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor2, lane2_shape[0].val)).address != NULL;
        const u32 back_pair = ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor2, lane2_shape[1].val)).address != NULL;
        if (!lane2_swapped && !front_pair && back_pair)
        {
            lane2_swapped = (u32) pipeline.frames_completed;
        }

        if (!lane2_both && front_pair && back_pair)
        {
            lane2_both = (u32) pipeline.frames_completed;
        }

        if (!lane2_neither && !front_pair && !back_pair)
        {
            lane2_neither = (u32) pipeline.frames_completed;
        }

        if (pipeline.frames_completed == 110)
        {
            /* both shapes of lane 1 are in: one body pair with two shape pairs, as old as the first shape's pair */
            const struct ds_SensorBodyPair *lane1_pair = ds_SensorBodyPairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1.val)).address;
            const struct ds_SensorShapePair *front = ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1_shape[1].val)).address;
            const struct ds_SensorShapePair *back = ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1_shape[0].val)).address;
            if (pipeline.sensor_shape_pair_pool.count != 4 || pipeline.sensor_body_pair_pool.count != 3 || !lane1_pair || !front || !back || lane1_pair->shape_pair_list.count != 2 || lane1_pair->ns_overlap_start != front->ns_overlap_start || back->ns_overlap_start <= front->ns_overlap_start)
            {
                fprintf(stdout, "    tick 110: %u shape pairs, %u body pairs, lane 1's body pair %u with its two shape pairs %u %u\n", pipeline.sensor_shape_pair_pool.count, pipeline.sensor_body_pair_pool.count, lane1_pair != NULL, front != NULL, back != NULL);
                success = 0;
            }
        }

        if (pipeline.frames_completed == 165)
        {
            /* lane 1's front shape has left, its body pair goes on with the back one; lane 2 has swapped */
            const struct ds_SensorBodyPair *lane1_pair = ds_SensorBodyPairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1.val)).address;
            if (pipeline.sensor_shape_pair_pool.count != 3 || pipeline.sensor_body_pair_pool.count != 3 || !lane1_pair || lane1_pair->shape_pair_list.count != 1 || ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1_shape[1].val)).address || !ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1_shape[0].val)).address)
            {
                fprintf(stdout, "    tick 165: %u shape pairs, %u body pairs, lane 1's body pair %u\n", pipeline.sensor_shape_pair_pool.count, pipeline.sensor_body_pair_pool.count, lane1_pair != NULL);
                success = 0;
            }
        }

        if (pipeline.frames_completed == 200 && (pipeline.sensor_shape_pair_pool.count != 2 || pipeline.sensor_body_pair_pool.count != 2 || ds_SensorBodyPairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1.val)).address))
        {
            fprintf(stdout, "    tick 200: %u shape pairs, %u body pairs, lane 1 still has a body pair %u\n", pipeline.sensor_shape_pair_pool.count, pipeline.sensor_body_pair_pool.count, ds_SensorBodyPairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, lane1.val)).address != NULL);
            success = 0;
        }
    }

    if (lane2_missing || lane2_restart != 150 || lane2_restart_again || lane2_current.ns_overlap_start != 150*ns_tick || lane2_swapped != 150 || lane2_both || lane2_neither)
    {
        fprintf(stdout, "    lane 2: no body pair at tick %u (0: never), its body pair started over at tick %u (150 expected) and again at %u (0: never), its shapes swapped at tick %u (150 expected), both in at tick %u and neither in at tick %u (0: never)\n", lane2_missing, lane2_restart, lane2_restart_again, lane2_swapped, lane2_both, lane2_neither);
        success = 0;
    }

    /* tick 250: lane 2 has left; the resident's pair is the only one */
    SensorPhaseTestTickTo(&digest, &pipeline, 250);
    if (pipeline.sensor_shape_pair_pool.count != 1 || pipeline.sensor_body_pair_pool.count != 1 || !ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, resident_shape.val)).address)
    {
        fprintf(stdout, "    tick 250: %u shape pairs, %u body pairs\n", pipeline.sensor_shape_pair_pool.count, pipeline.sensor_body_pair_pool.count);
        success = 0;
    }

    /* the sensor goes: so do its pairs */
    ds_BodyRemove(&mem, &pipeline, zone1);
    if (pipeline.sensor_shape_pair_pool.count != 0 || pipeline.sensor_body_pair_pool.count != 0 || pipeline.sensor_pool.count != 1 || ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor1, resident_shape.val)).address)
    {
        fprintf(stdout, "    after the sensor's removal: %u shape pairs, %u body pairs, %u sensors\n", pipeline.sensor_shape_pair_pool.count, pipeline.sensor_body_pair_pool.count, pipeline.sensor_pool.count);
        success = 0;
    }

    SensorPhaseTestTickTo(&digest, &pipeline, 252);
    if (digest != SENSOR_PHASE_TEST_DIGEST)
    {
        fprintf(stdout, "    the pairs' digest over the run is %016llx, expected %016llx\n", (unsigned long long) digest, (unsigned long long) SENSOR_PHASE_TEST_DIGEST);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* the sensor phase: pairs made, kept and removed (SensorPhaseTestRun) */
static struct test_Output DynamicsSensorPhaseTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorPhaseTestRun());

	return output;
}

#define SENSOR_MANY_TEST_COUNT       320     /* five blocks of 64 sensor slots */
/* the pairs after every tick of the run, as one number; the same at any worker count */
#define SENSOR_MANY_TEST_DIGEST     0xd9ee463ea5318361ull

/*
 * Many sensors, so that the sensor phase works on several blocks at once: SENSOR_MANY_TEST_COUNT static sensor
 * boxes in a row, 3 m apart, and one kinematic comb with a detectable box per sensor that sweeps through them
 * along +z at 2 m/s. The comb's boxes are staggered (9 different offsets, 7 cm apart), so every tick with entries
 * or exits has them in every block. Checked: every sensor holds its pair mid-way, none is left at the end, and the
 * pairs after every tick, folded into one digest, are the same at any worker count.
 */
static u32 SensorManyTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;
    u64 digest = 0xcbf29ce484222325ull;

    const struct c_Shape zone_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(1.0f, 1.0f, 1.0f)) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const struct ds_ShapePrefab zone_prefab = { .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("many_zone"), &zone_src).index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR };
    const u32 detectable_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("many_box"), &box_src).index;
    const struct ds_ShapePrefab detectable_prefab =
    {
        .cshape = detectable_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const ds_Transform t_identity = ds_TransformIdentity();
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const struct ds_BodyPrefab kinematic_prefab = { .motion = DS_MOTION_KINEMATIC };

    for (u32 i = 0; i < SENSOR_MANY_TEST_COUNT; ++i)
    {
        const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64Add(dynamics_test_origin[0], V3Promote(V3(3.0f * (f32) i, 1.0f, 0.0f))) };
        const ds_BodyId zone = ds_BodyAdd(&pipeline, &static_prefab, &t_world, DS_EXTERNAL_ID_NULL);
        ds_ShapeAdd(&pipeline, &zone_prefab, &t_identity, zone, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    }

    const ds_TransformWorld t_comb = { .rotation = QIdentity(), .position = V3F64Add(dynamics_test_origin[0], V3Promote(V3(0.0f, 1.0f, -4.0f))) };
    const ds_BodyId comb = ds_BodyAdd(&pipeline, &kinematic_prefab, &t_comb, DS_EXTERNAL_ID_NULL);
    for (u32 i = 0; i < SENSOR_MANY_TEST_COUNT; ++i)
    {
        const ds_Transform t_local = { .rotation = QIdentity(), .position = V3(3.0f * (f32) i, 0.0f, -0.07f * (f32) (i % 9)) };
        ds_ShapeAdd(&pipeline, &detectable_prefab, &t_local, comb, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    }
    ds_BodyVelocitySet(&pipeline, comb, V3(0.0f, 0.0f, 2.0f), V3Zero());

    /* tick 120: every box is in its sensor */
    SensorPhaseTestTickTo(&digest, &pipeline, 120);
    if (pipeline.sensor_pool.count != SENSOR_MANY_TEST_COUNT || pipeline.sensor_shape_pair_pool.count != SENSOR_MANY_TEST_COUNT || pipeline.sensor_body_pair_pool.count != SENSOR_MANY_TEST_COUNT)
    {
        fprintf(stdout, "    tick 120: %u sensors, %u shape pairs, %u body pairs, %u expected of each\n", pipeline.sensor_pool.count, pipeline.sensor_shape_pair_pool.count, pipeline.sensor_body_pair_pool.count, SENSOR_MANY_TEST_COUNT);
        success = 0;
    }

    /* tick 200: the comb has passed */
    SensorPhaseTestTickTo(&digest, &pipeline, 200);
    if (pipeline.sensor_shape_pair_pool.count != 0 || pipeline.sensor_body_pair_pool.count != 0)
    {
        fprintf(stdout, "    tick 200: %u shape pairs, %u body pairs left\n", pipeline.sensor_shape_pair_pool.count, pipeline.sensor_body_pair_pool.count);
        success = 0;
    }

    if (digest != SENSOR_MANY_TEST_DIGEST)
    {
        fprintf(stdout, "    the pairs' digest over the run is %016llx, expected %016llx\n", (unsigned long long) digest, (unsigned long long) SENSOR_MANY_TEST_DIGEST);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* the sensor phase over several ranges (SensorManyTestRun) */
static struct test_Output DynamicsSensorManyTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorManyTestRun());

	return output;
}

/* Fold the body's pose, bit for bit, into digest */
static u64 SensorPassTestPoseDigest(u64 digest, const struct ds_Dynamics *pipeline, const ds_BodyId body)
{
    const ds_TransformWorld pose = DynamicsTestPose(pipeline, body);
    const f32 rotation[4] = { pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w };
    u64 value[5];
    memcpy(value + 0, &pose.position.x, sizeof(f64));
    memcpy(value + 1, &pose.position.y, sizeof(f64));
    memcpy(value + 2, &pose.position.z, sizeof(f64));
    memcpy(value + 3, rotation, sizeof(rotation));
    for (u32 v = 0; v < 5; ++v)
    {
        digest = (digest ^ value[v]) * 0x100000001b3ull;
    }

    return digest;
}

#define SENSOR_PASS_TEST_TICKS  240

struct sensor_TestPass
{
    u64 digest;                 /* the box's pose after every tick                              */
    f32 height;                 /* the box's centre above the floor's top face at the end       */
    u32 pair_first;             /* first and last tick with a sensor shape pair, 0: never       */
    u32 pair_last;
    u32 fast_ticks;             /* ticks the box was flagged fast                               */
    u32 contact_max;            /* most contacts in use after any tick                          */
    u32 sensor_contact_ticks;   /* ticks the sensor shape had a contact                         */
};

/*
 * One scene of DynamicsSensorPassTest, with or without its sensor: a static floor slab with its top face at y = 0
 * and a dynamic detectable box of half width 0.25 with its centre 6 m above it.
 *   scene 0: the box is dropped through a static sensor box of half width 1 centred at y = 3;
 *   scene 1: the box is thrown down at 60 m/s (1 m per tick) through a static sensor slab, 0.1 m thick, at y = 3;
 *   scene 2: the box is thrown down at 60 m/s and carries a sensor box of half width 1 itself.
 * The sensor is added last, so the floor and the box have the same indices with and without it.
 */
static struct sensor_TestPass SensorPassTestRun(const u32 scene, const u32 with_sensor)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.enable_continuous = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);
    struct sensor_TestPass result = { .digest = 0xcbf29ce484222325ull };

    const struct c_Shape floor_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(5.0f, 0.5f, 5.0f)) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f)) };
    const struct c_Shape zone_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(1.0f, 1.0f, 1.0f)) };
    const struct c_Shape slab_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(3.0f, 0.05f, 3.0f)) };
    const u32 floor_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("pass_floor"), &floor_src).index;
    const struct ds_ShapePrefab floor_prefab =
    {
        .cshape = floor_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("pass_box"), &box_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab zone_prefab = { .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("pass_zone"), &zone_src).index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR };
    const struct ds_ShapePrefab slab_prefab = { .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("pass_slab"), &slab_src).index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR };
    const v3 centre = V3Zero();

    ds_ShapeId floor_shape;
    ds_ShapeId box_shape;
    ds_ShapeId sensor_shape = ds_ShapeIdNull();
    SensorPhaseTestBodyAdd(&floor_shape, &pipeline, DS_MOTION_STATIC, &floor_prefab, V3(0.0f, -0.5f, 0.0f), &centre, 1, DS_CATEGORY_SENSOR_UNDETECTABLE);
    const ds_BodyId box = SensorPhaseTestBodyAdd(&box_shape, &pipeline, DS_MOTION_DYNAMIC, &box_prefab, V3(0.0f, 6.0f, 0.0f), &centre, 1, 0);
    if (scene != 0)
    {
        ds_BodyVelocitySet(&pipeline, box, V3(0.0f, -60.0f, 0.0f), V3Zero());
    }

    if (with_sensor)
    {
        if (scene == 0)
        {
            SensorPhaseTestBodyAdd(&sensor_shape, &pipeline, DS_MOTION_STATIC, &zone_prefab, V3(0.0f, 3.0f, 0.0f), &centre, 1, 0);
        }
        else if (scene == 1)
        {
            SensorPhaseTestBodyAdd(&sensor_shape, &pipeline, DS_MOTION_STATIC, &slab_prefab, V3(0.0f, 3.0f, 0.0f), &centre, 1, 0);
        }
        else
        {
            const ds_Transform t_local = ds_TransformIdentity();
            sensor_shape = ds_ShapeAdd(&pipeline, &zone_prefab, &t_local, box, 0, 0, 0, DS_EXTERNAL_ID_NULL);
        }
    }

    for (u32 t = 1; t <= SENSOR_PASS_TEST_TICKS; ++t)
    {
        SnapshotTestTick(&pipeline);
        result.digest = SensorPassTestPoseDigest(result.digest, &pipeline, box);
        const struct ds_Body *b = ds_BodyLookup(&pipeline, box).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
        result.fast_ticks += (sim->flags & BODY_FLAG_FAST) >> BODY_FLAG_FAST_BIT;
        result.contact_max = U32Max(result.contact_max, pipeline.contact_pool.count);
        if (with_sensor)
        {
            const struct ds_Shape *sensor = ds_ShapeLookup(&pipeline, sensor_shape).address;
            if (!sensor || sensor->contact_list.count)
            {
                result.sensor_contact_ticks += 1;
            }

            if (pipeline.sensor_shape_pair_pool.count)
            {
                if (!result.pair_first)
                {
                    result.pair_first = t;
                }

                result.pair_last = t;
            }
        }
    }

    result.height = (f32) (DynamicsTestPose(&pipeline, box).position.y - dynamics_test_origin[0].y);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return result;
}

/*
 * A sensor shape does not collide (SensorPassTestRun's scenes). In each scene the box's poses over the run are,
 * bit for bit, those of the same scene without the sensor; the sensor shape never has a contact, the floor and
 * the box at most the one between them; the box ends on the floor. Scene 0: the box gets a pair with the sensor
 * while it falls through it, and the pair has ended before the run has. Scenes 1 and 2: the box is flagged fast,
 * so the continuous stage ran with a static sensor in its path (1) and with a sensor shape on the fast body (2).
 */
static struct test_Output DynamicsSensorPassTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    for (u32 scene = 0; scene < 3; ++scene)
    {
        const struct sensor_TestPass with = SensorPassTestRun(scene, 1);
        const struct sensor_TestPass without = SensorPassTestRun(scene, 0);
        u32 success = 1;
        if (with.digest != without.digest || F32Abs(with.height - 0.25f) > 0.02f || F32Abs(without.height - 0.25f) > 0.02f)
        {
            fprintf(stdout, "    scene %u: pose digest %016llx with the sensor, %016llx without; the box ends at %f and %f (0.25 expected)\n", scene, (unsigned long long) with.digest, (unsigned long long) without.digest, with.height, without.height);
            success = 0;
        }

        if (with.sensor_contact_ticks || with.contact_max > 1 || without.contact_max != with.contact_max)
        {
            fprintf(stdout, "    scene %u: the sensor shape had a contact after %u ticks; at most %u contacts with it, %u without\n", scene, with.sensor_contact_ticks, with.contact_max, without.contact_max);
            success = 0;
        }

        if (scene == 0 && (with.pair_first == 0 || with.pair_last >= 100))
        {
            fprintf(stdout, "    scene 0: a sensor pair from tick %u to tick %u (0: never; over before tick 100 expected)\n", with.pair_first, with.pair_last);
            success = 0;
        }

        if (scene != 0 && (with.fast_ticks == 0 || without.fast_ticks != with.fast_ticks))
        {
            fprintf(stdout, "    scene %u: the box was fast for %u ticks with the sensor, %u without\n", scene, with.fast_ticks, without.fast_ticks);
            success = 0;
        }

        TEST_TRUE(success);
    }

	return output;
}

/* Fold the mass properties a body's shapes decide into one number */
static u64 SensorMassTestDigest(const struct ds_Dynamics *pipeline, const ds_BodyId id)
{
    const struct ds_Body *body = ds_BodyLookup(pipeline, id).address;
    const struct ds_BodySim *sim = pipeline->solver_set_pool.buf[body->set].body_sim_pool.buf + body->sim;
    u32 value[2 + 3 + 9];
    ds_StaticAssert(sizeof(v3) == 3*sizeof(u32) && sizeof(m3) == 9*sizeof(u32), "the digest copies them as words");
    memcpy(value + 0, &sim->mass, sizeof(f32));
    memcpy(value + 1, &sim->inv_mass, sizeof(f32));
    memcpy(value + 2, &sim->local_center_of_mass, sizeof(v3));
    memcpy(value + 5, &sim->local_inv_inertia, sizeof(m3));
    u64 digest = 0xcbf29ce484222325ull;
    for (u32 v = 0; v < 14; ++v)
    {
        digest = (digest ^ value[v]) * 0x100000001b3ull;
    }

    return digest;
}

/*
 * A sensor shape has no mass. Four dynamic bodies: one with a box (half width 0.5, density 2) off its origin; one
 * with the same box and then a sensor box 3 m to the side; one with the sensor first and the box second; one with
 * the sensor only. The sensor's prefab has density 0, which a shape that is no sensor may not have on a dynamic
 * body. Checked: the first three have the same mass, centre of mass and inverse inertia, bit for bit, with a mass
 * of 2; the last has no mass; a box with density 0 is still refused; all of it holds after ten ticks. The sensor
 * counts in the extents: the box alone has max_extent (0.5, 0.5, 0.5) about its centre of mass (0.2, 0.1, 0), the
 * second and third (3.8, 1.1, 1), bit for bit alike, all three min_extent 0.5; the last (4, 1, 1) about its origin,
 * min_extent 1.
 */
static u32 SensorMassTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const struct c_Shape zone_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(1.0f, 1.0f, 1.0f)) };
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("mass_box"), &box_src).index;
    const struct ds_ShapePrefab box_prefab = { .cshape = box_cshape, .density = 2.0f, .restitution = 0.0f, .friction = 0.8f };
    const struct ds_ShapePrefab weightless_prefab = { .cshape = box_cshape, .density = 0.0f, .restitution = 0.0f, .friction = 0.8f };
    const struct ds_ShapePrefab zone_prefab = { .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("mass_zone"), &zone_src).index, .density = 0.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR };
    const ds_Transform t_box = { .rotation = QIdentity(), .position = V3(0.2f, 0.1f, 0.0f) };
    const ds_Transform t_zone = { .rotation = QIdentity(), .position = V3(3.0f, 0.0f, 0.0f) };
    const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };

    ds_BodyId body[4];
    for (u32 i = 0; i < 4; ++i)
    {
        const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64Add(dynamics_test_origin[0], V3Promote(V3(10.0f * (f32) i, 5.0f, 0.0f))) };
        body[i] = ds_BodyAdd(&pipeline, &body_prefab, &t_world, DS_EXTERNAL_ID_NULL);
    }

    u32 added = 1;
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &box_prefab, &t_box, body[0], 0, 0, 0, DS_EXTERNAL_ID_NULL));
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &box_prefab, &t_box, body[1], 0, 0, 0, DS_EXTERNAL_ID_NULL));
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &zone_prefab, &t_zone, body[1], 0, 0, 0, DS_EXTERNAL_ID_NULL));
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &zone_prefab, &t_zone, body[2], 0, 0, 0, DS_EXTERNAL_ID_NULL));
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &box_prefab, &t_box, body[2], 0, 0, 0, DS_EXTERNAL_ID_NULL));
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &zone_prefab, &t_zone, body[3], 0, 0, 0, DS_EXTERNAL_ID_NULL));
    const u32 refused = ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &weightless_prefab, &t_box, body[3], 0, 0, 0, DS_EXTERNAL_ID_NULL));
    if (!added || !refused || pipeline.sensor_pool.count != 3)
    {
        fprintf(stdout, "    the six shapes were added %u, the box with density 0 was refused %u, %u sensors (3 expected)\n", added, refused, pipeline.sensor_pool.count);
        success = 0;
    }

    for (u32 round = 0; round < 2; ++round)
    {
        const u64 digest[3] = { SensorMassTestDigest(&pipeline, body[0]), SensorMassTestDigest(&pipeline, body[1]), SensorMassTestDigest(&pipeline, body[2]) };
        const struct ds_Body *plain = ds_BodyLookup(&pipeline, body[0]).address;
        const struct ds_Body *only = ds_BodyLookup(&pipeline, body[3]).address;
        const struct ds_BodySim *only_sim = pipeline.solver_set_pool.buf[only->set].body_sim_pool.buf + only->sim;
        if (digest[1] != digest[0] || digest[2] != digest[0] || F32Abs(DynamicsTestBodyMass(&pipeline, plain) - 2.0f) > 0.0001f)
        {
            fprintf(stdout, "    round %u: mass properties %016llx for the box alone, %016llx with the sensor after it, %016llx with the sensor before it; mass %f (2 expected)\n", round, (unsigned long long) digest[0], (unsigned long long) digest[1], (unsigned long long) digest[2], DynamicsTestBodyMass(&pipeline, plain));
            success = 0;
        }

        if (only_sim->mass != 0.0f || only_sim->inv_mass != 0.0f)
        {
            fprintf(stdout, "    round %u: the body with a sensor only has mass %f, inverse mass %f\n", round, only_sim->mass, only_sim->inv_mass);
            success = 0;
        }

        const v3 expected_max[4] = { V3(0.5f, 0.5f, 0.5f), V3(3.8f, 1.1f, 1.0f), V3(3.8f, 1.1f, 1.0f), V3(4.0f, 1.0f, 1.0f) };
        const f32 expected_min[4] = { 0.5f, 0.5f, 0.5f, 1.0f };
        const struct ds_BodySim *extent_sim[4];
        for (u32 i = 0; i < 4; ++i)
        {
            const struct ds_Body *b = ds_BodyLookup(&pipeline, body[i]).address;
            const struct ds_BodySim *bsim = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
            extent_sim[i] = bsim;
            const v3 e = bsim->max_extent;
            const v3 d = V3Abs(V3Sub(e, expected_max[i]));
            const f32 off = F32Max(F32Max(d.x, d.y), F32Max(d.z, F32Abs(bsim->min_extent - expected_min[i])));
            if (off > 1e-4f)
            {
                fprintf(stdout, "    round %u: body %u has extents min %f, max (%f, %f, %f)\n", round, i, bsim->min_extent, e.x, e.y, e.z);
                success = 0;
            }
        }

        const v3 e1 = extent_sim[1]->max_extent;
        const v3 e2 = extent_sim[2]->max_extent;
        const u32 alike = e1.x == e2.x && e1.y == e2.y && e1.z == e2.z && extent_sim[1]->min_extent == extent_sim[2]->min_extent;
        if (!alike)
        {
            fprintf(stdout, "    round %u: the sensor after the box and before it give different extents\n", round);
            success = 0;
        }

        for (u32 t = 0; round == 0 && t < 10; ++t)
        {
            SnapshotTestTick(&pipeline);
        }
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* sensor shapes are left out of a body's mass properties (SensorMassTestRun) */
static struct test_Output DynamicsSensorMassTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorMassTestRun());

	return output;
}

#define SENSOR_SLEEP_TEST_TICKS 600     /* the box falls asleep well before */

/*
 * Sensors and sleep. A dynamic detectable box (half width 0.5) rests on a static floor slab until it sleeps. Then,
 * one step at a time, each followed by a tick:
 *   1. a static sensor box is added around the sleeping box;
 *   2. a sensor box is added to the sleeping body, 3 m above its box;
 *   3. a static detectable box is added inside the sensor of step 2, clear of the sleeping box.
 * Checked at each step, after the add and after the tick: the body sleeps, the contacts are those from before and
 * the body's mass properties have not changed; after the ticks of steps 1 and 3 the new overlap has its pair.
 * Last, the test's control: a static box added onto the sleeping box wakes it.
 */
static u32 SensorSleepTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape floor_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(5.0f, 0.5f, 5.0f)) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const struct c_Shape small_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f)) };
    const struct c_Shape zone_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(1.0f, 1.0f, 1.0f)) };
    const u32 floor_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sleep_floor"), &floor_src).index;
    const struct ds_ShapePrefab floor_prefab =
    {
        .cshape = floor_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sleep_box"), &box_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const u32 small_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sleep_small"), &small_src).index;
    const struct ds_ShapePrefab small_prefab =
    {
        .cshape = small_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab zone_prefab = { .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sleep_zone"), &zone_src).index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR };
    const v3 centre = V3Zero();

    ds_ShapeId floor_shape;
    ds_ShapeId box_shape;
    SensorPhaseTestBodyAdd(&floor_shape, &pipeline, DS_MOTION_STATIC, &floor_prefab, V3(0.0f, -0.5f, 0.0f), &centre, 1, DS_CATEGORY_SENSOR_UNDETECTABLE);
    const ds_BodyId box = SensorPhaseTestBodyAdd(&box_shape, &pipeline, DS_MOTION_DYNAMIC, &box_prefab, V3(0.0f, 0.5f, 0.0f), &centre, 1, 0);
    for (u32 t = 0; t < SENSOR_SLEEP_TEST_TICKS && pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count; ++t)
    {
        SnapshotTestTick(&pipeline);
    }

    const u32 contact_count = pipeline.contact_pool.count;
    const u64 mass_digest = SensorMassTestDigest(&pipeline, box);
    if (pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count || contact_count != 1)
    {
        fprintf(stdout, "    the box is not asleep after %u ticks (%u awake bodies), or has %u contacts (1 expected)\n", SENSOR_SLEEP_TEST_TICKS, pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count, contact_count);
        success = 0;
    }

    ds_ShapeId added_shape[3] = { ds_ShapeIdNull(), ds_ShapeIdNull(), ds_ShapeIdNull() };
    const u32 pair_count[3] = { 1, 1, 2 };
    for (u32 step = 0; step < 3; ++step)
    {
        if (step == 0)
        {
            SensorPhaseTestBodyAdd(added_shape + 0, &pipeline, DS_MOTION_STATIC, &zone_prefab, V3(0.0f, 0.5f, 0.0f), &centre, 1, 0);
        }
        else if (step == 1)
        {
            const ds_Transform t_local = { .rotation = QIdentity(), .position = V3(0.0f, 3.0f, 0.0f) };
            added_shape[1] = ds_ShapeAdd(&pipeline, &zone_prefab, &t_local, box, 0, 0, 0, DS_EXTERNAL_ID_NULL);
        }
        else
        {
            SensorPhaseTestBodyAdd(added_shape + 2, &pipeline, DS_MOTION_STATIC, &small_prefab, V3(0.0f, 3.5f, 0.0f), &centre, 1, 0);
        }

        for (u32 ticked = 0; ticked < 2; ++ticked)
        {
            const struct ds_Body *body = ds_BodyLookup(&pipeline, box).address;
            if (ds_ShapeIdNullCheck(added_shape[step]) || body->set == SOLVER_SET_ACTIVE || pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count || pipeline.contact_pool.count != contact_count || SensorMassTestDigest(&pipeline, box) != mass_digest)
            {
                fprintf(stdout, "    step %u, %u ticks after the add: the shape was added %u, the box's body is awake %u (%u awake bodies), %u contacts (%u expected), its mass properties changed %u\n", step + 1, ticked, !ds_ShapeIdNullCheck(added_shape[step]), body->set == SOLVER_SET_ACTIVE, pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count, pipeline.contact_pool.count, contact_count, SensorMassTestDigest(&pipeline, box) != mass_digest);
                success = 0;
            }

            if (ticked == 0)
            {
                SnapshotTestTick(&pipeline);
            }
        }

        if (pipeline.sensor_shape_pair_pool.count != pair_count[step])
        {
            fprintf(stdout, "    step %u: %u sensor shape pairs after its tick, %u expected\n", step + 1, pipeline.sensor_shape_pair_pool.count, pair_count[step]);
            success = 0;
        }
    }

    const u32 zone_sensor = ds_SensorLookup(&pipeline, added_shape[0]).index;
    const u32 body_sensor = ds_SensorLookup(&pipeline, added_shape[1]).index;
    if (zone_sensor == U32_MAX || body_sensor == U32_MAX || !ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(zone_sensor, box_shape.val)).address || !ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(body_sensor, added_shape[2].val)).address)
    {
        fprintf(stdout, "    the static sensor's pair with the sleeping box or the sleeping body's sensor's pair with the static box is missing\n");
        success = 0;
    }

    ds_ShapeId waker_shape;
    SensorPhaseTestBodyAdd(&waker_shape, &pipeline, DS_MOTION_STATIC, &floor_prefab, V3(0.0f, 1.4f, 0.0f), &centre, 1, DS_CATEGORY_SENSOR_UNDETECTABLE);
    const struct ds_Body *woken = ds_BodyLookup(&pipeline, box).address;
    if (woken->set != SOLVER_SET_ACTIVE)
    {
        fprintf(stdout, "    the control: a static box added onto the sleeping box did not wake it\n");
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* adding sensors wakes nobody, and sleeping shapes are detected (SensorSleepTestRun) */
static struct test_Output DynamicsSensorSleepTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorSleepTestRun());

	return output;
}

#define SENSOR_SWEEP_TEST_BOXES  8
#define SENSOR_SWEEP_TEST_TICKS  620
#define SENSOR_SWEEP_TEST_LATE   300    /* the boxes sleep well before */

struct sensor_TestSweep
{
    u64 digest;                 /* the boxes' poses after every tick                        */
    u32 seen_count;             /* boxes that had a pair with the sensor at some tick       */
    u32 pair_max;               /* most sensor shape pairs after any tick                   */
    u32 pair_end;               /* sensor shape pairs after the last tick                   */
    u32 contact_max;            /* most contacts in use after any tick                      */
    u32 sensor_contact_ticks;   /* ticks the sensor shape had a contact                     */
    u32 awake_last;             /* last tick with a box awake                               */
};

/*
 * DynamicsSensorSweepTest's scene, with or without its sensor: SENSOR_SWEEP_TEST_BOXES dynamic detectable boxes
 * (half width 0.25), 2 m apart along x, dropped from 1 m onto a static floor slab; a kinematic body whose only
 * shape is a sensor box of half width 1 moves along the row at 2 m/s, low enough to overlap the floor and the
 * resting boxes. While the boxes fall the dynamic tree is rebuilt every tick; once they rest only the sensor's
 * box moves. The sensor's body is added last, so the other indices are the same with and without it.
 */
static struct sensor_TestSweep SensorSweepTestRun(const u32 with_sensor)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    struct sensor_TestSweep result = { .digest = 0xcbf29ce484222325ull };

    const struct c_Shape floor_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(12.0f, 0.5f, 4.0f)) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f)) };
    const struct c_Shape zone_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(1.0f, 1.0f, 1.0f)) };
    const u32 floor_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sweep_floor"), &floor_src).index;
    const struct ds_ShapePrefab floor_prefab =
    {
        .cshape = floor_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sweep_box"), &box_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab zone_prefab = { .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sweep_zone"), &zone_src).index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f, .pool_flags = DS_SHAPE_SENSOR };
    const v3 centre = V3Zero();

    ds_ShapeId floor_shape;
    ds_ShapeId box_shape[SENSOR_SWEEP_TEST_BOXES];
    ds_BodyId box[SENSOR_SWEEP_TEST_BOXES];
    ds_ShapeId sensor_shape = ds_ShapeIdNull();
    u32 sensor = U32_MAX;
    SensorPhaseTestBodyAdd(&floor_shape, &pipeline, DS_MOTION_STATIC, &floor_prefab, V3(8.0f, -0.5f, 0.0f), &centre, 1, DS_CATEGORY_SENSOR_UNDETECTABLE);
    for (u32 i = 0; i < SENSOR_SWEEP_TEST_BOXES; ++i)
    {
        box[i] = SensorPhaseTestBodyAdd(box_shape + i, &pipeline, DS_MOTION_DYNAMIC, &box_prefab, V3(2.0f * (f32) (i + 1), 1.25f, 0.0f), &centre, 1, 0);
    }

    if (with_sensor)
    {
        const ds_BodyId sweeper = SensorPhaseTestBodyAdd(&sensor_shape, &pipeline, DS_MOTION_KINEMATIC, &zone_prefab, V3(-2.0f, 0.75f, 0.0f), &centre, 1, 0);
        ds_BodyVelocitySet(&pipeline, sweeper, V3(2.0f, 0.0f, 0.0f), V3Zero());
        sensor = ds_SensorLookup(&pipeline, sensor_shape).index;
    }

    u32 seen[SENSOR_SWEEP_TEST_BOXES] = { 0 };
    for (u32 t = 1; t <= SENSOR_SWEEP_TEST_TICKS; ++t)
    {
        SnapshotTestTick(&pipeline);
        result.contact_max = U32Max(result.contact_max, pipeline.contact_pool.count);
        for (u32 i = 0; i < SENSOR_SWEEP_TEST_BOXES; ++i)
        {
            result.digest = SensorPassTestPoseDigest(result.digest, &pipeline, box[i]);
            const struct ds_Body *body = ds_BodyLookup(&pipeline, box[i]).address;
            if (body->set == SOLVER_SET_ACTIVE)
            {
                result.awake_last = t;
            }

            if (with_sensor && ds_SensorShapePairLookup(&pipeline, ds_SensorPairKeyInit(sensor, box_shape[i].val)).address)
            {
                seen[i] = 1;
            }
        }

        if (with_sensor)
        {
            const struct ds_Shape *shape = ds_ShapeLookup(&pipeline, sensor_shape).address;
            if (!shape || shape->contact_list.count)
            {
                result.sensor_contact_ticks += 1;
            }

            result.pair_max = U32Max(result.pair_max, pipeline.sensor_shape_pair_pool.count);
        }
    }

    result.pair_end = pipeline.sensor_shape_pair_pool.count;
    for (u32 i = 0; i < SENSOR_SWEEP_TEST_BOXES; ++i)
    {
        result.seen_count += seen[i];
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return result;
}

/*
 * A moving sensor (SensorSweepTestRun): its box is written again every tick, in ticks with a rebuild of the
 * dynamic tree and in ticks without. Checked: every box gets a pair as the sensor passes, at most
 * two at a time, none at the end; the sensor shape never has a contact and the contacts are the boxes' with the
 * floor; the boxes' poses over the run are bit for bit those of the run without the sensor, and they fall asleep
 * at the same tick and stay asleep while the sensor passes over them.
 */
static struct test_Output DynamicsSensorSweepTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const struct sensor_TestSweep with = SensorSweepTestRun(1);
    const struct sensor_TestSweep without = SensorSweepTestRun(0);
    u32 success = 1;
    if (with.seen_count != SENSOR_SWEEP_TEST_BOXES || with.pair_max == 0 || with.pair_max > 2 || with.pair_end != 0)
    {
        fprintf(stdout, "    %u of %u boxes had a pair; at most %u pairs at a time (1 or 2 expected), %u at the end\n", with.seen_count, SENSOR_SWEEP_TEST_BOXES, with.pair_max, with.pair_end);
        success = 0;
    }

    if (with.sensor_contact_ticks || with.contact_max != SENSOR_SWEEP_TEST_BOXES || without.contact_max != SENSOR_SWEEP_TEST_BOXES)
    {
        fprintf(stdout, "    the sensor shape had a contact after %u ticks; at most %u contacts with it, %u without (%u expected)\n", with.sensor_contact_ticks, with.contact_max, without.contact_max, SENSOR_SWEEP_TEST_BOXES);
        success = 0;
    }

    if (with.digest != without.digest || with.awake_last != without.awake_last || with.awake_last == 0 || with.awake_last >= SENSOR_SWEEP_TEST_LATE)
    {
        fprintf(stdout, "    pose digest %016llx with the sensor, %016llx without; the last box slept after tick %u and %u (the same, before %u, expected)\n", (unsigned long long) with.digest, (unsigned long long) without.digest, with.awake_last, without.awake_last, SENSOR_SWEEP_TEST_LATE);
        success = 0;
    }

    TEST_TRUE(success);

	return output;
}

/* what the fetches of SensorFetchTestRun's sensor return, in the order the overlaps began */
struct sensor_TestFetch
{
    const struct ds_Dynamics *pipeline;
    ds_ShapeId  sensor;
    ds_BodyId   body[2];
    u64         body_external[2];
    u64         body_start[2];
    ds_ShapeId  shape[3];
    u64         shape_external[3];
    u64         shape_start[3];
};

/* an entry holds its pair's start time, the overlap time for ns_sim and its external id */
static u32 SensorFetchTestEntry(const struct ds_SensorData *entry, const u64 start, const u64 id, const u64 ns_sim)
{
    const u32 times = entry->ns_overlap_start == start && entry->ns_overlap == ns_sim - start;
    return times && entry->external_id == id;
}

/* both fetches at ns_sim return exactly f's bodies and shapes, in order, and use the arena for them only */
static u32 SensorFetchTestCompare(struct arena *mem, const struct sensor_TestFetch *f, const u64 ns_sim)
{
    ArenaPushRecord(mem);
    const u64 mem_left = mem->mem_left;
    const ds_Array(ds_SensorData) bodies = ds_SensorFetchBodyData(mem, f->pipeline, f->sensor, ns_sim);
    const u64 used = mem_left - mem->mem_left;
    const ds_Array(ds_SensorData) shapes = ds_SensorFetchShapeData(mem, f->pipeline, f->sensor, ns_sim);

    /* the two entries and at most an alignment gap */
    u32 ok = bodies.length == 2 && shapes.length == 3 && used <= 2*sizeof(struct ds_SensorData) + 16;
    for (u32 i = 0; ok && i < 2; ++i)
    {
        const struct ds_SensorData *entry = bodies.buf + i;
        ok = ds_BodyIdEqual(entry->body, f->body[i]);
        ok = ok && SensorFetchTestEntry(entry, f->body_start[i], f->body_external[i], ns_sim);
    }

    for (u32 i = 0; ok && i < 3; ++i)
    {
        const struct ds_SensorData *entry = shapes.buf + i;
        ok = ds_ShapeIdEqual(entry->shape, f->shape[i]);
        ok = ok && SensorFetchTestEntry(entry, f->shape_start[i], f->shape_external[i], ns_sim);
    }

    ArenaPopRecord(mem);
    return ok;
}

/* a body of the given motion at dynamics_test_origin[0] + position */
static ds_BodyId SensorFetchTestBody(struct ds_Dynamics *pipeline, const u32 motion, const v3 position, const u64 id)
{
    const struct ds_BodyPrefab prefab = { .motion = motion, .gravity_scale = 1.0f };
    const ds_TransformWorld t_world =
    {
        .rotation = QIdentity(),
        .position = V3F64Add(dynamics_test_origin[0], V3Promote(position)),
    };
    return ds_BodyAdd(pipeline, &prefab, &t_world, id);
}

/*
 * ds_SensorFetchBodyData and ds_SensorFetchShapeData. A static sensor box (half width 1); a static
 * detectable box inside it from the start; a kinematic body whose two detectable boxes, at x -0.6
 * and +0.6, enter one after the other (lane 1 of SensorPhaseTestRun). Every body and shape has its
 * own external id. At tick 110 all are in.
 * Checked: the entries are the pairs' visitors in the order the overlaps began, with their external
 * ids and the pairs' start times; ns_overlap for a time between two ticks and for the start of the
 * last pair (0 for it); a visitor removed after the phase is left out though its pairs are still
 * there; a removed shape's id, a shape that is no sensor and a sensor without pairs give an empty
 * array.
 */
static u32 SensorFetchTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape zone_src =
    {
        .type = C_SHAPE_CONVEX_HULL,
        .hull = DcelBox(&mem, V3(1.0f, 1.0f, 1.0f)),
    };
    const struct c_Shape box_src =
    {
        .type = C_SHAPE_CONVEX_HULL,
        .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)),
    };
    const u32 zone_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("fetch_zone"), &zone_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("fetch_box"), &box_src).index;
    const struct ds_ShapePrefab zone_prefab =
    {
        .cshape = zone_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
        .pool_flags = DS_SHAPE_SENSOR,
    };
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const ds_Transform t_identity = ds_TransformIdentity();
    const ds_Transform t_back = { .rotation = QIdentity(), .position = V3(-0.6f, 0.0f, 0.0f) };
    const ds_Transform t_front = { .rotation = QIdentity(), .position = V3(0.6f, 0.0f, 0.0f) };

    const ds_BodyId zone = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(0.0f, 1.0f, 0.0f), 900);
    const ds_ShapeId zone_shape = ds_ShapeAdd(&pipeline, &zone_prefab, &t_identity, zone, 0, 0, 0, 901);
    const ds_BodyId empty = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(0.0f, 1.0f, 40.0f), 910);
    const ds_ShapeId empty_shape = ds_ShapeAdd(&pipeline, &zone_prefab, &t_identity, empty, 0, 0, 0, 911);
    const ds_BodyId resident = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(0.0f, 1.0f, 0.0f), 1001);
    const ds_ShapeId resident_shape = ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, resident, 0, 0, 0, 2001);
    const ds_BodyId mover = SensorFetchTestBody(&pipeline, DS_MOTION_KINEMATIC, V3(-4.0f, 1.0f, 0.0f), 1002);
    const ds_ShapeId back_shape = ds_ShapeAdd(&pipeline, &box_prefab, &t_back, mover, 0, 0, 0, 2002);
    const ds_ShapeId front_shape = ds_ShapeAdd(&pipeline, &box_prefab, &t_front, mover, 0, 0, 0, 2003);
    ds_BodyVelocitySet(&pipeline, mover, V3(2.0f, 0.0f, 0.0f), V3Zero());

    while (pipeline.frames_completed < 110)
    {
        SnapshotTestTick(&pipeline);
    }

    /* the visitors in the order their overlaps began: resident, front box, back box */
    struct sensor_TestFetch f =
    {
        .pipeline = &pipeline,
        .sensor = zone_shape,
        .body = { resident, mover },
        .body_external = { 1001, 1002 },
        .shape = { resident_shape, front_shape, back_shape },
        .shape_external = { 2001, 2003, 2002 },
    };
    const u32 sensor = ds_SensorLookup(&pipeline, zone_shape).index;
    u32 pairs = 1;
    for (u32 i = 0; i < 2; ++i)
    {
        const struct ds_SensorPairKey key = ds_SensorPairKeyInit(sensor, f.body[i].val);
        const struct ds_SensorBodyPair *pair = ds_SensorBodyPairLookup(&pipeline, key).address;
        if (pair)
        {
            f.body_start[i] = pair->ns_overlap_start;
        }
        else
        {
            pairs = 0;
        }
    }

    for (u32 i = 0; i < 3; ++i)
    {
        const struct ds_SensorPairKey key = ds_SensorPairKeyInit(sensor, f.shape[i].val);
        const struct ds_SensorShapePair *pair = ds_SensorShapePairLookup(&pipeline, key).address;
        if (pair)
        {
            f.shape_start[i] = pair->ns_overlap_start;
        }
        else
        {
            pairs = 0;
        }
    }

    if (!pairs || f.shape_start[0] >= f.shape_start[1] || f.shape_start[1] >= f.shape_start[2])
    {
        fprintf(stdout, "    tick 110: a pair is missing, or the overlaps began in another order\n");
        success = 0;
    }

    /* between two ticks; the start of the last pair */
    const u64 ns_now = pipeline.frames_completed * pipeline.ns_tick;
    const u64 ns_sim[2] = { ns_now + pipeline.ns_tick / 2, f.shape_start[2] };
    for (u32 k = 0; success && k < 2; ++k)
    {
        if (!SensorFetchTestCompare(&mem, &f, ns_sim[k]))
        {
            fprintf(stdout, "    the fetches at time %llu ns differ from the pairs\n", (unsigned long long) ns_sim[k]);
            success = 0;
        }
    }

    /* the mover is removed after the phase: its pairs wait for the next one, the fetches leave it out */
    ds_BodyRemove(&mem, &pipeline, mover);
    const struct ds_Sensor *zone_sensor = ds_SensorLookup(&pipeline, zone_shape).address;
    const u32 pairs_kept = zone_sensor->body_pair_list.count == 2 && zone_sensor->shape_pair_list.count == 3;
    ArenaPushRecord(&mem);
    const ds_Array(ds_SensorData) bodies = ds_SensorFetchBodyData(&mem, &pipeline, zone_shape, ns_now);
    const ds_Array(ds_SensorData) shapes = ds_SensorFetchShapeData(&mem, &pipeline, zone_shape, ns_now);
    u32 resident_only = bodies.length == 1 && shapes.length == 1;
    if (resident_only)
    {
        resident_only = ds_BodyIdEqual(bodies.buf[0].body, resident) && bodies.buf[0].external_id == 1001;
        resident_only = resident_only && ds_ShapeIdEqual(shapes.buf[0].shape, resident_shape);
        resident_only = resident_only && shapes.buf[0].external_id == 2001;
    }

    if (!pairs_kept || !resident_only)
    {
        fprintf(stdout, "    after the removal: pairs kept %u, resident alone %u\n", pairs_kept, resident_only);
        success = 0;
    }

    /* a removed shape's id, a shape that is no sensor, a sensor without pairs */
    const ds_ShapeId no_entries[3] = { back_shape, resident_shape, empty_shape };
    u32 entry_count = 0;
    for (u32 i = 0; i < 3; ++i)
    {
        entry_count += ds_SensorFetchBodyData(&mem, &pipeline, no_entries[i], ns_now).length;
        entry_count += ds_SensorFetchShapeData(&mem, &pipeline, no_entries[i], ns_now).length;
    }

    if (entry_count != 0)
    {
        fprintf(stdout, "    %u entries fetched where none are expected\n", entry_count);
        success = 0;
    }
    ArenaPopRecord(&mem);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* the sensor fetch helpers (SensorFetchTestRun) */
static struct test_Output DynamicsSensorFetchTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorFetchTestRun());

	return output;
}

#define SENSOR_EVENT_TEST_MAX    64

/* a sensor event as the test records it */
struct sensor_TestEvent
{
    u32 type;
    u64 tick;
    u64 sensor;             /* the sensor shape's id */
    u64 visitor;            /* the visitor shape's or body's id */
    u64 sensor_external;
    u64 visitor_external;
};

/* the sensor events collected so far; a match looks at those from mark on */
struct sensor_TestLog
{
    struct sensor_TestEvent event[SENSOR_EVENT_TEST_MAX];
    u32 count;
    u32 mark;
};

/* the events expected of one sensor, in order */
struct sensor_TestExpect
{
    u64 sensor;
    u64 sensor_external;
    struct sensor_TestEvent event[8];
    u32 count;
};

/* move the pipeline's pending sensor events to the log, in order, and clear its event list */
static void SensorEventTestCollect(struct sensor_TestLog *log, struct ds_Dynamics *pipeline)
{
    const u32 type_first = PHYSICS_EVENT_SENSOR_SHAPE_BEGIN;
    const u32 type_last = PHYSICS_EVENT_SENSOR_BODY_END;
    const struct ds_PhysicsEvent *event = NULL;
    for (i32 i = pipeline->event_list.first; i != DLL_SENTINEL; i = event->node.next)
    {
        event = pipeline->event_pool.buf + i;
        const u32 type = (u32) event->type;
        if (type < type_first || type_last < type || log->count == SENSOR_EVENT_TEST_MAX)
        {
            continue;
        }

        log->event[log->count] = (struct sensor_TestEvent)
        {
            .type = type,
            .tick = event->ns / pipeline->ns_tick,
            .sensor = event->sensor_shape.val,
            .visitor = event->sensor_visitor_shape.val,
            .sensor_external = event->sensor_external,
            .visitor_external = event->sensor_visitor_external,
        };
        log->count += 1;
    }

    ds_PoolFlush(pipeline->event_pool);
    DLLFlush(pipeline->event_list);
}

/* one more expected event of x's sensor: the visitor's id and external id; tick 0 accepts any tick */
static void SensorEventTestExpect(struct sensor_TestExpect *x, const u32 type, const u64 tick, const u64 id, const u64 external)
{
    x->event[x->count] = (struct sensor_TestEvent)
    {
        .type = type,
        .tick = tick,
        .sensor = x->sensor,
        .visitor = id,
        .sensor_external = x->sensor_external,
        .visitor_external = external,
    };
    x->count += 1;
}

/* the log's events of x's sensor (found by its external id), from the mark on, are exactly the expected ones */
static u32 SensorEventTestMatch(const struct sensor_TestLog *log, const struct sensor_TestExpect *x)
{
    u32 matched = 0;
    for (u32 i = log->mark; i < log->count; ++i)
    {
        const struct sensor_TestEvent *event = log->event + i;
        if (event->sensor_external != x->sensor_external)
        {
            continue;
        }

        if (matched == x->count)
        {
            return 0;
        }

        const struct sensor_TestEvent *e = x->event + matched;
        const u32 ids = event->type == e->type && event->sensor == e->sensor && event->visitor == e->visitor;
        const u32 tick = e->tick == 0 || event->tick == e->tick;
        if (!ids || !tick || event->visitor_external != e->visitor_external)
        {
            return 0;
        }

        matched += 1;
    }

    return matched == x->count;
}

/* print the log's events of one sensor, from the mark on */
static void SensorEventTestPrint(const struct sensor_TestLog *log, const u64 sensor_external)
{
    for (u32 i = log->mark; i < log->count; ++i)
    {
        const struct sensor_TestEvent *event = log->event + i;
        if (event->sensor_external == sensor_external)
        {
            const unsigned long long tick = event->tick;
            const unsigned long long visitor = event->visitor_external;
            fprintf(stdout, "        type %u at tick %llu, visitor external id %llu\n", event->type, tick, visitor);
        }
    }
}

/* tick once and collect the tick's sensor events */
static void SensorEventTestTick(struct sensor_TestLog *log, struct ds_Dynamics *pipeline)
{
    ds_DynamicsConfigPush(pipeline);
    ds_DynamicsTick(DynamicsTestTickArena(), pipeline, NSEC_PER_SEC / 60);
    SensorEventTestCollect(log, pipeline);
}

/*
 * Sensor events. Static sensor boxes (half width 1), 10 m apart in z, each crossed along x by a kinematic
 * body with two detectable boxes, back and front (the lanes of SensorPhaseTestRun):
 *   lanes 0 to 3: no event flag, DS_SENSOR_EMIT_SHAPE_OVERLAP, DS_SENSOR_EMIT_BODY_OVERLAP, both; the
 *                 front box's overlap begins at tick 57 and ends at 148, the back one's at 93 and 184;
 *   lane 4:       both flags; the boxes swap within tick 150.
 * Checked per sensor: exactly the expected events, in order, with ids, external ids and ticks: none
 * without a flag; the body begin before its first shape begin and the last shape end before the body
 * end; in the swap tick the ends before the begins.
 * Then, at a sensor with both flags and a static box inside: the box's body is removed and another
 * takes its slots: no event at the removal; the next tick ends the old pairs with the old ids and a
 * null external id, then begins the new ones. The sensor is removed: its pairs end at once, with the
 * visitor's external id; a snapshot taken with those events pending restores them.
 */
static u32 SensorEventTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 32*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape zone_src =
    {
        .type = C_SHAPE_CONVEX_HULL,
        .hull = DcelBox(&mem, V3(1.0f, 1.0f, 1.0f)),
    };
    const struct c_Shape box_src =
    {
        .type = C_SHAPE_CONVEX_HULL,
        .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)),
    };
    const u32 zone_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("event_zone"), &zone_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("event_box"), &box_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    struct ds_ShapePrefab zone_prefab =
    {
        .cshape = zone_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const u32 both = DS_SENSOR_EMIT_SHAPE_OVERLAP | DS_SENSOR_EMIT_BODY_OVERLAP;
    const u32 lane_flags[5] = { 0, DS_SENSOR_EMIT_SHAPE_OVERLAP, DS_SENSOR_EMIT_BODY_OVERLAP, both, both };
    const ds_Transform t_identity = ds_TransformIdentity();
    const f32 pass_offset[2] = { -0.6f, 0.6f };
    const f32 swap_offset[2] = { -1.4833f, 1.5167f };

    /* external ids of lane k: sensor body 100 + k and shape 200 + k; mover 1000 + k, back 1100 + k, front 1200 + k */
    ds_ShapeId zone[5];
    ds_BodyId mover[5];
    ds_ShapeId box[5][2];
    for (u32 k = 0; k < 5; ++k)
    {
        const f32 z = 10.0f * (f32) k;
        zone_prefab.pool_flags = DS_SHAPE_SENSOR | lane_flags[k];
        const ds_BodyId zone_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(0.0f, 1.0f, z), 100 + k);
        zone[k] = ds_ShapeAdd(&pipeline, &zone_prefab, &t_identity, zone_body, 0, 0, 0, 200 + k);

        const f32 x = (k < 4) ? -4.0f : -5.0f;
        const f32 *offset = (k < 4) ? pass_offset : swap_offset;
        mover[k] = SensorFetchTestBody(&pipeline, DS_MOTION_KINEMATIC, V3(x, 1.0f, z), 1000 + k);
        for (u32 i = 0; i < 2; ++i)
        {
            const ds_Transform t_local = { .rotation = QIdentity(), .position = V3(offset[i], 0.0f, 0.0f) };
            box[k][i] = ds_ShapeAdd(&pipeline, &box_prefab, &t_local, mover[k], 0, 0, 0, 1100 + 100*i + k);
        }

        ds_BodyVelocitySet(&pipeline, mover[k], V3(2.0f, 0.0f, 0.0f), V3Zero());
    }

    struct sensor_TestLog *log = ArenaPushZero(&mem, sizeof(struct sensor_TestLog));
    while (pipeline.frames_completed < 250)
    {
        SensorEventTestTick(log, &pipeline);
    }

    const u32 bb = PHYSICS_EVENT_SENSOR_BODY_BEGIN;
    const u32 be = PHYSICS_EVENT_SENSOR_BODY_END;
    const u32 sb = PHYSICS_EVENT_SENSOR_SHAPE_BEGIN;
    const u32 se = PHYSICS_EVENT_SENSOR_SHAPE_END;
    for (u32 k = 0; k < 5; ++k)
    {
        struct sensor_TestExpect x = { .sensor = zone[k].val, .sensor_external = 200 + k };
        const u64 body = mover[k].val;
        const u64 back = box[k][0].val;
        const u64 front = box[k][1].val;
        if (k == 1)
        {
            SensorEventTestExpect(&x, sb, 57, front, 1200 + k);
            SensorEventTestExpect(&x, sb, 93, back, 1100 + k);
            SensorEventTestExpect(&x, se, 148, front, 1200 + k);
            SensorEventTestExpect(&x, se, 184, back, 1100 + k);
        }
        else if (k == 2)
        {
            SensorEventTestExpect(&x, bb, 57, body, 1000 + k);
            SensorEventTestExpect(&x, be, 184, body, 1000 + k);
        }
        else if (k == 3)
        {
            SensorEventTestExpect(&x, bb, 57, body, 1000 + k);
            SensorEventTestExpect(&x, sb, 57, front, 1200 + k);
            SensorEventTestExpect(&x, sb, 93, back, 1100 + k);
            SensorEventTestExpect(&x, se, 148, front, 1200 + k);
            SensorEventTestExpect(&x, se, 184, back, 1100 + k);
            SensorEventTestExpect(&x, be, 184, body, 1000 + k);
        }
        else if (k == 4)
        {
            SensorEventTestExpect(&x, bb, 0, body, 1000 + k);
            SensorEventTestExpect(&x, sb, 0, front, 1200 + k);
            SensorEventTestExpect(&x, se, 150, front, 1200 + k);
            SensorEventTestExpect(&x, be, 150, body, 1000 + k);
            SensorEventTestExpect(&x, bb, 150, body, 1000 + k);
            SensorEventTestExpect(&x, sb, 150, back, 1100 + k);
            SensorEventTestExpect(&x, se, 0, back, 1100 + k);
            SensorEventTestExpect(&x, be, 0, body, 1000 + k);
        }

        if (!SensorEventTestMatch(log, &x))
        {
            fprintf(stdout, "    lane %u: its sensor's events are not the %u expected ones\n", k, x.count);
            SensorEventTestPrint(log, x.sensor_external);
            success = 0;
        }
    }

    if (log->count != 20)
    {
        fprintf(stdout, "    %u sensor events over the lanes' run, 20 expected\n", log->count);
        success = 0;
    }

    /* a sensor with both flags (external ids 2000, 2001) and a static box in it (2100, 2101) */
    const v3 watch_position = V3(0.0f, 1.0f, 80.0f);
    zone_prefab.pool_flags = DS_SHAPE_SENSOR | both;
    const ds_BodyId watch_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, watch_position, 2000);
    const ds_ShapeId watch = ds_ShapeAdd(&pipeline, &zone_prefab, &t_identity, watch_body, 0, 0, 0, 2001);
    const ds_BodyId old_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, watch_position, 2100);
    const ds_ShapeId old_shape = ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, old_body, 0, 0, 0, 2101);
    log->mark = log->count;
    SensorEventTestTick(log, &pipeline);
    struct sensor_TestExpect entered = { .sensor = watch.val, .sensor_external = 2001 };
    SensorEventTestExpect(&entered, bb, 251, old_body.val, 2100);
    SensorEventTestExpect(&entered, sb, 251, old_shape.val, 2101);
    if (!SensorEventTestMatch(log, &entered))
    {
        fprintf(stdout, "    the box's begin events are not as expected\n");
        success = 0;
    }

    /* the box's body is removed and another (2200, 2201) takes its slots: nothing until the next phase */
    ds_BodyRemove(&mem, &pipeline, old_body);
    const ds_BodyId new_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, watch_position, 2200);
    const ds_ShapeId new_shape = ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, new_body, 0, 0, 0, 2201);
    log->mark = log->count;
    SensorEventTestCollect(log, &pipeline);
    const u32 body_slot_reused = ds_BodyIdIndex(new_body) == ds_BodyIdIndex(old_body);
    const u32 shape_slot_reused = ds_ShapeIdIndex(new_shape) == ds_ShapeIdIndex(old_shape);
    if (log->count != log->mark || !body_slot_reused || !shape_slot_reused)
    {
        fprintf(stdout, "    events at the removal, or the new box is not in the old slots\n");
        success = 0;
    }

    SensorEventTestTick(log, &pipeline);
    struct sensor_TestExpect replaced = { .sensor = watch.val, .sensor_external = 2001 };
    SensorEventTestExpect(&replaced, se, 252, old_shape.val, DS_EXTERNAL_ID_NULL);
    SensorEventTestExpect(&replaced, be, 252, old_body.val, DS_EXTERNAL_ID_NULL);
    SensorEventTestExpect(&replaced, bb, 252, new_body.val, 2200);
    SensorEventTestExpect(&replaced, sb, 252, new_shape.val, 2201);
    if (!SensorEventTestMatch(log, &replaced))
    {
        fprintf(stdout, "    the events after the box was replaced are not as expected\n");
        success = 0;
    }

    /* the sensor is removed: its pairs end at once; a snapshot taken now carries the pending events */
    ds_BodyRemove(&mem, &pipeline, watch_body);
    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    const u32 restored = ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external);
    struct sensor_TestExpect removed = { .sensor = watch.val, .sensor_external = 2001 };
    SensorEventTestExpect(&removed, se, 252, new_shape.val, 2201);
    SensorEventTestExpect(&removed, be, 252, new_body.val, 2200);
    log->mark = log->count;
    SensorEventTestCollect(log, &pipeline);
    u32 pending = SensorEventTestMatch(log, &removed);
    if (restored)
    {
        log->mark = log->count;
        SensorEventTestCollect(log, &copy);
        pending = pending && SensorEventTestMatch(log, &removed);
        ds_DynamicsDealloc(&copy);
    }

    if (!restored || !pending)
    {
        fprintf(stdout, "    the sensor's removal: restored %u, its end events in both %u\n", restored, pending);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* sensor events by the sensors' flags (SensorEventTestRun) */
static struct test_Output DynamicsSensorEventTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorEventTestRun());

	return output;
}

/* the boxes of SensorFilterTestRun's row in tree m that a query with filter must return: those whose category has no filter bit */
static u32 SensorFilterTestExpected(const u32 category[6], const u32 m, const u32 filter)
{
    u32 count = 0;
    for (u32 r = 0; r < 6; ++r)
    {
        if (r % 3 == m && !(category[r] & filter))
        {
            count += 1;
        }
    }

    return count;
}

/*
 * What a sensor finds is decided in the shape trees, which hold no sensor. A big static sensor box holds, well
 * apart from each other: a static, a kinematic and a dynamic box; the same three in category
 * DS_CATEGORY_SENSOR_UNDETECTABLE; and a small static sensor. Checked: both sensors are leaves of the static
 * sensor tree with the search's filter, each shape tree holds its boxes only, and the big sensor's leaf box is
 * its shape's world box and the speculative distance; a query of each shape tree over that box
 * returns every box there whose category has no filter bit, and only those, for no filter and the sensors'
 * filter DS_CATEGORY_SENSOR_UNDETECTABLE; a ray along the row hits, for those two filters, the first
 * undetectable box and the first box without the flag; after a tick the big sensor's pairs are the three
 * boxes without the flag, and the small sensor has none.
 */
static u32 SensorFilterTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape zone_src =
    {
        .type = C_SHAPE_CONVEX_HULL,
        .hull = DcelBox(&mem, V3(5.0f, 1.0f, 1.0f)),
    };
    const struct c_Shape box_src =
    {
        .type = C_SHAPE_CONVEX_HULL,
        .hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f)),
    };
    const u32 zone_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("filter_zone"), &zone_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("filter_box"), &box_src).index;
    struct ds_ShapePrefab prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const ds_Transform t_identity = ds_TransformIdentity();

    /* x -3, -2, -1: a static, a kinematic and a dynamic box; x 1, 2, 3: the same, undetectable */
    const u32 motion[3] = { DS_MOTION_STATIC, DS_MOTION_KINEMATIC, DS_MOTION_DYNAMIC };
    ds_ShapeId row[6];
    u32 category[6];
    for (u32 i = 0; i < 6; ++i)
    {
        const f32 x = (i < 3) ? -3.0f + (f32) i : (f32) i - 2.0f;
        const ds_BodyId body = SensorFetchTestBody(&pipeline, motion[i % 3], V3(x, 1.0f, 0.0f), 10 + i);
        category[i] = (i < 3) ? 0 : DS_CATEGORY_SENSOR_UNDETECTABLE;
        row[i] = ds_ShapeAdd(&pipeline, &prefab, &t_identity, body, category[i], 0, 0, 20 + i);
    }

    /* the small sensor at x 4, then the big one around everything */
    prefab.pool_flags = DS_SHAPE_SENSOR;
    const ds_BodyId small_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(4.0f, 1.0f, 0.0f), 30);
    const ds_ShapeId small_id = ds_ShapeAdd(&pipeline, &prefab, &t_identity, small_body, 0, 0, 0, 31);
    prefab.cshape = zone_cshape;
    const ds_BodyId big_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(0.0f, 1.0f, 0.0f), 40);
    const ds_ShapeId big = ds_ShapeAdd(&pipeline, &prefab, &t_identity, big_body, 0, 0, 0, 41);

    const struct ds_Shape *small_shape = ds_ShapeLookup(&pipeline, small_id).address;
    const struct ds_Shape *big_shape = ds_ShapeLookup(&pipeline, big).address;
    /* both sensors are leaves of the static sensor tree, with the search's filter */
    const struct BVH *sensor_bvh = &pipeline.static_sensor_bvh;
    const struct ds_Shape *sensor_shape[2] = { small_shape, big_shape };
    for (u32 s = 0; s < 2; ++s)
    {
        const struct BVHLeaf *leaf = sensor_bvh->leaf.buf + sensor_shape[s]->proxy;
        const u32 ok = sensor_shape[s]->proxy < sensor_bvh->leaf.count_max
            && ds_PoolSlotAllocated(leaf)
            && leaf->shape == ds_ShapeIdIndex(sensor_shape[s]->id)
            && leaf->category == 0
            && leaf->filter == DS_CATEGORY_SENSOR_UNDETECTABLE
            && leaf->group == 0;
        if (!ok)
        {
            fprintf(stdout, "    sensor %u: not its leaf in the static sensor tree\n", s);
            success = 0;
        }
    }

    if (sensor_bvh->leaf.count != 2 || pipeline.moving_sensor_bvh.leaf.count != 0)
    {
        fprintf(stdout, "    sensor trees: %u static leaves (2 expected), %u moving (0)\n", sensor_bvh->leaf.count, pipeline.moving_sensor_bvh.leaf.count);
        success = 0;
    }

    for (u32 m = 0; m < 3; ++m)
    {
        if (pipeline.bvh[motion[m]].leaf.count != SensorFilterTestExpected(category, m, 0))
        {
            fprintf(stdout, "    tree %u: %u leaves, not its boxes\n", motion[m], pipeline.bvh[motion[m]].leaf.count);
            success = 0;
        }
    }

    /* a static leaf: the world box and the speculative distance */
    const struct aabb box = sensor_bvh->leaf.buf[big_shape->proxy].bbox;
    const struct aabb big_world = ds_ShapeWorldBbox(&pipeline, big_shape);
    struct aabb big_limit = big_world;
    big_limit.min = V3AddConstant(big_limit.min, -pipeline.config.solver.speculative_distance);
    big_limit.max = V3AddConstant(big_limit.max, pipeline.config.solver.speculative_distance);
    if (!AabbContains(&box, &big_world) || !AabbContains(&big_limit, &box))
    {
        fprintf(stdout, "    the big sensor's leaf is not its shape's world box and the speculative distance\n");
        success = 0;
    }

    const u32 filter[2] = { 0, DS_CATEGORY_SENSOR_UNDETECTABLE };
    for (u32 m = 0; m < 3; ++m)
    {
        for (u32 f = 0; f < 2; ++f)
        {
            ArenaPushRecord(&mem);
            const ds_Array(u32) hits = BVHQuery(&mem, pipeline.bvh + motion[m], &box, 0, filter[f], 0);
            u32 ok = hits.length == SensorFilterTestExpected(category, m, filter[f]);
            for (u32 h = 0; ok && h < hits.length; ++h)
            {
                u32 r = 0;
                while (r < 6 && ds_ShapeIdIndex(row[r]) != hits.buf[h])
                {
                    r += 1;
                }

                ok = r < 6 && r % 3 == m && !(category[r] & filter[f]);
            }

            if (!ok)
            {
                fprintf(stdout, "    tree %u, filter %08x: wrong hits\n", motion[m], filter[f]);
                success = 0;
            }
            ArenaPopRecord(&mem);
        }
    }

    /* a ray from x 10 along -x through the row, past both sensors: the box at 3, the box at -1 */
    const struct rayWorld ray =
    {
        .origin = V3F64Add(dynamics_test_origin[0], V3Promote(V3(10.0f, 1.0f, 0.0f))),
        .dir = V3(-1.0f, 0.0f, 0.0f),
    };
    const ds_ShapeId ray_shape[2] = { row[5], row[2] };
    const f32 ray_t[2] = { 6.75f, 10.75f };
    for (u32 f = 0; f < 2; ++f)
    {
        const u32f32 hit = ds_DynamicsRayCastParameter(&pipeline, &ray, filter[f]);
        if (hit.u != ds_ShapeIdIndex(ray_shape[f]) || F32Abs(hit.f - ray_t[f]) > 0.001f)
        {
            fprintf(stdout, "    ray, filter %08x: shape %u at %f, not at %f\n", filter[f], hit.u, hit.f, ray_t[f]);
            success = 0;
        }
    }

    SnapshotTestTick(&pipeline);
    const u32 big_sensor = ds_SensorLookup(&pipeline, big).index;
    const struct ds_Sensor *small_sensor = ds_SensorLookup(&pipeline, small_id).address;
    u32 pairs = pipeline.sensor_shape_pair_pool.count == 3 && small_sensor->shape_pair_list.count == 0;
    for (u32 i = 0; pairs && i < 3; ++i)
    {
        const struct ds_SensorPairKey key = ds_SensorPairKeyInit(big_sensor, row[i].val);
        pairs = ds_SensorShapePairLookup(&pipeline, key).address != NULL;
    }

    if (!pairs)
    {
        const u32 count = pipeline.sensor_shape_pair_pool.count;
        fprintf(stdout, "    %u shape pairs after a tick; the big sensor's three and no other expected\n", count);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* the trees filter what a sensor finds (SensorFilterTestRun) */
static struct test_Output DynamicsSensorFilterTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorFilterTestRun());

	return output;
}

/* the sensor's leaf in its sensor tree (static or moving) names it and its body */
static u32 SensorTreeTestLeafCheck(const struct ds_Dynamics *pipeline, const ds_ShapeId id)
{
    const struct ds_Shape *shape = ds_ShapeLookup(pipeline, id).address;
    const struct BVH *bvh = ds_ShapeStaticCheck(shape) ? &pipeline->static_sensor_bvh : &pipeline->moving_sensor_bvh;
    return shape->proxy < bvh->leaf.count_max
        && ds_PoolSlotAllocated(bvh->leaf.buf + shape->proxy)
        && bvh->leaf.buf[shape->proxy].shape == ds_ShapeIdIndex(id)
        && bvh->leaf.buf[shape->proxy].body == shape->body;
}

static struct aabb SensorTreeTestLeafBox(const struct ds_Dynamics *pipeline, const ds_ShapeId id)
{
    const struct ds_Shape *shape = ds_ShapeLookup(pipeline, id).address;
    return pipeline->moving_sensor_bvh.leaf.buf[shape->proxy].bbox;
}

/*
 * The sensor trees. A static sensor box; a kinematic body carrying a sensor box, moving along +x at 6 m/s; a
 * dynamic body of a box and a sensor box above it, falling freely. Checked: each sensor is a leaf of its tree
 * (the static one in static_sensor_bvh, the others in moving_sensor_bvh) naming it and its body; the adds set
 * both trees' flags and the first tick clears the static one; on each of 60 ticks the moving sensors' leaves
 * hold their shape's box and are no larger than it and twice its padding, and moving_sensor_bvh_dirty is set
 * exactly when a moving sensor's leaf was re-inserted (on some tick); a snapshot keeps both trees' leaf boxes
 * and flags; a removal takes the leaf out and sets its tree's flag, and the next tick clears it.
 */
static u32 SensorTreeTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("tree_box"), &box_src).index;
    const struct ds_ShapePrefab solid =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab zone =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
        .pool_flags = DS_SHAPE_SENSOR,
    };
    const ds_Transform t_identity = ds_TransformIdentity();
    const ds_Transform t_above = { .rotation = QIdentity(), .position = V3(0.0f, 2.0f, 0.0f) };

    /* [0] static, [1] kinematic, [2] dynamic */
    ds_BodyId body[3];
    ds_ShapeId sensor[3];
    body[0] = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(-10.0f, 1.0f, 0.0f), 10);
    sensor[0] = ds_ShapeAdd(&pipeline, &zone, &t_identity, body[0], 0, 0, 0, 11);
    body[1] = SensorFetchTestBody(&pipeline, DS_MOTION_KINEMATIC, V3(0.0f, 1.0f, 0.0f), 20);
    sensor[1] = ds_ShapeAdd(&pipeline, &zone, &t_identity, body[1], 0, 0, 0, 21);
    body[2] = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(10.0f, 1.0f, 0.0f), 30);
    ds_ShapeAdd(&pipeline, &solid, &t_identity, body[2], 0, 0, 0, 31);
    sensor[2] = ds_ShapeAdd(&pipeline, &zone, &t_above, body[2], 0, 0, 0, 32);
    ds_BodyVelocitySet(&pipeline, body[1], V3(6.0f, 0.0f, 0.0f), V3Zero());

    if (pipeline.static_sensor_bvh.leaf.count != 1 || pipeline.moving_sensor_bvh.leaf.count != 2 || !pipeline.static_sensor_bvh_dirty || !pipeline.moving_sensor_bvh_dirty)
    {
        fprintf(stdout, "    after the adds: %u static and %u moving leaves (1, 2 expected), flags %u %u (1 1 expected)\n", pipeline.static_sensor_bvh.leaf.count, pipeline.moving_sensor_bvh.leaf.count, pipeline.static_sensor_bvh_dirty, pipeline.moving_sensor_bvh_dirty);
        success = 0;
    }

    for (u32 s = 0; s < 3; ++s)
    {
        if (!SensorTreeTestLeafCheck(&pipeline, sensor[s]))
        {
            fprintf(stdout, "    sensor %u: not its leaf in its sensor tree\n", s);
            success = 0;
        }
    }

    u32 reinsert_ticks = 0;
    for (u32 t = 0; t < 60; ++t)
    {
        const struct aabb before[2] = { SensorTreeTestLeafBox(&pipeline, sensor[1]), SensorTreeTestLeafBox(&pipeline, sensor[2]) };
        SnapshotTestTick(&pipeline);

        u32 reinserted = 0;
        for (u32 s = 1; s < 3; ++s)
        {
            const struct ds_Shape *shape = ds_ShapeLookup(&pipeline, sensor[s]).address;
            const struct aabb leaf = SensorTreeTestLeafBox(&pipeline, sensor[s]);
            const struct aabb world = ds_ShapeWorldBbox(&pipeline, shape);
            const f32 padding = 2.0f*(pipeline.config.solver.speculative_distance + shape->margin);
            struct aabb limit = world;
            limit.min = V3AddConstant(limit.min, -padding);
            limit.max = V3AddConstant(limit.max, padding);
            if (!AabbContains(&leaf, &world) || !AabbContains(&limit, &leaf) || !SensorTreeTestLeafCheck(&pipeline, sensor[s]))
            {
                fprintf(stdout, "    tick %u, sensor %u: its leaf does not hold its box, is too large or is not its own\n", t, s);
                success = 0;
            }

            if (!AabbContains(&leaf, before + s - 1) || !AabbContains(before + s - 1, &leaf))
            {
                reinserted = 1;
            }
        }

        reinsert_ticks += reinserted;
        if (pipeline.static_sensor_bvh_dirty || pipeline.moving_sensor_bvh_dirty != reinserted)
        {
            fprintf(stdout, "    tick %u: flags %u %u, a moving leaf re-inserted %u\n", t, pipeline.static_sensor_bvh_dirty, pipeline.moving_sensor_bvh_dirty, reinserted);
            success = 0;
        }
    }

    if (reinsert_ticks == 0)
    {
        fprintf(stdout, "    no moving sensor's leaf was re-inserted in 60 ticks\n");
        success = 0;
    }

    /* the snapshot keeps both trees and their flags */
    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);
    const u64 written = snap.bit_index;
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    if (written != 8*size || !ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external))
    {
        fprintf(stdout, "    the snapshot wrote %llu of %llu bits or did not restore\n", (unsigned long long) written, (unsigned long long) (8*size));
        success = 0;
    }
    else
    {
        ds_DynamicsValidate(&copy);
        u32 same = copy.static_sensor_bvh.leaf.count == 1
            && copy.moving_sensor_bvh.leaf.count == 2
            && copy.static_sensor_bvh_dirty == pipeline.static_sensor_bvh_dirty
            && copy.moving_sensor_bvh_dirty == pipeline.moving_sensor_bvh_dirty;
        for (u32 s = 0; same && s < 3; ++s)
        {
            const struct ds_Shape *shape = ds_ShapeLookup(&pipeline, sensor[s]).address;
            const struct BVH *bvh = (s == 0) ? &pipeline.static_sensor_bvh : &pipeline.moving_sensor_bvh;
            const struct BVH *bvh_copy = (s == 0) ? &copy.static_sensor_bvh : &copy.moving_sensor_bvh;
            const struct aabb *box = &bvh->leaf.buf[shape->proxy].bbox;
            const struct aabb *box_copy = &bvh_copy->leaf.buf[shape->proxy].bbox;
            same = SensorTreeTestLeafCheck(&copy, sensor[s]) && AabbContains(box, box_copy) && AabbContains(box_copy, box);
        }

        if (!same)
        {
            fprintf(stdout, "    the restored copy's sensor trees differ from the original's\n");
            success = 0;
        }

        ds_DynamicsDealloc(&copy);
    }

    /* the removals take the leaves out, the next tick rebuilds both trees */
    ArenaPushRecord(&mem);
    ds_BodyRemove(&mem, &pipeline, body[0]);
    ds_BodyRemove(&mem, &pipeline, body[1]);
    ArenaPopRecord(&mem);
    if (pipeline.static_sensor_bvh.leaf.count != 0 || pipeline.moving_sensor_bvh.leaf.count != 1 || !pipeline.static_sensor_bvh_dirty || !pipeline.moving_sensor_bvh_dirty)
    {
        fprintf(stdout, "    after the removals: %u static and %u moving leaves (0, 1 expected), flags %u %u (1 1 expected)\n", pipeline.static_sensor_bvh.leaf.count, pipeline.moving_sensor_bvh.leaf.count, pipeline.static_sensor_bvh_dirty, pipeline.moving_sensor_bvh_dirty);
        success = 0;
    }

    const struct aabb before = SensorTreeTestLeafBox(&pipeline, sensor[2]);
    SnapshotTestTick(&pipeline);
    const struct aabb after = SensorTreeTestLeafBox(&pipeline, sensor[2]);
    const u32 reinserted = !AabbContains(&after, &before) || !AabbContains(&before, &after);
    if (pipeline.static_sensor_bvh_dirty || pipeline.moving_sensor_bvh_dirty != reinserted || !SensorTreeTestLeafCheck(&pipeline, sensor[2]))
    {
        fprintf(stdout, "    the tick after the removals: flags %u %u (0 %u expected), or the dynamic body's sensor lost its leaf\n", pipeline.static_sensor_bvh_dirty, pipeline.moving_sensor_bvh_dirty, reinserted);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* static_sensor_bvh and moving_sensor_bvh (SensorTreeTestRun) */
static struct test_Output DynamicsSensorTreeTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorTreeTestRun());

	return output;
}

/********************************** sensor examples **********************************/

#define SENSOR_ELEVATOR_TEST_HEIGHT     4.0f    /* b above a, m */
#define SENSOR_ELEVATOR_TEST_SPEED      1.0f    /* m/s */
#define SENSOR_ELEVATOR_TEST_TICKS      600     /* the most a step of the test waits */

/* the elevator: where it is parked or heading (a: 0, b: 1) and how often it has left */
struct sensor_TestElevator
{
    ds_BodyId   platform;
    u64         sensor_external;
    u32         at_b;
    u32         moving;
    u32         trips;
};

/*
 * The elevator's logic, after every tick. Parked: a body begin event of its sensor among the tick's
 * events (the log's events from its mark on) sends it to the other end. Moving: it stops once there.
 */
static void SensorElevatorTestUpdate(struct sensor_TestElevator *e, struct ds_Dynamics *pipeline, const struct sensor_TestLog *log)
{
    const f64 y = DynamicsTestPose(pipeline, e->platform).position.y - dynamics_test_origin[0].y;
    const f32 height = (f32) y;
    if (e->moving)
    {
        const u32 arrived_b = e->at_b && height >= SENSOR_ELEVATOR_TEST_HEIGHT;
        const u32 arrived_a = !e->at_b && height <= 0.0f;
        if (arrived_a || arrived_b)
        {
            ds_BodyVelocitySet(pipeline, e->platform, V3Zero(), V3Zero());
            e->moving = 0;
        }

        return;
    }

    for (u32 i = log->mark; i < log->count; ++i)
    {
        const struct sensor_TestEvent *event = log->event + i;
        if (event->type == PHYSICS_EVENT_SENSOR_BODY_BEGIN && event->sensor_external == e->sensor_external)
        {
            e->at_b = !e->at_b;
            e->moving = 1;
            e->trips += 1;
            const f32 speed = (e->at_b) ? SENSOR_ELEVATOR_TEST_SPEED : -SENSOR_ELEVATOR_TEST_SPEED;
            ds_BodyVelocitySet(pipeline, e->platform, V3(0.0f, speed, 0.0f), V3Zero());
            break;
        }
    }
}

/* tick with the elevator's logic until it has made trips trips and is parked, or the tick budget is spent */
static void SensorElevatorTestRunTo(struct sensor_TestElevator *e, struct sensor_TestLog *log, struct ds_Dynamics *pipeline, const u32 trips)
{
    for (u32 t = 0; t < SENSOR_ELEVATOR_TEST_TICKS && (e->trips < trips || e->moving); ++t)
    {
        log->mark = log->count;
        SensorEventTestTick(log, pipeline);
        SensorElevatorTestUpdate(e, pipeline, log);
    }
}

/*
 * The elevator example. A kinematic platform (a deck 2 m wide) carries a sensor box on its own body,
 * over the deck, with DS_SENSOR_EMIT_BODY_OVERLAP. Its logic (SensorElevatorTestUpdate) runs after
 * every tick: a body arriving while it is parked sends it to the other end, 4 m up or down.
 *   1. a dynamic box is put on the deck at a: the elevator carries it to b and parks;
 *   2. the box is removed: a body end event with a null external id, and the elevator stays;
 *   3. a second box is put on the deck at b: the elevator carries it to a and parks.
 * Checked: the trips, where the platform parks, that each rider is still on the deck after its ride,
 * the sensor's events (begin, end, begin) and nothing else, the rider's entry in the fetched data
 * with the ride's time, that the sensor shape never has a contact, and that after the round trip
 * both of the platform's proxies (the deck's, the sensor's) hold their shape's box and are no larger than it
 * and twice its padding.
 */
static u32 SensorElevatorTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const v3 deck_hw = V3(1.0f, 0.1f, 1.0f);
    const v3 zone_hw = V3(0.9f, 0.4f, 0.9f);
    const v3 rider_hw = V3(0.25f, 0.25f, 0.25f);
    const struct c_Shape deck_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, deck_hw) };
    const struct c_Shape zone_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, zone_hw) };
    const struct c_Shape rider_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, rider_hw) };
    const u32 deck_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("elevator_deck"), &deck_src).index;
    const u32 zone_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("elevator_zone"), &zone_src).index;
    const u32 rider_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("elevator_rider"), &rider_src).index;
    const struct ds_ShapePrefab deck_prefab =
    {
        .cshape = deck_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    struct ds_ShapePrefab zone_prefab = deck_prefab;
    zone_prefab.cshape = zone_cshape;
    zone_prefab.pool_flags = DS_SHAPE_SENSOR | DS_SENSOR_EMIT_BODY_OVERLAP;
    struct ds_ShapePrefab rider_prefab = deck_prefab;
    rider_prefab.cshape = rider_cshape;
    const ds_Transform t_identity = ds_TransformIdentity();
    const ds_Transform t_zone = { .rotation = QIdentity(), .position = V3(0.0f, 0.5f, 0.0f) };

    /* the deck's top is 0.1 above the platform's origin, a rider at rest 0.35 above it */
    struct sensor_TestElevator elevator = { .sensor_external = 102 };
    elevator.platform = SensorFetchTestBody(&pipeline, DS_MOTION_KINEMATIC, V3Zero(), 100);
    ds_ShapeAdd(&pipeline, &deck_prefab, &t_identity, elevator.platform, 0, 0, 0, 101);
    const ds_ShapeId zone = ds_ShapeAdd(&pipeline, &zone_prefab, &t_zone, elevator.platform, 0, 0, 0, 102);
    struct sensor_TestLog *log = ArenaPushZero(&mem, sizeof(struct sensor_TestLog));

    /* 1. the first rider: carried from a to b */
    const ds_BodyId rider1 = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(0.0f, 0.45f, 0.0f), 500);
    ds_ShapeAdd(&pipeline, &rider_prefab, &t_identity, rider1, 0, 0, 0, 501);
    SensorElevatorTestRunTo(&elevator, log, &pipeline, 1);
    const f32 step = SENSOR_ELEVATOR_TEST_SPEED / 60.0f;
    const f32 b = SENSOR_ELEVATOR_TEST_HEIGHT;
    const f64 y0 = dynamics_test_origin[0].y;
    f32 height = (f32) (DynamicsTestPose(&pipeline, elevator.platform).position.y - y0);
    f32 above_deck = (f32) (DynamicsTestPose(&pipeline, rider1).position.y - y0) - height;
    const u32 parked_b = elevator.trips == 1 && !elevator.moving && elevator.at_b;
    if (!parked_b || height < b || height > b + 1.5f*step || F32Abs(above_deck - 0.35f) > 0.05f)
    {
        fprintf(stdout, "    ride 1: parked at b %u, platform at %f, ", parked_b, height);
        fprintf(stdout, "rider %f above it\n", above_deck);
        success = 0;
    }

    /* the rider's entry: there since its begin event */
    const u64 ns_now = pipeline.frames_completed * pipeline.ns_tick;
    ArenaPushRecord(&mem);
    const ds_Array(ds_SensorData) riders = ds_SensorFetchBodyData(&mem, &pipeline, zone, ns_now);
    u32 entry = riders.length == 1 && log->count == 1;
    if (entry)
    {
        const struct ds_SensorData *rider = riders.buf;
        const u64 ns_begin = log->event[0].tick * pipeline.ns_tick;
        const u32 ids = rider->body.val == rider1.val && rider->external_id == 500;
        entry = ids && rider->ns_overlap_start == ns_begin && rider->ns_overlap == ns_now - ns_begin;
    }

    if (!entry)
    {
        fprintf(stdout, "    ride 1: %u riders, %u events, or a wrong entry\n", riders.length, log->count);
        success = 0;
    }
    ArenaPopRecord(&mem);

    /* 2. the rider is removed: its end event, and the elevator stays where it is */
    ds_BodyRemove(&mem, &pipeline, rider1);
    for (u32 t = 0; t < 5; ++t)
    {
        log->mark = log->count;
        SensorEventTestTick(log, &pipeline);
        SensorElevatorTestUpdate(&elevator, &pipeline, log);
    }

    if (elevator.trips != 1 || elevator.moving)
    {
        fprintf(stdout, "    the elevator left after its rider was removed\n");
        success = 0;
    }

    /* 3. the second rider, put on the deck at b: carried to a */
    height = (f32) (DynamicsTestPose(&pipeline, elevator.platform).position.y - y0);
    const v3 rider2_position = V3(0.0f, height + 0.45f, 0.0f);
    const ds_BodyId rider2 = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, rider2_position, 600);
    ds_ShapeAdd(&pipeline, &rider_prefab, &t_identity, rider2, 0, 0, 0, 601);
    SensorElevatorTestRunTo(&elevator, log, &pipeline, 2);
    height = (f32) (DynamicsTestPose(&pipeline, elevator.platform).position.y - y0);
    above_deck = (f32) (DynamicsTestPose(&pipeline, rider2).position.y - y0) - height;
    const u32 parked_a = elevator.trips == 2 && !elevator.moving && !elevator.at_b;
    if (!parked_a || height > 0.0f || height < -1.5f*step || F32Abs(above_deck - 0.35f) > 0.05f)
    {
        fprintf(stdout, "    ride 2: parked at a %u, platform at %f, ", parked_a, height);
        fprintf(stdout, "rider %f above it\n", above_deck);
        success = 0;
    }

    /*
     * after the round trip the deck's proxy (kinematic tree) and the zone's (moving sensor tree) hold their
     * shape's box and are no larger than it and twice its padding
     */
    const struct ds_Body *platform = ds_BodyLookup(&pipeline, elevator.platform).address;
    const struct ds_Shape *part = NULL;
    for (i32 si = platform->shape_list.first; si != DLL_SENTINEL; si = part->body_shape.next)
    {
        part = pipeline.shape_pool.buf + si;
        const struct BVH *part_bvh = ds_ShapeSensorCheck(part) ? &pipeline.moving_sensor_bvh : &pipeline.bvh[DS_MOTION_KINEMATIC];
        const f32 padding = 2.0f*(pipeline.config.solver.speculative_distance + part->margin);
        const struct aabb world = ds_ShapeWorldBbox(&pipeline, part);
        struct aabb limit = world;
        limit.min = V3AddConstant(limit.min, -padding);
        limit.max = V3AddConstant(limit.max, padding);
        const struct aabb *proxy = &part_bvh->leaf.buf[part->proxy].bbox;
        if (!AabbContains(proxy, &world))
        {
            fprintf(stdout, "    a proxy of the platform does not hold its shape's box\n");
            success = 0;
        }

        if (!AabbContains(&limit, proxy))
        {
            const f32 tall = proxy->max.y - proxy->min.y;
            const f32 tall_limit = limit.max.y - limit.min.y;
            fprintf(stdout, "    a proxy of the platform is %f tall, its limit %f\n", tall, tall_limit);
            success = 0;
        }
    }

    /* the sensor's events over the whole run, and no contact on the sensor shape */
    struct sensor_TestExpect x = { .sensor = zone.val, .sensor_external = 102 };
    SensorEventTestExpect(&x, PHYSICS_EVENT_SENSOR_BODY_BEGIN, 0, rider1.val, 500);
    SensorEventTestExpect(&x, PHYSICS_EVENT_SENSOR_BODY_END, 0, rider1.val, DS_EXTERNAL_ID_NULL);
    SensorEventTestExpect(&x, PHYSICS_EVENT_SENSOR_BODY_BEGIN, 0, rider2.val, 600);
    log->mark = 0;
    const struct ds_Shape *zone_shape = ds_ShapeLookup(&pipeline, zone).address;
    if (!SensorEventTestMatch(log, &x) || log->count != 3 || zone_shape->contact_list.count != 0)
    {
        fprintf(stdout, "    %u sensor events, not begin, end, begin; or a contact\n", log->count);
        SensorEventTestPrint(log, 102);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* the elevator example: a sensor's events drive a kinematic platform (SensorElevatorTestRun) */
static struct test_Output DynamicsSensorElevatorTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorElevatorTestRun());

	return output;
}

#define SENSOR_CRATE_TEST_BOXES     6

/* the bodies the crate's sensor holds now: the fetched count, 0 if an entry is not one of the test's boxes */
static u32 SensorCrateTestCount(struct arena *mem, const struct ds_Dynamics *pipeline, const ds_ShapeId sensor)
{
    ArenaPushRecord(mem);
    const u64 ns_now = pipeline->frames_completed * pipeline->ns_tick;
    const ds_Array(ds_SensorData) bodies = ds_SensorFetchBodyData(mem, pipeline, sensor, ns_now);
    const ds_Array(ds_SensorData) shapes = ds_SensorFetchShapeData(mem, pipeline, sensor, ns_now);
    u32 count = bodies.length;
    if (shapes.length != bodies.length)
    {
        count = 0;
    }

    for (u32 i = 0; i < bodies.length; ++i)
    {
        const u64 id = bodies.buf[i].external_id;
        if (id < 200 || id >= 200 + SENSOR_CRATE_TEST_BOXES)
        {
            count = 0;
        }
    }

    ArenaPopRecord(mem);
    return count;
}

/*
 * The counting crate example. One static body is a crate with an open lid (a floor and four walls)
 * and a sensor box filling its inside, without event flags: it is read with the fetch helpers only.
 * Six dynamic boxes are dropped in, one every 30 ticks, then an undetectable box on top of the first.
 * Checked: the count after each drop is the number of boxes dropped; the undetectable box and the
 * crate's own shapes do not count; the count holds once every box sleeps; two boxes removed lower it
 * by two after the next tick; the sensor produced no event.
 */
static u32 SensorCrateTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const v3 floor_hw = V3(1.2f, 0.1f, 1.2f);
    const v3 wall_x_hw = V3(0.1f, 0.6f, 1.2f);
    const v3 wall_z_hw = V3(1.2f, 0.6f, 0.1f);
    const v3 zone_hw = V3(1.0f, 0.5f, 1.0f);
    const v3 box_hw = V3(0.2f, 0.2f, 0.2f);
    const struct c_Shape floor_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, floor_hw) };
    const struct c_Shape wall_x_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, wall_x_hw) };
    const struct c_Shape wall_z_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, wall_z_hw) };
    const struct c_Shape zone_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, zone_hw) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, box_hw) };
    const u32 floor_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("crate_floor"), &floor_src).index;
    const u32 wall_x_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("crate_wall_x"), &wall_x_src).index;
    const u32 wall_z_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("crate_wall_z"), &wall_z_src).index;
    const u32 zone_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("crate_zone"), &zone_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("crate_box"), &box_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    struct ds_ShapePrefab zone_prefab = box_prefab;
    zone_prefab.cshape = zone_cshape;
    zone_prefab.pool_flags = DS_SHAPE_SENSOR;
    const ds_Transform t_identity = ds_TransformIdentity();

    /* the crate: its inside is 2 x 1 x 2 m, from the floor's top at y 0 up to the walls' rim */
    const u32 wall_cshape[5] = { floor_cshape, wall_x_cshape, wall_x_cshape, wall_z_cshape, wall_z_cshape };
    const v3 wall_position[5] =
    {
        V3(0.0f, -0.1f, 0.0f),
        V3(-1.1f, 0.5f, 0.0f),
        V3(1.1f, 0.5f, 0.0f),
        V3(0.0f, 0.5f, -1.1f),
        V3(0.0f, 0.5f, 1.1f),
    };
    const ds_BodyId crate = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3Zero(), 100);
    for (u32 i = 0; i < 5; ++i)
    {
        struct ds_ShapePrefab wall_prefab = box_prefab;
        wall_prefab.cshape = wall_cshape[i];
        const ds_Transform t_wall = { .rotation = QIdentity(), .position = wall_position[i] };
        ds_ShapeAdd(&pipeline, &wall_prefab, &t_wall, crate, 0, 0, 0, 101 + i);
    }

    const ds_Transform t_zone = { .rotation = QIdentity(), .position = V3(0.0f, 0.5f, 0.0f) };
    const ds_ShapeId zone = ds_ShapeAdd(&pipeline, &zone_prefab, &t_zone, crate, 0, 0, 0, 110);
    struct sensor_TestLog *log = ArenaPushZero(&mem, sizeof(struct sensor_TestLog));

    /* box i (external ids 200 + i, 300 + i) is dropped over its place in a 3 x 2 grid */
    ds_BodyId box[SENSOR_CRATE_TEST_BOXES];
    for (u32 i = 0; i < SENSOR_CRATE_TEST_BOXES; ++i)
    {
        const f32 x = -0.6f + 0.6f * (f32) (i % 3);
        const f32 z = (i < 3) ? -0.4f : 0.4f;
        box[i] = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(x, 1.6f, z), 200 + i);
        ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, box[i], 0, 0, 0, 300 + i);
        for (u32 t = 0; t < 30; ++t)
        {
            SensorEventTestTick(log, &pipeline);
        }

        const u32 count = SensorCrateTestCount(&mem, &pipeline, zone);
        if (count != i + 1)
        {
            fprintf(stdout, "    %u boxes dropped, the sensor counts %u\n", i + 1, count);
            success = 0;
        }
    }

    /* an undetectable box lands on the first one, inside the sensor: not counted */
    const ds_BodyId hidden = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(-0.6f, 1.6f, -0.4f), 400);
    ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, hidden, DS_CATEGORY_SENSOR_UNDETECTABLE, 0, 0, 401);
    for (u32 t = 0; t < 600 && pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count; ++t)
    {
        SensorEventTestTick(log, &pipeline);
    }

    const u32 awake = pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count;
    const f64 hidden_y = DynamicsTestPose(&pipeline, hidden).position.y - dynamics_test_origin[0].y;
    const f32 hidden_height = (f32) hidden_y;
    const u32 asleep_count = SensorCrateTestCount(&mem, &pipeline, zone);
    if (awake || hidden_height > 0.8f || asleep_count != SENSOR_CRATE_TEST_BOXES)
    {
        fprintf(stdout, "    at rest: %u bodies awake, the count %u, ", awake, asleep_count);
        fprintf(stdout, "the undetectable box at %f\n", hidden_height);
        success = 0;
    }

    /* two boxes are removed: the count follows with the next tick */
    ds_BodyRemove(&mem, &pipeline, box[1]);
    ds_BodyRemove(&mem, &pipeline, box[4]);
    SensorEventTestTick(log, &pipeline);
    const u32 removed_count = SensorCrateTestCount(&mem, &pipeline, zone);
    if (removed_count != SENSOR_CRATE_TEST_BOXES - 2 || log->count != 0)
    {
        fprintf(stdout, "    after two removals: count %u, %u sensor events\n", removed_count, log->count);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* the counting crate example: a static sensor read with the fetch helpers (SensorCrateTestRun) */
static struct test_Output DynamicsSensorCrateTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorCrateTestRun());

	return output;
}

#define SENSOR_BALL_TEST_TICKS  480

struct sensor_TestBall
{
    u64 digest;         /* the ball's pose after every tick of the roll             */
    u32 asleep_before;  /* every body slept before the ball was pushed              */
    u32 box_awake;      /* ticks of the roll with one of the dynamic boxes awake    */
    u32 events_match;   /* the sensor's events are the expected ones                */
    u32 event_count;    /* sensor events of the roll                                */
    u32 pair_end;       /* sensor shape pairs after the last tick                   */
    f32 distance;       /* how far the ball rolled along x                          */
};

/*
 * The rolling ball example, with or without the ball's sensor. A heavy ball (radius 0.5) rests on an
 * undetectable floor and carries a sensor sphere of radius 2 with DS_SENSOR_EMIT_SHAPE_OVERLAP. Beside
 * its path, 1.5 m to the side, stand three dynamic boxes at x 4, 8 and 12 and, on the other side, a
 * static box at x 6. Everything sleeps; then the ball is pushed along x and rolls past them.
 * The sensor is added last, so the other indices are the same with and without it.
 */
static struct sensor_TestBall SensorBallTestRun(const u32 with_sensor)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    struct sensor_TestBall result = { .digest = 0xcbf29ce484222325ull };

    const v3 floor_hw = V3(16.0f, 0.5f, 4.0f);
    const v3 box_hw = V3(0.25f, 0.25f, 0.25f);
    const struct c_Shape floor_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, floor_hw) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, box_hw) };
    const struct c_Shape ball_src = { .type = C_SHAPE_SPHERE, .sphere.radius = 0.5f };
    const struct c_Shape reach_src = { .type = C_SHAPE_SPHERE, .sphere.radius = 2.0f };
    const u32 floor_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("ball_floor"), &floor_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("ball_box"), &box_src).index;
    const u32 ball_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("ball_ball"), &ball_src).index;
    const u32 reach_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("ball_reach"), &reach_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    struct ds_ShapePrefab floor_prefab = box_prefab;
    floor_prefab.cshape = floor_cshape;
    struct ds_ShapePrefab ball_prefab = box_prefab;
    ball_prefab.cshape = ball_cshape;
    ball_prefab.density = 4.0f;
    struct ds_ShapePrefab reach_prefab = box_prefab;
    reach_prefab.cshape = reach_cshape;
    reach_prefab.pool_flags = DS_SHAPE_SENSOR | DS_SENSOR_EMIT_SHAPE_OVERLAP;
    const ds_Transform t_identity = ds_TransformIdentity();

    /* visitor i: dynamic boxes 0, 1, 2 at x 4, 8, 12 on the +z side, the static box 3 at x 6, -z side */
    const ds_BodyId floor = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(12.0f, -0.5f, 0.0f), 100);
    ds_ShapeAdd(&pipeline, &floor_prefab, &t_identity, floor, DS_CATEGORY_SENSOR_UNDETECTABLE, 0, 0, 101);
    const ds_BodyId ball = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(0.0f, 0.5f, 0.0f), 700);
    ds_ShapeAdd(&pipeline, &ball_prefab, &t_identity, ball, DS_CATEGORY_SENSOR_UNDETECTABLE, 0, 0, 701);
    const v3 visitor_position[4] =
    {
        V3(4.0f, 0.25f, 1.5f),
        V3(8.0f, 0.25f, 1.5f),
        V3(12.0f, 0.25f, 1.5f),
        V3(6.0f, 0.25f, -1.5f),
    };
    ds_BodyId visitor[4];
    ds_ShapeId visitor_shape[4];
    for (u32 i = 0; i < 4; ++i)
    {
        const u32 motion = (i < 3) ? DS_MOTION_DYNAMIC : DS_MOTION_STATIC;
        visitor[i] = SensorFetchTestBody(&pipeline, motion, visitor_position[i], 800 + i);
        visitor_shape[i] = ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, visitor[i], 0, 0, 0, 900 + i);
    }

    ds_ShapeId reach = { 0 };
    if (with_sensor)
    {
        reach = ds_ShapeAdd(&pipeline, &reach_prefab, &t_identity, ball, 0, 0, 0, 702);
    }

    /* everything rests and sleeps; the push wakes the ball only */
    struct sensor_TestLog *log = ArenaPushZero(&mem, sizeof(struct sensor_TestLog));
    for (u32 t = 0; t < 600 && pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count; ++t)
    {
        SensorEventTestTick(log, &pipeline);
    }

    result.asleep_before = pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count == 0;
    log->count = 0;
    ds_BodyVelocitySet(&pipeline, ball, V3(4.0f, 0.0f, 0.0f), V3Zero());
    for (u32 t = 0; t < SENSOR_BALL_TEST_TICKS; ++t)
    {
        SensorEventTestTick(log, &pipeline);
        result.digest = SensorPassTestPoseDigest(result.digest, &pipeline, ball);
        for (u32 i = 0; i < 3; ++i)
        {
            const struct ds_Body *body = ds_BodyLookup(&pipeline, visitor[i]).address;
            if (body->set == SOLVER_SET_ACTIVE)
            {
                result.box_awake += 1;
            }
        }
    }

    /* each visitor's overlap begins and ends as the ball's reach passes it: 0, 3, 1, 2 along x */
    struct sensor_TestExpect x = { .sensor = reach.val, .sensor_external = 702 };
    const u32 begin = PHYSICS_EVENT_SENSOR_SHAPE_BEGIN;
    const u32 end = PHYSICS_EVENT_SENSOR_SHAPE_END;
    SensorEventTestExpect(&x, begin, 0, visitor_shape[0].val, 900);
    SensorEventTestExpect(&x, begin, 0, visitor_shape[3].val, 903);
    SensorEventTestExpect(&x, end, 0, visitor_shape[0].val, 900);
    SensorEventTestExpect(&x, begin, 0, visitor_shape[1].val, 901);
    SensorEventTestExpect(&x, end, 0, visitor_shape[3].val, 903);
    SensorEventTestExpect(&x, end, 0, visitor_shape[1].val, 901);
    SensorEventTestExpect(&x, begin, 0, visitor_shape[2].val, 902);
    SensorEventTestExpect(&x, end, 0, visitor_shape[2].val, 902);
    log->mark = 0;
    result.events_match = SensorEventTestMatch(log, &x);
    result.event_count = log->count;
    if (with_sensor && !result.events_match)
    {
        SensorEventTestPrint(log, 702);
    }

    result.pair_end = pipeline.sensor_shape_pair_pool.count;
    const f64 distance = DynamicsTestPose(&pipeline, ball).position.x - dynamics_test_origin[0].x;
    result.distance = (f32) distance;

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return result;
}

/*
 * The rolling ball example (SensorBallTestRun): a sensor that follows a dynamic body past sleeping and
 * static visitors. Checked: every body sleeps before the push; the ball rolls past the last box; the
 * sensor's events are each visitor's begin and end in the order the reach passes them, and no pair is
 * left; the dynamic boxes sleep through it; the ball's poses are bit for bit those of the run without
 * the sensor, which has no events.
 */
static struct test_Output DynamicsSensorBallTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const struct sensor_TestBall with = SensorBallTestRun(1);
    const struct sensor_TestBall without = SensorBallTestRun(0);
    u32 success = 1;
    if (!with.asleep_before || !without.asleep_before || with.distance < 14.5f || with.box_awake)
    {
        fprintf(stdout, "    asleep before the push %u %u, ", with.asleep_before, without.asleep_before);
        fprintf(stdout, "the ball rolled %f m, box awake ticks %u\n", with.distance, with.box_awake);
        success = 0;
    }

    if (!with.events_match || with.event_count != 8 || with.pair_end != 0 || without.event_count != 0)
    {
        fprintf(stdout, "    %u events with the sensor (8 expected, in order), ", with.event_count);
        fprintf(stdout, "%u without, %u pairs left\n", without.event_count, with.pair_end);
        success = 0;
    }

    if (with.digest != without.digest)
    {
        const unsigned long long a = with.digest;
        const unsigned long long b = without.digest;
        fprintf(stdout, "    pose digest %016llx with the sensor, %016llx without\n", a, b);
        success = 0;
    }

    TEST_TRUE(success);

	return output;
}

/*
 * The sensor's overlap test by shape type. Three static sensors, 10 m apart along z: a sphere (radius 1), a
 * capsule (radius 0.5, half height 1) and a box (half width 1) turned 45 degrees about y. Each has six static
 * detectable visitors: a sphere (radius 0.25), a capsule (radius 0.2, half height 0.25) and a box (half width
 * 0.25), once overlapping the sensor by 0.1 m or more and once inside the sensor's bounding box but clear
 * of the sensor by 0.17 m or more.
 * Checked after one tick: every sensor holds its three overlapping visitors and no other.
 */
static u32 SensorShapeTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    /* [0, 3): the sensors' shapes; [3, 6): the visitors'; sphere, capsule, box each */
    const struct dcel sensor_hull = DcelBox(&mem, V3(1.0f, 1.0f, 1.0f));
    const struct dcel visitor_hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f));
    const struct c_Shape src[6] =
    {
        { .type = C_SHAPE_SPHERE, .sphere.radius = 1.0f },
        { .type = C_SHAPE_CAPSULE, .capsule = { .half_height = 1.0f, .radius = 0.5f } },
        { .type = C_SHAPE_CONVEX_HULL, .hull = sensor_hull },
        { .type = C_SHAPE_SPHERE, .sphere.radius = 0.25f },
        { .type = C_SHAPE_CAPSULE, .capsule = { .half_height = 0.25f, .radius = 0.2f } },
        { .type = C_SHAPE_CONVEX_HULL, .hull = visitor_hull },
    };
    struct ds_ShapePrefab prefab[6];
    for (u32 i = 0; i < 6; ++i)
    {
        const utf8 name = Utf8Format(&mem, "sensor_shape_%u", i);
        const u32 cshape = c_ShapeDBAdd(&cshape_db, name, src + i).index;
        prefab[i] = (struct ds_ShapePrefab)
        {
            .cshape = cshape,
            .density = 1.0f,
            .restitution = 0.0f,
            .friction = 0.8f,
            .pool_flags = (i < 3) ? DS_SHAPE_SENSOR : 0,
        };
    }

    /* visitor [sensor][k]: k 0..2 the overlapping sphere, capsule, box; k 3..5 the clear ones */
    const v3 offset[3][6] =
    {
        {
            V3(1.1f, 0.0f, 0.0f),
            V3(-1.1f, 0.0f, 0.0f),
            V3(0.0f, 0.0f, 1.2f),
            V3(0.85f, 0.85f, 0.85f),
            V3(-0.9f, 0.9f, -0.9f),
            V3(0.95f, -0.95f, -0.95f),
        },
        {
            V3(0.6f, 0.0f, 0.0f),
            V3(-0.55f, 0.5f, 0.0f),
            V3(0.0f, 0.0f, 0.65f),
            V3(0.55f, 1.5f, 0.55f),
            V3(-0.55f, 1.6f, -0.55f),
            V3(0.65f, -1.65f, -0.65f),
        },
        {
            V3(0.0f, 1.15f, 0.0f),
            V3(0.0f, -1.3f, 0.0f),
            V3(0.3f, 0.0f, 0.3f),
            V3(1.05f, 0.0f, 1.05f),
            V3(-1.05f, 0.0f, 1.05f),
            V3(1.1f, 0.0f, -1.1f),
        },
    };

    const ds_Transform t_identity = ds_TransformIdentity();
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    ds_ShapeId sensor[3];
    for (u32 i = 0; i < 3; ++i)
    {
        /* the box sensor is turned, so that its bounding box is larger than it */
        const v3 center = V3(0.0f, 3.0f, 10.0f * (f32) i);
        const f32 angle = (i == 2) ? F32_PI / 4.0f : 0.0f;
        const ds_TransformWorld t_world =
        {
            .rotation = QAxisAngle(V3(0.0f, 1.0f, 0.0f), angle),
            .position = V3F64Add(dynamics_test_origin[0], V3Promote(center)),
        };
        const ds_BodyId body = ds_BodyAdd(&pipeline, &static_prefab, &t_world, 100 + i);
        sensor[i] = ds_ShapeAdd(&pipeline, prefab + i, &t_identity, body, 0, 0, 0, 200 + i);
        for (u32 k = 0; k < 6; ++k)
        {
            const u64 id = 1000 + 10*i + k;
            const v3 position = V3Add(center, offset[i][k]);
            const ds_BodyId visitor = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, position, id);
            ds_ShapeAdd(&pipeline, prefab + 3 + (k % 3), &t_identity, visitor, 0, 0, 0, 1000 + id);
        }
    }

    SnapshotTestTick(&pipeline);
    const u64 ns_now = pipeline.frames_completed * pipeline.ns_tick;
    for (u32 i = 0; i < 3; ++i)
    {
        ArenaPushRecord(&mem);
        const ds_Array(ds_SensorData) held = ds_SensorFetchShapeData(&mem, &pipeline, sensor[i], ns_now);
        u32 found = 0;
        for (u32 h = 0; h < held.length; ++h)
        {
            found |= (u32) 1 << (held.buf[h].external_id - (2000 + 10*i));
        }

        if (held.length != 3 || found != 0x7)
        {
            fprintf(stdout, "    sensor %u holds %u visitors, mask %02x (3, 07)\n", i, held.length, found);
            success = 0;
        }
        ArenaPopRecord(&mem);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* sensors and visitors of every convex shape type (SensorShapeTestRun) */
static struct test_Output DynamicsSensorShapeTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorShapeTestRun());

	return output;
}

/*
 * A turning sensor. A kinematic body turns about +y at a quarter turn per second (1.5 degrees per tick); its
 * sensor is a hand, a box 2 m long and 0.2 m thick reaching from the body's origin along its local +x, with
 * DS_SENSOR_EMIT_SHAPE_OVERLAP. Four static detectable boxes (half width 0.15) stand 1.5 m from the origin
 * at -z, -x, +z and +x: where the hand points after 90, 180, 270 and 360 degrees. The hand starts at 45
 * degrees and makes one turn in 240 ticks; a box is under it for 10.5 degrees on either side.
 * Checked: each box's begin and end, in that order, at ticks 23 + 60 i and 37 + 60 i within three ticks;
 * no other event; at tick 30 the sensor holds the first box only; no pair is left after the turn.
 */
static u32 SensorTurnTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const v3 hand_hw = V3(1.0f, 0.1f, 0.1f);
    const v3 box_hw = V3(0.15f, 0.15f, 0.15f);
    const struct c_Shape hand_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, hand_hw) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, box_hw) };
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("turn_box"), &box_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    struct ds_ShapePrefab hand_prefab = box_prefab;
    hand_prefab.cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("turn_hand"), &hand_src).index;
    hand_prefab.pool_flags = DS_SHAPE_SENSOR | DS_SENSOR_EMIT_SHAPE_OVERLAP;

    const ds_Transform t_identity = ds_TransformIdentity();
    const ds_Transform t_hand = { .rotation = QIdentity(), .position = V3(1.0f, 0.0f, 0.0f) };
    const struct ds_BodyPrefab kinematic_prefab = { .motion = DS_MOTION_KINEMATIC };
    const ds_TransformWorld t_world =
    {
        .rotation = QAxisAngle(V3(0.0f, 1.0f, 0.0f), F32_PI / 4.0f),
        .position = V3F64Add(dynamics_test_origin[0], V3Promote(V3(0.0f, 2.0f, 0.0f))),
    };
    const ds_BodyId body = ds_BodyAdd(&pipeline, &kinematic_prefab, &t_world, 300);
    const ds_ShapeId hand = ds_ShapeAdd(&pipeline, &hand_prefab, &t_hand, body, 0, 0, 0, 301);
    ds_BodyVelocitySet(&pipeline, body, V3Zero(), V3(0.0f, F32_PI / 2.0f, 0.0f));

    const v3 box_position[4] =
    {
        V3(0.0f, 2.0f, -1.5f),
        V3(-1.5f, 2.0f, 0.0f),
        V3(0.0f, 2.0f, 1.5f),
        V3(1.5f, 2.0f, 0.0f),
    };
    ds_ShapeId box[4];
    for (u32 i = 0; i < 4; ++i)
    {
        const ds_BodyId visitor = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, box_position[i], 400 + i);
        box[i] = ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, visitor, 0, 0, 0, 500 + i);
    }

    struct sensor_TestLog *log = ArenaPushZero(&mem, sizeof(struct sensor_TestLog));
    for (u32 t = 1; t <= 240; ++t)
    {
        SensorEventTestTick(log, &pipeline);
        if (t == 30)
        {
            const u64 ns_now = pipeline.frames_completed * pipeline.ns_tick;
            const ds_Array(ds_SensorData) held = ds_SensorFetchShapeData(&mem, &pipeline, hand, ns_now);
            if (held.length != 1 || held.buf[0].shape.val != box[0].val)
            {
                fprintf(stdout, "    at tick 30 the hand holds %u boxes, or not the first\n", held.length);
                success = 0;
            }
        }
    }

    struct sensor_TestExpect x = { .sensor = hand.val, .sensor_external = 301 };
    for (u32 i = 0; i < 4; ++i)
    {
        SensorEventTestExpect(&x, PHYSICS_EVENT_SENSOR_SHAPE_BEGIN, 0, box[i].val, 500 + i);
        SensorEventTestExpect(&x, PHYSICS_EVENT_SENSOR_SHAPE_END, 0, box[i].val, 500 + i);
    }

    u32 in_time = log->count == 8;
    for (u32 i = 0; in_time && i < 4; ++i)
    {
        const u64 begin = log->event[2*i].tick;
        const u64 end = log->event[2*i + 1].tick;
        in_time = 20 + 60*i <= begin && begin <= 26 + 60*i && 34 + 60*i <= end && end <= 40 + 60*i;
    }

    if (!SensorEventTestMatch(log, &x) || !in_time || pipeline.sensor_shape_pair_pool.count != 0)
    {
        fprintf(stdout, "    the hand's %u events are not the four boxes in turn and in time, ", log->count);
        fprintf(stdout, "or %u pairs are left\n", pipeline.sensor_shape_pair_pool.count);
        SensorEventTestPrint(log, 301);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* a turning kinematic sensor (SensorTurnTestRun) */
static struct test_Output DynamicsSensorTurnTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorTurnTestRun());

	return output;
}

#define SENSOR_CROWD_TEST_COUNT     1500    /* visitors: 50 x 30, 0.8 m apart */

/* count the pending sensor events (shape begin, shape end, body begin, body end) and clear the event list */
static void SensorCrowdTestEvents(u32 count[4], struct ds_Dynamics *pipeline)
{
    memset(count, 0, 4*sizeof(u32));
    const struct ds_PhysicsEvent *event = NULL;
    for (i32 i = pipeline->event_list.first; i != DLL_SENTINEL; i = event->node.next)
    {
        event = pipeline->event_pool.buf + i;
        const u32 type = (u32) event->type;
        if (PHYSICS_EVENT_SENSOR_SHAPE_BEGIN <= type && type <= PHYSICS_EVENT_SENSOR_BODY_END)
        {
            count[type - PHYSICS_EVENT_SENSOR_SHAPE_BEGIN] += 1;
        }
    }

    ds_PoolFlush(pipeline->event_pool);
    DLLFlush(pipeline->event_list);
}

/* a visitor of the crowd: a static detectable box at its place in the grid */
static ds_BodyId SensorCrowdTestVisitor(struct ds_Dynamics *pipeline, const struct ds_ShapePrefab *box, const u32 i)
{
    const ds_Transform t_identity = ds_TransformIdentity();
    const v3 position = V3(-19.6f + 0.8f * (f32) (i % 50), 2.0f, -11.6f + 0.8f * (f32) (i / 50));
    const ds_BodyId body = SensorFetchTestBody(pipeline, DS_MOTION_STATIC, position, 10000 + i);
    ds_ShapeAdd(pipeline, box, &t_identity, body, 0, 0, 0, 20000 + i);
    return body;
}

/*
 * One sensor with a crowd in it: the pair pools (256 slots at first) and the event pool grow within one
 * sensor phase. A static sensor box of 42 x 2 x 26 m with both event flags over SENSOR_CROWD_TEST_COUNT
 * static detectable boxes (half width 0.2), each its own body.
 *   1. a tick: a pair, a body pair, a shape begin and a body begin event per box; the fetched bodies are all
 *      of them, once each;
 *   2. every other box is removed, a tick: half the pairs are left, with an end event of each kind per
 *      removed box;
 *   3. the removed boxes are added again, a tick: all the pairs again, in the freed slots;
 *   4. the sensor's body is removed: no pair is left, at once, with an end event of each kind per box.
 */
static u32 SensorCrowdTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const u32 n = SENSOR_CROWD_TEST_COUNT;
    const v3 zone_hw = V3(21.0f, 1.0f, 13.0f);
    const v3 box_hw = V3(0.2f, 0.2f, 0.2f);
    const struct c_Shape zone_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, zone_hw) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, box_hw) };
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("crowd_box"), &box_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    struct ds_ShapePrefab zone_prefab = box_prefab;
    zone_prefab.cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("crowd_zone"), &zone_src).index;
    zone_prefab.pool_flags = DS_SHAPE_SENSOR | DS_SENSOR_EMIT_SHAPE_OVERLAP | DS_SENSOR_EMIT_BODY_OVERLAP;

    const ds_Transform t_identity = ds_TransformIdentity();
    const ds_BodyId zone_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(0.0f, 2.0f, 0.0f), 5);
    const ds_ShapeId zone = ds_ShapeAdd(&pipeline, &zone_prefab, &t_identity, zone_body, 0, 0, 0, 6);
    ds_BodyId *visitor = ArenaPush(&mem, n * sizeof(ds_BodyId));
    for (u32 i = 0; i < n; ++i)
    {
        visitor[i] = SensorCrowdTestVisitor(&pipeline, &box_prefab, i);
    }

    /* 1. every box gets its pairs and events; the fetched external ids are 10000 + [0, n), once each */
    u32 events[4];
    ds_DynamicsConfigPush(&pipeline);
    ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
    SensorCrowdTestEvents(events, &pipeline);
    u32 shape_pairs = pipeline.sensor_shape_pair_pool.count;
    u32 body_pairs = pipeline.sensor_body_pair_pool.count;
    u32 events_ok = events[0] == n && events[1] == 0 && events[2] == n && events[3] == 0;
    ArenaPushRecord(&mem);
    const u64 ns_now = pipeline.frames_completed * pipeline.ns_tick;
    const ds_Array(ds_SensorData) held = ds_SensorFetchBodyData(&mem, &pipeline, zone, ns_now);
    u8 *seen = ArenaPushZero(&mem, n);
    u32 distinct = 0;
    for (u32 h = 0; h < held.length; ++h)
    {
        const u64 index = held.buf[h].external_id - 10000;
        if (index < n && !seen[index])
        {
            seen[index] = 1;
            distinct += 1;
        }
    }

    if (shape_pairs != n || body_pairs != n || !events_ok || held.length != n || distinct != n)
    {
        fprintf(stdout, "    step 1: pairs %u %u, begins %u %u, ", shape_pairs, body_pairs, events[0], events[2]);
        fprintf(stdout, "fetched %u, distinct %u (%u each)\n", held.length, distinct, n);
        success = 0;
    }
    ArenaPopRecord(&mem);

    /* 2. every other box is removed */
    for (u32 i = 1; i < n; i += 2)
    {
        ds_BodyRemove(&mem, &pipeline, visitor[i]);
    }

    ds_DynamicsConfigPush(&pipeline);
    ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
    SensorCrowdTestEvents(events, &pipeline);
    shape_pairs = pipeline.sensor_shape_pair_pool.count;
    body_pairs = pipeline.sensor_body_pair_pool.count;
    events_ok = events[0] == 0 && events[1] == n / 2 && events[2] == 0 && events[3] == n / 2;
    if (shape_pairs != n / 2 || body_pairs != n / 2 || !events_ok)
    {
        fprintf(stdout, "    step 2: pairs %u %u, ends %u %u ", shape_pairs, body_pairs, events[1], events[3]);
        fprintf(stdout, "(%u each expected)\n", n / 2);
        success = 0;
    }

    /* 3. and added again */
    for (u32 i = 1; i < n; i += 2)
    {
        visitor[i] = SensorCrowdTestVisitor(&pipeline, &box_prefab, i);
    }

    ds_DynamicsConfigPush(&pipeline);
    ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
    SensorCrowdTestEvents(events, &pipeline);
    shape_pairs = pipeline.sensor_shape_pair_pool.count;
    const u32 slots = pipeline.sensor_shape_pair_pool.count_max;
    events_ok = events[0] == n / 2 && events[1] == 0 && events[2] == n / 2 && events[3] == 0;
    if (shape_pairs != n || slots != n || !events_ok)
    {
        fprintf(stdout, "    step 3: %u pairs in %u slots (%u expected), ", shape_pairs, slots, n);
        fprintf(stdout, "begin events %u %u (%u expected)\n", events[0], events[2], n / 2);
        success = 0;
    }

    /* 4. the sensor's body is removed: its pairs end at once */
    ds_BodyRemove(&mem, &pipeline, zone_body);
    SensorCrowdTestEvents(events, &pipeline);
    shape_pairs = pipeline.sensor_shape_pair_pool.count;
    body_pairs = pipeline.sensor_body_pair_pool.count;
    events_ok = events[0] == 0 && events[1] == n && events[2] == 0 && events[3] == n;
    if (shape_pairs != 0 || body_pairs != 0 || !events_ok || pipeline.sensor_pool.count != 0)
    {
        fprintf(stdout, "    step 4: pairs %u %u, ends %u %u ", shape_pairs, body_pairs, events[1], events[3]);
        fprintf(stdout, "(0 pairs, %u events expected)\n", n);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* one sensor with 1500 visitors: pool growth within one sensor phase (SensorCrowdTestRun) */
static struct test_Output DynamicsSensorCrowdTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorCrowdTestRun());

	return output;
}

/* a flat square mesh of n x n cells in its y = 0 plane, centered on its origin, facing +y */
static struct c_Shape SensorMeshTestGrid(struct arena *mem, const u32 n, const f32 cell)
{
    struct c_Shape shape = { .type = C_SHAPE_TRI_MESH };
    struct mesh *mesh = &shape.mesh;
    const u32 side = n + 1;
    const f32 half = 0.5f*cell*(f32) n;
    mesh->v_count = side*side;
    mesh->tri_count = 2*n*n;
    mesh->v = ArenaPush(mem, mesh->v_count*sizeof(v3));
    mesh->tri = ArenaPush(mem, mesh->tri_count*sizeof(v3u32));
    for (u32 i = 0; i < side; ++i)
    {
        for (u32 j = 0; j < side; ++j)
        {
            mesh->v[i*side + j] = V3(cell*(f32) i - half, 0.0f, cell*(f32) j - half);
        }
    }

    for (u32 i = 0; i < n; ++i)
    {
        for (u32 j = 0; j < n; ++j)
        {
            const u32 a = i*side + j;
            const u32 b = (i + 1)*side + j;
            const u32 c = i*side + j + 1;
            const u32 d = (i + 1)*side + j + 1;
            mesh->tri[2*(i*n + j)] = (v3u32) { .buf = { a, c, b } };
            mesh->tri[2*(i*n + j) + 1] = (v3u32) { .buf = { b, c, d } };
        }
    }

    MeshConstruct(mem, mesh);
    return shape;
}

/* a closed box mesh, half widths hw about its origin: 12 triangles, ccw seen from outside */
static struct c_Shape SensorMeshTestBox(struct arena *mem, const v3 hw)
{
    /* vertex i: bit 0, 1, 2 set for +x, +y, +z; per face its corners ccw seen from outside */
    static const u32 quad[6][4] =
    {
        { 0, 4, 6, 2 },
        { 1, 3, 7, 5 },
        { 0, 1, 5, 4 },
        { 2, 6, 7, 3 },
        { 0, 2, 3, 1 },
        { 4, 5, 7, 6 },
    };
    struct c_Shape shape = { .type = C_SHAPE_TRI_MESH };
    struct mesh *mesh = &shape.mesh;
    mesh->v_count = 8;
    mesh->tri_count = 12;
    mesh->v = ArenaPush(mem, 8*sizeof(v3));
    mesh->tri = ArenaPush(mem, 12*sizeof(v3u32));
    for (u32 i = 0; i < 8; ++i)
    {
        const f32 x = (i & 1) ? hw.x : -hw.x;
        const f32 y = (i & 2) ? hw.y : -hw.y;
        const f32 z = (i & 4) ? hw.z : -hw.z;
        mesh->v[i] = V3(x, y, z);
    }

    for (u32 f = 0; f < 6; ++f)
    {
        mesh->tri[2*f] = (v3u32) { .buf = { quad[f][0], quad[f][1], quad[f][2] } };
        mesh->tri[2*f + 1] = (v3u32) { .buf = { quad[f][0], quad[f][2], quad[f][3] } };
    }

    MeshConstruct(mem, mesh);
    return shape;
}

#define SENSOR_MESH_TEST_CROWD   132

/* a body with one shape; its body has the external id 100 + its index, its shape 200 + its index */
struct sensor_MeshTestShape
{
    u32 cshape;     /* index into SensorMeshTestRun's collision shapes */
    u32 motion;
    u32 pool_flags;
    u32 category;
    v3  p;
    v3  v;          /* kinematic bodies */
};

/* an expected event: sensor and visitor are indices of sensor_MeshTestShape; the tick within three ticks */
struct sensor_MeshTestEvent
{
    u32 sensor;
    u32 type;
    u32 visitor;
    u64 tick;
};

/*
 * Sensors and meshes. A mesh is its triangles, both sides.
 *
 * A mesh as visitor: a static flat grid (4 x 4 m) is the floor. A sensor sphere (r 0.5), capsule (r 0.25,
 * half height 0.5, upright) and box (half width 0.5), each on a kinematic body, start 0.5 m over it and sink
 * through it at 1 m/s. Each overlaps the floor from tick 30, when it touches, until it has left the floor's
 * back: the sphere and the box at tick 91, the capsule at 121. At tick 60 each holds the floor's shape and
 * its body. A static sensor sphere in a second grid of category DS_CATEGORY_SENSOR_UNDETECTABLE never has a pair.
 *
 * A mesh as sensor: a static closed box mesh (half width 2). A small static sphere at its center touches no
 * triangle and is never a visitor; nor is a static sphere beside one of its corners, inside its bounding
 * box and 0.1 m clear of it. A static sphere, capsule and box across three of its walls are visitors from
 * tick 1. A kinematic sphere (r 0.25) crosses it along x at 2 m/s: a visitor while it is in the -x wall
 * (ticks 23 to 37), not while inside, again in the +x wall (143 to 157). At tick 90 the sensor holds the
 * three static visitors only.
 *
 * Mesh against mesh has no overlap test: a static grid across the box sensor's +x wall is never a visitor.
 * DS_CONCAVE is the engine's: set on the mesh shapes only, also for the sphere across the +y wall, whose
 * prefab asks for it and which would otherwise be hidden from the box sensor.
 *
 * A crowd: 132 static sensor spheres, capsules and boxes stand in a third grid. They fill three blocks of the
 * sensor set, so that at two workers or more the mesh tests run side by side. Each holds that grid alone.
 *
 * Checked per sensor: exactly the expected events with their ids and external ids, each within three ticks.
 */
static u32 SensorMeshTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape grid_src = SensorMeshTestGrid(&mem, 4, 1.0f);
    const struct c_Shape zone_src = SensorMeshTestBox(&mem, V3(2.0f, 2.0f, 2.0f));
    const struct dcel box_hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f));
    const struct dcel small_hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f));
    /* 0: grid; 1: closed box; 2: sphere r 0.5; 3: capsule; 4: box 0.5; 5: sphere r 0.25; 6: box 0.25 */
    const struct c_Shape src[7] =
    {
        grid_src,
        zone_src,
        { .type = C_SHAPE_SPHERE, .sphere = { .radius = 0.5f } },
        { .type = C_SHAPE_CAPSULE, .capsule = { .half_height = 0.5f, .radius = 0.25f } },
        { .type = C_SHAPE_CONVEX_HULL, .hull = box_hull },
        { .type = C_SHAPE_SPHERE, .sphere = { .radius = 0.25f } },
        { .type = C_SHAPE_CONVEX_HULL, .hull = small_hull },
    };
    u32 cshape[7];
    for (u32 i = 0; i < 7; ++i)
    {
        const utf8 name = Utf8Format(&mem, "sensor_mesh_%u", i);
        cshape[i] = c_ShapeDBAdd(&cshape_db, name, src + i).index;
    }

    const u32 sensor = DS_SHAPE_SENSOR | DS_SENSOR_EMIT_SHAPE_OVERLAP;
    const u32 hidden = DS_CATEGORY_SENSOR_UNDETECTABLE;
    const u32 fixed = DS_MOTION_STATIC;
    const u32 kinematic = DS_MOTION_KINEMATIC;
    const v3 sink = V3(0.0f, -1.0f, 0.0f);
    const v3 cross = V3(2.0f, 0.0f, 0.0f);
    const struct sensor_MeshTestShape shape[] =
    {
        /* 0: the floor; 1 to 3: the sensors sinking through it */
        { .cshape = 0, .motion = fixed, .p = V3(0.0f, 0.0f, 0.0f) },
        { .cshape = 2, .motion = kinematic, .pool_flags = sensor, .p = V3(-1.0f, 1.0f, -1.0f), .v = sink },
        { .cshape = 3, .motion = kinematic, .pool_flags = sensor, .p = V3(1.0f, 1.25f, -1.0f), .v = sink },
        { .cshape = 4, .motion = kinematic, .pool_flags = sensor, .p = V3(0.0f, 1.0f, 1.0f), .v = sink },
        /* 4: the undetectable grid; 5: the sensor in it */
        { .cshape = 0, .motion = fixed, .category = hidden, .p = V3(0.0f, 0.0f, 10.0f) },
        { .cshape = 2, .motion = fixed, .pool_flags = sensor, .p = V3(0.0f, 0.2f, 10.0f) },
        /* 6: the box sensor; 7: inside it; 8 to 10: across its +y, +z and -y walls; 11: crossing it on x */
        { .cshape = 1, .motion = fixed, .pool_flags = sensor, .p = V3(20.0f, 3.0f, 0.0f) },
        { .cshape = 5, .motion = fixed, .p = V3(20.0f, 3.0f, 0.0f) },
        { .cshape = 2, .motion = fixed, .pool_flags = DS_CONCAVE, .p = V3(20.0f, 4.8f, 0.0f) },
        { .cshape = 3, .motion = fixed, .p = V3(20.0f, 3.0f, 1.9f) },
        { .cshape = 6, .motion = fixed, .p = V3(20.0f, 1.1f, 0.0f) },
        { .cshape = 5, .motion = kinematic, .p = V3(17.0f, 3.0f, 1.0f), .v = cross },
        /* 12: a grid across the box sensor's +x wall; 13: beside one of its corners */
        { .cshape = 0, .motion = fixed, .p = V3(21.0f, 2.0f, 0.0f) },
        { .cshape = 2, .motion = fixed, .p = V3(22.35f, 5.35f, 2.35f) },
    };
    const u32 shape_count = sizeof(shape) / sizeof(shape[0]);

    const ds_Transform t_identity = ds_TransformIdentity();
    ds_ShapeId id[sizeof(shape) / sizeof(shape[0])];
    for (u32 i = 0; i < shape_count; ++i)
    {
        const struct ds_ShapePrefab prefab =
        {
            .cshape = cshape[shape[i].cshape],
            .density = 1.0f,
            .restitution = 0.0f,
            .friction = 0.8f,
            .pool_flags = shape[i].pool_flags,
        };
        const ds_BodyId body = SensorFetchTestBody(&pipeline, shape[i].motion, shape[i].p, 100 + i);
        id[i] = ds_ShapeAdd(&pipeline, &prefab, &t_identity, body, shape[i].category, 0, 0, 200 + i);
        if (shape[i].motion == DS_MOTION_KINEMATIC)
        {
            ds_BodyVelocitySet(&pipeline, body, shape[i].v, V3Zero());
        }

        const struct ds_Shape *added = ds_ShapeLookup(&pipeline, id[i]).address;
        if ((ds_ShapeConcaveCheck(added) != 0) != (shape[i].cshape < 2))
        {
            fprintf(stdout, "    shape %u: DS_CONCAVE is set on a convex shape or missing on a mesh\n", i);
            success = 0;
        }
    }

    /* the crowd: its grid (shape 301), then the sensors (shapes 2000 + i) 0.3 m apart, 0.2 m over the grid */
    struct ds_ShapePrefab crowd_prefab =
    {
        .cshape = cshape[0],
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const v3 crowd_center = V3(0.0f, 0.0f, 30.0f);
    const ds_BodyId crowd_floor = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, crowd_center, 300);
    ds_ShapeAdd(&pipeline, &crowd_prefab, &t_identity, crowd_floor, 0, 0, 0, 301);
    crowd_prefab.pool_flags = DS_SHAPE_SENSOR;
    ds_ShapeId crowd[SENSOR_MESH_TEST_CROWD];
    for (u32 i = 0; i < SENSOR_MESH_TEST_CROWD; ++i)
    {
        const v3 position = V3(-1.8f + 0.3f*(f32) (i % 12), 0.2f, 28.2f + 0.3f*(f32) (i / 12));
        const ds_BodyId body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, position, 1000 + i);
        crowd_prefab.cshape = cshape[2 + (i % 3)];
        crowd[i] = ds_ShapeAdd(&pipeline, &crowd_prefab, &t_identity, body, 0, 0, 0, 2000 + i);
    }

    struct sensor_TestLog *log = ArenaPushZero(&mem, sizeof(struct sensor_TestLog));
    for (u32 t = 1; t <= 170; ++t)
    {
        SensorEventTestTick(log, &pipeline);
        const u64 ns_now = pipeline.frames_completed * pipeline.ns_tick;
        for (u32 s = 1; t == 60 && s <= 3; ++s)
        {
            ArenaPushRecord(&mem);
            const ds_Array(ds_SensorData) held = ds_SensorFetchShapeData(&mem, &pipeline, id[s], ns_now);
            const ds_Array(ds_SensorData) bodies = ds_SensorFetchBodyData(&mem, &pipeline, id[s], ns_now);
            u32 floor_held = held.length == 1 && bodies.length == 1;
            if (floor_held)
            {
                floor_held = held.buf[0].shape.val == id[0].val && held.buf[0].external_id == 200;
                floor_held &= bodies.buf[0].external_id == 100;
            }

            if (!floor_held)
            {
                fprintf(stdout, "    at tick 60 sensor %u does not hold the floor alone: ", s);
                fprintf(stdout, "%u shapes, %u bodies\n", held.length, bodies.length);
                success = 0;
            }
            ArenaPopRecord(&mem);
        }

        if (t == 90)
        {
            ArenaPushRecord(&mem);
            const ds_Array(ds_SensorData) held = ds_SensorFetchShapeData(&mem, &pipeline, id[6], ns_now);
            u32 found = 0;
            for (u32 h = 0; h < held.length; ++h)
            {
                found |= (u32) 1 << (held.buf[h].external_id - 200);
            }

            if (held.length != 3 || found != 0x700)
            {
                fprintf(stdout, "    at tick 90 the box sensor holds %u shapes, ", held.length);
                fprintf(stdout, "mask %04x (3, 0700)\n", found);
                success = 0;
            }
            ArenaPopRecord(&mem);
        }
    }

    const u32 begin = PHYSICS_EVENT_SENSOR_SHAPE_BEGIN;
    const u32 end = PHYSICS_EVENT_SENSOR_SHAPE_END;
    const struct sensor_MeshTestEvent expected[] =
    {
        { .sensor = 1, .type = begin, .visitor = 0, .tick = 30 },
        { .sensor = 1, .type = end, .visitor = 0, .tick = 91 },
        { .sensor = 2, .type = begin, .visitor = 0, .tick = 30 },
        { .sensor = 2, .type = end, .visitor = 0, .tick = 121 },
        { .sensor = 3, .type = begin, .visitor = 0, .tick = 30 },
        { .sensor = 3, .type = end, .visitor = 0, .tick = 91 },
        { .sensor = 6, .type = begin, .visitor = 8, .tick = 1 },
        { .sensor = 6, .type = begin, .visitor = 9, .tick = 1 },
        { .sensor = 6, .type = begin, .visitor = 10, .tick = 1 },
        { .sensor = 6, .type = begin, .visitor = 11, .tick = 23 },
        { .sensor = 6, .type = end, .visitor = 11, .tick = 38 },
        { .sensor = 6, .type = begin, .visitor = 11, .tick = 143 },
        { .sensor = 6, .type = end, .visitor = 11, .tick = 158 },
    };
    const u32 expected_count = sizeof(expected) / sizeof(expected[0]);

    /*
     * per sensor: each of its events in the log takes the first unused expected row of the same type and
     * visitor (a visitor's rows are in time order; visitors found in the same tick come in no set order)
     */
    const u32 sensors[5] = { 1, 2, 3, 5, 6 };
    for (u32 k = 0; k < 5; ++k)
    {
        const u32 s = sensors[k];
        u32 used = 0;
        u32 rows = 0;
        for (u32 e = 0; e < expected_count; ++e)
        {
            rows += (expected[e].sensor == s);
        }

        u32 seen = 0;
        u32 matched = 0;
        for (u32 l = 0; l < log->count; ++l)
        {
            const struct sensor_TestEvent *event = log->event + l;
            if (event->sensor_external != 200 + s)
            {
                continue;
            }

            seen += 1;
            for (u32 e = 0; e < expected_count; ++e)
            {
                const struct sensor_MeshTestEvent *x = expected + e;
                const u32 visitor = x->visitor;
                const u32 free_row = x->sensor == s && x->type == event->type && !(used & ((u32) 1 << e));
                const u32 ids = event->sensor == id[s].val && event->visitor == id[visitor].val;
                const u32 external = event->visitor_external == 200 + visitor;
                const u32 in_time = event->tick + 3 >= x->tick && event->tick <= x->tick + 3;
                if (free_row && ids && external && in_time)
                {
                    used |= (u32) 1 << e;
                    matched += 1;
                    break;
                }
            }
        }

        if (seen != rows || matched != rows)
        {
            fprintf(stdout, "    sensor %u: %u events, ", s, seen);
            fprintf(stdout, "%u of the %u expected ones matched in time:\n", matched, rows);
            SensorEventTestPrint(log, 200 + s);
            success = 0;
        }
    }

    const u64 ns_end = pipeline.frames_completed * pipeline.ns_tick;
    u32 crowd_held = 0;
    for (u32 i = 0; i < SENSOR_MESH_TEST_CROWD; ++i)
    {
        ArenaPushRecord(&mem);
        const ds_Array(ds_SensorData) held = ds_SensorFetchShapeData(&mem, &pipeline, crowd[i], ns_end);
        crowd_held += (held.length == 1 && held.buf[0].external_id == 301);
        ArenaPopRecord(&mem);
    }

    const u32 pairs_left = pipeline.sensor_shape_pair_pool.count;
    if (crowd_held != SENSOR_MESH_TEST_CROWD || pairs_left != 3 + SENSOR_MESH_TEST_CROWD)
    {
        fprintf(stdout, "    %u of the crowd's sensors hold their grid alone, ", crowd_held);
        fprintf(stdout, "%u shape pairs are left (%u)\n", pairs_left, 3 + SENSOR_MESH_TEST_CROWD);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* meshes as visitors and as sensors (SensorMeshTestRun) */
static struct test_Output DynamicsSensorMeshTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorMeshTestRun());

	return output;
}

/*
 * Meshes go on static and kinematic bodies only. A flat grid mesh (2 x 2 cells of 1 m) is offered to a dynamic,
 * a kinematic and a static body, as a shape and as a sensor. Checked: the dynamic body refuses both and the
 * shape and sensor pools do not grow; the kinematic and the static body take both.
 */
static u32 MeshMotionTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 8, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = 1;

    const struct c_Shape grid_src = SensorMeshTestGrid(&mem, 2, 1.0f);
    const u32 grid_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("mesh_motion_grid"), &grid_src).index;
    const struct ds_ShapePrefab shape_prefab =
    {
        .cshape = grid_cshape,
        .density = 1.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab sensor_prefab =
    {
        .cshape = grid_cshape,
        .density = 1.0f,
        .friction = 0.8f,
        .pool_flags = DS_SHAPE_SENSOR,
    };
    const ds_Transform t_identity = ds_TransformIdentity();

    const ds_BodyId dynamic_body = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(0.0f, 0.0f, 0.0f), 100);
    const u32 shape_count = pipeline.shape_pool.count;
    const u32 sensor_count = pipeline.sensor_pool.count;
    u32 refused = 1;
    refused &= ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &shape_prefab, &t_identity, dynamic_body, 0, 0, 0, 200));
    refused &= ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &sensor_prefab, &t_identity, dynamic_body, 0, 0, 0, 201));
    if (!refused || pipeline.shape_pool.count != shape_count || pipeline.sensor_pool.count != sensor_count)
    {
        fprintf(stdout, "    the dynamic body refused both meshes %u, ", refused);
        fprintf(stdout, "shapes %u (%u), sensors %u (%u)\n", pipeline.shape_pool.count, shape_count, pipeline.sensor_pool.count, sensor_count);
        success = 0;
    }

    const ds_BodyId kinematic_body = SensorFetchTestBody(&pipeline, DS_MOTION_KINEMATIC, V3(10.0f, 0.0f, 0.0f), 101);
    const ds_BodyId static_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(20.0f, 0.0f, 0.0f), 102);
    u32 added = 1;
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &shape_prefab, &t_identity, kinematic_body, 0, 0, 0, 210));
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &sensor_prefab, &t_identity, kinematic_body, 0, 0, 0, 211));
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &shape_prefab, &t_identity, static_body, 0, 0, 0, 220));
    added &= !ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &sensor_prefab, &t_identity, static_body, 0, 0, 0, 221));
    if (!added || pipeline.sensor_pool.count != sensor_count + 2)
    {
        fprintf(stdout, "    the kinematic and the static body took all four meshes %u, ", added);
        fprintf(stdout, "sensors %u (%u)\n", pipeline.sensor_pool.count, sensor_count + 2);
        success = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* meshes only on static and kinematic bodies (MeshMotionTestRun) */
static struct test_Output DynamicsMeshMotionTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(MeshMotionTestRun());

	return output;
}

#define SENSOR_CCD_TEST_LANES   8
#define SENSOR_CCD_TEST_TICKS   8
#define SENSOR_CCD_TEST_ROW     40

/*
 * Sensors and continuous collision, one run with it and one without (the control). Lanes 10 m apart in z, no
 * gravity, every sensor with both event flags. In each lane a box (half width 0.25), dynamic but in lane 7, starts
 * at x = -3 (lane 4: -6) and moves along x at 120 m/s: 2 m per tick, fast every tick. A thin static sensor gate (half x 0.05) stands
 * at x = 0; in the box's crossing tick (2) neither its start pose (x = -1) nor its end pose (x = 1) overlaps it.
 *   lane 0: the box crosses the gate;
 *   lane 1: a static wall (half x 0.05) at x = -0.5 stops it in front of the gate;
 *   lane 2: the box's category has DS_CATEGORY_SENSOR_UNDETECTABLE;
 *   lane 3: the gate's filter ignores the box's category;
 *   lane 4: a thick static sensor (half x 3) instead of the gate, with an undetectable static wall inside at
 *           x = 1.5; the box enters in tick 2 and stops at the wall, inside;
 *   lane 5: the gate is a flat mesh (4 x 4 m), its body turned so that the mesh stands in the x = 0 plane;
 *   lane 6: the box is joined to the gate's body by a slack distance joint;
 *   lane 7: the box is kinematic.
 * Checked with continuous collision: lanes 0, 5, 6 and 7 get BODY_BEGIN, SHAPE_BEGIN, SHAPE_END and BODY_END, in
 * that order, all in tick 2, and keep no pair; lanes 1 to 3 get no event and keep no pair; lane 4 gets BODY_BEGIN and
 * SHAPE_BEGIN in tick 2 only and keeps its one pair. Without it no lane but 4 gets an event.
 */
static u32 SensorCCDTestRun(const u32 continuous)
{
    struct arena mem = ArenaAlloc(NULL, 32*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.enable_continuous = continuous;
    pipeline.config_pending.solver.gravity = V3Zero();
    ds_DynamicsConfigUpdatePending(&pipeline);
    u32 success = 1;

    struct c_Shape gate_src = { .type = C_SHAPE_CONVEX_HULL };
    gate_src.hull = DcelBox(&mem, V3(0.05f, 2.0f, 2.0f));
    struct c_Shape thick_src = { .type = C_SHAPE_CONVEX_HULL };
    thick_src.hull = DcelBox(&mem, V3(3.0f, 2.0f, 2.0f));
    struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL };
    box_src.hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f));
    const struct c_Shape mesh_src = SensorMeshTestGrid(&mem, 2, 2.0f);
    const u32 gate_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_ccd_gate"), &gate_src).index;
    const u32 thick_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_ccd_thick"), &thick_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_ccd_box"), &box_src).index;
    const u32 mesh_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_ccd_mesh"), &mesh_src).index;

    const u32 both = DS_SHAPE_SENSOR | DS_SENSOR_EMIT_SHAPE_OVERLAP | DS_SENSOR_EMIT_BODY_OVERLAP;
    const struct ds_ShapePrefab gate_prefab =
    {
        .cshape = gate_cshape,
        .density = 1.0f,
        .friction = 0.8f,
        .pool_flags = both,
    };
    const struct ds_ShapePrefab thick_prefab =
    {
        .cshape = thick_cshape,
        .density = 1.0f,
        .friction = 0.8f,
        .pool_flags = both,
    };
    const struct ds_ShapePrefab mesh_prefab =
    {
        .cshape = mesh_cshape,
        .density = 1.0f,
        .friction = 0.8f,
        .pool_flags = both,
    };
    const struct ds_ShapePrefab wall_prefab =
    {
        .cshape = gate_cshape,
        .density = 1.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .friction = 0.8f,
    };

    const ds_Transform t_identity = ds_TransformIdentity();
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const ds_Transform beside = { .rotation = QIdentity(), .position = V3(0.0f, 0.0f, 5.0f) };
    const u32 ignored = (u32) 1 << 8;

    /* external ids of lane k: gate body 100 + k, sensor 200 + k, wall body 300 + k, wall 400 + k, box body 1000 + k, box 1100 + k */
    ds_ShapeId sensor[SENSOR_CCD_TEST_LANES];
    ds_BodyId box_body[SENSOR_CCD_TEST_LANES];
    ds_ShapeId box[SENSOR_CCD_TEST_LANES];
    for (u32 k = 0; k < SENSOR_CCD_TEST_LANES; ++k)
    {
        const f32 z = 10.0f*(f32) k;
        ds_TransformWorld t_gate =
        {
            .rotation = QIdentity(),
            .position = V3F64Add(dynamics_test_origin[0], V3Promote(V3(0.0f, 0.0f, z))),
        };
        if (k == 5)
        {
            t_gate.rotation = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), 0.5f*F32_PI);
        }

        const ds_BodyId gate_body = ds_BodyAdd(&pipeline, &static_prefab, &t_gate, 100 + k);
        if (k == 4)
        {
            sensor[k] = ds_ShapeAdd(&pipeline, &thick_prefab, &t_identity, gate_body, 0, 0, 0, 200 + k);
            const ds_BodyId wall_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(1.5f, 0.0f, z), 300 + k);
            ds_ShapeAdd(&pipeline, &wall_prefab, &t_identity, wall_body, DS_CATEGORY_SENSOR_UNDETECTABLE, 0, 0, 400 + k);
        }
        else if (k == 5)
        {
            sensor[k] = ds_ShapeAdd(&pipeline, &mesh_prefab, &t_identity, gate_body, 0, 0, 0, 200 + k);
        }
        else
        {
            const u32 filter = (k == 3) ? ignored : 0;
            sensor[k] = ds_ShapeAdd(&pipeline, &gate_prefab, &t_identity, gate_body, 0, filter, 0, 200 + k);
        }

        if (k == 1)
        {
            const ds_BodyId wall_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(-0.5f, 0.0f, z), 300 + k);
            ds_ShapeAdd(&pipeline, &wall_prefab, &t_identity, wall_body, 0, 0, 0, 400 + k);
        }

        u32 category = 0;
        if (k == 2)
        {
            category = DS_CATEGORY_SENSOR_UNDETECTABLE;
        }
        else if (k == 3)
        {
            category = ignored;
        }

        const f32 x = (k == 4) ? -6.0f : -3.0f;
        const u32 motion = (k == 7) ? DS_MOTION_KINEMATIC : DS_MOTION_DYNAMIC;
        box_body[k] = SensorFetchTestBody(&pipeline, motion, V3(x, 0.0f, z), 1000 + k);
        box[k] = ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, box_body[k], category, 0, 0, 1100 + k);
        ds_BodyVelocitySet(&pipeline, box_body[k], V3(120.0f, 0.0f, 0.0f), V3Zero());

        if (k == 6)
        {
            struct ds_DistanceJointPrefab joint_prefab;
            ds_DistanceJointPrefabRange(&joint_prefab, Intv(1.0f, 1000.0f), ds_BreakageOptionNone());
            ds_DistanceJointAdd(&pipeline, &joint_prefab, box_body[k], &t_identity, gate_body, &beside, 500 + k);
        }
    }

    struct sensor_TestLog *log = ArenaPushZero(&mem, sizeof(struct sensor_TestLog));
    while (pipeline.frames_completed < SENSOR_CCD_TEST_TICKS)
    {
        SensorEventTestTick(log, &pipeline);
    }

    const u32 bb = PHYSICS_EVENT_SENSOR_BODY_BEGIN;
    const u32 be = PHYSICS_EVENT_SENSOR_BODY_END;
    const u32 sb = PHYSICS_EVENT_SENSOR_SHAPE_BEGIN;
    const u32 se = PHYSICS_EVENT_SENSOR_SHAPE_END;
    const u64 ns_now = pipeline.frames_completed*pipeline.ns_tick;
    for (u32 k = 0; k < SENSOR_CCD_TEST_LANES; ++k)
    {
        if (!continuous && k == 4)
        {
            continue;
        }

        const u32 crossed = (k == 0 || k == 5 || k == 6 || k == 7);
        struct sensor_TestExpect x = { .sensor = sensor[k].val, .sensor_external = 200 + k };
        if (continuous && (crossed || k == 4))
        {
            SensorEventTestExpect(&x, bb, 2, box_body[k].val, 1000 + k);
            SensorEventTestExpect(&x, sb, 2, box[k].val, 1100 + k);
        }

        if (continuous && crossed)
        {
            SensorEventTestExpect(&x, se, 2, box[k].val, 1100 + k);
            SensorEventTestExpect(&x, be, 2, box_body[k].val, 1000 + k);
        }

        if (!SensorEventTestMatch(log, &x))
        {
            fprintf(stdout, "    continuous %u, lane %u: %u events expected, got\n", continuous, k, x.count);
            SensorEventTestPrint(log, 200 + k);
            success = 0;
        }

        if (!continuous)
        {
            continue;
        }

        ArenaPushRecord(&mem);
        const ds_Array(ds_SensorData) shapes = ds_SensorFetchShapeData(&mem, &pipeline, sensor[k], ns_now);
        const u32 kept = (k == 4) ? 1 : 0;
        if (shapes.length != kept || (kept && shapes.buf[0].external_id != 1100 + k))
        {
            fprintf(stdout, "    lane %u: %u pairs kept, %u expected\n", k, shapes.length, kept);
            success = 0;
        }
        ArenaPopRecord(&mem);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/*
 * The order of the continuous stage's sensor pairs: SENSOR_CCD_TEST_ROW dynamic boxes (half width 0.25), 1 m apart
 * in z, cross one wide static sensor gate (half x 0.05, both event flags) in tick 2 at 120 m/s along x, no gravity
 * (SensorCCDTestRun's lane 0). The boxes are the only active bodies, so they fill the body-update ranges (32 bodies
 * each) in the order they were added. Checked: no event in tick 1; in tick 2 exactly, box by box, BODY_BEGIN then
 * SHAPE_BEGIN, then, box by box, SHAPE_END then BODY_END.
 */
static u32 SensorCCDTestOrderRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 32*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.enable_continuous = 1;
    pipeline.config_pending.solver.gravity = V3Zero();
    ds_DynamicsConfigUpdatePending(&pipeline);
    u32 success = 1;

    struct c_Shape gate_src = { .type = C_SHAPE_CONVEX_HULL };
    gate_src.hull = DcelBox(&mem, V3(0.05f, 2.0f, 25.0f));
    struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL };
    box_src.hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f));
    const u32 gate_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_ccd_row_gate"), &gate_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_ccd_row_box"), &box_src).index;
    const struct ds_ShapePrefab gate_prefab =
    {
        .cshape = gate_cshape,
        .density = 1.0f,
        .friction = 0.8f,
        .pool_flags = DS_SHAPE_SENSOR | DS_SENSOR_EMIT_SHAPE_OVERLAP | DS_SENSOR_EMIT_BODY_OVERLAP,
    };
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .friction = 0.8f,
    };
    const ds_Transform t_identity = ds_TransformIdentity();

    const ds_BodyId gate_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3Zero(), 100);
    const ds_ShapeId gate = ds_ShapeAdd(&pipeline, &gate_prefab, &t_identity, gate_body, 0, 0, 0, 200);
    ds_BodyId box_body[SENSOR_CCD_TEST_ROW];
    ds_ShapeId box[SENSOR_CCD_TEST_ROW];
    for (u32 k = 0; k < SENSOR_CCD_TEST_ROW; ++k)
    {
        const f32 z = (f32) k - 0.5f*(f32) (SENSOR_CCD_TEST_ROW - 1);
        box_body[k] = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(-3.0f, 0.0f, z), 1000 + k);
        box[k] = ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, box_body[k], 0, 0, 0, 2000 + k);
        ds_BodyVelocitySet(&pipeline, box_body[k], V3(120.0f, 0.0f, 0.0f), V3Zero());
    }

    struct sensor_TestLog *log = ArenaPushZero(&mem, sizeof(struct sensor_TestLog));
    SensorEventTestTick(log, &pipeline);
    if (log->count)
    {
        fprintf(stdout, "    row: %u events in tick 1, none expected\n", log->count);
        success = 0;
    }

    ds_DynamicsConfigPush(&pipeline);
    ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);

    const u32 type_first = PHYSICS_EVENT_SENSOR_SHAPE_BEGIN;
    const u32 type_last = PHYSICS_EVENT_SENSOR_BODY_END;
    u32 n = 0;
    const struct ds_PhysicsEvent *event = NULL;
    for (i32 i = pipeline.event_list.first; i != DLL_SENTINEL; i = event->node.next)
    {
        event = pipeline.event_pool.buf + i;
        const u32 type = (u32) event->type;
        if (type < type_first || type_last < type)
        {
            continue;
        }

        u32 expected_type = 0;
        u64 expected_visitor = 0;
        if (n < 2*SENSOR_CCD_TEST_ROW)
        {
            const u32 k = n / 2;
            expected_type = (n % 2) ? PHYSICS_EVENT_SENSOR_SHAPE_BEGIN : PHYSICS_EVENT_SENSOR_BODY_BEGIN;
            expected_visitor = (n % 2) ? box[k].val : box_body[k].val;
        }
        else if (n < 4*SENSOR_CCD_TEST_ROW)
        {
            const u32 k = (n - 2*SENSOR_CCD_TEST_ROW) / 2;
            expected_type = (n % 2) ? PHYSICS_EVENT_SENSOR_BODY_END : PHYSICS_EVENT_SENSOR_SHAPE_END;
            expected_visitor = (n % 2) ? box_body[k].val : box[k].val;
        }

        const u32 tick = (u32) (event->ns / pipeline.ns_tick);
        const u64 visitor = event->sensor_visitor_shape.val;
        const u32 ids = visitor == expected_visitor && event->sensor_shape.val == gate.val;
        if (type != expected_type || !ids || tick != 2)
        {
            fprintf(stdout, "    row: event %u is type %u at tick %u, visitor %llu; expected type %u, visitor %llu\n",
                    n, type, tick, (unsigned long long) visitor, expected_type, (unsigned long long) expected_visitor);
            success = 0;
            break;
        }

        n += 1;
    }

    if (success && n != 4*SENSOR_CCD_TEST_ROW)
    {
        fprintf(stdout, "    row: %u events in tick 2, %u expected\n", n, 4*SENSOR_CCD_TEST_ROW);
        success = 0;
    }

    ds_PoolFlush(pipeline.event_pool);
    DLLFlush(pipeline.event_list);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* sensors and continuous collision (SensorCCDTestRun with and without it, SensorCCDTestOrderRun) */
static struct test_Output DynamicsSensorCCDTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorCCDTestRun(1));
    TEST_TRUE(SensorCCDTestRun(0));
    TEST_TRUE(SensorCCDTestOrderRun());

	return output;
}

#define SENSOR_STATIC_SWEEP_TEST_LANES  6
#define SENSOR_STATIC_SWEEP_TEST_TICKS  8

/*
 * Fast sensors swept against static shapes, one run with continuous collision and one without (the control).
 * Lanes 10 m apart in z, no gravity, every sensor with both event flags. In each lane a body, dynamic but in
 * lane 5, starts at x = -3 and moves along x at 120 m/s: 2 m per tick, fast every tick. A thin static wall (half x 0.05) stands at
 * x = 0; in the crossing tick (2) neither the body's start pose (x = -1) nor its end pose (x = 1) overlaps it.
 *   lane 0: the body has only a sensor box (half width 0.25) and crosses the wall;
 *   lane 1: the body has a box (half width 0.25) and a small sensor box (half width 0.1) at its center; a
 *           second static wall at x = -0.5 stops the box, so the sensor never reaches the wall at x = 0;
 *   lane 2: as lane 0, but the sensor's filter ignores the wall's category;
 *   lane 3: as lane 0, but the wall is a flat mesh (4 x 4 m), its body turned so that the mesh stands in the
 *           x = 0 plane;
 *   lane 4: as lane 1 without the second wall; the body is joined to the wall's body by a slack distance joint,
 *           so its box passes the wall;
 *   lane 5: as lane 0, but the body is kinematic.
 * Checked with continuous collision: lanes 0, 3, 4 and 5 get BODY_BEGIN, SHAPE_BEGIN, SHAPE_END and BODY_END, in
 * that order, all in tick 2; lanes 1 and 2 get no event. Without it no lane gets an event. No lane keeps a pair.
 */
static u32 SensorStaticSweepTestRun(const u32 continuous)
{
    struct arena mem = ArenaAlloc(NULL, 32*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.enable_continuous = continuous;
    pipeline.config_pending.solver.gravity = V3Zero();
    ds_DynamicsConfigUpdatePending(&pipeline);
    u32 success = 1;

    struct c_Shape wall_src = { .type = C_SHAPE_CONVEX_HULL };
    wall_src.hull = DcelBox(&mem, V3(0.05f, 2.0f, 2.0f));
    struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL };
    box_src.hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f));
    struct c_Shape small_src = { .type = C_SHAPE_CONVEX_HULL };
    small_src.hull = DcelBox(&mem, V3(0.1f, 0.1f, 0.1f));
    const struct c_Shape mesh_src = SensorMeshTestGrid(&mem, 2, 2.0f);
    const u32 wall_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_sweep_wall"), &wall_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_sweep_box"), &box_src).index;
    const u32 small_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_sweep_small"), &small_src).index;
    const u32 mesh_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("sensor_sweep_mesh"), &mesh_src).index;

    const u32 both = DS_SHAPE_SENSOR | DS_SENSOR_EMIT_SHAPE_OVERLAP | DS_SENSOR_EMIT_BODY_OVERLAP;
    const struct ds_ShapePrefab wall_prefab =
    {
        .cshape = wall_cshape,
        .density = 1.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab mesh_prefab =
    {
        .cshape = mesh_cshape,
        .density = 1.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab box_sensor_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .friction = 0.8f,
        .pool_flags = both,
    };
    const struct ds_ShapePrefab small_sensor_prefab =
    {
        .cshape = small_cshape,
        .density = 1.0f,
        .friction = 0.8f,
        .pool_flags = both,
    };

    const ds_Transform t_identity = ds_TransformIdentity();
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const ds_Transform beside = { .rotation = QIdentity(), .position = V3(0.0f, 0.0f, 5.0f) };
    const u32 ignored = (u32) 1 << 8;

    /*
     * external ids of lane k: wall body 100 + k, wall 200 + k, second wall body 300 + k, second wall 400 + k,
     * moving body 1000 + k, its sensor 1100 + k, its box 1200 + k
     */
    ds_BodyId wall_body[SENSOR_STATIC_SWEEP_TEST_LANES];
    ds_ShapeId wall[SENSOR_STATIC_SWEEP_TEST_LANES];
    ds_ShapeId sensor[SENSOR_STATIC_SWEEP_TEST_LANES];
    for (u32 k = 0; k < SENSOR_STATIC_SWEEP_TEST_LANES; ++k)
    {
        const f32 z = 10.0f*(f32) k;
        ds_TransformWorld t_wall =
        {
            .rotation = QIdentity(),
            .position = V3F64Add(dynamics_test_origin[0], V3Promote(V3(0.0f, 0.0f, z))),
        };
        if (k == 3)
        {
            t_wall.rotation = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), 0.5f*F32_PI);
        }

        wall_body[k] = ds_BodyAdd(&pipeline, &static_prefab, &t_wall, 100 + k);
        const u32 wall_category = (k == 2) ? ignored : 0;
        const struct ds_ShapePrefab *prefab = (k == 3) ? &mesh_prefab : &wall_prefab;
        wall[k] = ds_ShapeAdd(&pipeline, prefab, &t_identity, wall_body[k], wall_category, 0, 0, 200 + k);

        if (k == 1)
        {
            const ds_BodyId second_body = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(-0.5f, 0.0f, z), 300 + k);
            ds_ShapeAdd(&pipeline, &wall_prefab, &t_identity, second_body, 0, 0, 0, 400 + k);
        }

        const u32 motion = (k == 5) ? DS_MOTION_KINEMATIC : DS_MOTION_DYNAMIC;
        const ds_BodyId body = SensorFetchTestBody(&pipeline, motion, V3(-3.0f, 0.0f, z), 1000 + k);
        if (k == 1 || k == 4)
        {
            ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, body, 0, 0, 0, 1200 + k);
            sensor[k] = ds_ShapeAdd(&pipeline, &small_sensor_prefab, &t_identity, body, 0, 0, 0, 1100 + k);
        }
        else
        {
            const u32 filter = (k == 2) ? ignored : 0;
            sensor[k] = ds_ShapeAdd(&pipeline, &box_sensor_prefab, &t_identity, body, 0, filter, 0, 1100 + k);
        }
        ds_BodyVelocitySet(&pipeline, body, V3(120.0f, 0.0f, 0.0f), V3Zero());

        if (k == 4)
        {
            struct ds_DistanceJointPrefab joint_prefab;
            ds_DistanceJointPrefabRange(&joint_prefab, Intv(1.0f, 1000.0f), ds_BreakageOptionNone());
            ds_DistanceJointAdd(&pipeline, &joint_prefab, body, &t_identity, wall_body[k], &beside, 500 + k);
        }
    }

    struct sensor_TestLog *log = ArenaPushZero(&mem, sizeof(struct sensor_TestLog));
    while (pipeline.frames_completed < SENSOR_STATIC_SWEEP_TEST_TICKS)
    {
        SensorEventTestTick(log, &pipeline);
    }

    const u32 bb = PHYSICS_EVENT_SENSOR_BODY_BEGIN;
    const u32 be = PHYSICS_EVENT_SENSOR_BODY_END;
    const u32 sb = PHYSICS_EVENT_SENSOR_SHAPE_BEGIN;
    const u32 se = PHYSICS_EVENT_SENSOR_SHAPE_END;
    const u64 ns_now = pipeline.frames_completed*pipeline.ns_tick;
    for (u32 k = 0; k < SENSOR_STATIC_SWEEP_TEST_LANES; ++k)
    {
        struct sensor_TestExpect x = { .sensor = sensor[k].val, .sensor_external = 1100 + k };
        if (continuous && (k == 0 || k == 3 || k == 4 || k == 5))
        {
            SensorEventTestExpect(&x, bb, 2, wall_body[k].val, 100 + k);
            SensorEventTestExpect(&x, sb, 2, wall[k].val, 200 + k);
            SensorEventTestExpect(&x, se, 2, wall[k].val, 200 + k);
            SensorEventTestExpect(&x, be, 2, wall_body[k].val, 100 + k);
        }

        if (!SensorEventTestMatch(log, &x))
        {
            fprintf(stdout, "    continuous %u, lane %u: %u events expected, got\n", continuous, k, x.count);
            SensorEventTestPrint(log, 1100 + k);
            success = 0;
        }

        ArenaPushRecord(&mem);
        const ds_Array(ds_SensorData) shapes = ds_SensorFetchShapeData(&mem, &pipeline, sensor[k], ns_now);
        if (shapes.length != 0)
        {
            fprintf(stdout, "    continuous %u, lane %u: %u pairs kept, none expected\n", continuous, k, shapes.length);
            success = 0;
        }
        ArenaPopRecord(&mem);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* fast sensors swept against static shapes (SensorStaticSweepTestRun) */
static struct test_Output DynamicsSensorStaticSweepTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SensorStaticSweepTestRun(1));
    TEST_TRUE(SensorStaticSweepTestRun(0));

	return output;
}

#define SNAPSHOT_CACHE_TEST_BOXES       2       /* per side */
#define SNAPSHOT_CACHE_TEST_SLEEP_TICKS 600     /* the boxes fall asleep well before */
#define SNAPSHOT_CACHE_TEST_MAX         1       /* the lowered cache_count_max */

/* Whether a mesh contact outside the active set holds more triangle cache entries than cache_count_max */
static u32 SnapshotCacheTestLongSleeping(const struct ds_Dynamics *pipeline)
{
    for (u32 i = 0; i < pipeline->contact_pool.count_max; ++i)
    {
        const struct ds_Contact *c = pipeline->contact_pool.buf + i;
        if (!ds_PoolSlotAllocated(c) || ds_ContactConvexCheck(c) || c->set == SOLVER_SET_ACTIVE)
        {
            continue;
        }

        if (pipeline->contact_narrow_pool.buf[i].cache.concave.tri_count > pipeline->config.numerics.cache_count_max)
        {
            return 1;
        }
    }
    return 0;
}

/* Whether every active mesh contact holds at most cache_count_max triangle cache entries */
static u32 SnapshotCacheTestActiveCapped(const struct ds_Dynamics *pipeline)
{
    for (u32 i = 0; i < pipeline->contact_pool.count_max; ++i)
    {
        const struct ds_Contact *c = pipeline->contact_pool.buf + i;
        if (!ds_PoolSlotAllocated(c) || ds_ContactConvexCheck(c) || c->set != SOLVER_SET_ACTIVE)
        {
            continue;
        }

        if (pipeline->contact_narrow_pool.buf[i].cache.concave.tri_count > pipeline->config.numerics.cache_count_max)
        {
            return 0;
        }
    }
    return 1;
}

/* a lowered cache_count_max below a sleeping mesh contact's cache (file comment) */
static u32 SnapshotCacheMaxTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* mesh shapes sit at the body origin, unrotated; flat, so the boxes fall asleep */
    const f32 cell = 1.0f;
    const struct c_Shape terrain = McTerrain(&mem, cell, 0.0f, NULL);
    const struct slot slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("terrain"), &terrain);
    const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_STATIC };
    const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) };
    const ds_BodyId terrain_body = ds_BodyAdd(&pipeline, &body_prefab, &t_world, 0);
    const struct ds_ShapePrefab shape_prefab = { .cshape = slot.index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
    const ds_Transform t_local = ds_TransformIdentity();
    ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, terrain_body, 0, 0, 0, DS_EXTERNAL_ID_NULL);

    u32 index = 1;
    for (u32 i = 0; i < SNAPSHOT_CACHE_TEST_BOXES; ++i)
    {
        for (u32 j = 0; j < SNAPSHOT_CACHE_TEST_BOXES; ++j)
        {
            const struct dynamics_TestBox box = { .position = V3(3.0f + 3.0f*cell*(f32) i, 1.0f, 3.0f + 3.0f*cell*(f32) j), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1 };
            DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &box, dynamics_test_origin[0], index);
            index += 1;
        }
    }

    u32 success = 1;
    for (u32 t = 0; t < SNAPSHOT_CACHE_TEST_SLEEP_TICKS && pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count; ++t)
    {
        SnapshotTestTick(&pipeline);
    }

    if (pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count)
    {
        fprintf(stdout, "  cache max: the boxes are not asleep after %u ticks\n", SNAPSHOT_CACHE_TEST_SLEEP_TICKS);
        success = 0;
    }

    pipeline.config_pending.numerics.cache_count_max = SNAPSHOT_CACHE_TEST_MAX;
    ds_DynamicsConfigUpdatePending(&pipeline);
    SnapshotTestTick(&pipeline);
    if (!SnapshotCacheTestLongSleeping(&pipeline))
    {
        fprintf(stdout, "  cache max: no sleeping mesh contact holds more than %u cache entries\n", SNAPSHOT_CACHE_TEST_MAX);
        success = 0;
    }

    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);

    /* copy 0 restored with no config pushed, copy 1 with the original's */
    struct ds_Dynamics copy[2];
    u32 restored[2];
    ds_DynamicsConfigPop(&pipeline);
    snap.bit_index = 0;
    restored[0] = ds_DynamicsTryDeserialize(&mem, &snap, copy + 0, &external);
    ds_DynamicsConfigPush(&pipeline);
    snap.bit_index = 0;
    restored[1] = ds_DynamicsTryDeserialize(&mem, &snap, copy + 1, &external);

    for (u32 c = 0; c < 2; ++c)
    {
        if (!restored[c])
        {
            fprintf(stdout, "  cache max: restore %u failed\n", c);
            success = 0;
        }
        else if (!SnapshotTestEqual(copy + c, &pipeline))
        {
            fprintf(stdout, "  cache max: copy %u differs from the original as restored\n", c);
            success = 0;
        }
    }

    if (restored[0] && restored[1])
    {
        const u32 woken = SnapshotTestWakeAll(&pipeline);
        for (u32 c = 0; c < 2; ++c)
        {
            if (SnapshotTestWakeAll(copy + c) != woken)
            {
                fprintf(stdout, "  cache max: copy %u has another number of sleeping sets than the original (%u)\n", c, woken);
                success = 0;
            }
        }

        u32 differs = 0;
        for (u32 t = 0; t < SNAPSHOT_TEST_COMPARE_TICKS; ++t)
        {
            SnapshotTestTick(&pipeline);
            if (t == 0 && !SnapshotCacheTestActiveCapped(&pipeline))
            {
                fprintf(stdout, "  cache max: a woken mesh contact's rebuilt cache holds more than %u entries\n", SNAPSHOT_CACHE_TEST_MAX);
                success = 0;
            }

            for (u32 c = 0; c < 2; ++c)
            {
                SnapshotTestTick(copy + c);
                if (!differs && !SnapshotTestEqual(copy + c, &pipeline))
                {
                    fprintf(stdout, "  cache max: copy %u differs from the original %u ticks after the wake\n", c, t + 1);
                    differs = 1;
                    success = 0;
                }
            }
        }
    }

    for (u32 c = 0; c < 2; ++c)
    {
        if (restored[c])
        {
            ds_DynamicsDealloc(copy + c);
        }
    }

    /* the copies' wakes and ticks pushed their own */
    ds_DynamicsConfigPush(&pipeline);
    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);

    fprintf(stdout, "  cache max %u below a sleeping mesh contact's cache, snapshot %llu B, 2 copies over %u ticks: %s\n",
        SNAPSHOT_CACHE_TEST_MAX, (unsigned long long) size, SNAPSHOT_TEST_COMPARE_TICKS, (success) ? "equal" : "FAILED");
    return success;
}

/* a snapshot with caches longer than a lowered cache_count_max (file comment) */
static struct test_Output DynamicsSnapshotCacheMaxTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SnapshotCacheMaxTestRun());

	return output;
}

/*
 * Mesh contact array sizes over a terrain run (a measurement, no checks): per tick, every mesh contact's manifold
 * count and tri_pool count. Printed: the distribution of both, how often they change per tick (any change, and
 * a power-of-two class change), and two memory bounds in slots: the peak over ticks of the total (what one shared
 * buddy region needs) and the sum over counts of each count's peak (what per-size pools need). Every change is
 * written to mesh_array_trace.txt in the cwd ("t tick" lines, then "m slot old new" / "c slot old new") to drive an
 * allocator benchmark.
 */
#define MESH_STATS_TICKS        900
#define MESH_STATS_BOXES        8       /* per side */
#define MESH_STATS_COUNT_MAX    64      /* counts above land in the last bucket */

struct mesh_ArrayStats
{
    u64 hist[MESH_STATS_COUNT_MAX + 1];         /* contact-ticks per count */
    u64 change;                                 /* count changed since the previous tick */
    u64 change_pow2;                            /* the count's power-of-two class changed */
    u64 alloc;                                  /* 0 -> n */
    u64 free;                                   /* n -> 0 */
    u32 peak_per_count[MESH_STATS_COUNT_MAX + 1];   /* max over ticks of the contacts at that count */
    u64 peak_total;                             /* max over ticks of the slots in use */
    u64 peak_total_pow2;                        /* the same with counts rounded up to a power of two */
    u32 tick_per_count[MESH_STATS_COUNT_MAX + 1];   /* this tick */
};

static u32 MeshStatsPow2Class(const u32 n)
{
    u32 k = 0;
    while (((u32) 1 << k) < n)
    {
        k += 1;
    }
    return k;
}

static void MeshStatsRecord(struct mesh_ArrayStats *st, const u32 prev, const u32 now)
{
    const u32 bucket = (now < MESH_STATS_COUNT_MAX) ? now : MESH_STATS_COUNT_MAX;
    st->hist[bucket] += 1;
    st->tick_per_count[bucket] += 1;
    if (prev != now)
    {
        st->change += 1;
        st->change_pow2 += (MeshStatsPow2Class(prev) != MeshStatsPow2Class(now));
        st->alloc += (prev == 0);
        st->free += (now == 0);
    }
}

static void MeshStatsTickEnd(struct mesh_ArrayStats *st)
{
    u64 total = 0, total_pow2 = 0;
    for (u32 c = 0; c <= MESH_STATS_COUNT_MAX; ++c)
    {
        if (st->tick_per_count[c] > st->peak_per_count[c])
        {
            st->peak_per_count[c] = st->tick_per_count[c];
        }
        total += (u64) st->tick_per_count[c]*c;
        total_pow2 += (u64) st->tick_per_count[c]*((c) ? ((u32) 1 << MeshStatsPow2Class(c)) : 0);
        st->tick_per_count[c] = 0;
    }
    if (total > st->peak_total) { st->peak_total = total; }
    if (total_pow2 > st->peak_total_pow2) { st->peak_total_pow2 = total_pow2; }
}

static void MeshStatsPrint(const struct mesh_ArrayStats *st, const char *name, const u64 contact_ticks, const u32 ticks)
{
    fprintf(stdout, "\t%s: counts (percent of mesh contact-ticks):", name);
    for (u32 c = 0; c <= MESH_STATS_COUNT_MAX; ++c)
    {
        if (st->hist[c])
        {
            fprintf(stdout, " %u%s:%.1f", c, (c == MESH_STATS_COUNT_MAX) ? "+" : "", 100.0*(f64) st->hist[c] / (f64) contact_ticks);
        }
    }
    u64 sum_of_peaks = 0, sum_of_peaks_pow2 = 0;
    for (u32 c = 1; c <= MESH_STATS_COUNT_MAX; ++c)
    {
        sum_of_peaks += (u64) st->peak_per_count[c]*c;
        sum_of_peaks_pow2 += (u64) st->peak_per_count[c]*((u32) 1 << MeshStatsPow2Class(c));
    }
    fprintf(stdout, "\n\t%s: changes per tick %.2f (pow2 class %.2f; 0->n %.2f, n->0 %.2f); slots: peak of total %llu (pow2 %llu), sum of per-count peaks %llu (pow2 %llu)\n",
        name, (f64) st->change / (f64) ticks, (f64) st->change_pow2 / (f64) ticks, (f64) st->alloc / (f64) ticks, (f64) st->free / (f64) ticks,
        (unsigned long long) st->peak_total, (unsigned long long) st->peak_total_pow2,
        (unsigned long long) sum_of_peaks, (unsigned long long) sum_of_peaks_pow2);
}

static struct test_Output DynamicsMeshArrayStatsTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* the perf scene: the terrain on a static body at the origin, a grid of boxes dropped onto it */
    const f32 cell = 2.0f;
    const struct c_Shape terrain = McTerrain(&mem, cell, 0.5f, NULL);
    const struct slot slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("terrain"), &terrain);
    const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_STATIC };
    const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) };
    const ds_BodyId terrain_body = ds_BodyAdd(&pipeline, &body_prefab, &t_world, 0);
    const struct ds_ShapePrefab shape_prefab = { .cshape = slot.index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
    const ds_Transform t_local = ds_TransformIdentity();
    ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, terrain_body, 0, 0, 0, DS_EXTERNAL_ID_NULL);

    u32 index = 1;
    const f32 extent = cell*12.0f;
    const f32 spacing = (extent - 4.0f) / (f32) (MESH_STATS_BOXES - 1);
    for (u32 i = 0; i < MESH_STATS_BOXES; ++i)
    {
        for (u32 j = 0; j < MESH_STATS_BOXES; ++j)
        {
            const struct dynamics_TestBox box = { .position = V3(2.0f + spacing*(f32) i, 4.0f, 2.0f + spacing*(f32) j), .rotation = QNormalize(Q(0.1f*(f32) i, 0.3f, 0.1f*(f32) j, 1.0f)), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1 };
            DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &box, dynamics_test_origin[0], index++);
        }
    }

    struct file trace = FileNull();
    const u32 tracing = (FileTryCreateAtCwd(&mem, &trace, "mesh_array_trace.txt", 1) == FS_SUCCESS);
    struct mesh_ArrayStats manifold = { 0 }, tri = { 0 };
    u32 *prev_manifold = ArenaPush(&mem, 65536*sizeof(u32));
    u32 *prev_tri = ArenaPush(&mem, 65536*sizeof(u32));
    memset(prev_manifold, 0, 65536*sizeof(u32));
    memset(prev_tri, 0, 65536*sizeof(u32));
    u64 contact_ticks = 0;
    u32 mesh_contact_max = 0;
    char line[128];
    for (u32 t = 0; t < MESH_STATS_TICKS; ++t)
    {
        SnapshotTestTick(&pipeline);
        if (tracing)
        {
            const int n = snprintf(line, sizeof(line), "t %u\n", t);
            FileWriteAppend(&trace, (const u8 *) line, (u64) n);
        }

        u32 mesh_contacts = 0;
        ds_Assert(pipeline.contact_pool.count_max <= 65536);
        for (u32 i = 0; i < pipeline.contact_pool.count_max; ++i)
        {
            const struct ds_Contact *c = pipeline.contact_pool.buf + i;
            const u32 live = ds_PoolSlotAllocated(c) && ds_ContactConcaveCheck(c);
            const u32 m = (live) ? pipeline.contact_narrow_pool.buf[i].count : 0;
            const u32 k = (live) ? pipeline.contact_narrow_pool.buf[i].cache.concave.tri_count : 0;
            if (live)
            {
                mesh_contacts += 1;
                MeshStatsRecord(&manifold, prev_manifold[i], m);
                MeshStatsRecord(&tri, prev_tri[i], k);
            }
            if (tracing && m != prev_manifold[i])
            {
                const int n = snprintf(line, sizeof(line), "m %u %u %u\n", i, prev_manifold[i], m);
                FileWriteAppend(&trace, (const u8 *) line, (u64) n);
            }
            if (tracing && k != prev_tri[i])
            {
                const int n = snprintf(line, sizeof(line), "c %u %u %u\n", i, prev_tri[i], k);
                FileWriteAppend(&trace, (const u8 *) line, (u64) n);
            }
            prev_manifold[i] = m;
            prev_tri[i] = k;
        }
        contact_ticks += mesh_contacts;
        if (mesh_contacts > mesh_contact_max) { mesh_contact_max = mesh_contacts; }
        MeshStatsTickEnd(&manifold);
        MeshStatsTickEnd(&tri);
    }
    FileClose(&trace);

    fprintf(stdout, "\tterrain %u x %u boxes, %u ticks: at most %u mesh contacts, %u sleeping sets at the end%s\n",
        MESH_STATS_BOXES, MESH_STATS_BOXES, MESH_STATS_TICKS, mesh_contact_max, SnapshotTestSleepingSetCount(&pipeline),
        (tracing) ? "; trace in mesh_array_trace.txt" : "");
    MeshStatsPrint(&manifold, "manifolds", contact_ticks, MESH_STATS_TICKS);
    MeshStatsPrint(&tri, "tri cache", contact_ticks, MESH_STATS_TICKS);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
	return output;
}


/********************************** shapes (ds_shape.c) **********************************/

/* a world point's containment in an f32 box, in f64 (the box is rounded outward from f64) */
static u32 DynamicsTestBboxContains(const struct aabb *box, const v3f64 p)
{
    return (f64) box->min.x <= p.x && p.x <= (f64) box->max.x
        && (f64) box->min.y <= p.y && p.y <= (f64) box->max.y
        && (f64) box->min.z <= p.z && p.z <= (f64) box->max.z;
}

/*
Shapes on a body far from the origin: lookups by id, the id's generation after a removal and a slot reuse, world
boxes containing the shapes' extreme points (f64), the pair queries symmetric in their arguments, the raycast equal
to the collision raycast on the shape's world pose.
*/
static struct test_Output DynamicsShapeTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);	/* the pipeline's frame memory comes from it */
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);

    /* three collision shapes */
    const char *name[3] = { "sphere", "capsule", "box" };
    u32 cshape_index[3];
    for (u32 i = 0; i < 3; ++i)
    {
        const utf8 id = Utf8Format(&mem, "%s", name[i]);
        struct c_Shape src = { 0 };
        switch (i)
        {
            case 0: { src.type = C_SHAPE_SPHERE; src.sphere.radius = 0.3f; } break;
            case 1: { src.type = C_SHAPE_CAPSULE; src.capsule.radius = 0.2f; src.capsule.half_height = 0.5f; } break;
            default: { src.type = C_SHAPE_CONVEX_HULL; src.hull = DcelBox(&mem, V3(0.5f, 0.3f, 0.2f)); } break;
        }
        const struct slot slot = c_ShapeDBAdd(&cshape_db, id, &src);
        cshape_index[i] = slot.index;
    }

    const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const ds_TransformWorld t_body = { .rotation = QNormalize(Q(0.3f, -0.5f, 0.1f, 0.8f)), .position = V3F64(1e6, -1e6, 1e6) };
    const ds_BodyId body_id = ds_BodyAdd(&pipeline, &body_prefab, &t_body, 0);
    struct ds_Body *body = ds_BodyLookup(&pipeline, body_id).address;
    TEST_NOT_ZERO(body != NULL);

    ds_ShapeId shape_id[3];
    const ds_Transform t_local[3] =
    {
        { .rotation = QIdentity(), .position = V3(1.0f, 0.0f, 0.0f) },
        { .rotation = QNormalize(Q(0.7f, 0.1f, -0.2f, 0.6f)), .position = V3(0.0f, 1.0f, 0.0f) },
        { .rotation = QNormalize(Q(-0.2f, 0.4f, 0.4f, 0.8f)), .position = V3(0.0f, 0.0f, 1.0f) },
    };
    for (u32 i = 0; i < 3; ++i)
    {
        const struct ds_ShapePrefab prefab = { .cshape = cshape_index[i], .density = 1.0f, .friction = 0.5f };
        shape_id[i] = ds_ShapeAdd(&pipeline, &prefab, &t_local[i], body_id, 0, 0, 0, DS_EXTERNAL_ID_NULL);
        TEST_NOT_ZERO(!ds_ShapeIdNullCheck(shape_id[i]));
    }
    TEST_NOT_ZERO(body->shape_list.count == 3 && DynamicsTestBodyMass(&pipeline, body) > 0.0f);

    /* lookups, and the world box contains each shape's extreme points */
    const struct ds_Shape *shape[3];
    for (u32 i = 0; i < 3; ++i)
    {
        const struct slot slot = ds_ShapeLookup(&pipeline, shape_id[i]);
        shape[i] = slot.address;
        TEST_NOT_ZERO(shape[i] != NULL && slot.index == ds_ShapeIdIndex(shape_id[i]) && shape[i]->body == ds_BodyIdIndex(body_id));

        ds_TransformWorld t;
        ds_ShapeWorldTransform(&t, &pipeline, shape[i]);
        const struct aabb box = ds_ShapeWorldBbox(&pipeline, shape[i]);
        const struct c_Shape *cshape = c_ShapeDBShape(&cshape_db, shape[i]->cshape_handle);
        u32 contained = 1;
        if (cshape->type == C_SHAPE_CONVEX_HULL)
        {
            for (u32 v = 0; v < cshape->hull.v_count; ++v)
            {
                contained &= DynamicsTestBboxContains(&box, V3F64Transform(cshape->hull.v[v], &t));
            }
        }
        else
        {
            const f32 r = (cshape->type == C_SHAPE_SPHERE) ? cshape->sphere.radius : cshape->capsule.radius;
            const f32 h = (cshape->type == C_SHAPE_SPHERE) ? 0.0f : cshape->capsule.half_height;
            for (u32 k = 0; k < 6; ++k)
            {
                /* the six axis-extreme points of the sphere or the two caps */
                v3 local = V3Zero();
                local.buf[k % 3] = (k < 3) ? r : -r;
                local.y += (k < 3) ? h : -h;
                contained &= DynamicsTestBboxContains(&box, V3F64Transform(local, &t));
                local.y -= (k < 3) ? 2.0f*h : -2.0f*h;
                contained &= DynamicsTestBboxContains(&box, V3F64Transform(local, &t));
            }
        }
        if (!contained)
        {
            fprintf(stderr, "shape %s: world box does not contain its extreme points\n", name[i]);
            TEST_FAILURE;
        }
    }

    /* pair queries: symmetric in their arguments */
    for (u32 a = 0; a < 3; ++a)
    for (u32 b = a + 1; b < 3; ++b)
    {
        TEST_NOT_ZERO(ds_ShapeTest(&pipeline, shape[a], shape[b]) == ds_ShapeTest(&pipeline, shape[b], shape[a]));
        v3f64 c0, c1, d0, d1;
        const f32 dab = ds_ShapeDistance(&c0, &c1, &pipeline, shape[a], shape[b]);
        const f32 dba = ds_ShapeDistance(&d0, &d1, &pipeline, shape[b], shape[a]);
        TEST_NOT_ZERO(F32Abs(dab - dba) <= 1e-5f * (1.0f + dab));
        if (dab > 0.0f)
        {
            TEST_NOT_ZERO(DynamicsTestDistanceSquared(c0, d1) <= 1e-8 && DynamicsTestDistanceSquared(c1, d0) <= 1e-8);
            TEST_NOT_ZERO((ds_ShapeTest(&pipeline, shape[a], shape[b]) == 0));
        }
    }

    /* raycasts: the pipeline's shape raycast is the collision raycast on the shape's world pose */
    for (u32 i = 0; i < 3; ++i)
    {
        ds_TransformWorld t;
        ds_ShapeWorldTransform(&t, &pipeline, shape[i]);
        const struct c_Shape *cshape = c_ShapeDBShape(&cshape_db, shape[i]->cshape_handle);
        for (u32 k = 0; k < 50; ++k)
        {
            v3 offset;
            offset.x = RngF32Range(-3.0f, 3.0f);
            offset.y = RngF32Range(-3.0f, 3.0f);
            offset.z = RngF32Range(-3.0f, 3.0f);
            v3 dir;
            dir.x = RngF32Range(-1.0f, 1.0f);
            dir.y = RngF32Range(-1.0f, 1.0f);
            dir.z = RngF32Range(-1.0f, 1.0f);
            const struct rayWorld ray = { .origin = V3F64Add(t.position, V3Promote(offset)), .dir = dir };
            if (V3LengthSquared(ray.dir) == 0.0f) { continue; }
            const f32 expected = (cshape->type == C_SHAPE_SPHERE) ? c_SphereRayCastParameter(cshape, &t, &ray)
                               : (cshape->type == C_SHAPE_CAPSULE) ? c_CapsuleRayCastParameter(cshape, &t, &ray)
                               : c_HullRayCastParameter(cshape, &t, &ray);
            TEST_NOT_ZERO(ds_ShapeRayCastParameter(&pipeline, shape[i], &ray) == expected);
        }
    }

    /* removal: the id dies, a new shape in the reused slot gets another generation */
    const ds_ShapeId removed = shape_id[1];
    const u32 removed_index = ds_ShapeIdIndex(removed);
    ds_ShapeRemove(&pipeline, body, removed_index);
    ds_BodyUpdateMassProperties(&pipeline, body_id);
    TEST_NOT_ZERO(ds_ShapeLookup(&pipeline, removed).address == NULL && body->shape_list.count == 2);
    const struct ds_ShapePrefab again = { .cshape = cshape_index[1], .density = 1.0f, .friction = 0.5f };
    const ds_ShapeId reused = ds_ShapeAdd(&pipeline, &again, &t_local[1], body_id, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(reused) && !ds_ShapeIdEqual(reused, removed));
    TEST_NOT_ZERO(ds_ShapeLookup(&pipeline, removed).address == NULL && ds_ShapeLookup(&pipeline, reused).address != NULL);
    TEST_NOT_ZERO(ds_ShapeLookup(&pipeline, ds_ShapeIdNull()).address == NULL);
    TEST_NOT_ZERO(body->shape_list.count == 3);

    ds_BodyRemove(&mem, &pipeline, body_id);
    TEST_NOT_ZERO(pipeline.shape_pool.count == 0 && ds_ShapeLookup(&pipeline, reused).address == NULL);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}


/********************************** bodies (ds_body.c) **********************************/

static u32 DynamicsTestNear(const f32 a, const f32 b, const f32 scale)
{
    return F32Abs(a - b) <= 1e-4f * scale;
}

/*
Bodies: a dynamic body of two spheres of different densities has the mass, center of mass and inverse inertia of
the closed forms (parallel axis); a static body has none; lookups by id; a removal frees the body's usage bit and a
second removal with the dead id is a no-op that leaves the other bodies untouched.
*/
static struct test_Output DynamicsBodyTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);

    const f32 r = 0.5f;
    const utf8 id = Utf8Format(&mem, "sphere");
    const struct c_Shape src = { .type = C_SHAPE_SPHERE, .sphere.radius = r };
    const struct slot slot = c_ShapeDBAdd(&cshape_db, id, &src);
    const struct c_Shape *cshape = slot.address;
    const f32 volume = cshape->volume;

    const struct ds_BodyPrefab dynamic_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const ds_TransformWorld t_a = { .rotation = QIdentity(), .position = V3F64(10.0, 20.0, 30.0) };
    const ds_TransformWorld t_b = { .rotation = QNormalize(Q(0.1f, 0.2f, 0.3f, 0.9f)), .position = V3F64(-5.0, 0.0, 5.0) };
    const ds_BodyId a = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_a, 0);
    const ds_BodyId b = ds_BodyAdd(&pipeline, &static_prefab, &t_b, 1);
    TEST_NOT_ZERO(!ds_BodyIdNullCheck(a) && !ds_BodyIdNullCheck(b) && !ds_BodyIdEqual(a, b));

    /* two spheres on a: density 1 at x = +1, density 3 at x = -1 */
    const struct ds_ShapePrefab light = { .cshape = slot.index, .density = 1.0f, .friction = 0.5f };
    const struct ds_ShapePrefab heavy = { .cshape = slot.index, .density = 3.0f, .friction = 0.5f };
    const ds_Transform at_plus = { .rotation = QIdentity(), .position = V3(1.0f, 0.0f, 0.0f) };
    const ds_Transform at_minus = { .rotation = QIdentity(), .position = V3(-1.0f, 0.0f, 0.0f) };
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &light, &at_plus, a, 0, 0, 0, DS_EXTERNAL_ID_NULL)));
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &heavy, &at_minus, a, 0, 0, 0, DS_EXTERNAL_ID_NULL)));
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &heavy, &at_minus, b, 0, 0, 0, DS_EXTERNAL_ID_NULL)));

    /* closed forms: masses V and 3V, com at -0.5; I_xx = 2/5 (4V) r^2, I_yy = I_zz = I_xx + V 1.5^2 + 3V 0.5^2 */
    const f32 mass = 4.0f * volume;
    const f32 i_xx = 0.4f * mass * r*r;
    const f32 i_yy = i_xx + volume * 2.25f + 3.0f * volume * 0.25f;
    {
        const struct ds_Body *body = ds_BodyLookup(&pipeline, a).address;
        TEST_NOT_ZERO(body != NULL && body->set == SOLVER_SET_ACTIVE && body->shape_list.count == 2);
        const struct ds_SolverSet *set = pipeline.solver_set_pool.buf + body->set;
        const struct ds_BodySim *sim = set->body_sim_pool.buf + body->sim;
        TEST_NOT_ZERO(DynamicsTestNear(sim->mass, mass, mass) && DynamicsTestNear(sim->inv_mass, 1.0f / mass, 1.0f / mass));
        TEST_NOT_ZERO(DynamicsTestNear(sim->local_center_of_mass.x, -0.5f, 1.0f) && DynamicsTestNear(sim->local_center_of_mass.y, 0.0f, 1.0f) && DynamicsTestNear(sim->local_center_of_mass.z, 0.0f, 1.0f));
        const m3 inv = sim->local_inv_inertia;
        const f32 scale = 1.0f / i_xx;
        TEST_NOT_ZERO(DynamicsTestNear(inv.a11, 1.0f / i_xx, scale) && DynamicsTestNear(inv.a22, 1.0f / i_yy, scale) && DynamicsTestNear(inv.a33, 1.0f / i_yy, scale));
        TEST_NOT_ZERO(DynamicsTestNear(inv.a12, 0.0f, scale) && DynamicsTestNear(inv.a13, 0.0f, scale) && DynamicsTestNear(inv.a23, 0.0f, scale));
        TEST_NOT_ZERO(sim->world.position.x == 10.0 && sim->world.position.y == 20.0 && sim->world.position.z == 30.0);
    }
    {
        const struct ds_Body *body = ds_BodyLookup(&pipeline, b).address;
        TEST_NOT_ZERO(body != NULL && body->set == SOLVER_SET_STATIC && body->island == POOL_NULL && DynamicsTestBodyMass(&pipeline, body) == 0.0f);
        const struct ds_SolverSet *set = pipeline.solver_set_pool.buf + body->set;
        const struct ds_BodySim *sim = set->body_sim_pool.buf + body->sim;
        TEST_NOT_ZERO(sim->inv_mass == 0.0f && sim->local_inv_inertia.a11 == 0.0f && sim->local_inv_inertia.a22 == 0.0f && sim->local_inv_inertia.a33 == 0.0f);
    }

    /* lookups: another generation of the same index is not found */
    TEST_NOT_ZERO(ds_BodyLookup(&pipeline, ds_BodyIdNextGeneration(a)).address == NULL);
    TEST_NOT_ZERO(ds_BodyLookup(&pipeline, ds_BodyIdNull()).address == NULL);

    /* removal: the usage bit goes, the id dies, and removing it again changes nothing */
    const u32 index_a = ds_BodyIdIndex(a);
    ds_BodyRemove(&mem, &pipeline, a);
    TEST_NOT_ZERO(ds_BodyLookup(&pipeline, a).address == NULL && pipeline.body_pool.count == 2 && pipeline.shape_pool.count == 1);
    TEST_NOT_ZERO(ds_BitSetGet(&pipeline.body_usage_set, index_a) == 0);
    const struct ds_Body *body_b = ds_BodyLookup(&pipeline, b).address;
    const u32 sim_b = body_b->sim;
    ds_BodyRemove(&mem, &pipeline, a);
    TEST_NOT_ZERO(pipeline.body_pool.count == 2 && ds_BodyLookup(&pipeline, b).address == body_b && body_b->sim == sim_b);
    const struct ds_SolverSet *static_set = pipeline.solver_set_pool.buf + SOLVER_SET_STATIC;
    TEST_NOT_ZERO(static_set->body_sim_pool.count == 2 && static_set->body_sim_pool.buf[sim_b].world.position.x == -5.0);

    /* the slot is reusable with a new generation */
    const ds_BodyId c = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_a, 2);
    TEST_NOT_ZERO(!ds_BodyIdNullCheck(c) && !ds_BodyIdEqual(c, a) && ds_BodyLookup(&pipeline, a).address == NULL && ds_BodyLookup(&pipeline, c).address != NULL);

    ds_BodyRemove(&mem, &pipeline, b);
    ds_BodyRemove(&mem, &pipeline, c);
    TEST_NOT_ZERO(pipeline.body_pool.count == 1 && pipeline.shape_pool.count == 0);

    /* the mouse anchor stays: its removal is refused */
    ds_BodyRemove(&mem, &pipeline, DS_BODY_MOUSE_ANCHOR_ID);
    TEST_NOT_ZERO(pipeline.body_pool.count == 1 && ds_BodyLookup(&pipeline, DS_BODY_MOUSE_ANCHOR_ID).address != NULL);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}


/*
Body extents: min_extent is the smallest com_inscribed_sphere_radius of the body's shapes, max_extent per axis
the largest distance of a shape point from the body's center of mass. Checked after the first shape (a sphere: its
radius on every axis) and after three (sphere, quarter-turned capsule and box) against the shapes' boxes, which are
tight at quarter turns. A static body with a shape and a dynamic body without shapes keep the no-shape values. A
kinematic body has extents about its origin. A sensor counts in the extents: of two boxes (half width 0.25) moving
at 3.6 m/s without gravity, 0.06 m a tick, under ccd_safe_advancement_factor (0.5) times the box's min_extent 0.25
but over it times 0.05, only the one carrying a sensor of half width 0.05 is flagged fast.
*/
static struct test_Output DynamicsBodyExtentTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);

    const utf8 id_sphere = Utf8Format(&mem, "sphere");
    const utf8 id_capsule = Utf8Format(&mem, "capsule");
    const utf8 id_box = Utf8Format(&mem, "box");
    const struct dcel hull = DcelBox(&mem, V3(0.5f, 0.3f, 0.2f));
    const struct c_Shape src[3] =
    {
        { .type = C_SHAPE_SPHERE, .sphere.radius = 0.5f },
        { .type = C_SHAPE_CAPSULE, .capsule = { .half_height = 0.75f, .radius = 0.25f } },
        { .type = C_SHAPE_CONVEX_HULL, .hull = hull },
    };
    struct slot slot[3];
    slot[0] = c_ShapeDBAdd(&cshape_db, id_sphere, src + 0);
    slot[1] = c_ShapeDBAdd(&cshape_db, id_capsule, src + 1);
    slot[2] = c_ShapeDBAdd(&cshape_db, id_box, src + 2);

    const struct ds_ShapePrefab prefab[3] =
    {
        { .cshape = slot[0].index, .density = 1.0f, .friction = 0.5f },
        { .cshape = slot[1].index, .density = 2.0f, .friction = 0.5f },
        { .cshape = slot[2].index, .density = 3.0f, .friction = 0.5f },
    };
    const ds_Transform t[3] =
    {
        { .rotation = QIdentity(), .position = V3(2.0f, 0.0f, 0.0f) },
        { .rotation = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), 0.5f*F32_PI), .position = V3(0.0f, 1.0f, -0.5f) },
        { .rotation = QUnitAxisAngle(V3(0.0f, 1.0f, 0.0f), 0.5f*F32_PI), .position = V3(-1.0f, 0.5f, 0.5f) },
    };

    const struct ds_BodyPrefab dynamic_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) };
    const ds_BodyId a = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_world, 0);
    const ds_BodyId b = ds_BodyAdd(&pipeline, &static_prefab, &t_world, 1);
    const ds_BodyId c = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_world, 2);

    /* one sphere: the center of mass is its center */
    const ds_ShapeId shape0 = ds_ShapeAdd(&pipeline, prefab + 0, t + 0, a, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(shape0));
    {
        const struct ds_Body *body = ds_BodyLookup(&pipeline, a).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[body->set].body_sim_pool.buf + body->sim;
        TEST_NOT_ZERO(DynamicsTestNear(sim->min_extent, 0.5f, 1.0f));
        TEST_NOT_ZERO(DynamicsTestNear(sim->max_extent.x, 0.5f, 1.0f) && DynamicsTestNear(sim->max_extent.y, 0.5f, 1.0f) && DynamicsTestNear(sim->max_extent.z, 0.5f, 1.0f));
    }

    const ds_ShapeId shape1 = ds_ShapeAdd(&pipeline, prefab + 1, t + 1, a, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    const ds_ShapeId shape2 = ds_ShapeAdd(&pipeline, prefab + 2, t + 2, a, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(shape1) && !ds_ShapeIdNullCheck(shape2));
    {
        const struct ds_Body *body = ds_BodyLookup(&pipeline, a).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[body->set].body_sim_pool.buf + body->sim;
        v3 extent = V3Zero();
        for (u32 i = 0; i < 3; ++i)
        {
            const struct aabb bbox = c_ShapeBbox(slot[i].address, t + i);
            const v3 far_corner = V3Max(V3Abs(V3Sub(bbox.min, sim->local_center_of_mass)), V3Abs(V3Sub(bbox.max, sim->local_center_of_mass)));
            extent = V3Max(extent, far_corner);
        }
        TEST_NOT_ZERO(DynamicsTestNear(sim->min_extent, 0.2f, 1.0f));
        TEST_NOT_ZERO(DynamicsTestNear(sim->max_extent.x, extent.x, 1.0f) && DynamicsTestNear(sim->max_extent.y, extent.y, 1.0f) && DynamicsTestNear(sim->max_extent.z, extent.z, 1.0f));
    }

    /* no extents for a static body or a body without shapes */
    const ds_ShapeId shape3 = ds_ShapeAdd(&pipeline, prefab + 0, t + 0, b, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(shape3));
    const ds_BodyId no_extent[2] = { b, c };
    for (u32 i = 0; i < 2; ++i)
    {
        const struct ds_Body *body = ds_BodyLookup(&pipeline, no_extent[i]).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[body->set].body_sim_pool.buf + body->sim;
        TEST_NOT_ZERO(sim->min_extent == F32_MAX_POSITIVE_NORMAL && sim->max_extent.x == 0.0f && sim->max_extent.y == 0.0f && sim->max_extent.z == 0.0f);
    }

    /* a kinematic body: the sphere 2 m along x from its origin */
    const struct ds_BodyPrefab kinematic_prefab = { .motion = DS_MOTION_KINEMATIC };
    const ds_BodyId kinematic = ds_BodyAdd(&pipeline, &kinematic_prefab, &t_world, 3);
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, prefab + 0, t + 0, kinematic, 0, 0, 0, DS_EXTERNAL_ID_NULL)));
    {
        const struct ds_Body *body = ds_BodyLookup(&pipeline, kinematic).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[body->set].body_sim_pool.buf + body->sim;
        TEST_NOT_ZERO(DynamicsTestNear(sim->min_extent, 0.5f, 1.0f));
        TEST_NOT_ZERO(DynamicsTestNear(sim->max_extent.x, 2.5f, 1.0f) && DynamicsTestNear(sim->max_extent.y, 0.5f, 1.0f) && DynamicsTestNear(sim->max_extent.z, 0.5f, 1.0f));
    }

    /* a small sensor makes its body fast */
    pipeline.config_pending.solver.gravity = V3Zero();
    ds_DynamicsConfigUpdatePending(&pipeline);
    struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL };
    box_src.hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f));
    struct c_Shape small_src = { .type = C_SHAPE_CONVEX_HULL };
    small_src.hull = DcelBox(&mem, V3(0.05f, 0.05f, 0.05f));
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("extent_box"), &box_src).index;
    const u32 small_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("extent_small"), &small_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .friction = 0.5f,
    };
    const struct ds_ShapePrefab small_sensor_prefab =
    {
        .cshape = small_cshape,
        .density = 1.0f,
        .friction = 0.5f,
        .pool_flags = DS_SHAPE_SENSOR,
    };

    const ds_Transform t_identity = ds_TransformIdentity();
    ds_BodyId mover[2];
    for (u32 i = 0; i < 2; ++i)
    {
        const ds_TransformWorld t_mover = { .rotation = QIdentity(), .position = V3F64(20.0 + 10.0*(f64) i, 0.0, 0.0) };
        mover[i] = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_mover, 4 + i);
        ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, mover[i], 0, 0, 0, DS_EXTERNAL_ID_NULL);
        ds_BodyVelocitySet(&pipeline, mover[i], V3(3.6f, 0.0f, 0.0f), V3Zero());
    }
    ds_ShapeAdd(&pipeline, &small_sensor_prefab, &t_identity, mover[1], 0, 0, 0, DS_EXTERNAL_ID_NULL);

    SnapshotTestTick(&pipeline);
    u32 fast[2];
    for (u32 i = 0; i < 2; ++i)
    {
        const struct ds_Body *body = ds_BodyLookup(&pipeline, mover[i]).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[body->set].body_sim_pool.buf + body->sim;
        fast[i] = (sim->flags & BODY_FLAG_FAST) >> BODY_FLAG_FAST_BIT;
    }
    if (fast[0] || !fast[1])
    {
        fprintf(stdout, "    fast: %u for the box alone, %u with the small sensor (0, 1 expected)\n", fast[0], fast[1]);
    }
    TEST_NOT_ZERO(!fast[0] && fast[1]);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

#define GRAVITY_SCALE_TEST_TICKS    10

/*
The body prefab's gravity_scale, in free fall under the default gravity for GRAVITY_SCALE_TEST_TICKS ticks, 5 m
apart: dynamic boxes (half width 0.25, centred on their origin) with scale 1, 2 and 0, and a dynamic body with only
a sensor (no mass), scale 1, moving at 1 m/s along x. Checked: the scale-2 box's velocity is exactly twice the
scale-1 box's (the scale and the step are powers of two apart); the scale-0 box and the massless body keep their
height exactly, the massless body's vertical velocity stays 0; a snapshot restores every body's scale.
*/
static struct test_Output DynamicsGravityScaleTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);

    struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL };
    box_src.hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f));
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("gravity_scale_box"), &box_src).index;
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .friction = 0.5f,
    };
    const struct ds_ShapePrefab sensor_prefab =
    {
        .cshape = box_cshape,
        .density = 1.0f,
        .friction = 0.5f,
        .pool_flags = DS_SHAPE_SENSOR,
    };

    const f32 scale[4] = { 1.0f, 2.0f, 0.0f, 1.0f };
    const ds_Transform t_identity = ds_TransformIdentity();
    ds_BodyId body[4];
    for (u32 k = 0; k < 4; ++k)
    {
        const struct ds_BodyPrefab prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = scale[k] };
        const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64(5.0*(f64) k, 0.0, 0.0) };
        body[k] = ds_BodyAdd(&pipeline, &prefab, &t_world, k);
        const struct ds_ShapePrefab *shape_prefab = (k == 3) ? &sensor_prefab : &box_prefab;
        ds_ShapeAdd(&pipeline, shape_prefab, &t_identity, body[k], 0, 0, 0, DS_EXTERNAL_ID_NULL);
    }
    ds_BodyVelocitySet(&pipeline, body[3], V3(1.0f, 0.0f, 0.0f), V3Zero());

    for (u32 tick = 0; tick < GRAVITY_SCALE_TEST_TICKS; ++tick)
    {
        SnapshotTestTick(&pipeline);
    }

    const struct ds_BodySim *sim[4];
    for (u32 k = 0; k < 4; ++k)
    {
        const struct ds_Body *b = ds_BodyLookup(&pipeline, body[k]).address;
        sim[k] = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
    }

    const struct ds_Body *b0 = ds_BodyLookup(&pipeline, body[0]).address;
    const struct ds_Body *b1 = ds_BodyLookup(&pipeline, body[1]).address;
    const struct ds_Body *b3 = ds_BodyLookup(&pipeline, body[3]).address;
    const v3 v0 = pipeline.solver_set_pool.buf[b0->set].body_compute_pool.buf[b0->sim].linear_velocity;
    const v3 v1 = pipeline.solver_set_pool.buf[b1->set].body_compute_pool.buf[b1->sim].linear_velocity;
    const v3 v_massless = pipeline.solver_set_pool.buf[b3->set].body_compute_pool.buf[b3->sim].linear_velocity;
    const u32 doubled = v0.y < 0.0f && v1.x == 2.0f*v0.x && v1.y == 2.0f*v0.y && v1.z == 2.0f*v0.z;
    if (!doubled)
    {
        fprintf(stdout, "    velocity (%g, %g, %g) at scale 1, (%g, %g, %g) at scale 2\n", v0.x, v0.y, v0.z, v1.x, v1.y, v1.z);
    }
    TEST_NOT_ZERO(doubled);

    const u32 held = sim[2]->world.position.y == 0.0 && sim[3]->world.position.y == 0.0 && v_massless.y == 0.0f && v_massless.x > 0.0f;
    if (!held)
    {
        fprintf(stdout, "    heights %g (scale 0), %g (no mass); the massless body's velocity (%g, %g, %g)\n",
                sim[2]->world.position.y, sim[3]->world.position.y, v_massless.x, v_massless.y, v_massless.z);
    }
    TEST_NOT_ZERO(held);

    ArenaPushRecord(&mem);
    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    const u32 restored = ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external);
    TEST_NOT_ZERO(restored);
    if (restored)
    {
        for (u32 k = 0; k < 4; ++k)
        {
            const struct ds_Body *b = ds_BodyLookup(&copy, body[k]).address;
            const struct ds_BodySim *copy_sim = copy.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
            TEST_NOT_ZERO(copy_sim->gravity_scale == scale[k]);
        }
        ds_DynamicsDealloc(&copy);
    }
    ArenaPopRecord(&mem);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

/*
Fast check, one tick without gravity, the bodies far apart. A 1 m box at rest is not fast; one at 30 m/s moves
0.5 m, over half its min_extent 0.5, and is. A 4 x 0.2 x 0.2 m stick (min_extent 0.1, max_extent (2, 0.1, 0.1))
spinning at 3 rad/s about its long axis has the per-axis speed bound |(0, 0.3, 0.3)| = 0.42 m/s, 0.007 m per tick:
not fast. About a short axis the bound is |(0.3, 0, 6)| = 6.0 m/s, 0.1 m per tick: fast (a scalar max extent,
3 * 2.005 / 60 = 0.1 m, would flag both). With enable_continuous off nothing is fast.
*/
static struct test_Output DynamicsFastCheckTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.gravity = V3Zero();
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const struct dynamics_TestBox box[4] =
    {
        { .position = V3(0.0f, 10.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(10.0f, 10.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(20.0f, 10.0f, 0.0f), .rotation = QIdentity(), .hw = V3(2.0f, 0.1f, 0.1f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(30.0f, 10.0f, 0.0f), .rotation = QIdentity(), .hw = V3(2.0f, 0.1f, 0.1f), .dynamic = 1, .friction = 0.5f },
    };
    const v3 linear_velocity[4] = { V3Zero(), V3(30.0f, 0.0f, 0.0f), V3Zero(), V3Zero() };
    const v3 angular_velocity[4] = { V3Zero(), V3Zero(), V3(3.0f, 0.0f, 0.0f), V3(0.0f, 3.0f, 0.0f) };
    const u32 fast[4] = { 0, 1, 0, 1 };
    ds_BodyId body[4];
    for (u32 i = 0; i < 4; ++i)
    {
        body[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, box + i, (v3f64) { 0 }, i);
        const struct ds_Body *b = ds_BodyLookup(&pipeline, body[i]).address;
        struct ds_BodyCompute *compute = pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf + b->sim;
        compute->linear_velocity = linear_velocity[i];
        compute->angular_velocity = angular_velocity[i];
    }

    ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
    for (u32 i = 0; i < 4; ++i)
    {
        const struct ds_Body *b = ds_BodyLookup(&pipeline, body[i]).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
        TEST_EQUAL(fast[i], (sim->flags & BODY_FLAG_FAST) >> BODY_FLAG_FAST_BIT);
    }

    pipeline.config_pending.solver.enable_continuous = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
    for (u32 i = 0; i < 4; ++i)
    {
        const struct ds_Body *b = ds_BodyLookup(&pipeline, body[i]).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
        TEST_EQUAL(0u, sim->flags & BODY_FLAG_FAST);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

/********************************** contacts (ds_contact.c) **********************************/

/*
Contacts: two dynamic boxes resting on a static ground after one tick; the pair's contacts are found by key and by
id, the shapes list them, the bodies share an island, the validation holds; removing a body takes its contacts with
it, its ids die, and the rest validates.
*/
static struct test_Output DynamicsContactTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* ground, and two unit boxes side by side on it, overlapping each other slightly */
    const struct dynamics_TestBox box[3] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(5.0f, 1.0f, 5.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(-0.49f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.49f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId body[3];
    for (u32 i = 0; i < 3; ++i)
    {
        body[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, box + i, (v3f64) { 0 }, i);
    }
    ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
    ds_PoolFlush(pipeline.event_pool);
    DLLFlush(pipeline.event_list);
    ds_ContactValidateAll(&pipeline);

    /* the pair's contact by key and by id */
    const struct ds_Body *b1 = ds_BodyLookup(&pipeline, body[1]).address;
    const struct ds_Body *b2 = ds_BodyLookup(&pipeline, body[2]).address;
    TEST_NOT_ZERO(b1 && b2 && b1->shape_list.count == 1 && b2->shape_list.count == 1);
    const u32 s1 = b1->shape_list.first, s2 = b2->shape_list.first;
    const struct ds_ContactKey key = ds_ContactKeyCanonical(s2, s1);
    TEST_NOT_ZERO(key.shape[0] < key.shape[1] && ds_ContactKeyEquivalence(key, ds_ContactKeyCanonical(s1, s2)));
    const struct slot found = ds_ContactKeyLookup(&pipeline, key);
    const struct ds_Contact *c = found.address;
    TEST_NOT_ZERO(c != NULL && ds_ContactKeyEquivalence(c->key, key));
    const ds_ContactId contact_id = ds_ContactIdInit(found.index, c->generation);
    TEST_NOT_ZERO(ds_ContactLookup(&pipeline, contact_id).address == c);
    TEST_NOT_ZERO(ds_ContactLookup(&pipeline, ds_ContactIdNextGeneration(contact_id)).address == NULL);
    TEST_NOT_ZERO(ds_ContactLookup(&pipeline, ds_ContactIdNull()).address == NULL);

    /* the shapes list it (each with the ground's contact too), and the touching boxes share an island */
    const struct ds_Shape *shape1 = pipeline.shape_pool.buf + s1;
    const struct ds_Shape *shape2 = pipeline.shape_pool.buf + s2;
    TEST_NOT_ZERO(shape1->contact_list.count == 2 && shape2->contact_list.count == 2);
    TEST_NOT_ZERO(pipeline.contact_narrow_pool.buf[found.index].count > 0 && c->set == SOLVER_SET_NULL && c->color != CG_INVALID_COLOR);
    TEST_NOT_ZERO(b1->island == b2->island && c->island == b1->island);
    TEST_NOT_ZERO(pipeline.contact_pool.count == 3);

    /* removing box 2 takes its contacts: box 1 keeps the ground's */
    ds_BodyRemove(&mem, &pipeline, body[2]);
    ds_ContactValidateAll(&pipeline);
    TEST_NOT_ZERO(ds_ContactLookup(&pipeline, contact_id).address == NULL && ds_ContactKeyLookup(&pipeline, key).address == NULL);
    TEST_NOT_ZERO(shape1->contact_list.count == 1 && pipeline.contact_pool.count == 1);
    ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
    ds_PoolFlush(pipeline.event_pool);
    DLLFlush(pipeline.event_list);
    ds_ContactValidateAll(&pipeline);
    TEST_NOT_ZERO(pipeline.contact_pool.count == 1 && ds_BodyLookup(&pipeline, body[1]).address != NULL);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}


/********************************** islands (ds_island.c) **********************************/

/*
Islands: a lone dynamic body's island; its id dies with the body and a body in the reused slot gets another
generation; three boxes in a row share one island, and removing the middle one splits the rest into two valid
islands on the next tick.
*/
static struct test_Output DynamicsIslandTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* a lone body: its island, its island's id, and the id's death */
    const struct dynamics_TestBox lone = { .position = V3(0.0f, 10.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f };
    const ds_BodyId a = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &lone, (v3f64) { 0 }, 0);
    const struct ds_Body *body_a = ds_BodyLookup(&pipeline, a).address;
    const u32 island_a = body_a->island;
    const ds_IslandId island_a_id = pipeline.island_pool.buf[island_a].id;
    TEST_NOT_ZERO(ds_IslandLookup(&pipeline, island_a_id).index == island_a);
    TEST_NOT_ZERO(ds_IslandLookup(&pipeline, ds_IslandIdNextGeneration(island_a_id)).address == NULL);
    TEST_NOT_ZERO(ds_IslandLookup(&pipeline, ds_IslandIdNull()).address == NULL);
    ds_IslandValidateAll(&pipeline);

    ds_BodyRemove(&mem, &pipeline, a);
    TEST_NOT_ZERO(pipeline.island_pool.count == 0 && ds_IslandLookup(&pipeline, island_a_id).address == NULL);
    const ds_BodyId b = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &lone, (v3f64) { 0 }, 1);
    const struct ds_Body *body_b = ds_BodyLookup(&pipeline, b).address;
    const ds_IslandId island_b_id = pipeline.island_pool.buf[body_b->island].id;
    if (ds_IslandIdEqual(island_b_id, island_a_id) || ds_IslandLookup(&pipeline, island_a_id).address != NULL)
    {
        fprintf(stderr, "island: the removed island's id %llx is alive again as %llx\n", (long long unsigned int) island_a_id.val, (long long unsigned int) island_b_id.val);
        TEST_FAILURE;
    }
    ds_BodyRemove(&mem, &pipeline, b);

    /* three boxes in a row on a ground: one island; without the middle one, two */
    const struct dynamics_TestBox row[4] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(8.0f, 1.0f, 8.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(-0.98f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.98f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId body[4];
    for (u32 i = 0; i < 4; ++i)
    {
        body[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, row + i, (v3f64) { 0 }, 2 + i);
    }
    ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
    ds_PoolFlush(pipeline.event_pool);
    DLLFlush(pipeline.event_list);
    ds_IslandValidateAll(&pipeline);
    const struct ds_Body *left = ds_BodyLookup(&pipeline, body[1]).address;
    const struct ds_Body *middle = ds_BodyLookup(&pipeline, body[2]).address;
    const struct ds_Body *right = ds_BodyLookup(&pipeline, body[3]).address;
    TEST_NOT_ZERO(left->island == middle->island && middle->island == right->island);
    TEST_NOT_ZERO(pipeline.island_pool.buf[left->island].body_list.count == 3 && pipeline.island_pool.count == 1);

    ds_BodyRemove(&mem, &pipeline, body[2]);
    /* with sleeping on, the pipeline splits a flagged island once its bodies have rested for the sleep time threshold: let them settle */
    for (u32 t = 0; t < 600 && pipeline.island_pool.count < 2; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        ds_PoolFlush(pipeline.event_pool);
        DLLFlush(pipeline.event_list);
        ds_IslandValidateAll(&pipeline);
    }
    TEST_NOT_ZERO(left->island != right->island && pipeline.island_pool.count == 2);
    TEST_NOT_ZERO(pipeline.island_pool.buf[left->island].body_list.count == 1 && pipeline.island_pool.buf[right->island].body_list.count == 1);
    TEST_NOT_ZERO(pipeline.island_pool.buf[left->island].contact_list.count == 1 && pipeline.island_pool.buf[right->island].contact_list.count == 1);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* the solver sets' sleep and wake bookkeeping (file comment) */
static struct test_Output DynamicsSleepTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* a ground, a two-box stack and a lone box: two islands that fall asleep */
    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    const struct dynamics_TestBox scene[4] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(-4.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(-4.0f, 1.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(4.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[4];
    for (u32 i = 0; i < 4; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const struct ds_Body *bottom = ds_BodyLookup(&pipeline, id[1]).address;
    const struct ds_Body *top = ds_BodyLookup(&pipeline, id[2]).address;
    const struct ds_Body *lone = ds_BodyLookup(&pipeline, id[3]).address;
    const u32 bottom_index = ds_BodyLookup(&pipeline, id[1]).index;

    u32 t;
    for (t = 0; t < 600 && (bottom->set < SOLVER_SET_SLEEPING_FIRST || lone->set < SOLVER_SET_SLEEPING_FIRST); ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600);
    TEST_NOT_ZERO(top->set == bottom->set && bottom->set != lone->set);
    TEST_NOT_ZERO(SnapshotTestSleepingSetCount(&pipeline) == 2);

    /* the active set is empty; each sleeping set holds one island and its bodies' simulation state without compute state, in one arena; its contacts only name it */
    const struct ds_SolverSet *active = pipeline.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    TEST_NOT_ZERO(active->island_pool.count == 0 && active->body_sim_pool.count == 0 && active->body_compute_pool.count == 0);
    for (u32 i = SOLVER_SET_SLEEPING_FIRST; i < pipeline.solver_set_pool.count_max; ++i)
    {
        const struct ds_SolverSet *set = pipeline.solver_set_pool.buf + i;
        if (!ds_PoolSlotAllocated(set))
        {
            continue;
        }
        TEST_NOT_ZERO(set->island_pool.count == 1 && set->mem.mem_size != 0);
        const struct ds_Island *island = pipeline.island_pool.buf + set->island_pool.buf[0];
        TEST_NOT_ZERO(island->set == i && island->set_island_index == 0);
        TEST_NOT_ZERO(set->body_sim_pool.count == island->body_list.count && set->body_compute_pool.count == 0);
        TEST_NOT_ZERO(set->contact_pool.count == 0 && DynamicsTestSetContactCount(&pipeline, i) == island->contact_list.count);
        ds_SolverSetValidate(&pipeline, i);
    }
    ds_IslandValidateAll(&pipeline);
    const struct ds_SolverSet *stack_set = pipeline.solver_set_pool.buf + bottom->set;
    const struct ds_SolverSet *lone_set = pipeline.solver_set_pool.buf + lone->set;
    TEST_NOT_ZERO(stack_set->body_sim_pool.count == 2 && DynamicsTestSetContactCount(&pipeline, bottom->set) == 2);
    TEST_NOT_ZERO(lone_set->body_sim_pool.count == 1 && DynamicsTestSetContactCount(&pipeline, lone->set) == 1);
    TEST_NOT_ZERO(stack_set->body_sim_pool.buf[bottom->sim].body == bottom_index);

    /* waking a set that is not sleeping is a no-op */
    ds_SolverSetWakeUp(&pipeline, SOLVER_SET_ACTIVE);
    ds_SolverSetWakeUp(&pipeline, SOLVER_SET_STATIC);
    ds_SolverSetWakeUp(&pipeline, SOLVER_SET_NULL);
    active = pipeline.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    TEST_NOT_ZERO(SnapshotTestSleepingSetCount(&pipeline) == 2 && active->body_sim_pool.count == 0);

    /* removing the top box wakes the stack's set: the bottom box is active again with fresh compute state and a reset sleep timer; the lone box still sleeps */
    const u32 stack_set_index = bottom->set;
    ds_BodyRemove(&mem, &pipeline, id[2]);
    active = pipeline.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    TEST_NOT_ZERO(!ds_PoolSlotAllocated(pipeline.solver_set_pool.buf + stack_set_index));
    TEST_NOT_ZERO(bottom->set == SOLVER_SET_ACTIVE && lone->set >= SOLVER_SET_SLEEPING_FIRST);
    TEST_NOT_ZERO(active->body_sim_pool.count == 1 && active->body_compute_pool.count == 1 && active->island_pool.count == 1);
    TEST_NOT_ZERO(active->body_sim_pool.buf[bottom->sim].body == bottom_index && bottom->low_velocity_time == 0.0f);
    ds_SolverSetValidate(&pipeline, SOLVER_SET_ACTIVE);
    ds_IslandValidateAll(&pipeline);

    /* the bottom box rests and sleeps again, into the freed set slot */
    for (t = 0; t < 600 && bottom->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && bottom->set == stack_set_index && SnapshotTestSleepingSetCount(&pipeline) == 2);

    /* disabling sleeping wakes everything */
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    SnapshotTestTick(&pipeline);
    active = pipeline.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    TEST_NOT_ZERO(SnapshotTestSleepingSetCount(&pipeline) == 0 && bottom->set == SOLVER_SET_ACTIVE && lone->set == SOLVER_SET_ACTIVE);
    TEST_NOT_ZERO(active->body_sim_pool.count == 2 && active->body_compute_pool.count == 2 && active->island_pool.count == 2);
    ds_SolverSetValidate(&pipeline, SOLVER_SET_ACTIVE);
    ds_IslandValidateAll(&pipeline);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/*
 * The broadphase after the dirty-set change: once every island sleeps, no shape queries (the dirty set is empty
 * after a tick) and the sleeping contacts persist; a box dropped onto the sleeping stack, with a larger body
 * index than every sleeping body, is paired with the top box by its own query and wakes the stack through that
 * contact; the three then rest and sleep as one island.
 */
static struct test_Output DynamicsWakeByContactTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    const struct dynamics_TestBox scene[4] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(0.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.0f, 1.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.0f, 4.0f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[4];
    for (u32 i = 0; i < 3; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const struct ds_Body *bottom = ds_BodyLookup(&pipeline, id[1]).address;
    const struct ds_Body *top = ds_BodyLookup(&pipeline, id[2]).address;

    u32 t;
    for (t = 0; t < 600 && bottom->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && top->set == bottom->set);
    const u32 stack_set_index = bottom->set;
    TEST_NOT_ZERO(DynamicsTestSetContactCount(&pipeline, stack_set_index) == 2);

    /* asleep: nothing is dirty after a tick, and the sleeping contacts stay */
    for (t = 0; t < 60; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    u64 dirty_bits = 0;
    for (u64 block = 0; block < pipeline.shape_dirty_set.block_count; ++block)
    {
        dirty_bits |= pipeline.shape_dirty_set.bits[block];
    }
    TEST_NOT_ZERO(dirty_bits == 0);
    TEST_NOT_ZERO(bottom->set == stack_set_index && DynamicsTestSetContactCount(&pipeline, stack_set_index) == 2);

    /* the dropped box has the largest body index: its own query must report the pair with the sleeping top box */
    id[3] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + 3, (v3f64) { 0 }, 3);
    const struct ds_Body *dropped = ds_BodyLookup(&pipeline, id[3]).address;
    TEST_NOT_ZERO(ds_BodyLookup(&pipeline, id[3]).index > ds_BodyLookup(&pipeline, id[2]).index);
    for (t = 0; t < 600 && bottom->set != SOLVER_SET_ACTIVE; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && top->set == SOLVER_SET_ACTIVE && dropped->set == SOLVER_SET_ACTIVE);
    const struct ds_ContactKey key = ds_ContactKeyCanonical((u32) dropped->shape_list.first, (u32) top->shape_list.first);
    TEST_NOT_ZERO(ds_ContactKeyLookup(&pipeline, key).address != NULL);
    ds_IslandValidateAll(&pipeline);

    /* the three rest and sleep as one island */
    for (t = 0; t < 900 && dropped->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 900 && dropped->set == bottom->set && top->set == bottom->set);
    TEST_NOT_ZERO(SnapshotTestSleepingSetCount(&pipeline) == 1);
    ds_SolverSetValidate(&pipeline, bottom->set);
    ds_IslandValidateAll(&pipeline);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* Index of the contact between the first shapes of the two bodies; U32_MAX if there is none */
static u32 DynamicsTestContactIndex(const struct ds_Dynamics *pipeline, const ds_BodyId body0, const ds_BodyId body1)
{
    const struct ds_Body *b0 = ds_BodyLookup(pipeline, body0).address;
    const struct ds_Body *b1 = ds_BodyLookup(pipeline, body1).address;
    return ds_ContactKeyLookup(pipeline, ds_ContactKeyCanonical(b0->shape_list.first, b1->shape_list.first)).index;
}

/*
 * Parking: a sleeping island's non-touching contacts whose other body is static or asleep leave the active set for
 * the disabled set. Two boxes 3 cm apart under a plank (one island; the boxes' contact does not touch) and a box 3 cm
 * from a static wall (its own island) fall asleep: both non-touching contacts are disabled with the partial sleeping
 * bit clear, the touching ones name their island's set, and the active set holds no contact. Waking the lone box
 * returns its wall contact to the active set with the bit set (static XOR awake); waking the plank's island returns
 * the boxes' contact with the bit clear and its touching contacts to the graph. Both islands sleep and park again.
 * A contact created between two sleeping bodies starts in the disabled set; a shape added to the sleeping lone box
 * wakes it, and its wall contacts are active with the bit set.
 */
static struct test_Output DynamicsParkingTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* ground, wall, two boxes 3 cm apart under a plank, a lone box 3 cm from the wall */
    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    const struct dynamics_TestBox scene[6] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(3.0f, 1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 1.0f, 1.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(-0.515f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.515f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.0f, 1.25f, 0.0f), .rotation = QIdentity(), .hw = V3(1.0f, 0.25f, 0.5f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(1.97f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[6];
    for (u32 i = 0; i < 6; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const struct ds_Body *wall = ds_BodyLookup(&pipeline, id[1]).address;
    const struct ds_Body *box = ds_BodyLookup(&pipeline, id[2]).address;
    const struct ds_Body *lone = ds_BodyLookup(&pipeline, id[5]).address;

    u32 t;
    for (t = 0; t < 600 && (box->set < SOLVER_SET_SLEEPING_FIRST || lone->set < SOLVER_SET_SLEEPING_FIRST); ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && box->set != lone->set);

    /* the non-touching contacts are disabled with the bit clear; the touching box-plank contact names the island's set */
    const u32 boxes = DynamicsTestContactIndex(&pipeline, id[2], id[3]);
    const u32 lone_wall = DynamicsTestContactIndex(&pipeline, id[5], id[1]);
    const u32 box_plank = DynamicsTestContactIndex(&pipeline, id[2], id[4]);
    TEST_NOT_ZERO(boxes != U32_MAX && lone_wall != U32_MAX && box_plank != U32_MAX);
    const struct ds_Contact *c = pipeline.contact_pool.buf + boxes;
    TEST_NOT_ZERO(c->set == SOLVER_SET_DISABLED && !ds_ContactPartialSleepingCheck(c) && pipeline.contact_narrow_pool.buf[boxes].count == 0);
    c = pipeline.contact_pool.buf + lone_wall;
    TEST_NOT_ZERO(c->set == SOLVER_SET_DISABLED && !ds_ContactPartialSleepingCheck(c) && pipeline.contact_narrow_pool.buf[lone_wall].count == 0);
    c = pipeline.contact_pool.buf + box_plank;
    TEST_NOT_ZERO(c->set == box->set && !ds_ContactPartialSleepingCheck(c));
    const struct ds_SolverSet *active = pipeline.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    const struct ds_SolverSet *disabled = pipeline.solver_set_pool.buf + SOLVER_SET_DISABLED;
    TEST_NOT_ZERO(active->contact_pool.count == 0 && disabled->contact_pool.count == 2);
    ds_ContactValidateAll(&pipeline);

    /* waking the lone box returns its wall contact to the active set with the bit set */
    ds_SolverSetWakeUp(&pipeline, lone->set);
    c = pipeline.contact_pool.buf + lone_wall;
    TEST_NOT_ZERO(lone->set == SOLVER_SET_ACTIVE && c->set == SOLVER_SET_ACTIVE && ds_ContactPartialSleepingCheck(c));
    c = pipeline.contact_pool.buf + boxes;
    TEST_NOT_ZERO(c->set == SOLVER_SET_DISABLED);
    ds_ContactValidateAll(&pipeline);

    /* waking the plank's island returns the boxes' contact with the bit clear, and its touching contacts to the graph */
    ds_SolverSetWakeUp(&pipeline, box->set);
    c = pipeline.contact_pool.buf + boxes;
    TEST_NOT_ZERO(box->set == SOLVER_SET_ACTIVE && c->set == SOLVER_SET_ACTIVE && !ds_ContactPartialSleepingCheck(c));
    c = pipeline.contact_pool.buf + box_plank;
    TEST_NOT_ZERO(c->set == SOLVER_SET_NULL && c->color != CG_INVALID_COLOR);
    active = pipeline.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    disabled = pipeline.solver_set_pool.buf + SOLVER_SET_DISABLED;
    TEST_NOT_ZERO(active->contact_pool.count == 2 && disabled->contact_pool.count == 0);
    ds_ContactValidateAll(&pipeline);

    /* both islands sleep and park again */
    for (t = 0; t < 600 && (box->set < SOLVER_SET_SLEEPING_FIRST || lone->set < SOLVER_SET_SLEEPING_FIRST); ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600);
    c = pipeline.contact_pool.buf + boxes;
    TEST_NOT_ZERO(c->set == SOLVER_SET_DISABLED && !ds_ContactPartialSleepingCheck(c));
    c = pipeline.contact_pool.buf + lone_wall;
    TEST_NOT_ZERO(c->set == SOLVER_SET_DISABLED && !ds_ContactPartialSleepingCheck(c));
    active = pipeline.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    disabled = pipeline.solver_set_pool.buf + SOLVER_SET_DISABLED;
    TEST_NOT_ZERO(active->contact_pool.count == 0 && disabled->contact_pool.count == 2);

    /* a contact created between two sleeping bodies (the lone box and the plank) starts disabled with the bit clear */
    const struct ds_Body *plank = ds_BodyLookup(&pipeline, id[4]).address;
    TEST_NOT_ZERO(DynamicsTestContactIndex(&pipeline, id[5], id[4]) == U32_MAX);
    const u32 lone_plank = ds_ContactTryAdd(&pipeline, ds_ContactKeyCanonical(lone->shape_list.first, plank->shape_list.first)).index;
    TEST_NOT_ZERO(lone_plank != U32_MAX);
    c = pipeline.contact_pool.buf + lone_plank;
    TEST_NOT_ZERO(c->set == SOLVER_SET_DISABLED && !ds_ContactPartialSleepingCheck(c));
    ds_ContactValidateAll(&pipeline);

    /* a shape added to the sleeping lone box beside the wall wakes it: its wall contacts are active with the bit set */
    const struct c_Shape src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, hw) };
    const struct slot cshape = c_ShapeDBAdd(&cshape_db, Utf8Format(&mem, "box_upper"), &src);
    const struct ds_ShapePrefab shape_prefab = { .cshape = cshape.index, .density = 1.0f, .friction = 0.5f };
    const ds_Transform t_local = { .rotation = QIdentity(), .position = V3(0.0f, 1.03f, 0.0f) };
    const ds_ShapeId upper = ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, id[5], 0, 0, 0, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(lone->set == SOLVER_SET_ACTIVE && box->set >= SOLVER_SET_SLEEPING_FIRST);
    SnapshotTestTick(&pipeline);
    const u32 upper_wall = ds_ContactKeyLookup(&pipeline, ds_ContactKeyCanonical(ds_ShapeLookup(&pipeline, upper).index, wall->shape_list.first)).index;
    TEST_NOT_ZERO(upper_wall != U32_MAX);
    c = pipeline.contact_pool.buf + upper_wall;
    TEST_NOT_ZERO(c->set == SOLVER_SET_ACTIVE && ds_ContactPartialSleepingCheck(c));
    c = pipeline.contact_pool.buf + lone_wall;
    TEST_NOT_ZERO(c->set == SOLVER_SET_ACTIVE && ds_ContactPartialSleepingCheck(c));
    ds_ContactValidateAll(&pipeline);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* sleeping just switched off: no sleeping set, nothing parked, every rest timer zero, the contacts' sets and bits valid */
static u32 SleepToggleTestAwake(const struct ds_Dynamics *pipeline)
{
    u32 ok = (SnapshotTestSleepingSetCount(pipeline) == 0);
    ok &= (pipeline->solver_set_pool.buf[SOLVER_SET_DISABLED].contact_pool.count == 0);
    for (u32 i = 0; i < pipeline->body_pool.count_max; ++i)
    {
        const struct ds_Body *body = pipeline->body_pool.buf + i;
        ok &= (!ds_PoolSlotAllocated(body) || body->low_velocity_time == 0.0f);
    }
    ds_ContactValidateAll(pipeline);
    ds_IslandValidateAll(pipeline);
    return ok;
}

/* sleeping switched off over parked contacts, on a restored copy and on the original, and back on (file comment) */
static struct test_Output DynamicsSleepToggleTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* the parking scene: ground, wall, two boxes 3 cm apart under a plank, a lone box 3 cm from the wall */
    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    const struct dynamics_TestBox scene[6] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(3.0f, 1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 1.0f, 1.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(-0.515f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.515f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.0f, 1.25f, 0.0f), .rotation = QIdentity(), .hw = V3(1.0f, 0.25f, 0.5f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(1.97f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[6];
    for (u32 i = 0; i < 6; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const struct ds_Body *box = ds_BodyLookup(&pipeline, id[2]).address;
    const struct ds_Body *box_right = ds_BodyLookup(&pipeline, id[3]).address;
    const struct ds_Body *lone = ds_BodyLookup(&pipeline, id[5]).address;

    u32 t;
    for (t = 0; t < 600 && (box->set < SOLVER_SET_SLEEPING_FIRST || lone->set < SOLVER_SET_SLEEPING_FIRST); ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && SnapshotTestSleepingSetCount(&pipeline) == 2 && pipeline.solver_set_pool.buf[SOLVER_SET_DISABLED].contact_pool.count == 2);

    /* a copy restored from the sleeping scene, switched off: everything awake, nothing parked */
    ArenaPushRecord(&mem);
    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    const u32 restored = ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external);
    TEST_NOT_ZERO(restored);
    TEST_NOT_ZERO(SnapshotTestSleepingSetCount(&copy) == 2 && copy.solver_set_pool.buf[SOLVER_SET_DISABLED].contact_pool.count == 2);
    ds_DynamicsConfigPush(&copy);
    copy.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&copy);
    TEST_NOT_ZERO(SleepToggleTestAwake(&copy));
    ds_DynamicsDealloc(&copy);
    ArenaPopRecord(&mem);
    ds_DynamicsConfigPush(&pipeline);

    /* the original with the lone box awake and partly rested, switched off: its timer is zeroed too */
    ds_SolverSetWakeUp(&pipeline, lone->set);
    for (t = 0; t < 10; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(lone->set == SOLVER_SET_ACTIVE && lone->low_velocity_time > 0.0f && box->set >= SOLVER_SET_SLEEPING_FIRST);
    TEST_NOT_ZERO(pipeline.solver_set_pool.buf[SOLVER_SET_DISABLED].contact_pool.count == 1);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    TEST_NOT_ZERO(SleepToggleTestAwake(&pipeline));

    /* sleeping off: without the plank its boxes are an island with removed constraints; two seconds of rest neither time, split nor sleep it */
    ds_BodyRemove(&mem, &pipeline, id[4]);
    TEST_NOT_ZERO(box->island == box_right->island && pipeline.island_pool.buf[box->island].constraint_remove_count > 0);
    u32 quiet = 1;
    for (t = 0; t < 120; ++t)
    {
        SnapshotTestTick(&pipeline);
        quiet &= (ds_IslandIdNullCheck(pipeline.island_to_split) && box->low_velocity_time == 0.0f && lone->low_velocity_time == 0.0f);
    }
    TEST_NOT_ZERO(quiet && box->island == box_right->island && SnapshotTestSleepingSetCount(&pipeline) == 0);

    /* back on: the timers start from zero, so the boxes' island is split and both sleep only after the threshold */
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);
    const u32 threshold_ticks = (u32) (pipeline.config.solver.sleep_time_threshold * 60.0f);
    for (t = 0; t < 600 && (box->set < SOLVER_SET_SLEEPING_FIRST || box_right->set < SOLVER_SET_SLEEPING_FIRST); ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && t >= threshold_ticks && box->island != box_right->island && box->set != box_right->set);
    TEST_NOT_ZERO(lone->set >= SOLVER_SET_SLEEPING_FIRST && pipeline.solver_set_pool.buf[SOLVER_SET_DISABLED].contact_pool.count == 2);
    ds_ContactValidateAll(&pipeline);
    ds_IslandValidateAll(&pipeline);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/*
 * A static shape added into resting dynamic shapes: static shapes never query the broadphase and a resting shape is
 * not dirty, so ds_ShapeAdd pairs them itself. A sleeping box, and then an awake resting box (sleeping disabled, its
 * shape not dirty), each get a static wall added 5 cm into them: right after the add the contact exists in the
 * active set with the partial sleeping bit set and the box is awake; the next tick finds it touching and colours it.
 */
static struct test_Output DynamicsStaticShapeAddTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* ground, two resting boxes, and the two walls added later, each 5 cm into one box */
    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    const struct dynamics_TestBox scene[5] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(0.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(5.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.95f, 1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 1.0f, 1.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(5.95f, 1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 1.0f, 1.0f), .dynamic = 0, .friction = 0.5f },
    };
    ds_BodyId id[5];
    for (u32 i = 0; i < 3; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const struct ds_Body *sleeper = ds_BodyLookup(&pipeline, id[1]).address;
    const struct ds_Body *rester = ds_BodyLookup(&pipeline, id[2]).address;

    u32 t;
    for (t = 0; t < 600 && sleeper->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600);

    /* a wall added into the sleeping box: the contact exists at once, active with the bit set, and the box is awake */
    id[3] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + 3, (v3f64) { 0 }, 3);
    u32 ci = DynamicsTestContactIndex(&pipeline, id[1], id[3]);
    TEST_NOT_ZERO(ci != U32_MAX && sleeper->set == SOLVER_SET_ACTIVE);
    const struct ds_Contact *c = pipeline.contact_pool.buf + ci;
    TEST_NOT_ZERO(c->set == SOLVER_SET_ACTIVE && ds_ContactPartialSleepingCheck(c));
    ds_ContactValidateAll(&pipeline);
    SnapshotTestTick(&pipeline);
    c = pipeline.contact_pool.buf + ci;
    TEST_NOT_ZERO(c->set == SOLVER_SET_NULL && pipeline.contact_narrow_pool.buf[ci].count > 0);

    /* sleeping disabled: the other box is awake and resting, its shape not dirty after a tick */
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    for (t = 0; t < 60; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(rester->set == SOLVER_SET_ACTIVE && !ds_BitSetGet(&pipeline.shape_dirty_set, rester->shape_list.first));

    /* a wall added into the awake resting box: the contact exists at once and touches after a tick */
    id[4] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + 4, (v3f64) { 0 }, 4);
    ci = DynamicsTestContactIndex(&pipeline, id[2], id[4]);
    TEST_NOT_ZERO(ci != U32_MAX);
    c = pipeline.contact_pool.buf + ci;
    TEST_NOT_ZERO(c->set == SOLVER_SET_ACTIVE && ds_ContactPartialSleepingCheck(c));
    SnapshotTestTick(&pipeline);
    c = pipeline.contact_pool.buf + ci;
    TEST_NOT_ZERO(c->set == SOLVER_SET_NULL && pipeline.contact_narrow_pool.buf[ci].count > 0);
    ds_ContactValidateAll(&pipeline);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/*
 * The constraint graph's invariants: every coloured contact and joint is between an active island's bodies, a
 * static colour holds static-dynamic constraints and a dynamic colour dynamic-dynamic ones, no dynamic body has
 * two constraints of one colour, and a colour's body bit set marks exactly the dynamic bodies with a constraint
 * in it. Returns the number of contacts in the colours, or U32_MAX on a violation.
 */
static u32 GraphTestCheck(const struct ds_Dynamics *pipeline)
{
    struct arena *tmp = ArenaPushScratch();
    u32 *colour_count = ArenaPush(tmp, pipeline->body_pool.count_max*sizeof(u32));
    u32 total = 0;
    u32 ok = 1;
    for (u32 c = 0; c < CG_COLOR_COUNT && ok; ++c)
    {
        const struct ds_CGraphColor *colour = pipeline->cgraph.color + c;
        for (u32 i = 0; i < pipeline->body_pool.count_max; ++i)
        {
            colour_count[i] = 0;
        }
        for (u32 i = 0; i < colour->contact_pool.count; ++i)
        {
            const struct ds_Contact *contact = pipeline->contact_pool.buf + colour->contact_pool.buf[i];
            const struct ds_Body *body[2] = { pipeline->body_pool.buf + contact->body[0], pipeline->body_pool.buf + contact->body[1] };
            const u32 dynamic = (ds_BodyDynamicCheck(body[0]) != 0) + (ds_BodyDynamicCheck(body[1]) != 0);
            ok &= (contact->color == c && contact->compute == i && contact->set == SOLVER_SET_NULL);
            ok &= (pipeline->island_pool.buf[contact->island].set == SOLVER_SET_ACTIVE);
            ok &= (c > CG_STATIC_COLOR_LAST || dynamic == 1);
            ok &= (c < CG_DYNAMIC_COLOR_FIRST || c > CG_DYNAMIC_COLOR_LAST || dynamic == 2);
            for (u32 k = 0; k < 2; ++k)
            {
                if (ds_BodyDynamicCheck(body[k]))
                {
                    colour_count[contact->body[k]] += 1;
                }
            }
            total += 1;
        }
        for (u32 i = 0; i < colour->joint_sim_pool.count; ++i)
        {
            const struct ds_Joint *joint = pipeline->joint_pool.buf + colour->joint_sim_pool.buf[i].joint;
            const struct ds_Body *body[2] = { pipeline->body_pool.buf + joint->body[0], pipeline->body_pool.buf + joint->body[1] };
            const u32 dynamic = (ds_BodyDynamicCheck(body[0]) != 0) + (ds_BodyDynamicCheck(body[1]) != 0);
            ok &= (joint->color == c && joint->sim == i && joint->set == SOLVER_SET_NULL);
            ok &= (pipeline->island_pool.buf[joint->island].set == SOLVER_SET_ACTIVE);
            ok &= (c > CG_STATIC_COLOR_LAST || dynamic == 1);
            ok &= (c < CG_DYNAMIC_COLOR_FIRST || c > CG_DYNAMIC_COLOR_LAST || dynamic == 2);
            for (u32 k = 0; k < 2; ++k)
            {
                if (ds_BodyDynamicCheck(body[k]))
                {
                    colour_count[joint->body[k]] += 1;
                }
            }
        }
        if (c == CG_SERIAL_COLOR)
        {
            continue;
        }
        for (u32 i = 0; i < pipeline->body_pool.count_max; ++i)
        {
            ok &= (colour_count[i] <= 1);
            ok &= (ds_BitSetGet(&colour->body_bitset, i) == (colour_count[i] == 1));
        }
    }
    ArenaPopScratch();
    return (ok) ? total : U32_MAX;
}

/* the constraint graph's colouring (file comment) */
static struct test_Output DynamicsGraphTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /*
     * A ground, a three-box row touching along x, and a slab carrying two more small boxes than there are dynamic
     * colours, on a grid of 2.5 m: more neighbours than dynamic colours.
     */
    #define GRAPH_TEST_SLAB_BOXES   (CG_DYNAMIC_COLOR_COUNT + 2)
    #define GRAPH_TEST_SLAB_SIDE    5                           /* grid side: side^2 >= GRAPH_TEST_SLAB_BOXES */
    #define GRAPH_TEST_BOXES        (5 + GRAPH_TEST_SLAB_BOXES)      /* ground, row, slab, small boxes */
    ds_Assert(GRAPH_TEST_SLAB_SIDE*GRAPH_TEST_SLAB_SIDE >= GRAPH_TEST_SLAB_BOXES);
    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    struct dynamics_TestBox scene[GRAPH_TEST_BOXES];
    u32 count = 0;
    scene[count++] = (struct dynamics_TestBox) { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f };
    for (u32 i = 0; i < 3; ++i)
    {
        scene[count++] = (struct dynamics_TestBox) { .position = V3(-8.0f + 0.98f * ((f32) i - 1.0f), 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f };
    }
    const u32 slab = count;
    const f32 slab_hw = 0.5f + 2.5f * 0.5f * (f32) GRAPH_TEST_SLAB_SIDE;
    scene[count++] = (struct dynamics_TestBox) { .position = V3(6.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(slab_hw, 0.5f, slab_hw), .dynamic = 1, .friction = 0.5f };
    for (u32 i = 0; i < GRAPH_TEST_SLAB_BOXES; ++i)
    {
        const f32 x = 6.0f + 2.5f * ((f32) (i % GRAPH_TEST_SLAB_SIDE) - 0.5f * (f32) (GRAPH_TEST_SLAB_SIDE - 1));
        const f32 z = 2.5f * ((f32) (i / GRAPH_TEST_SLAB_SIDE) - 0.5f * (f32) (GRAPH_TEST_SLAB_SIDE - 1));
        scene[count++] = (struct dynamics_TestBox) { .position = V3(x, 1.5f, z), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f };
    }
    ds_Assert(count == GRAPH_TEST_BOXES);
    ds_BodyId id[GRAPH_TEST_BOXES];
    for (u32 i = 0; i < count; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }

    /* after a tick every contact is coloured: 4 with the ground, 2 in the row, one per small box on the slab; at least two of the slab's overflow into the serial colour */
    SnapshotTestTick(&pipeline);
    ds_CGraphValidate(&pipeline);
    TEST_NOT_ZERO(GraphTestCheck(&pipeline) == 6 + GRAPH_TEST_SLAB_BOXES);
    TEST_NOT_ZERO(pipeline.cgraph.color[CG_SERIAL_COLOR].contact_pool.count >= GRAPH_TEST_SLAB_BOXES - CG_DYNAMIC_COLOR_COUNT);
    const u32 slab_index = ds_BodyLookup(&pipeline, id[slab]).index;
    u32 slab_dynamic_colours = 0;
    for (u32 c = CG_DYNAMIC_COLOR_FIRST; c <= CG_DYNAMIC_COLOR_LAST; ++c)
    {
        slab_dynamic_colours += ds_BitSetGet(&pipeline.cgraph.color[c].body_bitset, slab_index);
    }
    TEST_NOT_ZERO(slab_dynamic_colours == CG_DYNAMIC_COLOR_COUNT);

    /* removing the slab takes its contacts out of the colours and clears its bits; the rest stay coloured */
    ds_BodyRemove(&mem, &pipeline, id[slab]);
    ds_CGraphValidate(&pipeline);
    TEST_NOT_ZERO(GraphTestCheck(&pipeline) == 5);
    for (u32 c = 0; c < CG_COLOR_COUNT; ++c)
    {
        TEST_NOT_ZERO(c == CG_SERIAL_COLOR || ds_BitSetGet(&pipeline.cgraph.color[c].body_bitset, slab_index) == 0);
    }

    /* the small boxes land on the ground: static-dynamic contacts for them and the row, the row's two dynamic ones, nothing serial */
    for (u32 t = 0; t < 120; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    ds_CGraphValidate(&pipeline);
    TEST_NOT_ZERO(GraphTestCheck(&pipeline) == 5 + GRAPH_TEST_SLAB_BOXES);
    u32 dynamic_contacts = 0;
    for (u32 c = CG_DYNAMIC_COLOR_FIRST; c <= CG_DYNAMIC_COLOR_LAST; ++c)
    {
        dynamic_contacts += pipeline.cgraph.color[c].contact_pool.count;
    }
    TEST_NOT_ZERO(dynamic_contacts == 2 && pipeline.cgraph.color[CG_SERIAL_COLOR].contact_pool.count == 0);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

static u32 JointTestV3Equal(const v3 a, const v3 b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

/* the joint bookkeeping that is finished: add, lookup, remove (file comment) */
static struct test_Output DynamicsJointTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    const struct dynamics_TestBox scene[3] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(8.0f, 1.0f, 8.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(-2.0f, 3.0f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(2.0f, 3.0f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[3];
    for (u32 i = 0; i < 3; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const struct ds_Body *ground = ds_BodyLookup(&pipeline, id[0]).address;
    const struct ds_Body *a = ds_BodyLookup(&pipeline, id[1]).address;
    const struct ds_Body *b = ds_BodyLookup(&pipeline, id[2]).address;
    const u32 index[3] = { ds_BodyLookup(&pipeline, id[0]).index, ds_BodyLookup(&pipeline, id[1]).index, ds_BodyLookup(&pipeline, id[2]).index };

    /* a static-dynamic joint and a dynamic-dynamic one: found by id, in both bodies' lists, coloured with their sims pointing back */
    const ds_Transform frame_ground = { .rotation = QIdentity(), .position = V3(-2.0f, 1.0f, 0.0f) };
    const ds_Transform frame_a = { .rotation = QUnitAxisAngle(V3(0.0f, 1.0f, 0.0f), 0.5f), .position = V3(0.0f, -0.5f, 0.0f) };
    const ds_Transform frame_b = { .rotation = QIdentity(), .position = V3(-0.5f, 0.0f, 0.0f) };
    struct ds_DistanceJointPrefab prefab;
    ds_DistanceJointPrefab(&prefab, 1.0f, ds_BreakageOptionNone());
    const ds_JointId j0 = ds_DistanceJointAdd(&pipeline, &prefab, id[0], &frame_ground, id[1], &frame_a, DS_EXTERNAL_ID_NULL);
    const ds_JointId j1 = ds_DistanceJointAdd(&pipeline, &prefab, id[1], &frame_a, id[2], &frame_b, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(j0) && !ds_JointIdNullCheck(j1) && !ds_JointIdEqual(j0, j1));
    TEST_NOT_ZERO(ds_JointIdNullCheck(ds_DistanceJointAdd(&pipeline, &prefab, id[0], &frame_ground, ds_BodyIdNull(), &frame_a, DS_EXTERNAL_ID_NULL)));
    TEST_NOT_ZERO(ds_JointLookup(&pipeline, ds_JointIdNull()).address == NULL);
    TEST_NOT_ZERO(ds_JointLookup(&pipeline, ds_JointIdNextGeneration(j0)).address == NULL);
    const struct slot s0 = ds_JointLookup(&pipeline, j0);
    const struct slot s1 = ds_JointLookup(&pipeline, j1);
    TEST_NOT_ZERO(s0.address != NULL && s1.address != NULL && s0.index == ds_JointIdIndex(j0) && s1.index == ds_JointIdIndex(j1));
    const struct ds_Joint *joint0 = s0.address;
    const struct ds_Joint *joint1 = s1.address;
    /* the add's canonical slot: the static ground is body 1 of joint0 although it was passed first */
    TEST_NOT_ZERO(joint0->body[0] == index[1] && joint0->body[1] == index[0] && joint1->body[0] == index[1] && joint1->body[1] == index[2]);
    TEST_NOT_ZERO(ds_JointStaticCheck(joint0) && !ds_JointStaticCheck(joint1));
    TEST_NOT_ZERO(ground->joint_list.count == 1 && a->joint_list.count == 2 && b->joint_list.count == 1);
    TEST_NOT_ZERO(joint0->set == SOLVER_SET_NULL && joint0->color <= CG_STATIC_COLOR_LAST);
    TEST_NOT_ZERO(joint1->set == SOLVER_SET_NULL && CG_DYNAMIC_COLOR_FIRST <= joint1->color && joint1->color <= CG_DYNAMIC_COLOR_LAST);
    const struct ds_JointSim *sim0 = pipeline.cgraph.color[joint0->color].joint_sim_pool.buf + joint0->sim;
    const struct ds_JointSim *sim1 = pipeline.cgraph.color[joint1->color].joint_sim_pool.buf + joint1->sim;
    TEST_NOT_ZERO(sim0->joint == s0.index && sim1->joint == s1.index && sim0->type == DS_JOINT_TYPE_DISTANCE && sim1->type == DS_JOINT_TYPE_DISTANCE);
    TEST_NOT_ZERO(JointTestV3Equal(sim0->local_frame[0].position, frame_a.position) && JointTestV3Equal(sim0->local_frame[1].position, frame_ground.position));
    TEST_NOT_ZERO(sim1->local_frame[0].rotation.x == frame_a.rotation.x && sim1->local_frame[0].rotation.w == frame_a.rotation.w && JointTestV3Equal(sim1->local_frame[1].position, frame_b.position));

    /* removing one by id: gone from the lists, its colour and the lookup; a second removal is a no-op */
    const u32 colour0 = joint0->color;
    ds_JointRemove(&pipeline, j0);
    TEST_NOT_ZERO(ds_JointLookup(&pipeline, j0).address == NULL && ds_JointLookup(&pipeline, j1).address == joint1);
    TEST_NOT_ZERO(ground->joint_list.count == 0 && a->joint_list.count == 1 && b->joint_list.count == 1);
    TEST_NOT_ZERO(pipeline.cgraph.color[colour0].joint_sim_pool.count == 0 && pipeline.joint_pool.count == 1);
    ds_JointRemove(&pipeline, j0);
    TEST_NOT_ZERO(pipeline.joint_pool.count == 1 && a->joint_list.first == (i32) s1.index);

    /* a reused slot gets a new generation; removing a body takes its joints */
    const ds_JointId j2 = ds_DistanceJointAdd(&pipeline, &prefab, id[0], &frame_ground, id[2], &frame_b, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(ds_JointIdIndex(j2) == ds_JointIdIndex(j0) && !ds_JointIdEqual(j2, j0) && ds_JointLookup(&pipeline, j0).address == NULL);
    TEST_NOT_ZERO(b->joint_list.count == 2 && ground->joint_list.count == 1);
    ds_BodyRemove(&mem, &pipeline, id[2]);
    TEST_NOT_ZERO(pipeline.joint_pool.count == 0 && ground->joint_list.count == 0 && a->joint_list.count == 0);
    TEST_NOT_ZERO(ds_JointLookup(&pipeline, j1).address == NULL && ds_JointLookup(&pipeline, j2).address == NULL);
    for (u32 c = 0; c < CG_COLOR_COUNT; ++c)
    {
        TEST_NOT_ZERO(pipeline.cgraph.color[c].joint_sim_pool.count == 0);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

static struct test_Output DynamicsJointIslandTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* a ground and three boxes resting on it, far enough apart never to touch */
    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    const struct dynamics_TestBox scene[4] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(-4.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(4.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[4];
    for (u32 i = 0; i < 4; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const struct ds_Body *a = ds_BodyLookup(&pipeline, id[1]).address;
    const struct ds_Body *b = ds_BodyLookup(&pipeline, id[2]).address;
    const struct ds_Body *c = ds_BodyLookup(&pipeline, id[3]).address;
    const ds_Transform frame = { .rotation = QIdentity(), .position = V3(0.0f, 0.0f, 0.0f) };
    struct ds_DistanceJointPrefab prefab;
    ds_DistanceJointPrefab(&prefab, 4.0f, ds_BreakageOptionNone());
    u32 t;

    /* each box rests in its own island */
    for (t = 0; t < 5; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(a->island != b->island && b->island != c->island && a->island != c->island);

    /* a joint merges a and b: one island holding both bodies and the joint */
    const ds_JointId jab = ds_DistanceJointAdd(&pipeline, &prefab, id[1], &frame, id[2], &frame, DS_EXTERNAL_ID_NULL);
    const struct ds_Joint *joint_ab = ds_JointLookup(&pipeline, jab).address;
    TEST_NOT_ZERO(joint_ab != NULL && a->island == b->island && joint_ab->island == a->island);
    const struct ds_Island *island = pipeline.island_pool.buf + a->island;
    TEST_NOT_ZERO(island->body_list.count == 2 && island->joint_list.count == 1 && island->joint_list.first == (i32) ds_JointIdIndex(jab));
    ds_DynamicsValidate(&pipeline);
    SnapshotTestTick(&pipeline);

    /* a second joint merges c; removing it marks the island, and the split keeps the jointed pair together */
    const ds_JointId jbc = ds_DistanceJointAdd(&pipeline, &prefab, id[2], &frame, id[3], &frame, DS_EXTERNAL_ID_NULL);
    island = pipeline.island_pool.buf + a->island;
    TEST_NOT_ZERO(a->island == c->island && island->body_list.count == 3 && island->joint_list.count == 2);
    ds_DynamicsValidate(&pipeline);
    SnapshotTestTick(&pipeline);
    ds_JointRemove(&pipeline, jbc);
    island = pipeline.island_pool.buf + a->island;
    TEST_NOT_ZERO(island->constraint_remove_count == 1 && island->joint_list.count == 1 && b->joint_list.count == 1 && c->joint_list.count == 0);
    for (t = 0; t < 600 && a->island == c->island; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && a->island == b->island && a->island != c->island);
    joint_ab = ds_JointLookup(&pipeline, jab).address;
    island = pipeline.island_pool.buf + a->island;
    TEST_NOT_ZERO(joint_ab != NULL && joint_ab->island == a->island && island->joint_list.count == 1 && island->body_list.count == 2);
    TEST_NOT_ZERO((pipeline.island_pool.buf + c->island)->joint_list.count == 0 && (pipeline.island_pool.buf + c->island)->body_list.count == 1);
    ds_DynamicsValidate(&pipeline);

    /* removing the last joint splits the pair */
    ds_JointRemove(&pipeline, jab);
    for (t = 0; t < 600 && a->island == b->island; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && (pipeline.island_pool.buf + a->island)->joint_list.count == 0 && (pipeline.island_pool.buf + b->island)->joint_list.count == 0);
    ds_DynamicsValidate(&pipeline);

    /* the jointed pair's set carries the joint: in the set's pool, out of the colours */
    const ds_JointId jab2 = ds_DistanceJointAdd(&pipeline, &prefab, id[1], &frame, id[2], &frame, DS_EXTERNAL_ID_NULL);
    for (t = 0; t < 600 && (a->set < SOLVER_SET_SLEEPING_FIRST || c->set < SOLVER_SET_SLEEPING_FIRST); ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && a->set == b->set && a->set != c->set);
    const struct ds_Joint *joint_ab2 = ds_JointLookup(&pipeline, jab2).address;
    TEST_NOT_ZERO(joint_ab2 != NULL && joint_ab2->set == a->set && joint_ab2->color == CG_INVALID_COLOR && joint_ab2->island == a->island);
    const struct ds_SolverSet *set_ab = pipeline.solver_set_pool.buf + a->set;
    TEST_NOT_ZERO(set_ab->joint_sim_pool.count == 1 && joint_ab2->sim == 0);
    TEST_NOT_ZERO(set_ab->joint_sim_pool.buf[0].joint == ds_JointIdIndex(jab2) && set_ab->joint_sim_pool.buf[0].type == DS_JOINT_TYPE_DISTANCE);
    TEST_NOT_ZERO(set_ab->joint_sim_pool.buf[0].distance.target == 4.0f);
    for (u32 colour = 0; colour < CG_COLOR_COUNT; ++colour)
    {
        TEST_NOT_ZERO(pipeline.cgraph.color[colour].joint_sim_pool.count == 0);
    }
    ds_DynamicsValidate(&pipeline);

    /* a joint to the sleeping third box wakes both sets and merges the islands; both joints are coloured again */
    const ds_JointId jbc2 = ds_DistanceJointAdd(&pipeline, &prefab, id[2], &frame, id[3], &frame, DS_EXTERNAL_ID_NULL);
    joint_ab2 = ds_JointLookup(&pipeline, jab2).address;
    const struct ds_Joint *joint_bc2 = ds_JointLookup(&pipeline, jbc2).address;
    TEST_NOT_ZERO(joint_ab2 != NULL && joint_bc2 != NULL);
    TEST_NOT_ZERO(a->set == SOLVER_SET_ACTIVE && b->set == SOLVER_SET_ACTIVE && c->set == SOLVER_SET_ACTIVE && a->island == c->island);
    TEST_NOT_ZERO(joint_ab2->set == SOLVER_SET_NULL && joint_ab2->color != CG_INVALID_COLOR && joint_ab2->island == a->island);
    TEST_NOT_ZERO(joint_bc2->set == SOLVER_SET_NULL && joint_bc2->color != CG_INVALID_COLOR && joint_bc2->island == a->island);
    island = pipeline.island_pool.buf + a->island;
    TEST_NOT_ZERO(island->joint_list.count == 2 && island->body_list.count == 3 && SnapshotTestSleepingSetCount(&pipeline) == 0);
    TEST_NOT_ZERO(pipeline.cgraph.color[joint_ab2->color].joint_sim_pool.buf[joint_ab2->sim].distance.target == 4.0f);
    ds_DynamicsValidate(&pipeline);

    /* removing a sleeping jointed body takes its joints and wakes the others */
    for (t = 0; t < 600 && a->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && a->set == c->set && (pipeline.solver_set_pool.buf + a->set)->joint_sim_pool.count == 2);
    ds_BodyRemove(&mem, &pipeline, id[2]);
    TEST_NOT_ZERO(pipeline.joint_pool.count == 0 && a->joint_list.count == 0 && c->joint_list.count == 0);
    TEST_NOT_ZERO(a->set == SOLVER_SET_ACTIVE && c->set == SOLVER_SET_ACTIVE && ds_JointLookup(&pipeline, jab2).address == NULL && ds_JointLookup(&pipeline, jbc2).address == NULL);
    ds_DynamicsValidate(&pipeline);
    for (t = 0; t < 600 && a->island == c->island; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600);
    ds_DynamicsValidate(&pipeline);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* the contact between the two bodies' first shapes, or NULL */
static const struct ds_Contact *JointTestContact(const struct ds_Dynamics *pipeline, const struct ds_Body *a, const struct ds_Body *b)
{
    const struct ds_ContactKey key = ds_ContactKeyCanonical((u32) a->shape_list.first, (u32) b->shape_list.first);
    return ds_ContactKeyLookup(pipeline, key).address;
}

static struct test_Output DynamicsJointCollisionTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* a ground, a box on it and a box on that: the stacked pair touches */
    const v3 hw = V3(0.5f, 0.5f, 0.5f);
    const struct dynamics_TestBox scene[3] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(0.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.0f, 1.5f, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[3];
    for (u32 i = 0; i < 3; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const struct ds_Body *ground = ds_BodyLookup(&pipeline, id[0]).address;
    const struct ds_Body *a = ds_BodyLookup(&pipeline, id[1]).address;
    const struct ds_Body *b = ds_BodyLookup(&pipeline, id[2]).address;
    const u32 ia = ds_BodyLookup(&pipeline, id[1]).index;
    const u32 ib = ds_BodyLookup(&pipeline, id[2]).index;
    const ds_Transform frame = { .rotation = QIdentity(), .position = V3(0.0f, 0.0f, 0.0f) };
    struct ds_DistanceJointPrefab suppress, allow;
    ds_DistanceJointPrefab(&suppress, 1.0f, ds_BreakageOptionNone());
    ds_DistanceJointPrefab(&allow, 1.0f, ds_BreakageOptionNone());
    allow.collide_connected = 1;
    u32 t;

    for (t = 0; t < 3; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(JointTestContact(&pipeline, a, b) != NULL && JointTestContact(&pipeline, ground, a) != NULL);
    TEST_NOT_ZERO(ds_BodyPairMayCollide(&pipeline, ia, ib) == 1 && a->island == b->island);
    const u32 contact_count = pipeline.contact_pool.count;

    /* a suppressing joint removes the pair's contact at once, without a counted constraint removal, and ticks do not bring it back */
    const ds_JointId j0 = ds_DistanceJointAdd(&pipeline, &suppress, id[1], &frame, id[2], &frame, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(j0) && ds_BodyPairMayCollide(&pipeline, ia, ib) == 0);
    TEST_NOT_ZERO(JointTestContact(&pipeline, a, b) == NULL && JointTestContact(&pipeline, ground, a) != NULL);
    TEST_NOT_ZERO(pipeline.contact_pool.count == contact_count - 1 && a->island == b->island);
    TEST_NOT_ZERO((pipeline.island_pool.buf + a->island)->constraint_remove_count == 0);
    ds_DynamicsValidate(&pipeline);
    for (t = 0; t < 3; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(JointTestContact(&pipeline, a, b) == NULL && pipeline.contact_pool.count == contact_count - 1);

    /* a second joint allowing collision changes nothing: the suppressing one wins */
    const ds_JointId j1 = ds_DistanceJointAdd(&pipeline, &allow, id[1], &frame, id[2], &frame, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(j1) && ds_BodyPairMayCollide(&pipeline, ia, ib) == 0);
    for (t = 0; t < 3; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(JointTestContact(&pipeline, a, b) == NULL);

    /* removing the suppressing joint dirties the shapes: the next tick recreates the contact */
    ds_JointRemove(&pipeline, j0);
    TEST_NOT_ZERO(ds_BodyPairMayCollide(&pipeline, ia, ib) == 1 && ds_BitSetGet(&pipeline.shape_dirty_set, (u32) a->shape_list.first));
    SnapshotTestTick(&pipeline);
    TEST_NOT_ZERO(JointTestContact(&pipeline, a, b) != NULL && pipeline.contact_pool.count == contact_count);
    ds_DynamicsValidate(&pipeline);

    /* a joint allowing collision alone leaves the contact in place; removing it changes nothing either */
    for (t = 0; t < 3; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(JointTestContact(&pipeline, a, b) != NULL && pipeline.contact_pool.count == contact_count);
    ds_JointRemove(&pipeline, j1);
    TEST_NOT_ZERO(ds_BodyPairMayCollide(&pipeline, ia, ib) == 1 && JointTestContact(&pipeline, a, b) != NULL);
    SnapshotTestTick(&pipeline);
    TEST_NOT_ZERO(JointTestContact(&pipeline, a, b) != NULL && pipeline.contact_pool.count == contact_count);
    ds_DynamicsValidate(&pipeline);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

static v3 SolverTestVelocity(const struct ds_Dynamics *pipeline, const ds_BodyId id)
{
    const struct ds_Body *body = ds_BodyLookup(pipeline, id).address;
    const struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    ds_Assert(body->set == SOLVER_SET_ACTIVE);
    return active->body_compute_pool.buf[body->sim].linear_velocity;
}

/* a box hanging from a static pivot on a rigid distance joint: length held, period and decay of a damped pendulum (file comment) */
static struct test_Output DynamicsPendulumTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* the bob's frame is its centre of mass: no torque on it, so it swings as a point mass on a string of length L */
    const f32 L = 2.0f;
    const f32 angle_0 = 0.1f;
    const v3 pivot = V3(0.0f, 6.0f, 0.0f);
    const v3 bob = V3Add(pivot, V3Scale(V3(F32Sin(angle_0), -F32Cos(angle_0), 0.0f), L));
    const struct dynamics_TestBox scene[2] =
    {
        { .position = pivot, .rotation = QIdentity(), .hw = V3(0.25f, 0.25f, 0.25f), .dynamic = 0, .friction = 0.5f },
        { .position = bob, .rotation = QIdentity(), .hw = V3(0.25f, 0.25f, 0.25f), .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[2];
    for (u32 i = 0; i < 2; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const ds_Transform frame = ds_TransformIdentity();
    struct ds_DistanceJointPrefab prefab;
    ds_DistanceJointPrefab(&prefab, L, ds_BreakageOptionNone());
    TEST_NOT_ZERO(!ds_JointIdNullCheck(ds_DistanceJointAdd(&pipeline, &prefab, id[0], &frame, id[1], &frame, DS_EXTERNAL_ID_NULL)));

    /*
     * 10 s of swing. The length error, the bob's spin and its motion out of the swing plane stay small; the
     * period comes from the zero crossings of x (interpolated between ticks) and the decay from the ratio of
     * successive swing maxima, against the solver's velocity damping v <- v / (1 + d dt) (amplitude ~ exp(-d t / 2)).
     */
    const f32 dt = pipeline.timestep;
    const u32 tick_count = 600;
    f32 length_error = 0.0f;
    f32 spin = 0.0f;
    f32 out_of_plane = 0.0f;
    f32 x_prev = L * F32Sin(angle_0);
    f32 crossing_first = 0.0f;
    f32 crossing_last = 0.0f;
    u32 crossing_count = 0;
    f32 max_current = x_prev;
    f32 max_first = 0.0f;
    f32 max_last = 0.0f;
    u32 max_count = 0;
    for (u32 t = 1; t <= tick_count; ++t)
    {
        SnapshotTestTick(&pipeline);
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[1]);
        const v3 d = V3F64Demote(V3F64Sub(pose.position, V3Promote(pivot)));
        length_error = F32Max(length_error, F32Abs(V3Length(d) - L));
        spin = F32Max(spin, DynamicsTestAngle(QIdentity(), pose.rotation));
        out_of_plane = F32Max(out_of_plane, F32Abs(d.z));

        const f32 x = d.x;
        if ((x_prev < 0.0f) != (x < 0.0f))
        {
            const f32 crossing = ((f32) (t - 1) + x_prev / (x_prev - x)) * dt;
            crossing_first = (crossing_count == 0) ? crossing : crossing_first;
            crossing_last = crossing;
            crossing_count += 1;

            /* the swing that just ended peaked at max_current */
            if (max_count > 0)
            {
                max_first = (max_count == 1) ? max_current : max_first;
                max_last = max_current;
            }
            max_current = 0.0f;
            max_count += 1;
        }
        max_current = F32Max(max_current, F32Abs(x));
        x_prev = x;
    }

    const f32 period_expected = F32_PI2 * F32Sqrt(L / -pipeline.config.solver.gravity.y);
    const f32 period = (crossing_count >= 2) ? 2.0f * (crossing_last - crossing_first) / (f32) (crossing_count - 1) : 0.0f;
    /*
     * max_first is the peak of the first full half swing, max_last that of the last complete one, (max_count - 2) half
     * periods apart; velocity damping by damp per tick decays the amplitude by sqrt(damp) per tick
     */
    const f32 decay_expected = (max_count >= 3) ? F32Pow(1.0f / (1.0f + pipeline.config.solver.linear_dampening * dt), 0.25f * (f32) (max_count - 2) * period / dt) : 1.0f;
    const f32 decay = (max_count >= 3 && max_first > 0.0f) ? max_last / max_first : 0.0f;
    const u32 ok = crossing_count >= 6 && max_count >= 3
                && length_error <= pipeline.config.solver.linear_slop
                && spin <= 1e-3f && out_of_plane <= 1e-3f
                && F32Abs(period - period_expected) <= 0.01f * period_expected
                && F32Abs(decay - decay_expected) <= 0.02f;
    if (!ok)
    {
        fprintf(stderr, "pendulum: length error %g, spin %g, out of plane %g, period %f (expected %f, %u crossings), decay %f (expected %f, %u maxima)\n",
                length_error, spin, out_of_plane, period, period_expected, crossing_count, decay, decay_expected, max_count);
    }
    TEST_NOT_ZERO(ok);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* a box thrown up on a slack rope: free between the bounds, stopped at each bound by the range rows (file comment) */
static struct test_Output DynamicsSlackRopeTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* frames at the centres of mass: no torque, the motion stays on the anchor's vertical */
    const intv range = Intv(1.0f, 3.0f);
    const f32 distance_0 = 2.0f;
    const f32 throw_speed = 6.0f;
    const v3 anchor = V3(0.0f, 8.0f, 0.0f);
    const struct dynamics_TestBox scene[2] =
    {
        { .position = anchor, .rotation = QIdentity(), .hw = V3(0.25f, 0.25f, 0.25f), .dynamic = 0, .friction = 0.5f },
        { .position = V3Sub(anchor, V3(0.0f, distance_0, 0.0f)), .rotation = QIdentity(), .hw = V3(0.25f, 0.25f, 0.25f), .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[2];
    for (u32 i = 0; i < 2; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const ds_Transform frame = ds_TransformIdentity();
    struct ds_DistanceJointPrefab prefab;
    ds_DistanceJointPrefabRange(&prefab, range, ds_BreakageOptionNone());
    TEST_NOT_ZERO(!ds_JointIdNullCheck(ds_DistanceJointAdd(&pipeline, &prefab, id[0], &frame, id[1], &frame, DS_EXTERNAL_ID_NULL)));
    {
        const struct ds_Body *body = ds_BodyLookup(&pipeline, id[1]).address;
        TEST_NOT_ZERO(body->set == SOLVER_SET_ACTIVE);
        pipeline.solver_set_pool.buf[body->set].body_compute_pool.buf[body->sim].linear_velocity = V3(0.0f, throw_speed, 0.0f);
    }

    /*
     * 5 s. The model is the distance along the anchor's vertical: the solver's gravity and damping step
     * v <- (v + g dt) / (1 + d dt), then the range rows clamp the separating velocity to what reaches a bound at
     * the end of the tick, -(distance - low) / dt <= v <= (high - distance) / dt; inside the range, far from the
     * bounds, the joint applies nothing.
     */
    const f32 dt = pipeline.timestep;
    const f32 g = -pipeline.config.solver.gravity.y;
    const f32 damp = 1.0f / (1.0f + pipeline.config.solver.linear_dampening * dt);
    const u32 tick_count = 300;
    const u32 rest_ticks = 60;
    f32 distance_model = distance_0;
    f32 velocity_model = -throw_speed;
    f32 model_error = 0.0f;
    f32 violation = 0.0f;
    f32 low_gap = range.high;
    f32 high_gap = range.high;
    f32 rest_error = 0.0f;
    f32 lateral = 0.0f;
    f32 spin = 0.0f;
    for (u32 t = 1; t <= tick_count; ++t)
    {
        velocity_model = (velocity_model + g * dt) * damp;
        const f32 velocity_min = -F32Max(0.0f, distance_model - range.low) / dt;
        const f32 velocity_max = F32Max(0.0f, range.high - distance_model) / dt;
        velocity_model = F32Clamp(velocity_model, velocity_min, velocity_max);
        distance_model += velocity_model * dt;

        SnapshotTestTick(&pipeline);
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[1]);
        const v3 d = V3F64Demote(V3F64Sub(pose.position, V3Promote(anchor)));
        const f32 distance = V3Length(d);
        model_error = F32Max(model_error, F32Abs(distance - distance_model));
        violation = F32Max(violation, F32Max(range.low - distance, distance - range.high));
        low_gap = F32Min(low_gap, F32Abs(distance - range.low));
        high_gap = F32Min(high_gap, F32Abs(distance - range.high));
        rest_error = (t > tick_count - rest_ticks) ? F32Max(rest_error, F32Abs(distance - range.high)) : rest_error;
        lateral = F32Max(lateral, F32Max(F32Abs(d.x), F32Abs(d.z)));
        spin = F32Max(spin, DynamicsTestAngle(QIdentity(), pose.rotation));
    }

    const f32 slop = pipeline.config.solver.linear_slop;
    const u32 ok = model_error <= 1e-3f
                && violation <= slop
                && low_gap <= slop && high_gap <= slop
                && rest_error <= slop
                && lateral <= 1e-3f && spin <= 1e-3f;
    if (!ok)
    {
        fprintf(stderr, "slack rope: model error %g, violation %g, gap to low %g, to high %g, rest error %g, lateral %g, spin %g\n",
                model_error, violation, low_gap, high_gap, rest_error, lateral, spin);
    }
    TEST_NOT_ZERO(ok);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

struct dynamics_SpringModel
{
    f32 x;              /* distance below the anchor */
    f32 v;              /* separating velocity, positive away from the anchor */
    f32 impulse;
    f32 impulse_low;
    f32 impulse_high;
};

/*
 * one tick of the solver on a body hanging from a static anchor along the vertical, the distance joint's rows as in
 * ds_DistanceJointConstraintInit / Iterate / PositionConstraintIterate; the effective mass is the body's mass
 */
static void DynamicsSpringModelTick(struct dynamics_SpringModel *m, const struct ds_DynamicsConfig *config, const struct ds_DistanceJointPrefab *prefab, const f32 mass, const f32 dt)
{
    const f32 g = -config->solver.gravity.y;
    const f32 damp = 1.0f / (1.0f + config->solver.linear_dampening * dt);
    const f32 inv_mass = 1.0f / mass;
    const f32 low = prefab->range.low;
    const f32 high = prefab->range.high;

    m->v = (m->v + g * dt) * damp;

    /* prepare */
    const f32 C = m->x - prefab->target;
    const f32 velocity_min = -F32Max(0.0f, m->x - low) / dt;
    const f32 velocity_max = F32Max(0.0f, high - m->x) / dt;
    f32 gamma = 0.0f;
    f32 bias_velocity = 0.0f;
    f32 soft_mass = 0.0f;
    if (prefab->enable_spring)
    {
        const f32 omega = F32_PI2 * prefab->hertz;
        const f32 k = mass * omega * omega;
        const f32 c = 2.0f * mass * prefab->damping_ratio * omega;
        gamma = 1.0f / (dt * (c + k * dt));
        bias_velocity = dt * k * gamma * C;
        soft_mass = 1.0f / (inv_mass + gamma);
    }
    const f32 target_mass = (low == high) ? mass : (prefab->enable_spring ? soft_mass : 0.0f);

    /* warm start */
    m->v += (m->impulse + m->impulse_low - m->impulse_high) * inv_mass;

    for (u32 i = 0; i < config->solver.pgs_iteration_count; ++i)
    {
        f32 delta = -target_mass * (m->v + bias_velocity + gamma * m->impulse);
        m->impulse += delta;
        if (low < high)
        {
            f32 delta_low = mass * (velocity_min - m->v) - delta;
            const f32 new_low = F32Max(0.0f, m->impulse_low + delta_low);
            delta_low = new_low - m->impulse_low;
            delta += delta_low;
            m->impulse_low = new_low;

            f32 delta_high = mass * (m->v - velocity_max) + delta;
            const f32 new_high = F32Max(0.0f, m->impulse_high + delta_high);
            delta_high = new_high - m->impulse_high;
            delta -= delta_high;
            m->impulse_high = new_high;
        }
        m->v += delta * inv_mass;
    }

    m->x += m->v * dt;

    /* position pass: K = inv_mass, the correction moves the body by -C */
    for (u32 i = 0; i < config->solver.ngs_iteration_count; ++i)
    {
        const f32 error = m->x - F32Clamp(m->x, low, high);
        m->x -= F32Clamp(error, -config->solver.max_linear_correction, config->solver.max_linear_correction);
    }
}

struct dynamics_SpringRun
{
    f32 model_error;    /* largest |distance - emulation| over the run */
    f32 lateral;        /* largest sideways offset from the anchor's vertical */
    f32 spin;           /* largest rotation of the box */
};

/*
 * a box (half width 0.25) hanging distance_0 below a static anchor on the prefab's joint, both frames at the centres
 * of mass, released at rest; distance[t] is the distance after tick t + 1
 */
static struct dynamics_SpringRun DynamicsSpringRun(f32 *distance, const u32 tick_count, const struct ds_DistanceJointPrefab *prefab, const f32 distance_0)
{
    struct dynamics_SpringRun run = { 0 };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const v3 anchor = V3(0.0f, 8.0f, 0.0f);
    const struct dynamics_TestBox scene[2] =
    {
        { .position = anchor, .rotation = QIdentity(), .hw = V3(0.25f, 0.25f, 0.25f), .dynamic = 0, .friction = 0.5f },
        { .position = V3Sub(anchor, V3(0.0f, distance_0, 0.0f)), .rotation = QIdentity(), .hw = V3(0.25f, 0.25f, 0.25f), .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[2];
    for (u32 i = 0; i < 2; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const ds_Transform frame = ds_TransformIdentity();
    const ds_JointId joint = ds_DistanceJointAdd(&pipeline, prefab, id[0], &frame, id[1], &frame, DS_EXTERNAL_ID_NULL);
    ds_Assert(!ds_JointIdNullCheck(joint));
    const struct ds_Body *body = ds_BodyLookup(&pipeline, id[1]).address;
    const f32 mass = DynamicsTestBodyMass(&pipeline, body);

    struct dynamics_SpringModel model = { .x = distance_0 };
    for (u32 t = 0; t < tick_count; ++t)
    {
        DynamicsSpringModelTick(&model, &pipeline.config, prefab, mass, pipeline.timestep);
        SnapshotTestTick(&pipeline);
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[1]);
        const v3 d = V3F64Demote(V3F64Sub(pose.position, V3Promote(anchor)));
        distance[t] = V3Length(d);
        run.model_error = F32Max(run.model_error, F32Abs(distance[t] - model.x));
        run.lateral = F32Max(run.lateral, F32Max(F32Abs(d.x), F32Abs(d.z)));
        run.spin = F32Max(run.spin, DynamicsTestAngle(QIdentity(), pose.rotation));
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return run;
}

/* a box hanging on a spring joint: period, decay and rest point for damping ratio 0.2, no overshoot for 1 (file comment) */
static struct test_Output DynamicsSpringTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const f32 L = 2.0f;
    const f32 hertz = 1.0f;
    const u32 tick_count = 600;
    const f32 dt = 1.0f / 60.0f;
    const f32 g = -ds_DynamicsConfigDefault().solver.gravity.y;
    const f32 omega = F32_PI2 * hertz;
    const f32 sag_expected = g / (omega * omega);
    f32 distance[600];

    /* underdamped: period from the spacing of the first three maxima, which must decrease */
    {
        const f32 zeta = 0.2f;
        struct ds_DistanceJointPrefab prefab;
        struct ds_SolverConfig solver = ds_SolverConfigDefault();    /* the prefab reads the pushed solver config */
        ds_SolverConfigPush(&solver);
        ds_DistanceJointPrefabSpring(&prefab, L, hertz, zeta, ds_BreakageOptionNone());
        ds_SolverConfigPop();
        const struct dynamics_SpringRun run = DynamicsSpringRun(distance, tick_count, &prefab, L);

        u32 max_count = 0;
        f32 max_time[3] = { 0 };
        f32 max_value[3] = { 0 };
        for (u32 t = 1; t + 1 < tick_count && max_count < 3; ++t)
        {
            if (distance[t - 1] < distance[t] && distance[t] >= distance[t + 1])
            {
                max_time[max_count] = (f32) t * dt;
                max_value[max_count] = distance[t];
                max_count += 1;
            }
        }
        const f32 period_expected = 1.0f / (hertz * F32Sqrt(1.0f - zeta * zeta));
        const f32 period = (max_count == 3) ? 0.5f * (max_time[2] - max_time[0]) : 0.0f;
        const f32 sag = distance[tick_count - 1] - L;
        const u32 ok = max_count == 3
                    && max_value[0] > max_value[1] && max_value[1] > max_value[2]
                    && F32Abs(period - period_expected) <= 0.05f * period_expected
                    && F32Abs(sag - sag_expected) <= 0.1f * sag_expected
                    && run.model_error <= 1e-4f && run.lateral <= 1e-3f && run.spin <= 1e-3f;
        if (!ok)
        {
            fprintf(stderr, "spring zeta 0.2: %u maxima (%g %g %g), period %f (expected %f), sag %f (expected %f), model error %g, lateral %g, spin %g\n",
                    max_count, max_value[0], max_value[1], max_value[2], period, period_expected, sag, sag_expected, run.model_error, run.lateral, run.spin);
        }
        TEST_NOT_ZERO(ok);
    }

    /* critically damped: monotone approach to the same rest point */
    {
        struct ds_DistanceJointPrefab prefab;
        struct ds_SolverConfig solver = ds_SolverConfigDefault();
        ds_SolverConfigPush(&solver);
        ds_DistanceJointPrefabSpring(&prefab, L, hertz, 1.0f, ds_BreakageOptionNone());
        ds_SolverConfigPop();
        const struct dynamics_SpringRun run = DynamicsSpringRun(distance, tick_count, &prefab, L);

        f32 backstep = 0.0f;
        for (u32 t = 1; t < tick_count; ++t)
        {
            backstep = F32Max(backstep, distance[t - 1] - distance[t]);
        }
        const f32 sag = distance[tick_count - 1] - L;
        const u32 ok = backstep <= 1e-6f
                    && F32Abs(sag - sag_expected) <= 0.1f * sag_expected
                    && run.model_error <= 1e-4f && run.lateral <= 1e-3f && run.spin <= 1e-3f;
        if (!ok)
        {
            fprintf(stderr, "spring zeta 1: backstep %g, sag %f (expected %f), model error %g, lateral %g, spin %g\n",
                    backstep, sag, sag_expected, run.model_error, run.lateral, run.spin);
        }
        TEST_NOT_ZERO(ok);
    }

    return output;
}

/* a box hanging on a range spring whose rest point lies beyond range.high: it comes to rest on the bound (file comment) */
static struct test_Output DynamicsRangeSpringTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const intv range = Intv(1.5f, 2.2f);
    const f32 hertz = 0.5f;
    const u32 tick_count = 600;
    const u32 rest_ticks = 60;
    const f32 g = -ds_DynamicsConfigDefault().solver.gravity.y;
    const f32 omega = F32_PI2 * hertz;
    f32 distance[600];

    struct ds_DistanceJointPrefab prefab;
    struct ds_SolverConfig solver = ds_SolverConfigDefault();    /* the prefab reads the pushed solver config */
    ds_SolverConfigPush(&solver);
    ds_DistanceJointPrefabRangeSpring(&prefab, range, hertz, 0.2f, ds_BreakageOptionNone());
    ds_SolverConfigPop();
    /* the free spring would rest g / omega^2 below the target, past the upper bound */
    ds_Assert(prefab.target + g / (omega * omega) > range.high);
    const struct dynamics_SpringRun run = DynamicsSpringRun(distance, tick_count, &prefab, prefab.target);

    f32 violation = 0.0f;
    f32 rest_error = 0.0f;
    for (u32 t = 0; t < tick_count; ++t)
    {
        violation = F32Max(violation, F32Max(range.low - distance[t], distance[t] - range.high));
        rest_error = (t + rest_ticks >= tick_count) ? F32Max(rest_error, F32Abs(distance[t] - range.high)) : rest_error;
    }
    const f32 slop = ds_DynamicsConfigDefault().solver.linear_slop;
    const u32 ok = violation <= slop && rest_error <= slop
                && run.model_error <= 1e-4f && run.lateral <= 1e-3f && run.spin <= 1e-3f;
    if (!ok)
    {
        fprintf(stderr, "range spring: violation %g, rest error %g, model error %g, lateral %g, spin %g\n",
                violation, rest_error, run.model_error, run.lateral, run.spin);
    }
    TEST_NOT_ZERO(ok);

    return output;
}

/* teleport a body to position with zero velocity; the next tick reads the pose from the sim (ds_BodyUpdateSolverDataRange) */
static void DynamicsTestTeleport(struct ds_Dynamics *pipeline, const ds_BodyId id, const v3 position)
{
    const struct ds_Body *body = ds_BodyLookup(pipeline, id).address;
    ds_Assert(body->set == SOLVER_SET_ACTIVE);
    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + body->set;
    active->body_sim_pool.buf[body->sim].world.position = V3Promote(position);
    active->body_compute_pool.buf[body->sim].linear_velocity = V3Zero();
    active->body_compute_pool.buf[body->sim].angular_velocity = V3Zero();
}

/* anchors on one point: the add rejects a bound that demands separation, a free bound waits; a rigid joint pushes along its kept axis (file comment) */
static struct test_Output DynamicsCoincidentAnchorsTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* the anchor point P is 2 m below the static box and 3 m above the dynamic one: the boxes never touch */
    const f32 L = 2.0f;
    const v3 P = V3(0.0f, 6.0f, 0.0f);
    const struct dynamics_TestBox scene[2] =
    {
        { .position = V3Add(P, V3(0.0f, 2.0f, 0.0f)), .rotation = QIdentity(), .hw = V3(0.25f, 0.25f, 0.25f), .dynamic = 0, .friction = 0.5f },
        { .position = V3Sub(P, V3(0.0f, 3.0f, 0.0f)), .rotation = QIdentity(), .hw = V3(0.25f, 0.25f, 0.25f), .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[2];
    for (u32 i = 0; i < 2; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const ds_Transform frame_static = { .rotation = QIdentity(), .position = V3(0.0f, -2.0f, 0.0f) };
    const ds_Transform frame_up = { .rotation = QIdentity(), .position = V3(0.0f, 3.0f, 0.0f) };
    const ds_Transform frame = ds_TransformIdentity();
    const f32 slop = pipeline.config.solver.linear_slop;

    /*
     * Both anchors at P: a rigid joint starts with +x as its axis (warning) and the position pass pushes the box
     * out along it in the first tick, gravity alone would drop it straight down; the box is caught at L.
     */
    struct ds_DistanceJointPrefab rigid, spring;
    ds_DistanceJointPrefab(&rigid, L, ds_BreakageOptionNone());
    ds_DistanceJointPrefabSpring(&spring, L, 1.0f, 1.0f, ds_BreakageOptionNone());
    const ds_JointId rigid_id = ds_DistanceJointAdd(&pipeline, &rigid, id[0], &frame_static, id[1], &frame_up, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(rigid_id));
    SnapshotTestTick(&pipeline);
    {
        /* the anchor, not the centre: 3 m above it, the push mostly turns the box; the sign follows the slot order */
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[1]);
        const v3 d = V3Add(V3F64Demote(V3F64Sub(pose.position, V3Promote(P))), QUnitRotate(pose.rotation, frame_up.position));
        const u32 ok = F32Abs(d.x) >= 0.5f * pipeline.config.solver.max_linear_correction && F32Abs(d.z) <= 1.0e-6f;
        if (!ok)
        {
            fprintf(stderr, "coincident anchors, rigid at add: after one tick the anchor moved (%f, %f, %f), max_linear_correction %f\n", d.x, d.y, d.z, pipeline.config.solver.max_linear_correction);
        }
        TEST_NOT_ZERO(ok);
    }
    for (u32 t = 0; t < 60; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    {
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[1]);
        const v3 d = V3Add(V3F64Demote(V3F64Sub(pose.position, V3Promote(P))), QUnitRotate(pose.rotation, frame_up.position));
        const u32 ok = F32Abs(V3Length(d) - L) <= 2.0f * slop;
        if (!ok)
        {
            fprintf(stderr, "coincident anchors, rigid at add: distance %f after 61 ticks\n", V3Length(d));
        }
        TEST_NOT_ZERO(ok);
    }
    ds_JointRemove(&pipeline, rigid_id);

    /* a spring with its free lower bound starts there without a warning */
    DynamicsTestTeleport(&pipeline, id[1], scene[1].position);
    const ds_JointId spring_id = ds_DistanceJointAdd(&pipeline, &spring, id[0], &frame_static, id[1], &frame_up, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(spring_id));

    /*
     * The spring's first axis is +x too: its first tick pushes the box out sideways, after which it swings as a
     * damped pendulum on a spring. The run stays finite, and five seconds later the box hangs below P at a
     * distance the spring can hold (its rest g / omega^2 below the target, plus the swing's centripetal stretch).
     */
    const f32 omega = F32_PI2 * spring.hertz;
    const f32 rest = L - pipeline.config.solver.gravity.y / (omega * omega);
    for (u32 t = 0; t < 300; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    {
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[1]);
        const v3 d = V3Add(V3F64Demote(V3F64Sub(pose.position, V3Promote(P))), QUnitRotate(pose.rotation, frame_up.position));
        const f32 distance = V3Length(d);
        const u32 ok = F32FiniteCheck(distance) && d.y < 0.0f && distance >= L && distance <= rest + 1.0f;
        if (!ok)
        {
            fprintf(stderr, "coincident anchors, spring: distance %f (rest %f), d = (%f, %f, %f)\n", distance, rest, d.x, d.y, d.z);
        }
        TEST_NOT_ZERO(ok);
    }
    ds_JointRemove(&pipeline, spring_id);

    /*
     * A rigid joint of length L along +x, one tick to make that its axis, then the box is put on P. The next
     * tick finds no axis and keeps +x: the position pass pushes the box out along it. The length is back within
     * a few ticks, and holds through the swing that follows.
     */
    DynamicsTestTeleport(&pipeline, id[1], V3Add(P, V3(L, 0.0f, 0.0f)));
    TEST_NOT_ZERO(!ds_JointIdNullCheck(ds_DistanceJointAdd(&pipeline, &rigid, id[0], &frame_static, id[1], &frame, DS_EXTERNAL_ID_NULL)));
    SnapshotTestTick(&pipeline);
    DynamicsTestTeleport(&pipeline, id[1], P);
    SnapshotTestTick(&pipeline);
    {
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[1]);
        const v3 d = V3F64Demote(V3F64Sub(pose.position, V3Promote(P)));
        const u32 ok = d.x >= 0.5f * pipeline.config.solver.max_linear_correction && F32Abs(d.z) <= 1.0e-6f;
        if (!ok)
        {
            fprintf(stderr, "coincident anchors, rigid: after one tick d = (%f, %f, %f), max_linear_correction %f\n", d.x, d.y, d.z, pipeline.config.solver.max_linear_correction);
        }
        TEST_NOT_ZERO(ok);
    }
    f32 length_error = 0.0f;
    f32 out_of_plane = 0.0f;
    u32 t;
    for (t = 0; t < 10; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    for (; t < 120; ++t)
    {
        SnapshotTestTick(&pipeline);
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[1]);
        const v3 d = V3F64Demote(V3F64Sub(pose.position, V3Promote(P)));
        length_error = F32Max(length_error, F32Abs(V3Length(d) - L));
        out_of_plane = F32Max(out_of_plane, F32Abs(d.z));
    }
    {
        const u32 ok = length_error <= 2.0f * slop && out_of_plane <= 1.0e-4f;
        if (!ok)
        {
            fprintf(stderr, "coincident anchors, rigid: length error %g, out of plane %g\n", length_error, out_of_plane);
        }
        TEST_NOT_ZERO(ok);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* the cached target-row impulse of a distance joint, wherever its sim lives (a colour of the graph, or a sleeping set) */
static f32 DynamicsTestJointImpulse(const struct ds_Dynamics *pipeline, const ds_JointId id)
{
    const struct ds_Joint *joint = ds_JointLookup(pipeline, id).address;
    const struct ds_JointSim *sim = (joint->set == SOLVER_SET_NULL)
        ? pipeline->cgraph.color[joint->color].joint_sim_pool.buf + joint->sim
        : pipeline->solver_set_pool.buf[joint->set].joint_sim_pool.buf + joint->sim;
    return sim->distance.impulse;
}

/* a hanging chain sleeps under load: the joint sims and their impulses move with the island, the warm start holds it after waking (file comment) */
static struct test_Output DynamicsJointSleepTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /*
     * A static pivot and four boxes 1 m apart under it, at rest where the chain hangs; the fourth joins later and
     * is dropped onto the ground at the end (an island splits only once all of it rests: it has to land).
     */
    const f32 L = 1.0f;
    const v3 pivot = V3(0.0f, 6.0f, 0.0f);
    const v3 hw = V3(0.25f, 0.25f, 0.25f);
    const struct dynamics_TestBox scene[6] =
    {
        { .position = pivot, .rotation = QIdentity(), .hw = hw, .dynamic = 0, .friction = 0.5f },
        { .position = V3Sub(pivot, V3(0.0f, 1.0f*L, 0.0f)), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3Sub(pivot, V3(0.0f, 2.0f*L, 0.0f)), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3Sub(pivot, V3(0.0f, 3.0f*L, 0.0f)), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3Sub(pivot, V3(0.0f, 4.0f*L, 0.0f)), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f },
    };
    ds_BodyId id[4];
    for (u32 i = 0; i < 4; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + 5, (v3f64) { 0 }, 5);
    const ds_Transform frame = ds_TransformIdentity();
    struct ds_DistanceJointPrefab prefab;
    ds_DistanceJointPrefab(&prefab, L, ds_BreakageOptionNone());
    ds_JointId jid[4];
    for (u32 i = 0; i < 3; ++i)
    {
        jid[i] = ds_DistanceJointAdd(&pipeline, &prefab, id[i], &frame, id[i + 1], &frame, DS_EXTERNAL_ID_NULL);
        TEST_NOT_ZERO(!ds_JointIdNullCheck(jid[i]));
    }
    const struct ds_Body *box[4] = { ds_BodyLookup(&pipeline, id[1]).address, ds_BodyLookup(&pipeline, id[2]).address, ds_BodyLookup(&pipeline, id[3]).address, NULL };
    const f32 mass = DynamicsTestBodyMass(&pipeline, box[0]);
    const f32 g = -pipeline.config.solver.gravity.y;
    const f32 h = pipeline.timestep;

    /* the chain hangs still and falls asleep as one island with its three joints in the set, out of the colours */
    u32 t;
    for (t = 0; t < 600 && box[0]->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && box[1]->set == box[0]->set && box[2]->set == box[0]->set);
    const u32 chain_set = box[0]->set;
    const struct ds_SolverSet *set = pipeline.solver_set_pool.buf + chain_set;
    TEST_NOT_ZERO(set->joint_sim_pool.count == 3 && set->body_sim_pool.count == 3);
    for (u32 i = 0; i < 3; ++i)
    {
        const struct ds_Joint *joint = ds_JointLookup(&pipeline, jid[i]).address;
        TEST_NOT_ZERO(joint->set == chain_set && joint->color == CG_INVALID_COLOR && joint->island == box[0]->island);
    }
    ds_DynamicsValidate(&pipeline);

    /*
     * Each joint's cached impulse is the tick's weight below it: (3 - i) m g h, less the velocity damping's share
     * (the solver damps the gravity velocity before the rows see it), negative since the rows push apart.
     */
    const f32 damp = 1.0f / (1.0f + pipeline.config.solver.linear_dampening * h);
    f32 impulse_sleeping[3];
    for (u32 i = 0; i < 3; ++i)
    {
        impulse_sleeping[i] = DynamicsTestJointImpulse(&pipeline, jid[i]);
        const f32 expected = -(f32) (3 - i) * mass * g * h * damp;
        const u32 ok = F32Abs(impulse_sleeping[i] - expected) <= 0.02f * F32Abs(expected);
        if (!ok)
        {
            fprintf(stderr, "joint sleep: joint %u sleeping impulse %g, expected %g\n", i, impulse_sleeping[i], expected);
        }
        TEST_NOT_ZERO(ok);
    }

    /* waking the set puts the joints back in the colours with their impulses; the warm start holds the chain still */
    v3 position_before[3];
    for (u32 i = 0; i < 3; ++i)
    {
        position_before[i] = V3F64Demote(DynamicsTestPose(&pipeline, id[i + 1]).position);
    }
    ds_SolverSetWakeUp(&pipeline, chain_set);
    TEST_NOT_ZERO(box[0]->set == SOLVER_SET_ACTIVE && box[1]->set == SOLVER_SET_ACTIVE && box[2]->set == SOLVER_SET_ACTIVE);
    for (u32 i = 0; i < 3; ++i)
    {
        const struct ds_Joint *joint = ds_JointLookup(&pipeline, jid[i]).address;
        TEST_NOT_ZERO(joint->set == SOLVER_SET_NULL && joint->color != CG_INVALID_COLOR);
        TEST_NOT_ZERO(DynamicsTestJointImpulse(&pipeline, jid[i]) == impulse_sleeping[i]);
    }
    ds_DynamicsValidate(&pipeline);
    f32 drift = 0.0f;
    for (t = 0; t < 10; ++t)
    {
        SnapshotTestTick(&pipeline);
        for (u32 i = 0; i < 3; ++i)
        {
            const v3 d = V3Sub(V3F64Demote(DynamicsTestPose(&pipeline, id[i + 1]).position), position_before[i]);
            drift = F32Max(drift, V3Length(d));
        }
    }
    if (drift > 1.0e-4f)
    {
        fprintf(stderr, "joint sleep: the chain drifted %g in the 10 ticks after waking\n", drift);
    }
    TEST_NOT_ZERO(drift <= 1.0e-4f);

    /* it sleeps again; a joint to a fourth box wakes it and merges the islands; the longer chain sleeps with four joints */
    for (t = 0; t < 600 && box[0]->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600);
    ds_BodyId id4 = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + 4, (v3f64) { 0 }, 4);
    box[3] = ds_BodyLookup(&pipeline, id4).address;
    jid[3] = ds_DistanceJointAdd(&pipeline, &prefab, id[3], &frame, id4, &frame, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(jid[3]));
    TEST_NOT_ZERO(box[0]->set == SOLVER_SET_ACTIVE && box[3]->set == SOLVER_SET_ACTIVE && box[3]->island == box[0]->island);
    TEST_NOT_ZERO((pipeline.island_pool.buf + box[0]->island)->joint_list.count == 4 && SnapshotTestSleepingSetCount(&pipeline) == 0);
    ds_DynamicsValidate(&pipeline);
    for (t = 0; t < 600 && box[0]->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && box[3]->set == box[0]->set);
    set = pipeline.solver_set_pool.buf + box[0]->set;
    TEST_NOT_ZERO(set->joint_sim_pool.count == 4 && set->body_sim_pool.count == 4);
    for (u32 i = 0; i < 4; ++i)
    {
        const f32 expected = -(f32) (4 - i) * mass * g * h * damp;
        const f32 impulse = DynamicsTestJointImpulse(&pipeline, jid[i]);
        const u32 ok = F32Abs(impulse - expected) <= 0.02f * F32Abs(expected);
        if (!ok)
        {
            fprintf(stderr, "joint sleep: joint %u sleeping impulse %g after the merge, expected %g\n", i, impulse, expected);
        }
        TEST_NOT_ZERO(ok);
    }
    ds_DynamicsValidate(&pipeline);

    /* removing the sleeping bottom joint wakes the chain: the fourth box drops to the ground, the island splits, both parts sleep */
    const f32 y4 = (f32) DynamicsTestPose(&pipeline, id4).position.y;
    ds_JointRemove(&pipeline, jid[3]);
    TEST_NOT_ZERO(box[0]->set == SOLVER_SET_ACTIVE && box[3]->set == SOLVER_SET_ACTIVE && SnapshotTestSleepingSetCount(&pipeline) == 0);
    ds_DynamicsValidate(&pipeline);
    for (t = 0; t < 600 && (box[0]->set < SOLVER_SET_SLEEPING_FIRST || box[3]->set < SOLVER_SET_SLEEPING_FIRST); ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && box[3]->set != box[0]->set && box[3]->island != box[0]->island);
    set = pipeline.solver_set_pool.buf + box[0]->set;
    TEST_NOT_ZERO(set->joint_sim_pool.count == 3 && set->body_sim_pool.count == 3);
    TEST_NOT_ZERO((f32) DynamicsTestPose(&pipeline, id4).position.y < y4 - 1.0f);
    const v3 d_top = V3F64Demote(V3F64Sub(DynamicsTestPose(&pipeline, id[1]).position, V3Promote(pivot)));
    TEST_NOT_ZERO(F32Abs(V3Length(d_top) - L) <= pipeline.config.solver.linear_slop);
    ds_DynamicsValidate(&pipeline);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* one dynamic box (half width 0.25) alone in the air, held by nothing yet; sleep as asked */
struct dynamics_MouseRig
{
    struct arena mem;
    struct c_ShapeDB cshape_db;
    struct ds_DynamicsExternal external;
    ds_SDB(ds_BodyPrefab) prefab_db;
    struct ds_Dynamics pipeline;
    ds_BodyId box;
    const struct ds_Body *body;
};

/* rig is filled in place: its pipeline points at its external, and that at its cshape_db */
static void DynamicsMouseRigAlloc(struct dynamics_MouseRig *rig, const v3 position, const u32 sleep_enabled)
{
    *rig = (struct dynamics_MouseRig) { 0 };
    rig->mem = ArenaAlloc(NULL, 64*1024*1024);
    c_ShapeDBAlloc(NULL, &rig->cshape_db, 32, GROWABLE);
    ds_SDBAlloc(NULL, rig->prefab_db, 32, GROWABLE);
    rig->external = (struct ds_DynamicsExternal) { .cshape_db = &rig->cshape_db };
    rig->pipeline = ds_DynamicsAllocDefault(&rig->external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&rig->pipeline);
    rig->pipeline.config_pending.solver.sleep_enabled = sleep_enabled;
    ds_DynamicsConfigUpdatePending(&rig->pipeline);

    const struct dynamics_TestBox box = { .position = position, .rotation = QIdentity(), .hw = V3(0.25f, 0.25f, 0.25f), .dynamic = 1, .friction = 0.5f };
    rig->box = DynamicsTestBoxAdd(&rig->mem, &rig->pipeline, &rig->cshape_db, &box, (v3f64) { 0 }, 0);
    rig->body = ds_BodyLookup(&rig->pipeline, rig->box).address;
}

static void DynamicsMouseRigFree(struct dynamics_MouseRig *rig)
{
    ds_DynamicsDealloc(&rig->pipeline);
    c_ShapeDBDealloc(&rig->cshape_db);
    ds_SDBDealloc(rig->prefab_db);
    ArenaFree(&rig->mem);
}

/* the box's velocities, valid while it is awake */
static struct ds_BodyCompute *DynamicsMouseRigCompute(struct dynamics_MouseRig *rig)
{
    ds_Assert(rig->body->set == SOLVER_SET_ACTIVE);
    return rig->pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.buf + rig->body->sim;
}

static const struct ds_MouseJoint *DynamicsTestMouseSim(const struct ds_Dynamics *pipeline, const ds_JointId id)
{
    const struct ds_Joint *joint = ds_JointLookup(pipeline, id).address;
    const struct ds_JointSim *sim = (joint->set == SOLVER_SET_NULL)
        ? pipeline->cgraph.color[joint->color].joint_sim_pool.buf + joint->sim
        : pipeline->solver_set_pool.buf[joint->set].joint_sim_pool.buf + joint->sim;
    return &sim->mouse;
}

/* the box's centre after tick_count ticks */
static v3 DynamicsMouseRigRun(struct dynamics_MouseRig *rig, const u32 tick_count)
{
    for (u32 t = 0; t < tick_count; ++t)
    {
        SnapshotTestTick(&rig->pipeline);
    }
    return V3F64Demote(DynamicsTestPose(&rig->pipeline, rig->box).position);
}

/*
 * A step of the target by 1 m up from rest: the ticks until the box has covered 90 % of the way, whether it ever
 * moved down meanwhile, and its largest sideways offset and rotation
 */
struct dynamics_MouseStep
{
    u32 rise_ticks;
    f32 descent;
    f32 lateral;
    f32 spin;
};

static struct dynamics_MouseStep DynamicsMouseRigStep(struct dynamics_MouseRig *rig, const ds_JointId joint, v3f64 *target, const u32 tick_count)
{
    struct dynamics_MouseStep step = { .rise_ticks = U32_MAX };
    const v3 start = V3F64Demote(DynamicsTestPose(&rig->pipeline, rig->box).position);
    *target = V3F64Add(*target, V3F64(0.0, 1.0, 0.0));
    ds_MouseJointTargetSet(&rig->pipeline, joint, *target);

    f32 y_prev = start.y;
    for (u32 t = 0; t < tick_count; ++t)
    {
        SnapshotTestTick(&rig->pipeline);
        const ds_TransformWorld pose = DynamicsTestPose(&rig->pipeline, rig->box);
        const v3 p = V3F64Demote(pose.position);
        step.descent = F32Max(step.descent, y_prev - p.y);
        step.lateral = F32Max(step.lateral, F32Max(F32Abs(p.x - start.x), F32Abs(p.z - start.z)));
        step.spin = F32Max(step.spin, DynamicsTestAngle(QIdentity(), pose.rotation));
        if (step.rise_ticks == U32_MAX && p.y - start.y >= 0.9f)
        {
            step.rise_ticks = t + 1;
        }
        y_prev = p.y;
    }
    return step;
}

/* a box held at its centre by a mouse joint: the sag, the lag against hertz, the cap, the spin braking (file comment) */
static struct test_Output DynamicsMouseJointTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const f32 g = -ds_DynamicsConfigDefault().solver.gravity.y;
    const v3 start = V3(0.0f, 4.0f, 0.0f);
    const ds_Transform frame = ds_TransformIdentity();

    /* hold: at rest the box hangs g / omega^2 below the target, straight down, unturned */
    for (u32 pass = 0; pass < 2; ++pass)
    {
        const f32 hertz = (pass == 0) ? 1.0f : 4.0f;
        struct dynamics_MouseRig rig;
        DynamicsMouseRigAlloc(&rig, start, 0);
        v3f64 target = V3Promote(start);
        struct ds_MouseJointPrefab prefab;
        ds_MouseJointPrefabFromBody(&prefab, &rig.pipeline, rig.box, target, hertz, 1.0f, 100.0f, 0.0f, ds_BreakageOptionNone());
        const ds_JointId joint = ds_MouseJointAdd(&rig.pipeline, &prefab, rig.box, &frame, DS_EXTERNAL_ID_NULL);
        TEST_NOT_ZERO(!ds_JointIdNullCheck(joint));

        const f32 omega = 2.0f * F32_PI * hertz;
        const f32 sag = g / (omega * omega);
        const v3 rest = DynamicsMouseRigRun(&rig, 180);
        const f32 sag_measured = start.y - rest.y;
        if (!(F32Abs(sag_measured - sag) <= 0.1f * sag)) { fprintf(stderr, "mouse joint: failed: F32Abs(sag_measured - sag) <= 0.1f * sag\n"); }
        TEST_NOT_ZERO(F32Abs(sag_measured - sag) <= 0.1f * sag);
        TEST_NOT_ZERO(F32Abs(rest.x) < 1e-4f && F32Abs(rest.z) < 1e-4f);
        TEST_NOT_ZERO(DynamicsTestAngle(QIdentity(), DynamicsTestPose(&rig.pipeline, rig.box).rotation) < 1e-4f);

        /* the joint pulls the tick's weight at rest: |impulse| = m g h */
        const struct ds_MouseJoint *mouse = DynamicsTestMouseSim(&rig.pipeline, joint);
        const f32 weight_tick = DynamicsTestBodyMass(&rig.pipeline, rig.body) * g * rig.pipeline.timestep;
        TEST_NOT_ZERO(F32Abs(V3Length(mouse->impulse) - weight_tick) <= 0.05f * weight_tick);

        /* a step of 1 m up: critically damped, so no descent, no sideways motion; the rise is measured below */
        const struct dynamics_MouseStep step = DynamicsMouseRigStep(&rig, joint, &target, 240);
        TEST_NOT_ZERO(step.rise_ticks != U32_MAX && step.descent < 1e-4f && step.lateral < 1e-4f && step.spin < 1e-4f);
        const f32 after = V3F64Demote(DynamicsTestPose(&rig.pipeline, rig.box).position).y;
        TEST_NOT_ZERO(F32Abs((after - rest.y) - 1.0f) < 0.01f);

        /* the critically damped rise to 90 % takes 3.89 / omega: 37 ticks at 1 Hz, 9 at 4 Hz, within a quarter */
        const f32 rise_expected = 3.89f / omega / rig.pipeline.timestep;
        if (!(F32Abs((f32) step.rise_ticks - rise_expected) <= 0.25f * rise_expected + 1.0f)) { fprintf(stderr, "mouse joint: failed: F32Abs((f32) step.rise_ticks - rise_expected) <= 0.25f * rise_expected + 1.0f\n"); }
        TEST_NOT_ZERO(F32Abs((f32) step.rise_ticks - rise_expected) <= 0.25f * rise_expected + 1.0f);

        DynamicsMouseRigFree(&rig);
    }

    /* the cap: a hand of half the weight cannot hold the box, it falls at g / 2 with the pull at the cap; two weights lift it */
    for (u32 pass = 0; pass < 2; ++pass)
    {
        const f32 force_scale = (pass == 0) ? 0.5f : 2.0f;
        struct dynamics_MouseRig rig;
        DynamicsMouseRigAlloc(&rig, start, 0);
        const v3f64 target = V3F64Add(V3Promote(start), V3F64(0.0, 1.0, 0.0));
        struct ds_MouseJointPrefab prefab;
        ds_MouseJointPrefabFromBody(&prefab, &rig.pipeline, rig.box, target, 2.0f, 1.0f, force_scale, 0.0f, ds_BreakageOptionNone());
        const ds_JointId joint = ds_MouseJointAdd(&rig.pipeline, &prefab, rig.box, &frame, DS_EXTERNAL_ID_NULL);
        TEST_NOT_ZERO(!ds_JointIdNullCheck(joint));
        const f32 weight = DynamicsTestBodyMass(&rig.pipeline, rig.body) * g;
        TEST_NOT_ZERO(F32Abs(prefab.max_force - force_scale * weight) <= 1e-5f * weight);

        const v3 after = DynamicsMouseRigRun(&rig, 60);
        const struct ds_MouseJoint *mouse = DynamicsTestMouseSim(&rig.pipeline, joint);
        if (pass == 0)
        {
            /* one second of g / 2 less the velocity damping: well over 2 m down, with the pull pinned at the cap */
            if (!(start.y - after.y > 2.0f)) { fprintf(stderr, "mouse joint: failed: start.y - after.y > 2.0f\n"); }
        TEST_NOT_ZERO(start.y - after.y > 2.0f);
            TEST_NOT_ZERO(F32Abs(V3Length(mouse->impulse) - mouse->max_impulse) <= 1e-6f * mouse->max_impulse);
        }
        else
        {
            const f32 omega = 2.0f * F32_PI * 2.0f;
            const f32 sag = g / (omega * omega);
            if (!(F32Abs(after.y - (start.y + 1.0f - sag)) < 0.02f)) { fprintf(stderr, "mouse joint: failed: F32Abs(after.y - (start.y + 1.0f - sag)) < 0.02f\n"); }
        TEST_NOT_ZERO(F32Abs(after.y - (start.y + 1.0f - sag)) < 0.02f);
            TEST_NOT_ZERO(V3Length(mouse->impulse) < mouse->max_impulse);
        }
        DynamicsMouseRigFree(&rig);
    }

    /* spin: a box spinning at 5 rad/s held at its centre keeps spinning (the solver's damping aside); with braking it stops */
    for (u32 pass = 0; pass < 2; ++pass)
    {
        const f32 torque_scale = (pass == 0) ? 0.0f : 1.0f;
        struct dynamics_MouseRig rig;
        DynamicsMouseRigAlloc(&rig, start, 0);
        struct ds_MouseJointPrefab prefab;
        ds_MouseJointPrefabFromBody(&prefab, &rig.pipeline, rig.box, V3Promote(start), 2.0f, 1.0f, 100.0f, torque_scale, ds_BreakageOptionNone());
        const ds_JointId joint = ds_MouseJointAdd(&rig.pipeline, &prefab, rig.box, &frame, DS_EXTERNAL_ID_NULL);
        TEST_NOT_ZERO(!ds_JointIdNullCheck(joint));
        const f32 w0 = 5.0f;
        DynamicsMouseRigCompute(&rig)->angular_velocity = V3(0.0f, 0.0f, w0);

        SnapshotTestTick(&rig.pipeline);
        const struct ds_MouseJoint *mouse = DynamicsTestMouseSim(&rig.pipeline, joint);
        if (pass == 0)
        {
            TEST_NOT_ZERO(mouse->max_angular_impulse == 0.0f && V3Length(mouse->angular_impulse) == 0.0f);
        }
        else
        {
            /* the first tick's braking is at the cap: the spin's momentum is many ticks of max torque */
            TEST_NOT_ZERO(mouse->max_angular_impulse > 0.0f);
            TEST_NOT_ZERO(F32Abs(V3Length(mouse->angular_impulse) - mouse->max_angular_impulse) <= 1e-6f * mouse->max_angular_impulse);
        }

        DynamicsMouseRigRun(&rig, 59);
        const f32 w = V3Length(DynamicsMouseRigCompute(&rig)->angular_velocity);
        const f32 damped = w0 * F32Pow(1.0f / (1.0f + rig.pipeline.config.solver.angular_dampening * rig.pipeline.timestep), 60.0f);
        if (pass == 0)
        {
            if (!(F32Abs(w - damped) <= 0.02f * damped)) { fprintf(stderr, "mouse joint: failed: F32Abs(w - damped) <= 0.02f * damped\n"); }
        TEST_NOT_ZERO(F32Abs(w - damped) <= 0.02f * damped);
        }
        else
        {
            if (!(w < 1e-3f)) { fprintf(stderr, "mouse joint: failed: w < 1e-3f\n"); }
        TEST_NOT_ZERO(w < 1e-3f);
        }
        DynamicsMouseRigFree(&rig);
    }

    return output;
}

/* a held box sleeps with its joint, a target move wakes it, the removal of the sleeping joint drops it (file comment) */
static struct test_Output DynamicsMouseJointSleepTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const f32 g = -ds_DynamicsConfigDefault().solver.gravity.y;
    const v3 start = V3(0.0f, 4.0f, 0.0f);
    const ds_Transform frame = ds_TransformIdentity();
    struct dynamics_MouseRig rig;
    DynamicsMouseRigAlloc(&rig, start, 1);
    v3f64 target = V3Promote(start);
    struct ds_MouseJointPrefab prefab;
    ds_MouseJointPrefabFromBody(&prefab, &rig.pipeline, rig.box, target, 2.0f, 1.0f, 100.0f, 0.0f, ds_BreakageOptionNone());
    const ds_JointId joint = ds_MouseJointAdd(&rig.pipeline, &prefab, rig.box, &frame, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(joint));
    const f32 sag = g / (4.0f * F32_PI * F32_PI * 4.0f);

    /* the box settles and sleeps: the joint sim moves into the set, out of the colours, holding the tick's weight */
    u32 t;
    for (t = 0; t < 600 && rig.body->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&rig.pipeline);
    }
    TEST_NOT_ZERO(t < 600);
    const struct ds_Joint *j = ds_JointLookup(&rig.pipeline, joint).address;
    TEST_NOT_ZERO(j->set == rig.body->set && j->color == CG_INVALID_COLOR);
    TEST_NOT_ZERO(rig.pipeline.solver_set_pool.buf[rig.body->set].joint_sim_pool.count == 1);
    const f32 weight_tick = DynamicsTestBodyMass(&rig.pipeline, rig.body) * g * rig.pipeline.timestep;
    TEST_NOT_ZERO(F32Abs(V3Length(DynamicsTestMouseSim(&rig.pipeline, joint)->impulse) - weight_tick) <= 0.05f * weight_tick);
    ds_DynamicsValidate(&rig.pipeline);

    /* a target move wakes the set at once and the box follows: 1 m to the side within 2 s, then sleeps again */
    target = V3F64Add(target, V3F64(1.0, 0.0, 0.0));
    ds_MouseJointTargetSet(&rig.pipeline, joint, target);
    TEST_NOT_ZERO(rig.body->set == SOLVER_SET_ACTIVE && j->color != CG_INVALID_COLOR);
    const v3 moved = DynamicsMouseRigRun(&rig, 120);
    if (!(F32Abs(moved.x - 1.0f) < 0.01f && F32Abs(moved.y - (start.y - sag)) < 0.01f)) { fprintf(stderr, "mouse joint: failed: F32Abs(moved.x - 1.0f) < 0.01f && F32Abs(moved.y - (start.y - sag)) < 0.01f\n"); }
        TEST_NOT_ZERO(F32Abs(moved.x - 1.0f) < 0.01f && F32Abs(moved.y - (start.y - sag)) < 0.01f);
    for (t = 0; t < 600 && rig.body->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&rig.pipeline);
    }
    TEST_NOT_ZERO(t < 600);
    ds_DynamicsValidate(&rig.pipeline);

    /* the setters on a sleeping joint wake it; a removed joint makes them NO-OPs */
    ds_MouseJointStrengthSet(&rig.pipeline, joint, 2.0f * prefab.max_force);
    TEST_NOT_ZERO(rig.body->set == SOLVER_SET_ACTIVE && DynamicsTestMouseSim(&rig.pipeline, joint)->max_force == 2.0f * prefab.max_force);
    for (t = 0; t < 600 && rig.body->set < SOLVER_SET_SLEEPING_FIRST; ++t)
    {
        SnapshotTestTick(&rig.pipeline);
    }
    TEST_NOT_ZERO(t < 600);

    /* removing the sleeping joint wakes the box, which falls */
    const f32 y_held = V3F64Demote(DynamicsTestPose(&rig.pipeline, rig.box).position).y;
    ds_JointRemove(&rig.pipeline, joint);
    TEST_NOT_ZERO(ds_JointLookup(&rig.pipeline, joint).address == NULL && rig.body->set == SOLVER_SET_ACTIVE);
    TEST_NOT_ZERO(rig.pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].joint_sim_pool.count == 0);
    ds_MouseJointTargetSet(&rig.pipeline, joint, target);
    const v3 fallen = DynamicsMouseRigRun(&rig, 30);
    if (!(y_held - fallen.y > 0.5f)) { fprintf(stderr, "mouse joint: failed: y_held - fallen.y > 0.5f\n"); }
        TEST_NOT_ZERO(y_held - fallen.y > 0.5f);
    ds_DynamicsValidate(&rig.pipeline);

    DynamicsMouseRigFree(&rig);
    return output;
}

/* a frictionless box sliding down a 30 degree slope against the damped free-slide recurrence (file comment) */
static struct test_Output DynamicsSlideTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const f32 angle = 30.0f * F32_PI / 180.0f;
    const q slope = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), angle);
    const v3 n = QUnitRotate(slope, V3(0.0f, 1.0f, 0.0f));
    const v3 gravity = pipeline.config.solver.gravity;
    const v3 downhill = V3Normalize(V3Sub(gravity, V3Scale(n, V3Dot(n, gravity))));
    const struct dynamics_TestBox scene[2] =
    {
        { .position = V3Scale(n, -0.5f), .rotation = slope, .hw = V3(8.0f, 0.5f, 4.0f), .dynamic = 0, .friction = 0.0f },
        { .position = V3Scale(n, 0.5f), .rotation = slope, .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.0f },
    };
    ds_BodyId id[2];
    for (u32 i = 0; i < 2; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }

    /* each tick adds the downhill gravity and damps (ds_BodyIntegrateExternalForcesRange); the contacts only cancel the normal part */
    const f32 g_t = V3Dot(gravity, downhill);
    const f32 damp = 1.0f / (1.0f + pipeline.config.solver.linear_dampening * pipeline.timestep);
    f32 expected = 0.0f;
    for (u32 t = 0; t < 60; ++t)
    {
        SnapshotTestTick(&pipeline);
        expected = (expected + g_t * pipeline.timestep) * damp;
    }
    const v3 v = SolverTestVelocity(&pipeline, id[1]);
    const f32 along = V3Dot(v, downhill);
    const v3 across = V3Sub(v, V3Scale(downhill, along));
    if (!(F32Abs(along - expected) <= 0.01f * expected && V3Length(across) <= 0.01f * expected))
    {
        fprintf(stderr, "slide: speed %f downhill (expected %f), %f across\n", along, expected, V3Length(across));
        TEST_FAILURE;
    }
    const struct ds_Body *box = ds_BodyLookup(&pipeline, id[1]).address;
    const v3 w = pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.buf[box->sim].angular_velocity;
    TEST_NOT_ZERO(V3Length(w) <= 0.01f);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* a box dropped flat on the ground with restitution 1 bounces with its impact speed, with 0 it stops (file comment) */
static struct test_Output DynamicsBounceTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const struct dynamics_TestBox scene[3] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f, .restitution = 0.0f },
        { .position = V3(-4.0f, 3.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f, .restitution = 1.0f },
        { .position = V3(4.0f, 3.0f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f, .restitution = 0.0f },
    };
    ds_BodyId id[3];
    for (u32 i = 0; i < 3; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }

    /* tick until the bouncy box moves up; the impact speed is the last downward speed plus one tick of gravity */
    const f32 g_dt = -pipeline.config.solver.gravity.y * pipeline.timestep;
    f32 down = 0.0f;
    f32 up = 0.0f;
    u32 t;
    for (t = 0; t < 120; ++t)
    {
        SnapshotTestTick(&pipeline);
        const f32 vy = SolverTestVelocity(&pipeline, id[1]).y;
        if (vy > 0.0f)
        {
            up = vy;
            break;
        }
        down = -vy;
    }
    TEST_NOT_ZERO(t < 120 && down > 5.0f);
    if (!(0.9f * down <= up && up <= 1.05f * (down + g_dt)))
    {
        fprintf(stderr, "bounce: impact speed at least %f, bounced at %f\n", down, up);
        TEST_FAILURE;
    }
    /* the dead box, dropped at the same time, has no bounce: its speed after the impact tick stays within a few percent of the impact speed */
    const f32 dead = F32Abs(SolverTestVelocity(&pipeline, id[2]).y);
    TEST_NOT_ZERO(dead <= 0.05f * down);
    for (u32 k = 0; k < 30; ++k)
    {
        SnapshotTestTick(&pipeline);
        TEST_NOT_ZERO(F32Abs(SolverTestVelocity(&pipeline, id[2]).y) <= 0.05f * down);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* a box with restitution 1 resting on the floor stays there (file comment) */
static struct test_Output DynamicsRestingBounceTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const struct dynamics_TestBox scene[2] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f, .restitution = 0.0f },
        { .position = V3(0.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f, .restitution = 1.0f },
    };
    ds_BodyId id[2];
    for (u32 i = 0; i < 2; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }

    f32 rise = 0.0f;
    for (u32 t = 0; t < 120; ++t)
    {
        SnapshotTestTick(&pipeline);
        rise = F32Max(rise, (f32) DynamicsTestPose(&pipeline, id[1]).position.y - 0.5f);
    }
    if (!(rise < 0.001f))
    {
        fprintf(stderr, "resting bounce: the box rose %f m\n", rise);
        TEST_FAILURE;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* a free box faster than both velocity caps: one tick clamps both stored velocities, directions kept (file comment) */
static struct test_Output DynamicsVelocityCapTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.gravity = V3(0.0f, 0.0f, 0.0f);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const struct c_Shape cube = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const struct slot cube_slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("cap_cube"), &cube);
    const struct ds_BodyPrefab dynamic_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const ds_Transform t_local = ds_TransformIdentity();
    const ds_TransformWorld t_body = { .rotation = QIdentity(), .position = V3F64(0.0, 10.0, 0.0) };
    const ds_BodyId id = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_body, 1);
    const struct ds_ShapePrefab shape_prefab = { .cshape = cube_slot.index, .density = 1.0f, .restitution = 0.0f, .friction = 0.5f };
    ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, id, 0, 0, 0, DS_EXTERNAL_ID_NULL);

    const f32 v_max = pipeline.config.solver.max_linear_velocity_magnitude;
    const f32 w_max = pipeline.config.solver.max_angular_velocity_magnitude;
    TEST_TRUE(v_max > 0.0f && w_max > 0.0f);
    const v3 v_dir = V3Normalize(V3(1.0f, 2.0f, -3.0f));
    const v3 w_dir = V3Normalize(V3(-2.0f, 1.0f, 1.0f));
    {
        const struct ds_Body *body = ds_BodyLookup(&pipeline, id).address;
        struct ds_BodyCompute *bcomp = pipeline.solver_set_pool.buf[body->set].body_compute_pool.buf + body->sim;
        bcomp->linear_velocity = V3Scale(v_dir, 2.0f*v_max);
        bcomp->angular_velocity = V3Scale(w_dir, 3.0f*w_max);
    }

    SnapshotTestTick(&pipeline);
    const struct ds_Body *body = ds_BodyLookup(&pipeline, id).address;
    const struct ds_BodyCompute *bcomp = pipeline.solver_set_pool.buf[body->set].body_compute_pool.buf + body->sim;
    const v3 v = bcomp->linear_velocity;
    const v3 w = bcomp->angular_velocity;
    const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id);
    const f64 dx = pose.position.x - t_body.position.x, dy = pose.position.y - t_body.position.y, dz = pose.position.z - t_body.position.z;
    const f64 moved_sq = dx*dx + dy*dy + dz*dz;
    const f64 step_max = (f64) v_max*(f64) pipeline.timestep*(1.0 + 1e-4);
    const u32 ok = F32Abs(V3Length(v) - v_max) <= 1e-4f*v_max && F32Abs(V3Length(w) - w_max) <= 1e-4f*w_max && V3Dot(V3Normalize(v), v_dir) > 0.99999f && V3Dot(V3Normalize(w), w_dir) > 0.99999f && moved_sq <= step_max*step_max;
    if (!ok)
    {
        fprintf(stderr, "velocity cap: |v| %g (max %g), |w| %g (max %g), moved^2 %g (max %g)\n", (f64) V3Length(v), (f64) v_max, (f64) V3Length(w), (f64) w_max, moved_sq, step_max*step_max);
        TEST_FAILURE;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

/* a sphere 1 cm above a static sphere, moving down at 5 m/s: restitution 0 stops it on contact, 1 bounces it from the gap (file comment) */
static struct test_Output DynamicsSpeculativeSphereTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const struct c_Shape big = { .type = C_SHAPE_SPHERE, .sphere.radius = 10.0f };
    const struct c_Shape small_sphere = { .type = C_SHAPE_SPHERE, .sphere.radius = 0.5f };
    const struct slot big_slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("spec_big"), &big);
    const struct slot small_slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("spec_small"), &small_sphere);
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const struct ds_BodyPrefab dynamic_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const ds_Transform t_local = ds_TransformIdentity();
    const f64 rest = 10.5;
    const f64 gap = 0.01;
    const f32 speed = 5.0f;

    /* case i: restitution i, its own static sphere at x = 30 (2 i - 1) */
    ds_BodyId ball[2];
    for (u32 i = 0; i < 2; ++i)
    {
        const f64 x = 30.0 * (2.0 * (f64) i - 1.0);
        const ds_TransformWorld t_fixed = { .rotation = QIdentity(), .position = V3F64(x, 0.0, 0.0) };
        const ds_BodyId fixed = ds_BodyAdd(&pipeline, &static_prefab, &t_fixed, 2*i);
        const struct ds_ShapePrefab big_prefab = { .cshape = big_slot.index, .density = 1.0f, .restitution = 0.0f, .friction = 0.5f };
        ds_ShapeAdd(&pipeline, &big_prefab, &t_local, fixed, 0, 0, 0, DS_EXTERNAL_ID_NULL);

        const ds_TransformWorld t_ball = { .rotation = QIdentity(), .position = V3F64(x, rest + gap, 0.0) };
        ball[i] = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_ball, 2*i + 1);
        const struct ds_ShapePrefab small_prefab = { .cshape = small_slot.index, .density = 1.0f, .restitution = (f32) i, .friction = 0.5f };
        ds_ShapeAdd(&pipeline, &small_prefab, &t_local, ball[i], 0, 0, 0, DS_EXTERNAL_ID_NULL);

        const struct ds_Body *body = ds_BodyLookup(&pipeline, ball[i]).address;
        TEST_NOT_ZERO(body->set == SOLVER_SET_ACTIVE);
        pipeline.solver_set_pool.buf[body->set].body_compute_pool.buf[body->sim].linear_velocity = V3(0.0f, -speed, 0.0f);
    }

    /* the speculative point lets the gap close within the first tick: restitution 0 arrives at gap / dt, restitution 1 leaves at its approach speed */
    SnapshotTestTick(&pipeline);
    const f64 gap_dead = DynamicsTestPose(&pipeline, ball[0]).position.y - rest;
    const f32 v_dead = SolverTestVelocity(&pipeline, ball[0]).y;
    const f64 gap_bouncy = DynamicsTestPose(&pipeline, ball[1]).position.y - rest;
    const f32 v_bouncy = SolverTestVelocity(&pipeline, ball[1]).y;
    const f32 arrival = (f32) gap / pipeline.timestep;
    if (!(-1e-4 < gap_dead && gap_dead < 1e-4 && F32Abs(v_dead + arrival) < 1e-2f && gap_bouncy > gap && F32Abs(v_bouncy - speed) < 1e-2f))
    {
        fprintf(stderr, "speculative sphere, first tick: restitution 0 gap %g v %g (expected 0, %g); restitution 1 gap %g v %g (expected > %g, %g)\n", gap_dead, v_dead, -arrival, gap_bouncy, v_bouncy, gap, speed);
        TEST_FAILURE;
    }

    /* half a second: the dead sphere neither bounces nor sinks beyond the slop, the bouncy one never reaches its static sphere */
    for (u32 t = 0; t < 30; ++t)
    {
        SnapshotTestTick(&pipeline);
        const f64 dead = DynamicsTestPose(&pipeline, ball[0]).position.y - rest;
        const f64 bouncy = DynamicsTestPose(&pipeline, ball[1]).position.y - rest;
        TEST_NOT_ZERO(dead > -pipeline.config.solver.linear_slop && SolverTestVelocity(&pipeline, ball[0]).y < 0.05f && bouncy > 0.0);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

/* a sphere, a flat capsule and a box 1 cm above a static box, moving down at 5 m/s, as DynamicsSpeculativeSphereTest; capsules and boxes stay flat (file comment) */
static struct test_Output DynamicsSpeculativeHullTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const struct dynamics_TestBox ground = { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f, .restitution = 0.0f };
    DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &ground, (v3f64) { 0 }, 0);

    const struct c_Shape sphere = { .type = C_SHAPE_SPHERE, .sphere.radius = 0.5f };
    const struct c_Shape capsule = { .type = C_SHAPE_CAPSULE, .capsule.half_height = 0.5f, .capsule.radius = 0.25f };
    const struct c_Shape cube = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const struct slot sphere_slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("spec_sphere"), &sphere);
    const struct slot capsule_slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("spec_capsule"), &capsule);
    const struct slot cube_slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("spec_cube"), &cube);
    const struct ds_BodyPrefab dynamic_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const ds_Transform t_local = ds_TransformIdentity();
    const q along_x = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), -F32_PI/2.0f);
    const u32 cshape[3] = { sphere_slot.index, capsule_slot.index, cube_slot.index };
    const q rotation[3] = { QIdentity(), along_x, QIdentity() };
    const f64 rest[3] = { 0.5, 0.25, 0.5 };
    const f64 gap = 0.01;
    const f32 speed = 5.0f;

    /* body i: shape i / 2 (sphere, capsule lying along x, box), restitution i % 2, at x = 4 i - 10 */
    ds_BodyId id[6];
    for (u32 i = 0; i < 6; ++i)
    {
        const u32 kind = i / 2;
        const ds_TransformWorld t_body = { .rotation = rotation[kind], .position = V3F64(4.0 * (f64) i - 10.0, rest[kind] + gap, 0.0) };
        id[i] = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_body, i + 1);
        const struct ds_ShapePrefab shape_prefab = { .cshape = cshape[kind], .density = 1.0f, .restitution = (f32) (i % 2), .friction = 0.5f };
        ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, id[i], 0, 0, 0, DS_EXTERNAL_ID_NULL);

        const struct ds_Body *body = ds_BodyLookup(&pipeline, id[i]).address;
        TEST_NOT_ZERO(body->set == SOLVER_SET_ACTIVE);
        pipeline.solver_set_pool.buf[body->set].body_compute_pool.buf[body->sim].linear_velocity = V3(0.0f, -speed, 0.0f);
    }

    /* the speculative points let the gap close within the first tick: restitution 0 arrives at gap / dt, restitution 1 leaves at its approach speed */
    SnapshotTestTick(&pipeline);
    const f32 arrival = (f32) gap / pipeline.timestep;
    for (u32 i = 0; i < 6; ++i)
    {
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[i]);
        const f64 g = pose.position.y - rest[i / 2];
        const f32 vy = SolverTestVelocity(&pipeline, id[i]).y;
        const f32 turn = DynamicsTestAngle(rotation[i / 2], pose.rotation);
        u32 ok = 0;
        if (i % 2)
        {
            ok = g > gap && F32Abs(vy - speed) < 1e-2f;
        }
        else
        {
            ok = -1e-4 < g && g < 1e-4 && F32Abs(vy + arrival) < 1e-2f;
        }
        if (!(ok && turn < 1e-3f))
        {
            fprintf(stderr, "speculative hull, first tick, body %u (restitution %u): gap %g v %g turned %g rad\n", i, i % 2, g, vy, turn);
            TEST_FAILURE;
        }
    }

    /* half a second: the dead bodies neither bounce nor sink beyond the slop and stay flat, the bouncy ones never reach the box */
    for (u32 t = 0; t < 30; ++t)
    {
        SnapshotTestTick(&pipeline);
        for (u32 i = 0; i < 6; ++i)
        {
            const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[i]);
            const f64 g = pose.position.y - rest[i / 2];
            const f32 turn = DynamicsTestAngle(rotation[i / 2], pose.rotation);
            const f32 vy = SolverTestVelocity(&pipeline, id[i]).y;
            u32 ok = 0;
            if (i % 2)
            {
                ok = g > 0.0;
            }
            else
            {
                ok = g > -pipeline.config.solver.linear_slop && vy < 0.05f && turn < 1e-3f;
            }
            if (!ok)
            {
                fprintf(stderr, "speculative hull, tick %u, body %u (restitution %u): gap %g v %g turned %g rad\n", t + 2, i, i % 2, g, vy, turn);
                TEST_FAILURE;
            }
        }
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

/* the first tick with more bodies than the pipeline's initial size (file comment) */
static struct test_Output DynamicsFirstTickTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_DynamicsConfig config = ds_DynamicsConfigDefault();
    config.initial_size = 64;
    struct ds_Dynamics pipeline = ds_DynamicsAlloc(&config, &external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    const u64 initial_bit_count = pipeline.cgraph.color[CG_DYNAMIC_COLOR_FIRST].body_bitset.bit_count;

    /* a ground and a 10 by 10 grid of boxes on it: 101 bodies, the pools grow past 64 before the first tick */
    const struct dynamics_TestBox ground = { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(16.0f, 1.0f, 16.0f), .dynamic = 0, .friction = 0.5f };
    DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &ground, (v3f64) { 0 }, 0);
    ds_BodyId id[100];
    for (u32 i = 0; i < 100; ++i)
    {
        const struct dynamics_TestBox box = { .position = V3(-13.5f + 3.0f * (f32) (i % 10), 0.5f, -13.5f + 3.0f * (f32) (i / 10)), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f };
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &box, (v3f64) { 0 }, 1 + i);
    }
    TEST_NOT_ZERO(initial_bit_count == 64 && pipeline.body_pool.length > 64 && pipeline.body_pool.count == 102);

    /* the last two boxes of the grid, both past the bit sets' initial size, joined before the first tick */
    TEST_NOT_ZERO(ds_BodyIdIndex(id[98]) >= initial_bit_count && ds_BodyIdIndex(id[99]) >= initial_bit_count);
    struct ds_DistanceJointPrefab prefab;
    ds_DistanceJointPrefab(&prefab, 3.0f, ds_BreakageOptionNone());
    const ds_Transform centre = ds_TransformIdentity();
    const ds_JointId joint = ds_DistanceJointAdd(&pipeline, &prefab, id[98], &centre, id[99], &centre, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(joint));
    const u32 joint_colour = pipeline.joint_pool.buf[ds_JointIdIndex(joint)].color;
    TEST_NOT_ZERO(CG_DYNAMIC_COLOR_FIRST <= joint_colour && joint_colour <= CG_DYNAMIC_COLOR_LAST);
    TEST_NOT_ZERO(GraphTestCheck(&pipeline) == 0);

    SnapshotTestTick(&pipeline);
    ds_CGraphValidate(&pipeline);
    ds_IslandValidateAll(&pipeline);
    TEST_NOT_ZERO(GraphTestCheck(&pipeline) == 100 && pipeline.island_pool.count == 99);
    for (u32 c = 0; c < CG_COLOR_COUNT; ++c)
    {
        TEST_NOT_ZERO(c == CG_SERIAL_COLOR || pipeline.cgraph.color[c].body_bitset.bit_count >= pipeline.body_pool.count_max);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* a flushed pipeline is empty and simulates again; a split flagged before the flush does not survive it (file comment) */
static struct test_Output DynamicsFlushTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    /* three boxes in a row on a ground; without the middle one the island is flagged, and once rested, chosen for a split */
    const struct dynamics_TestBox row[4] =
    {
        { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(8.0f, 1.0f, 8.0f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(-0.98f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
        { .position = V3(0.98f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId body[4];
    for (u32 i = 0; i < 4; ++i)
    {
        body[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, row + i, (v3f64) { 0 }, i);
    }
    SnapshotTestTick(&pipeline);
    ds_BodyRemove(&mem, &pipeline, body[2]);
    u32 t;
    for (t = 0; t < 600 && ds_IslandIdNullCheck(pipeline.island_to_split); ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    TEST_NOT_ZERO(t < 600 && !ds_IslandIdNullCheck(pipeline.island_to_split));

    /* the flush empties everything, the flagged split included */
    ds_DynamicsFlush(&pipeline);
    TEST_NOT_ZERO(pipeline.body_pool.count == 1 && pipeline.shape_pool.count == 0 && pipeline.contact_pool.count == 0 && pipeline.island_pool.count == 0);
    TEST_NOT_ZERO(pipeline.frames_completed == 0 && ds_IslandIdNullCheck(pipeline.island_to_split));
    TEST_NOT_ZERO(SnapshotTestSleepingSetCount(&pipeline) == 0 && pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count == 0);

    /*
     * three lone boxes take the island slots the row had, with the ids a fresh pipeline gives; the ticks after the
     * flush must not split any of them (sleeping off: the resting boxes stay coloured)
     */
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    for (u32 i = 0; i < 4; ++i)
    {
        const struct dynamics_TestBox box = { .position = V3(-4.0f + 2.0f * (f32) i, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = (i != 0), .friction = 0.5f };
        if (i == 0)
        {
            DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, row + 0, (v3f64) { 0 }, 4);
        }
        else
        {
            DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &box, (v3f64) { 0 }, 4 + i);
        }
    }
    for (t = 0; t < 60; ++t)
    {
        SnapshotTestTick(&pipeline);
        ds_IslandValidateAll(&pipeline);
    }
    TEST_NOT_ZERO(pipeline.island_pool.count == 3 && GraphTestCheck(&pipeline) == 3);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/* the numerics config's push: pending values clamped and applied, the derived values from the applied angles (file comment) */
static struct test_Output DynamicsNumericsConfigTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    struct ds_NumericsConfig *global_before = g_numerics_config;

    /* the defaults and their derived values (tan^2 2.86, cos 3.62, sin^2 0.5 degrees) */
    struct ds_NumericsConfig config = ds_NumericsConfigDefault();
    ds_NumericsConfigPush(&config);
    TEST_NOT_ZERO(g_numerics_config == &config);
    TEST_NOT_ZERO(config.gjk_max_iterations >= 1);
    TEST_NOT_ZERO(F32Abs(config.capsule_parallel_tan_sq - 0.00249579f) < 1e-6f);
    TEST_NOT_ZERO(F32Abs(config.face_parallel_cos - 0.99800475f) < 1e-6f);
    TEST_NOT_ZERO(F32Abs(config.edge_parallel_sin_sq - 7.6152422e-5f) < 1e-8f);

    /* the derived values follow the set ones */
    config.capsule_parallel_max_degrees = 45.0f;
    config.face_parallel_max_degrees = 0.0f;
    config.edge_parallel_max_degrees = 45.0f;
    config = ds_NumericsConfigDerive(&config);
    TEST_NOT_ZERO(F32Abs(config.capsule_parallel_tan_sq - 1.0f) < 1e-5f);
    TEST_NOT_ZERO(config.face_parallel_cos == 1.0f);
    TEST_NOT_ZERO(F32Abs(config.edge_parallel_sin_sq - 0.5f) < 1e-6f);

    ds_NumericsConfigPop();
    TEST_NOT_ZERO(g_numerics_config == NULL);
    g_numerics_config = global_before;
    return output;
}


/*
 * Warm start by id (agent_notes/warm_start_design.txt): the metrics count the constraint points with a cache and
 * those matched. Three scenes, the static ground always shape 0 of its contacts (added first): the aligned four-box
 * stack (degenerate clipping: vertices on the side planes), a resting pile (box pyramid, lying and standing
 * capsules, spheres) and a 20 degree slope with a box, a capsule and a sphere sliding and rolling down. Every
 * manifold's ids must be unique; prints the match rates over the measured ticks and checks their consistency.
 */
struct dynamics_WarmShape
{
    struct c_Shape  shape;      /* type and its parameters; the hull is built from hw */
    v3              hw;
    v3              position;
    q               rotation;
    u32             dynamic;
    f32             friction;
};

static ds_BodyId DynamicsWarmShapeAdd(struct arena *mem, struct ds_Dynamics *pipeline, struct c_ShapeDB *cshape_db, const struct dynamics_WarmShape *ws, const u32 index)
{
    const utf8 id = Utf8Format(mem, "warm%u", index);
    struct c_Shape src = { .type = ws->shape.type };
    switch (src.type)
    {
        case C_SHAPE_SPHERE:    src.sphere = ws->shape.sphere; break;
        case C_SHAPE_CAPSULE:   src.capsule = ws->shape.capsule; break;
        default:                src.hull = DcelBox(mem, ws->hw); break;
    }
    const struct slot slot = c_ShapeDBAdd(cshape_db, id, &src);

    const struct ds_BodyPrefab body_prefab = { .motion = (ws->dynamic) ? DS_MOTION_DYNAMIC : DS_MOTION_STATIC, .gravity_scale = 1.0f };
    const ds_TransformWorld t_world = { .rotation = ws->rotation, .position = V3Promote(ws->position) };
    const ds_BodyId body = ds_BodyAdd(pipeline, &body_prefab, &t_world, index);
    const struct ds_ShapePrefab shape_prefab = { .cshape = slot.index, .density = 1.0f, .restitution = 0.0f, .friction = ws->friction };
    const ds_Transform t_local = ds_TransformIdentity();
    ds_ShapeAdd(pipeline, &shape_prefab, &t_local, body, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    return body;
}

#define DYNAMICS_WARM_SHAPE_MAX 64

struct dynamics_WarmScene
{
    struct dynamics_WarmShape   shape[DYNAMICS_WARM_SHAPE_MAX];
    u32                         count;
};

static void DynamicsWarmSceneAdd(struct dynamics_WarmScene *scene, const struct dynamics_WarmShape *ws)
{
    if (scene->count < DYNAMICS_WARM_SHAPE_MAX)
    {
        scene->shape[scene->count++] = *ws;
    }
}

/* run the scene settle + measure ticks; metrics summed over the measured ticks */
static void DynamicsWarmSceneRun(struct ds_DynamicsMetrics *sum, const struct dynamics_WarmScene *scene, const u32 settle_ticks, const u32 measure_ticks)
{
    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 128, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    for (u32 i = 0; i < scene->count; ++i)
    {
        DynamicsWarmShapeAdd(&mem, &pipeline, &cshape_db, scene->shape + i, i);
    }

    ds_DynamicsMetricsFlush(sum);
    u32 duplicate_manifolds = 0;
    u32 manifolds = 0;
    for (u32 t = 0; t < settle_ticks + measure_ticks; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        ds_PoolFlush(pipeline.event_pool);
        DLLFlush(pipeline.event_list);
        if (settle_ticks <= t)
        {
            ds_DynamicsMetricsAdd(sum, &pipeline.runtime.metrics);
        }

        /* ids unique within every manifold */
        for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
        {
            const struct ds_CGraphColor *color = pipeline.cgraph.color + ci;
            for (u32 i = 0; i < color->contact_pool.count; ++i)
            {
                const ds_Array(ds_SolverManifold) manifold = ds_SolverManifoldArray(&pipeline, color->contact_pool.buf[i]);
                for (u32 mi = 0; mi < manifold.length; ++mi)
                {
                    const struct ds_SolverManifold *m = manifold.buf + mi;
                    u32 duplicate = 0;
                    for (u32 a = 0; a < m->point_count; ++a)
                    {
                        for (u32 b = a + 1; b < m->point_count; ++b)
                        {
                            duplicate |= c_PointIdEqual(m->id[a], m->id[b]);
                        }
                    }
                    manifolds += 1;
                    if (duplicate)
                    {
                        if (duplicate_manifolds < 4)
                        {
                            fprintf(stdout, "\tduplicate ids, tick %u, %u points:", t, m->point_count);
                            for (u32 a = 0; a < m->point_count; ++a) { fprintf(stdout, " %08x", m->id[a].val); }
                            fprintf(stdout, "\n");
                        }
                        duplicate_manifolds += 1;
                    }
                }
            }
        }
    }
    fprintf(stdout, "\tmanifolds with duplicate ids: %u of %u\n", duplicate_manifolds, manifolds);

    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);
    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    ds_SDBDealloc(prefab_db);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
}

static u32 DynamicsWarmMetricsReport(const char *name, const struct ds_DynamicsMetrics *m, const u32 ticks)
{
    const f32 points = (f32) m->warm_point_count;
    fprintf(stdout, "\twarm start, %s: %u points over %u ticks (%.1f per tick); matched by id %.2f%%\n",
            name, m->warm_point_count, ticks, points / (f32) ticks, 100.0f * (f32) m->warm_match_id / points);
    return m->warm_point_count != 0 && m->warm_match_id <= m->warm_point_count;
}

static struct test_Output DynamicsWarmStartMetricsTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    const struct c_Shape box = { .type = C_SHAPE_CONVEX_HULL };
    const struct c_Shape capsule = { .type = C_SHAPE_CAPSULE, .capsule = { .half_height = 0.5f, .radius = 0.25f } };
    const struct c_Shape sphere = { .type = C_SHAPE_SPHERE, .sphere = { .radius = 0.3f } };
    const q lying = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), 0.5f * F32_PI);

    /* resting pile: the ground first (shape 0 of every ground contact). A scene is 336 kB: arena, not stack. */
    struct dynamics_WarmScene *pile = ArenaPushAlignedZero(env->mem_1, sizeof(struct dynamics_WarmScene), DS_CACHE_LINE);
    DynamicsWarmSceneAdd(pile, &(struct dynamics_WarmShape) { .shape = box, .hw = V3(10.0f, 0.5f, 10.0f), .position = V3(0.0f, -0.5f, 0.0f), .rotation = QIdentity(), .dynamic = 0, .friction = 0.6f });
    const u32 layers = 4;
    for (u32 k = 0; k < layers; ++k)
    {
        const u32 n = layers - k;
        const f32 offset = -0.5f * (f32) (n - 1);
        for (u32 i = 0; i < n; ++i)
        {
            for (u32 j = 0; j < n; ++j)
            {
                DynamicsWarmSceneAdd(pile, &(struct dynamics_WarmShape) { .shape = box, .hw = V3(0.5f, 0.5f, 0.5f), .position = V3(offset + (f32) i, (f32) k + 0.5f, offset + (f32) j), .rotation = QIdentity(), .dynamic = 1, .friction = 0.6f });
            }
        }
    }
    for (u32 i = 0; i < 4; ++i)
    {
        const f32 x = 4.0f + 1.5f * (f32) i;
        DynamicsWarmSceneAdd(pile, &(struct dynamics_WarmShape) { .shape = capsule, .position = V3(x, 0.25f, 3.0f), .rotation = lying, .dynamic = 1, .friction = 0.6f });
        DynamicsWarmSceneAdd(pile, &(struct dynamics_WarmShape) { .shape = capsule, .position = V3(x, 0.75f, -3.0f), .rotation = QIdentity(), .dynamic = 1, .friction = 0.6f });
        DynamicsWarmSceneAdd(pile, &(struct dynamics_WarmShape) { .shape = sphere, .position = V3(-x, 0.3f, 3.0f), .rotation = QIdentity(), .dynamic = 1, .friction = 0.6f });
        DynamicsWarmSceneAdd(pile, &(struct dynamics_WarmShape) { .shape = box, .hw = V3(0.5f, 0.5f, 0.5f), .position = V3(-x, 0.5f, -3.0f), .rotation = QIdentity(), .dynamic = 1, .friction = 0.6f });
    }
    /* a box on a lying capsule and a sphere on a box: dynamic-dynamic pairs of mixed types */
    DynamicsWarmSceneAdd(pile, &(struct dynamics_WarmShape) { .shape = box, .hw = V3(0.5f, 0.5f, 0.5f), .position = V3(4.0f, 1.0f, 3.0f), .rotation = QIdentity(), .dynamic = 1, .friction = 0.6f });
    DynamicsWarmSceneAdd(pile, &(struct dynamics_WarmShape) { .shape = sphere, .position = V3(-4.0f, 1.3f, -3.0f), .rotation = QIdentity(), .dynamic = 1, .friction = 0.6f });

    /* slope: 20 degrees, the ground first; low friction so the box keeps sliding; the capsule lies across the fall line */
    const f32 angle = 20.0f * F32_PI / 180.0f;
    const q slope = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), angle);
    const v3 n = QUnitRotate(slope, V3(0.0f, 1.0f, 0.0f));
    const v3 up = QUnitRotate(slope, V3(1.0f, 0.0f, 0.0f));     /* uphill along the slope */
    struct dynamics_WarmScene *ramp = ArenaPushAlignedZero(env->mem_1, sizeof(struct dynamics_WarmScene), DS_CACHE_LINE);
    DynamicsWarmSceneAdd(ramp, &(struct dynamics_WarmShape) { .shape = box, .hw = V3(60.0f, 0.5f, 10.0f), .position = V3Scale(n, -0.5f), .rotation = slope, .dynamic = 0, .friction = 0.1f });
    for (u32 i = 0; i < 4; ++i)
    {
        const v3 base = V3Scale(up, 40.0f - 3.0f * (f32) i);
        DynamicsWarmSceneAdd(ramp, &(struct dynamics_WarmShape) { .shape = box, .hw = V3(0.5f, 0.5f, 0.5f), .position = V3Add(base, V3Add(V3Scale(n, 0.5f), V3(0.0f, 0.0f, -4.0f))), .rotation = slope, .dynamic = 1, .friction = 0.1f });
        DynamicsWarmSceneAdd(ramp, &(struct dynamics_WarmShape) { .shape = capsule, .position = V3Add(base, V3Add(V3Scale(n, 0.25f), V3(0.0f, 0.0f, 0.0f))), .rotation = QMul(slope, lying), .dynamic = 1, .friction = 0.1f });
        DynamicsWarmSceneAdd(ramp, &(struct dynamics_WarmShape) { .shape = sphere, .position = V3Add(base, V3Add(V3Scale(n, 0.3f), V3(0.0f, 0.0f, 4.0f))), .rotation = QIdentity(), .dynamic = 1, .friction = 0.1f });
    }

    /* the aligned four-box stack of DynamicsRestingStackTest: coincident edges, degenerate clipping */
    struct dynamics_WarmScene *stack = ArenaPushAlignedZero(env->mem_1, sizeof(struct dynamics_WarmScene), DS_CACHE_LINE);
    DynamicsWarmSceneAdd(stack, &(struct dynamics_WarmShape) { .shape = box, .hw = V3(5.0f, 0.5f, 5.0f), .position = V3(0.0f, -0.5f, 0.0f), .rotation = QIdentity(), .dynamic = 0, .friction = 0.8f });
    for (u32 i = 1; i < 5; ++i)
    {
        DynamicsWarmSceneAdd(stack, &(struct dynamics_WarmShape) { .shape = box, .hw = V3(0.5f, 0.5f, 0.5f), .position = V3(0.0f, (f32) i - 0.5f, 0.0f), .rotation = QIdentity(), .dynamic = 1, .friction = 1.0f });
    }

    struct ds_DynamicsMetrics m;
    DynamicsWarmSceneRun(&m, stack, 0, DYNAMICS_TEST_SETTLE_TICKS);
    TEST_NOT_ZERO(DynamicsWarmMetricsReport("aligned stack, settling", &m, DYNAMICS_TEST_SETTLE_TICKS));
    DynamicsWarmSceneRun(&m, stack, DYNAMICS_TEST_SETTLE_TICKS, DYNAMICS_TEST_MEASURE_TICKS);
    TEST_NOT_ZERO(DynamicsWarmMetricsReport("aligned stack", &m, DYNAMICS_TEST_MEASURE_TICKS));
    DynamicsWarmSceneRun(&m, pile, DYNAMICS_TEST_SETTLE_TICKS, DYNAMICS_TEST_MEASURE_TICKS);
    TEST_NOT_ZERO(DynamicsWarmMetricsReport("resting pile", &m, DYNAMICS_TEST_MEASURE_TICKS));
    DynamicsWarmSceneRun(&m, ramp, 30, 150);
    TEST_NOT_ZERO(DynamicsWarmMetricsReport("slope", &m, 150));

    return output;
}


/*
 * Warm start on sliding contacts (agent_notes/warm_start_design.txt): a box, a sphere and a capsule lying across
 * the fall line on a static 20 degree slope added first (shape 0 of every contact), friction 0.3 (tan 20 deg = 0.36:
 * the box slides, the others roll). Prints, over the run, the final downhill speed (the box against the Coulomb
 * recurrence v = (v + (g sin a - mu g cos a) dt) / (1 + d dt) from rest), the height above the slope's surface
 * (min, max), its largest tick-to-tick change, the box's largest angular speed and the rollers' v / (w r).
 * A measurement: no bounds.
 */
static f64 SlideWarmAbs(const f64 a) { return (a < 0.0) ? -a : a; }

static ds_BodyId SlideWarmAdd(struct arena *mem, struct ds_Dynamics *pipeline, struct c_ShapeDB *cshape_db, const enum c_ShapeType type, const v3 hw, const f32 radius, const f32 half_height, const v3 position, const q rotation, const u32 dynamic, const f32 friction, const u32 index)
{
    const utf8 id = Utf8Format(mem, "slide%u", index);
    struct c_Shape src = { .type = type };
    switch (type)
    {
        case C_SHAPE_SPHERE:    src.sphere.radius = radius; break;
        case C_SHAPE_CAPSULE:   src.capsule.radius = radius; src.capsule.half_height = half_height; break;
        default:                src.hull = DcelBox(mem, hw); break;
    }
    const struct slot slot = c_ShapeDBAdd(cshape_db, id, &src);

    const struct ds_BodyPrefab body_prefab = { .motion = (dynamic) ? DS_MOTION_DYNAMIC : DS_MOTION_STATIC, .gravity_scale = 1.0f };
    const ds_TransformWorld t_world = { .rotation = rotation, .position = V3Promote(position) };
    const ds_BodyId body = ds_BodyAdd(pipeline, &body_prefab, &t_world, index);
    const struct ds_ShapePrefab shape_prefab = { .cshape = slot.index, .density = 1.0f, .restitution = 0.0f, .friction = friction };
    const ds_Transform t_local = ds_TransformIdentity();
    ds_ShapeAdd(pipeline, &shape_prefab, &t_local, body, 0, 0, 0, DS_EXTERNAL_ID_NULL);
    return body;
}

static struct test_Output DynamicsSlideWarmTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const f32 angle = 20.0f * F32_PI / 180.0f;
    const f32 mu = 0.3f;
    const q slope = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), angle);
    const v3 n = QUnitRotate(slope, V3(0.0f, 1.0f, 0.0f));
    const v3 up = QUnitRotate(slope, V3(1.0f, 0.0f, 0.0f));
    const v3 gravity = pipeline.config.solver.gravity;
    const v3 downhill = V3Normalize(V3Sub(gravity, V3Scale(n, V3Dot(n, gravity))));
    const q across = QMul(slope, QUnitAxisAngle(V3(1.0f, 0.0f, 0.0f), 0.5f * F32_PI));   /* the capsule's axis along z */

    /* the slope's top surface is the plane n . x = 0 */
    SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(60.0f, 0.5f, 10.0f), 0.0f, 0.0f, V3Scale(n, -0.5f), slope, 0, mu, 0);
    const v3 start = V3Scale(up, 40.0f);
    const char *name[3] = { "box", "sphere", "capsule" };
    const f32 offset[3] = { 0.5f, 0.3f, 0.25f };    /* height of the center above the surface when touching */
    ds_BodyId body[3];
    body[0] = SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(0.5f, 0.5f, 0.5f), 0.0f, 0.0f, V3Add(start, V3Add(V3Scale(n, offset[0]), V3(0.0f, 0.0f, -4.0f))), slope, 1, mu, 1);
    body[1] = SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_SPHERE, V3(0.0f, 0.0f, 0.0f), 0.3f, 0.0f, V3Add(start, V3Scale(n, offset[1])), QIdentity(), 1, mu, 2);
    body[2] = SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CAPSULE, V3(0.0f, 0.0f, 0.0f), 0.25f, 0.5f, V3Add(start, V3Add(V3Scale(n, offset[2]), V3(0.0f, 0.0f, 4.0f))), across, 1, mu, 3);

    const u32 ticks = 240;
    f64 h_min[3] = { 1e30, 1e30, 1e30 }, h_max[3] = { -1e30, -1e30, -1e30 }, dh_max[3] = { 0.0, 0.0, 0.0 }, h_prev[3] = { 0.0, 0.0, 0.0 };
    f32 w_max[3] = { 0.0f, 0.0f, 0.0f };
    u32 dh_tick[3] = { 0, 0, 0 };
    f32 coulomb = 0.0f;
    const f32 g_t = V3Dot(gravity, downhill);
    const f32 g_n = -V3Dot(gravity, n);
    const f32 damp = 1.0f / (1.0f + pipeline.config.solver.linear_dampening * pipeline.timestep);
    for (u32 t = 0; t < ticks; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        ds_PoolFlush(pipeline.event_pool);
        DLLFlush(pipeline.event_list);
        coulomb = (coulomb + (g_t - mu * g_n) * pipeline.timestep) * damp;
        for (u32 i = 0; i < 3; ++i)
        {
            const ds_TransformWorld pose = DynamicsTestPose(&pipeline, body[i]);
            const f64 h = (f64) n.x * pose.position.x + (f64) n.y * pose.position.y + (f64) n.z * pose.position.z - (f64) offset[i];
            if (t && dh_max[i] < SlideWarmAbs(h - h_prev[i]))
            {
                dh_max[i] = SlideWarmAbs(h - h_prev[i]);
                dh_tick[i] = t;
            }
            h_prev[i] = h;
            h_min[i] = (h < h_min[i]) ? h : h_min[i];
            h_max[i] = (h_max[i] < h) ? h : h_max[i];
            const struct ds_Body *b = ds_BodyLookup(&pipeline, body[i]).address;
            const v3 w = pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.buf[b->sim].angular_velocity;
            w_max[i] = F32Max(w_max[i], V3Length(w));
        }
    }

    for (u32 i = 0; i < 3; ++i)
    {
        const v3 v = SolverTestVelocity(&pipeline, body[i]);
        const struct ds_Body *b = ds_BodyLookup(&pipeline, body[i]).address;
        const v3 w = pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.buf[b->sim].angular_velocity;
        const f32 along = V3Dot(v, downhill);
        const f32 across_v = V3Length(V3Sub(v, V3Scale(downhill, along)));
        const f32 r = (i == 1) ? 0.3f : 0.25f;
        fprintf(stdout, "\tslide warm, %s: v %.4f m/s downhill (%.4f across); height above slope min %.3e max %.3e, max tick change %.3e at tick %u; w max %.4f",
                name[i], along, across_v, h_min[i], h_max[i], dh_max[i], dh_tick[i], w_max[i]);
        if (i == 0) { fprintf(stdout, "; coulomb %.4f\n", coulomb); }
        else        { fprintf(stdout, "; v / (w r) %.4f\n", along / (V3Length(w) * r)); }
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/*
 * Mass at the source (DynamicsMassRejectTest): a shape whose density is not finite and positive is refused on a
 * dynamic body and accepted on a static one; a joint on a dynamic body without mass (no shapes) is refused; both
 * succeed once the body has a shape.
 */
static struct test_Output DynamicsMassRejectTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 8, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 8, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);

    const utf8 id = Utf8Inline("mass_box");
    const struct c_Shape src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const struct slot slot = c_ShapeDBAdd(&cshape_db, id, &src);
    const struct c_Shape *cshape = slot.address;

    const struct ds_BodyPrefab dynamic_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const ds_TransformWorld t_dynamic = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) };
    const ds_TransformWorld t_static = { .rotation = QIdentity(), .position = V3F64(0.0, 3.0, 0.0) };
    const ds_BodyId dynamic = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_dynamic, 0);
    const ds_BodyId fixed = ds_BodyAdd(&pipeline, &static_prefab, &t_static, 1);
    const ds_Transform t_local = ds_TransformIdentity();
    struct ds_ShapePrefab prefab = { .cshape = slot.index, .density = 0.0f, .restitution = 0.0f, .friction = 0.5f };

    /* density zero, negative and NaN: refused on the dynamic body; the static body takes any */
    volatile f32 zero = 0.0f;
    TEST_NOT_ZERO(ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &prefab, &t_local, dynamic, 0, 0, 0, DS_EXTERNAL_ID_NULL)));
    prefab.density = -1.0f;
    TEST_NOT_ZERO(ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &prefab, &t_local, dynamic, 0, 0, 0, DS_EXTERNAL_ID_NULL)));
    prefab.density = zero / zero;
    TEST_NOT_ZERO(ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &prefab, &t_local, dynamic, 0, 0, 0, DS_EXTERNAL_ID_NULL)));
    prefab.density = 0.0f;
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &prefab, &t_local, fixed, 0, 0, 0, DS_EXTERNAL_ID_NULL)));

    /* joints on the shapeless dynamic body: refused; with a shape: accepted */
    struct ds_DistanceJointPrefab distance_prefab;
    ds_DistanceJointPrefab(&distance_prefab, 1.0f, ds_BreakageOptionNone());
    struct ds_MouseJointPrefab mouse_prefab;
    ds_MouseJointPrefab(&mouse_prefab, V3F64(0.0, 1.0, 0.0), 2.0f, 1.0f, 10.0f, 1.0f, ds_BreakageOptionNone());
    TEST_NOT_ZERO(ds_JointIdNullCheck(ds_DistanceJointAdd(&pipeline, &distance_prefab, dynamic, &t_local, fixed, &t_local, DS_EXTERNAL_ID_NULL)));
    TEST_NOT_ZERO(ds_JointIdNullCheck(ds_DistanceJointAdd(&pipeline, &distance_prefab, fixed, &t_local, dynamic, &t_local, DS_EXTERNAL_ID_NULL)));
    TEST_NOT_ZERO(ds_JointIdNullCheck(ds_MouseJointAdd(&pipeline, &mouse_prefab, dynamic, &t_local, DS_EXTERNAL_ID_NULL)));
    prefab.density = 1.0f;
    TEST_NOT_ZERO(!ds_ShapeIdNullCheck(ds_ShapeAdd(&pipeline, &prefab, &t_local, dynamic, 0, 0, 0, DS_EXTERNAL_ID_NULL)));
    TEST_NOT_ZERO(!ds_JointIdNullCheck(ds_DistanceJointAdd(&pipeline, &distance_prefab, dynamic, &t_local, fixed, &t_local, DS_EXTERNAL_ID_NULL)));
    TEST_NOT_ZERO(!ds_JointIdNullCheck(ds_MouseJointAdd(&pipeline, &mouse_prefab, dynamic, &t_local, DS_EXTERNAL_ID_NULL)));

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/*
 * Island split with a moving partner (DynamicsIslandSplitTest): two boxes joined by a distance joint rest on a
 * frictionless floor; the joint is removed and one box is pushed. The island has a removed constraint and a
 * moving body, so it stays awake until the sleep pass nominates it for a split from its resting body; after the
 * split the resting box sleeps while the pushed one keeps sliding.
 */
static struct test_Output DynamicsIslandSplitTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    struct arena mem = ArenaAlloc(NULL, 32*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 8, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 8, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const struct dynamics_TestBox floor = { .position = V3(0.0f, -0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(50.0f, 0.5f, 50.0f), .dynamic = 0, .friction = 0.0f };
    const struct dynamics_TestBox box_a = { .position = V3(0.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.0f };
    const struct dynamics_TestBox box_b = { .position = V3(2.0f, 0.5f, 0.0f), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.0f };
    DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &floor, (v3f64) { 0 }, 0);
    const ds_BodyId a = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &box_a, (v3f64) { 0 }, 1);
    const ds_BodyId b = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, &box_b, (v3f64) { 0 }, 2);
    struct ds_DistanceJointPrefab prefab;
    ds_DistanceJointPrefab(&prefab, 2.0f, ds_BreakageOptionNone());
    const ds_Transform frame = ds_TransformIdentity();
    const ds_JointId joint = ds_DistanceJointAdd(&pipeline, &prefab, a, &frame, b, &frame, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(joint));

    /* 10 ticks of rest (below the sleep threshold), then cut and push */
    for (u32 t = 0; t < 10; ++t)
    {
        SnapshotTestTick(&pipeline);
    }
    const struct ds_Body *body_a = ds_BodyLookup(&pipeline, a).address;
    const struct ds_Body *body_b = ds_BodyLookup(&pipeline, b).address;
    TEST_NOT_ZERO(body_a->set == SOLVER_SET_ACTIVE && body_b->set == SOLVER_SET_ACTIVE && body_a->island == body_b->island);
    ds_JointRemove(&pipeline, joint);
    {
        struct ds_BodyCompute *compute = pipeline.solver_set_pool.buf[SOLVER_SET_ACTIVE].body_compute_pool.buf + body_b->sim;
        compute->linear_velocity = V3(1.0f, 0.0f, 0.0f);
    }

    /* the threshold is 0.5 s: within 60 ticks the island splits and box a sleeps; box b slides on */
    u32 slept_tick = U32_MAX;
    for (u32 t = 0; t < 120; ++t)
    {
        SnapshotTestTick(&pipeline);
        body_a = ds_BodyLookup(&pipeline, a).address;
        body_b = ds_BodyLookup(&pipeline, b).address;
        if (slept_tick == U32_MAX && body_a->set != SOLVER_SET_ACTIVE)
        {
            slept_tick = t;
        }
    }
    const struct ds_BodySim *sim_b = pipeline.solver_set_pool.buf[body_b->set].body_sim_pool.buf + body_b->sim;
    if (slept_tick > 60 || body_b->set != SOLVER_SET_ACTIVE || body_a->island == body_b->island || sim_b->world.position.x < 3.5)
    {
        fprintf(stderr, "island split: box a slept at tick %u, box b set %u x %f, islands %u %u\n", slept_tick, body_b->set, sim_b->world.position.x, body_a->island, body_b->island);
        TEST_NOT_ZERO(0);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/*
 * Joint breakage (DynamicsJointBreakingTest): two boxes hang still from a static anchor on rigid distance joints
 * anchored at the centres of mass, so each joint carries its box's weight m*g and nothing else. The joint whose
 * threshold is below it reports breaking every tick, the other never; removing the breaking joint between ticks
 * (the game's response) ends the events and drops its box.
 */
static struct test_Output DynamicsJointBreakingTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    struct arena mem = ArenaAlloc(NULL, 32*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 8, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 8, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const f32 L = 2.0f;
    const v3 hw = V3(0.25f, 0.25f, 0.25f);
    const struct dynamics_TestBox scene[3] =
    {
        { .position = V3(0.0f, 6.0f, 0.0f), .rotation = QIdentity(), .hw = V3(2.0f, 0.25f, 0.25f), .dynamic = 0, .friction = 0.5f },
        { .position = V3(-1.0f, 6.0f - L, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
        { .position = V3(1.0f, 6.0f - L, 0.0f), .rotation = QIdentity(), .hw = hw, .dynamic = 1, .friction = 0.5f },
    };
    ds_BodyId id[3];
    for (u32 i = 0; i < 3; ++i)
    {
        id[i] = DynamicsTestBoxAdd(&mem, &pipeline, &cshape_db, scene + i, (v3f64) { 0 }, i);
    }
    const struct ds_Body *body1 = ds_BodyLookup(&pipeline, id[1]).address;
    const f32 weight = DynamicsTestBodyMass(&pipeline, body1) * V3Length(pipeline.config.solver.gravity);

    /* the anchor frames straight above each box's centre; strong holds 1.5 weights, weak 0.5 */
    const ds_Transform frame = ds_TransformIdentity();
    const ds_Transform anchor_strong = { .rotation = QIdentity(), .position = V3(-1.0f, 0.0f, 0.0f) };
    const ds_Transform anchor_weak = { .rotation = QIdentity(), .position = V3(1.0f, 0.0f, 0.0f) };
    struct ds_DistanceJointPrefab strong, weak;
    ds_DistanceJointPrefab(&strong, L, ds_BreakageOption(1.5f * weight, F32_INFINITY));
    ds_DistanceJointPrefab(&weak, L, ds_BreakageOption(0.5f * weight, F32_INFINITY));
    const ds_JointId j_strong = ds_DistanceJointAdd(&pipeline, &strong, id[0], &anchor_strong, id[1], &frame, DS_EXTERNAL_ID_NULL);
    const ds_JointId j_weak = ds_DistanceJointAdd(&pipeline, &weak, id[0], &anchor_weak, id[2], &frame, DS_EXTERNAL_ID_NULL);
    TEST_NOT_ZERO(!ds_JointIdNullCheck(j_strong) && !ds_JointIdNullCheck(j_weak));

    /* 60 ticks: every tick one event, the weak joint's */
    u32 event_count = 0;
    u32 event_weak_count = 0;
    for (u32 t = 0; t < 60; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        for (i32 ei = pipeline.event_list.first; ei != DLL_SENTINEL; ei = pipeline.event_pool.buf[ei].node.next)
        {
            const struct ds_PhysicsEvent *event = pipeline.event_pool.buf + ei;
            if (event->type == PHYSICS_EVENT_JOINT_BREAKING)
            {
                event_count += 1;
                event_weak_count += ds_JointIdEqual(event->joint, j_weak);
            }
        }
        ds_PoolFlush(pipeline.event_pool);
        DLLFlush(pipeline.event_list);
    }
    if (event_count != 60 || event_weak_count != 60)
    {
        fprintf(stderr, "joint breaking: %u events (%u weak) in 60 ticks\n", event_count, event_weak_count);
        TEST_NOT_ZERO(0);
    }

    /* the game's response: the weak joint goes, no more events, its box falls while the other hangs */
    ds_JointRemove(&pipeline, j_weak);
    event_count = 0;
    for (u32 t = 0; t < 30; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        for (i32 ei = pipeline.event_list.first; ei != DLL_SENTINEL; ei = pipeline.event_pool.buf[ei].node.next)
        {
            event_count += (pipeline.event_pool.buf[ei].type == PHYSICS_EVENT_JOINT_BREAKING);
        }
        ds_PoolFlush(pipeline.event_pool);
        DLLFlush(pipeline.event_list);
    }
    const f32 y_strong = (f32) DynamicsTestPose(&pipeline, id[1]).position.y;
    const f32 y_weak = (f32) DynamicsTestPose(&pipeline, id[2]).position.y;
    if (event_count != 0 || F32Abs(y_strong - (6.0f - L)) > pipeline.config.solver.linear_slop || y_weak > 6.0f - L - 0.5f)
    {
        fprintf(stderr, "joint breaking after removal: %u events, y strong %f weak %f\n", event_count, y_strong, y_weak);
        TEST_NOT_ZERO(0);
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ds_SDBDealloc(prefab_db);
    ArenaFree(&mem);
    return output;
}

/*
 * ds_DynamicsAlloc applies every group of the config: the pools' capacity, gravity in the pipeline and the
 * solver, the solver's values in g_solver_config (a velocity limit of 0 giving inverse 0), the numerics pending
 * values resolved, the draw config. The default config is applied again afterwards, since the solver config is
 * process state the later tests read.
 */
static struct test_Output DynamicsAllocConfigTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    ds_SDB(ds_BodyPrefab) prefab_db = { 0 };
    ds_SDBAlloc(NULL, prefab_db, 32, GROWABLE);

    struct ds_DynamicsConfig config = ds_DynamicsConfigDefault();
    config.initial_size = 32;
    config.solver.gravity = V3(1.0f, -2.0f, 3.0f);
    config.solver.pgs_iteration_count = 5;
    config.solver.ngs_iteration_count = 2;
    config.solver.warmup_solver = 0;
    config.solver.max_linear_velocity_magnitude = 0.0f;
    config.solver.max_angular_velocity_magnitude = 4.0f;
    config.solver.linear_slop = 0.002f;
    config.solver.sleep_enabled = 0;
    config.numerics.gjk_max_iterations = 9;
    config.numerics.capsule_parallel_max_degrees = 10.0f;

    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAlloc(&config, &external, NSEC_PER_SEC / 60);

    TEST_EQUAL(32u, pipeline.body_pool.length);
    TEST_EQUAL(32u, pipeline.shape_pool.length);
    TEST_TRUE(JointTestV3Equal(config.solver.gravity, pipeline.config.solver.gravity));
    TEST_TRUE(JointTestV3Equal(config.solver.gravity, pipeline.config.solver.gravity));
    TEST_EQUAL(5u, pipeline.config.solver.pgs_iteration_count);
    TEST_EQUAL(2u, pipeline.config.solver.ngs_iteration_count);
    TEST_EQUAL(0u, pipeline.config.solver.warmup_solver);
    TEST_EQUAL(0u, pipeline.config.solver.sleep_enabled);
    TEST_TRUE(pipeline.config.solver.max_linear_velocity_magnitude_inv == 0.0f);
    TEST_TRUE(pipeline.config.solver.max_angular_velocity_magnitude_inv == 0.25f);
    TEST_TRUE(pipeline.config.solver.linear_slop == 0.002f);
    TEST_TRUE(pipeline.config.solver.speculative_distance == 0.008f);
    TEST_EQUAL(9u, pipeline.config.numerics.gjk_max_iterations);
    TEST_TRUE(pipeline.config.numerics.capsule_parallel_max_degrees == 10.0f);
    TEST_EQUAL(1u, pipeline.runtime.draw_config.draw_shapes);     /* the draw config is the default, outside the simulation config */

    ds_DynamicsDealloc(&pipeline);

    /* the defaults back into the process-global solver config */
    const struct ds_DynamicsConfig def = ds_DynamicsConfigDefault();
    pipeline = ds_DynamicsAlloc(&def, &external, NSEC_PER_SEC / 60);
    TEST_EQUAL(def.solver.pgs_iteration_count, pipeline.config.solver.pgs_iteration_count);
    TEST_EQUAL(def.solver.sleep_enabled, pipeline.config.solver.sleep_enabled);
    TEST_TRUE(JointTestV3Equal(def.solver.gravity, pipeline.config.solver.gravity));
    TEST_EQUAL(def.initial_size, pipeline.body_pool.length);
    ds_DynamicsDealloc(&pipeline);

    ds_SDBDealloc(prefab_db);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
	return output;
}

/********************************** one-sided mesh contacts **********************************/

/* a flat floor of 12 x 12 cells of side cell at y = 0 ([0, 12 cell] in x and z), faces up (McTerrain, relief 0), on a static body at the origin */
static void DynamicsTestFloorAdd(struct arena *mem, struct ds_Dynamics *pipeline, struct c_ShapeDB *cshape_db, const f32 cell)
{
    const struct c_Shape terrain = McTerrain(mem, cell, 0.0f, NULL);
    const struct slot slot = c_ShapeDBAdd(cshape_db, Utf8Inline("floor"), &terrain);
    const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_STATIC };
    const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) };
    const ds_BodyId floor = ds_BodyAdd(pipeline, &body_prefab, &t_world, 0);
    const struct ds_ShapePrefab shape_prefab = { .cshape = slot.index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
    const ds_Transform t_local = ds_TransformIdentity();
    ds_ShapeAdd(pipeline, &shape_prefab, &t_local, floor, 0, 0, 0, DS_EXTERNAL_ID_NULL);
}

/*
One-sided mesh contacts, 3 s on the floor (DynamicsTestFloorAdd) with gravity. A unit box, a sphere (r 0.4) and a
capsule (r 0.25, half height 0.5) lying along x, each in three scenes:
    dropped from 1 m above its resting height (0.5, 0.4, 0.25): rests on the floor, its center at the resting height
    within [-2 slop, slop];
    thrown up at 9 m/s from 2 m below the floor: rises through it (no contact while its center is behind, a hull's
    center of mass beyond linear_slop), falls back onto it and rests as above. The box, its center of mass reaching
    the floor's plane, never takes its own top face as the contact face (it would push the box back down);
    thrown up from 2 m below to an apex about 0.1 m below the floor, partly through it: the floor pushes nothing, its
    apex is the free flight's (the solver's integration, in f64) within 1 mm, and it falls away (below -1.5 m at the
    end). The free flight's apex is checked to leave each shape overlapping the floor with its center behind.
*/
static struct test_Output DynamicsMeshOneSidedTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    DynamicsTestFloorAdd(&mem, &pipeline, &cshape_db, 1.0f);

    const f64 slop = (f64) pipeline.config.solver.linear_slop;
    const f64 g = (f64) pipeline.config.solver.gravity.y;
    const f64 h = (f64) pipeline.timestep;
    const f64 damp = 1.0 / (1.0 + (f64) pipeline.config.solver.linear_dampening*h);
    const enum c_ShapeType type[3] = { C_SHAPE_CONVEX_HULL, C_SHAPE_SPHERE, C_SHAPE_CAPSULE };
    const f32 radius[3] = { 0.0f, 0.4f, 0.25f };
    const f64 rest[3] = { 0.5, 0.4, 0.25 };
    const q lying = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), 0.5f*F32_PI);
    const f32 start_y[3] = { 0.0f, -2.0f, -2.0f };
    const f32 v_throw[3] = { 0.0f, 9.0f, F32Sqrt(2.0f*(f32) -g*1.9f) };
    const u32 tick_count = 180;

    /* the partial throw in free flight: v <- (v + g h) damp, y <- y + v h, as the solver integrates */
    f64 y_free = (f64) start_y[2];
    f64 v_free = (f64) v_throw[2];
    f64 apex_free = y_free;
    for (u32 t = 0; t < tick_count; ++t)
    {
        v_free = (v_free + g*h)*damp;
        y_free += v_free*h;
        if (apex_free < y_free)
        {
            apex_free = y_free;
        }
    }
    for (u32 k = 0; k < 3; ++k)
    {
        TEST_TRUE(apex_free < -slop && apex_free + rest[k] > 0.0);
    }

    ds_BodyId body[3][3];
    for (u32 k = 0; k < 3; ++k)
    for (u32 scene = 0; scene < 3; ++scene)
    {
        const f32 y = (scene == 0) ? (f32) rest[k] + 1.0f : start_y[scene];
        const v3 position = V3(2.0f + 4.0f*(f32) k, y, 2.0f + 4.0f*(f32) scene);
        const q rotation = (type[k] == C_SHAPE_CAPSULE) ? lying : QIdentity();
        body[k][scene] = SlideWarmAdd(&mem, &pipeline, &cshape_db, type[k], V3(0.5f, 0.5f, 0.5f), radius[k], 0.5f, position, rotation, 1, 0.8f, 1 + 3*k + scene);
        const struct ds_Body *b = ds_BodyLookup(&pipeline, body[k][scene]).address;
        pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf[b->sim].linear_velocity = V3(0.0f, v_throw[scene], 0.0f);
    }

    f64 apex[3] = { -1e300, -1e300, -1e300 };
    for (u32 t = 0; t < tick_count; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        for (u32 k = 0; k < 3; ++k)
        {
            const f64 y = DynamicsTestPose(&pipeline, body[k][2]).position.y;
            if (apex[k] < y)
            {
                apex[k] = y;
            }
        }
    }

    static const char *shape_id[3] = { "box", "sphere", "capsule" };
    for (u32 k = 0; k < 3; ++k)
    {
        for (u32 scene = 0; scene < 2; ++scene)
        {
            const f64 y = DynamicsTestPose(&pipeline, body[k][scene]).position.y;
            if (!(rest[k] - 2.0*slop <= y && y <= rest[k] + slop))
            {
                fprintf(stderr, "Mesh one-sided %s, %s: center at %g, resting height %g\n", shape_id[k], (scene == 0) ? "dropped" : "thrown through", y, rest[k]);
                TEST_FAILURE;
            }
        }

        const f64 y_end = DynamicsTestPose(&pipeline, body[k][2]).position.y;
        const f64 apex_error = apex[k] - apex_free;
        if (!(-1e-3 <= apex_error && apex_error <= 1e-3) || !(y_end < -1.5))
        {
            fprintf(stderr, "Mesh one-sided %s, partly through: apex %g (free flight %g), end %g\n", shape_id[k], apex[k], apex_free, y_end);
            TEST_FAILURE;
        }
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

/*
A plate (1 x 1 m, half thickness linear_slop: the thinnest at the engine's scale) resting on the floor
(DynamicsTestFloorAdd) for 3 s stays on it. Resting, it sinks by up to the solver's slop, its center of mass about on
the floor's plane: a hull is culled only beyond -linear_slop (with hysteresis). Its center stays within
[-1.5 slop, slop] of its resting height (slop).
*/
static struct test_Output DynamicsMeshThinPlateTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    DynamicsTestFloorAdd(&mem, &pipeline, &cshape_db, 1.0f);

    const f64 slop = (f64) pipeline.config.solver.linear_slop;
    const f32 half_thickness = pipeline.config.solver.linear_slop;
    const ds_BodyId plate = SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(0.5f, half_thickness, 0.5f), 0.0f, 0.0f, V3(6.0f, half_thickness, 6.0f), QIdentity(), 1, 0.8f, 1);
    f64 lowest = 1e300;
    for (u32 t = 0; t < 180; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        const f64 y = DynamicsTestPose(&pipeline, plate).position.y;
        if (y < lowest)
        {
            lowest = y;
        }
    }

    const f64 y = DynamicsTestPose(&pipeline, plate).position.y;
    if (!((f64) half_thickness - 1.5*slop <= lowest && y <= (f64) half_thickness + slop))
    {
        fprintf(stderr, "Mesh thin plate: center at %g (lowest %g), resting height %g\n", y, lowest, (f64) half_thickness);
        TEST_FAILURE;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

/* a sphere, a flat capsule and a box 1 cm above the mesh floor, moving down at 5 m/s, as DynamicsSpeculativeHullTest (file comment) */
static struct test_Output DynamicsSpeculativeMeshTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    DynamicsTestFloorAdd(&mem, &pipeline, &cshape_db, 1.0f);

    const struct c_Shape sphere = { .type = C_SHAPE_SPHERE, .sphere.radius = 0.5f };
    const struct c_Shape capsule = { .type = C_SHAPE_CAPSULE, .capsule.half_height = 0.5f, .capsule.radius = 0.25f };
    const struct c_Shape cube = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const struct slot sphere_slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("spec_sphere"), &sphere);
    const struct slot capsule_slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("spec_capsule"), &capsule);
    const struct slot cube_slot = c_ShapeDBAdd(&cshape_db, Utf8Inline("spec_cube"), &cube);
    const struct ds_BodyPrefab dynamic_prefab = { .motion = DS_MOTION_DYNAMIC, .gravity_scale = 1.0f };
    const ds_Transform t_local = ds_TransformIdentity();
    const q along_x = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), -F32_PI/2.0f);
    const u32 cshape[3] = { sphere_slot.index, capsule_slot.index, cube_slot.index };
    const q rotation[3] = { QIdentity(), along_x, QIdentity() };
    const f64 rest[3] = { 0.5, 0.25, 0.5 };
    const f64 gap = 0.01;
    const f32 speed = 5.0f;

    /* body i: shape i / 2 (sphere; capsule lying along x and box, both across cell boundaries), restitution i % 2, at x = 1.3 + 1.9 i, z = 6.4 */
    ds_BodyId id[6];
    for (u32 i = 0; i < 6; ++i)
    {
        const u32 kind = i / 2;
        const ds_TransformWorld t_body = { .rotation = rotation[kind], .position = V3F64(1.3 + 1.9 * (f64) i, rest[kind] + gap, 6.4) };
        id[i] = ds_BodyAdd(&pipeline, &dynamic_prefab, &t_body, i + 1);
        const struct ds_ShapePrefab shape_prefab = { .cshape = cshape[kind], .density = 1.0f, .restitution = (f32) (i % 2), .friction = 0.5f };
        ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, id[i], 0, 0, 0, DS_EXTERNAL_ID_NULL);

        const struct ds_Body *body = ds_BodyLookup(&pipeline, id[i]).address;
        TEST_NOT_ZERO(body->set == SOLVER_SET_ACTIVE);
        pipeline.solver_set_pool.buf[body->set].body_compute_pool.buf[body->sim].linear_velocity = V3(0.0f, -speed, 0.0f);
    }

    SnapshotTestTick(&pipeline);
    const f32 arrival = (f32) gap / pipeline.timestep;
    for (u32 i = 0; i < 6; ++i)
    {
        const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[i]);
        const f64 g = pose.position.y - rest[i / 2];
        const f32 vy = SolverTestVelocity(&pipeline, id[i]).y;
        const f32 turn = DynamicsTestAngle(rotation[i / 2], pose.rotation);
        u32 ok = 0;
        if (i % 2)
        {
            ok = g > gap && F32Abs(vy - speed) < 1e-2f;
        }
        else
        {
            ok = -1e-4 < g && g < 1e-4 && F32Abs(vy + arrival) < 1e-2f;
        }
        if (!(ok && turn < 1e-3f))
        {
            fprintf(stderr, "speculative mesh, first tick, body %u (restitution %u): gap %g v %g turned %g rad\n", i, i % 2, g, vy, turn);
            TEST_FAILURE;
        }
    }

    for (u32 t = 0; t < 30; ++t)
    {
        SnapshotTestTick(&pipeline);
        for (u32 i = 0; i < 6; ++i)
        {
            const ds_TransformWorld pose = DynamicsTestPose(&pipeline, id[i]);
            const f64 g = pose.position.y - rest[i / 2];
            const f32 turn = DynamicsTestAngle(rotation[i / 2], pose.rotation);
            const f32 vy = SolverTestVelocity(&pipeline, id[i]).y;
            u32 ok = 0;
            if (i % 2)
            {
                ok = g > 0.0;
            }
            else
            {
                ok = g > -pipeline.config.solver.linear_slop && vy < 0.05f && turn < 1e-3f;
            }
            if (!ok)
            {
                fprintf(stderr, "speculative mesh, tick %u, body %u (restitution %u): gap %g v %g turned %g rad\n", t + 2, i, i % 2, g, vy, turn);
                TEST_FAILURE;
            }
        }
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

/********************************** continuous collision against statics **********************************/

/*
Fast bodies thrown down onto two floors with top face at y = 0, 3 s with gravity: the mesh floor
(DynamicsTestFloorAdd) and a thin static box slab (12 x 0.1 x 12 m) beside it. A box (half width 0.25), a sphere
(r 0.25) and a capsule (r 0.15, half height 0.3) lying along x start 2.4 m above their resting heights (0.25, 0.25,
0.15) at 1, 3, 8 and 20 times their min extent per tick (box and sphere 15 to 300 m/s, capsule 9 to 180 m/s).
With continuous collision every body is flagged fast, its center never reaches the floor's plane, and it ends at its
resting height within [-2 slop, slop]. Without continuous collision, the bodies at 20 times their min extent per tick
end below both floors (the test's control).
*/
static struct test_Output DynamicsCCDFloorTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    static const char *shape_id[3] = { "box", "sphere", "capsule" };
    static const char *target_id[2] = { "mesh", "hull slab" };
    const enum c_ShapeType type[3] = { C_SHAPE_CONVEX_HULL, C_SHAPE_SPHERE, C_SHAPE_CAPSULE };
    const f32 radius[3] = { 0.0f, 0.25f, 0.15f };
    const f32 rest[3] = { 0.25f, 0.25f, 0.15f };
    const f32 speed_scale[4] = { 1.0f, 3.0f, 8.0f, 20.0f };
    const q lying = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), 0.5f*F32_PI);
    const u32 tick_count = 180;

    for (u32 continuous = 0; continuous < 2; ++continuous)
    {
        struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
        struct c_ShapeDB cshape_db = { 0 };
        c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
        const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
        struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
        ds_DynamicsConfigPush(&pipeline);
        pipeline.config_pending.solver.enable_continuous = continuous;
        ds_DynamicsConfigUpdatePending(&pipeline);
        DynamicsTestFloorAdd(&mem, &pipeline, &cshape_db, 1.0f);
        SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(6.0f, 0.05f, 6.0f), 0.0f, 0.0f, V3(26.0f, -0.05f, 6.0f), QIdentity(), 0, 0.8f, 100);

        const f32 slop = pipeline.config.solver.linear_slop;
        const f32 h = pipeline.timestep;
        ds_BodyId body[2][3][4];
        f32 lowest[2][3][4];
        u32 fast[2][3][4];
        for (u32 target = 0; target < 2; ++target)
        for (u32 k = 0; k < 3; ++k)
        for (u32 i = 0; i < 4; ++i)
        {
            const v3 position = V3(1.5f + 20.0f*(f32) target + 3.0f*(f32) i, rest[k] + 2.4f, 2.0f + 4.0f*(f32) k);
            const q rotation = (type[k] == C_SHAPE_CAPSULE) ? lying : QIdentity();
            const u32 index = 1 + 12*target + 4*k + i;
            body[target][k][i] = SlideWarmAdd(&mem, &pipeline, &cshape_db, type[k], V3(0.25f, 0.25f, 0.25f), radius[k], 0.3f, position, rotation, 1, 0.8f, index);
            const struct ds_Body *b = ds_BodyLookup(&pipeline, body[target][k][i]).address;
            pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf[b->sim].linear_velocity = V3(0.0f, -speed_scale[i]*rest[k]/h, 0.0f);
            lowest[target][k][i] = position.y;
            fast[target][k][i] = 0;
        }

        for (u32 t = 0; t < tick_count; ++t)
        {
            ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
            for (u32 target = 0; target < 2; ++target)
            for (u32 k = 0; k < 3; ++k)
            for (u32 i = 0; i < 4; ++i)
            {
                const struct ds_Body *b = ds_BodyLookup(&pipeline, body[target][k][i]).address;
                const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
                lowest[target][k][i] = F32Min(lowest[target][k][i], (f32) sim->world.position.y);
                fast[target][k][i] |= (sim->flags & BODY_FLAG_FAST) >> BODY_FLAG_FAST_BIT;
            }
        }

        for (u32 target = 0; target < 2; ++target)
        for (u32 k = 0; k < 3; ++k)
        for (u32 i = 0; i < 4; ++i)
        {
            const f32 speed = speed_scale[i]*rest[k]/h;
            const f32 y = (f32) DynamicsTestPose(&pipeline, body[target][k][i]).position.y;
            if (!continuous)
            {
                if (i == 3 && !(y < -1.0f))
                {
                    fprintf(stderr, "CCD floor, no CCD: %s on %s at %g m/s ends at %g, not below the floor\n", shape_id[k], target_id[target], (f64) speed, (f64) y);
                    TEST_FAILURE;
                }
                continue;
            }

            if (!fast[target][k][i] || !(lowest[target][k][i] > 0.0f) || !(rest[k] - 2.0f*slop <= y && y <= rest[k] + slop))
            {
                fprintf(stderr, "CCD floor: %s on %s at %g m/s: fast %u, lowest center %g, end %g, resting height %g\n", shape_id[k], target_id[target], (f64) speed, fast[target][k][i], (f64) lowest[target][k][i], (f64) y, (f64) rest[k]);
                TEST_FAILURE;
            }
        }

        ds_DynamicsConfigPop(&pipeline);
        ds_DynamicsDealloc(&pipeline);
        c_ShapeDBDealloc(&cshape_db);
        ArenaFree(&mem);
    }

    return output;
}

/*
Spinning thin bodies thrown down at 100 m/s onto a 120 x 120 m mesh floor (DynamicsTestFloorAdd, 10 m cells) and a
static hull slab as thin as DynamicsCCDFloorTest's (120 x 0.1 x 120 m), 5 s with gravity: an edge-first impact turns
the fall into spin and a sideways kick of up to about 30 m/s, so the floors leave room to land again. Spinning at
30 rad/s (under the default 10 pi cap) about x, about z and about the diagonal (1, 1, 1): a stick (half widths 2 x 0.1 x 0.1, min extent 0.1) and a thin plate (0.5 x 0.02 x 0.5, min
extent 0.02), most of whose motion per step is the rotation. Each is flagged fast, ends resting on its floor (its
center within [-2 slop, slop] of its half thickness) and never passes under: its center never sinks more than its
half thickness below the floor's top. Printed: the lowest and the end center.
*/
static struct test_Output DynamicsCCDSpinTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    static const char *body_id[2] = { "stick", "plate" };
    static const char *axis_id[3] = { "x", "z", "diagonal" };
    static const char *target_id[2] = { "mesh", "hull slab" };
    const v3 hw[2] = { V3(2.0f, 0.1f, 0.1f), V3(0.5f, 0.02f, 0.5f) };
    const v3 axis[3] = { V3(1.0f, 0.0f, 0.0f), V3(0.0f, 0.0f, 1.0f), V3Normalize(V3(1.0f, 1.0f, 1.0f)) };
    const f32 spin = 30.0f;
    const f32 speed = 100.0f;
    const u32 tick_count = 300;

    for (u32 a = 0; a < 3; ++a)
    {
        struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
        struct c_ShapeDB cshape_db = { 0 };
        c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
        const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
        struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
        ds_DynamicsConfigPush(&pipeline);
        DynamicsTestFloorAdd(&mem, &pipeline, &cshape_db, 10.0f);
        SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(60.0f, 0.05f, 60.0f), 0.0f, 0.0f, V3(200.0f, -0.05f, 60.0f), QIdentity(), 0, 0.8f, 100);

        const f32 slop = pipeline.config.solver.linear_slop;
        ds_BodyId body[2][2];
        f32 lowest[2][2];
        u32 fast[2][2];
        for (u32 target = 0; target < 2; ++target)
        for (u32 b = 0; b < 2; ++b)
        {
            const v3 position = V3(55.0f + 10.0f*(f32) b + 140.0f*(f32) target, 4.4f, 60.0f);
            body[target][b] = SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, hw[b], 0.0f, 0.0f, position, QIdentity(), 1, 0.8f, 1 + 2*target + b);
            const struct ds_Body *body_ptr = ds_BodyLookup(&pipeline, body[target][b]).address;
            struct ds_BodyCompute *compute = pipeline.solver_set_pool.buf[body_ptr->set].body_compute_pool.buf + body_ptr->sim;
            compute->linear_velocity = V3(0.0f, -speed, 0.0f);
            compute->angular_velocity = V3Scale(axis[a], spin);
            lowest[target][b] = position.y;
            fast[target][b] = 0;
        }

        for (u32 t = 0; t < tick_count; ++t)
        {
            ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
            for (u32 target = 0; target < 2; ++target)
            for (u32 b = 0; b < 2; ++b)
            {
                const struct ds_Body *body_ptr = ds_BodyLookup(&pipeline, body[target][b]).address;
                const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[body_ptr->set].body_sim_pool.buf + body_ptr->sim;
                lowest[target][b] = F32Min(lowest[target][b], (f32) sim->world.position.y);
                fast[target][b] |= (sim->flags & BODY_FLAG_FAST) >> BODY_FLAG_FAST_BIT;
            }
        }

        for (u32 target = 0; target < 2; ++target)
        for (u32 b = 0; b < 2; ++b)
        {
            const f32 y = (f32) DynamicsTestPose(&pipeline, body[target][b]).position.y;
            const u32 rests = (hw[b].y - 2.0f*slop <= y && y <= hw[b].y + slop);
            const char *outcome = "passed through";
            if (rests && lowest[target][b] > 0.0f)
            {
                outcome = "held, resting";
            }
            else if (y > 0.0f)
            {
                outcome = "on top, not resting or sank past its center";
            }
            fprintf(stdout, "\tCCD spin, %s about %s on %s: lowest center %g, end %g (%s)\n", body_id[b], axis_id[a], target_id[target], (f64) lowest[target][b], (f64) y, outcome);
            if (!fast[target][b] || !rests || !(lowest[target][b] > -hw[b].y))
            {
                fprintf(stderr, "CCD spin: %s about %s on %s: fast %u, lowest center %g, end %g, resting height %g\n", body_id[b], axis_id[a], target_id[target], fast[target][b], (f64) lowest[target][b], (f64) y, (f64) hw[b].y);
                TEST_FAILURE;
            }
        }

        ds_DynamicsConfigPop(&pipeline);
        ds_DynamicsDealloc(&pipeline);
        c_ShapeDBDealloc(&cshape_db);
        ArenaFree(&mem);
    }

    return output;
}

/*
Fast bodies grazing the top edge of a thin static wall (hull, 0.1 m thick, top edge at y = 1, front face x = 9.95),
no gravity, 3 s. The box, sphere and capsule of DynamicsCCDFloorTest fly along +x from x = 7.6 at 1, 3, 8 and 20 times
their min extent per tick, at two heights:
    clipping, their bottom 0.1 m below the edge: each is flagged fast and ends in front of the wall or above it
    (center minus its bounding sphere radius above the edge: deflected over), never through it;
    clearing, their bottom 3 slop above the edge (past TOI's target slop + tolerance 0.25 slop): no false hit, each
    ends past the wall at its start height (1e-4) with the free flight's damped speed (relative 1e-5).
Without continuous collision the clipping bodies at 20 times end past the wall below its edge (the test's control;
the start x leaves even the capsule clear of the wall after its first step).
*/
static struct test_Output DynamicsCCDCornerTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    static const char *shape_id[3] = { "box", "sphere", "capsule" };
    const enum c_ShapeType type[3] = { C_SHAPE_CONVEX_HULL, C_SHAPE_SPHERE, C_SHAPE_CAPSULE };
    const f32 radius[3] = { 0.0f, 0.25f, 0.15f };
    const f32 rest[3] = { 0.25f, 0.25f, 0.15f };
    const f32 bound[3] = { 0.25f*F32Sqrt(3.0f), 0.25f, 0.45f };
    const f32 speed_scale[4] = { 1.0f, 3.0f, 8.0f, 20.0f };
    const q lying = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), 0.5f*F32_PI);
    const f32 edge_y = 1.0f;
    const f32 front = 9.95f;
    const f32 back = 10.05f;
    const f32 start_x = 7.6f;
    const u32 tick_count = 180;

    for (u32 continuous = 0; continuous < 2; ++continuous)
    {
        struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
        struct c_ShapeDB cshape_db = { 0 };
        c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
        const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
        struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
        ds_DynamicsConfigPush(&pipeline);
        pipeline.config_pending.solver.gravity = V3Zero();
        pipeline.config_pending.solver.enable_continuous = continuous;
        ds_DynamicsConfigUpdatePending(&pipeline);
        SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(0.05f, 0.5f, 15.0f), 0.0f, 0.0f, V3(10.0f, 0.5f, 15.0f), QIdentity(), 0, 0.8f, 100);

        const f32 slop = pipeline.config.solver.linear_slop;
        const f32 h = pipeline.timestep;
        const f32 damp = 1.0f / (1.0f + pipeline.config.solver.linear_dampening*h);
        ds_BodyId body[2][3][4];
        f32 start_y[2][3][4];
        u32 fast[2][3][4];
        for (u32 clip = 0; clip < 2; ++clip)
        for (u32 k = 0; k < 3; ++k)
        for (u32 i = 0; i < 4; ++i)
        {
            const f32 y = (clip == 0) ? edge_y - 0.1f + rest[k] : edge_y + 3.0f*slop + rest[k];
            const u32 index = 1 + 12*clip + 4*k + i;
            const v3 position = V3(start_x, y, 1.2f*(f32) index);
            const q rotation = (type[k] == C_SHAPE_CAPSULE) ? lying : QIdentity();
            body[clip][k][i] = SlideWarmAdd(&mem, &pipeline, &cshape_db, type[k], V3(0.25f, 0.25f, 0.25f), radius[k], 0.3f, position, rotation, 1, 0.8f, index);
            const struct ds_Body *b = ds_BodyLookup(&pipeline, body[clip][k][i]).address;
            pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf[b->sim].linear_velocity = V3(speed_scale[i]*rest[k]/h, 0.0f, 0.0f);
            start_y[clip][k][i] = y;
            fast[clip][k][i] = 0;
        }

        f32 v_scale = 1.0f;
        for (u32 t = 0; t < tick_count; ++t)
        {
            ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
            v_scale *= damp;
            for (u32 clip = 0; clip < 2; ++clip)
            for (u32 k = 0; k < 3; ++k)
            for (u32 i = 0; i < 4; ++i)
            {
                const struct ds_Body *b = ds_BodyLookup(&pipeline, body[clip][k][i]).address;
                const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
                fast[clip][k][i] |= (sim->flags & BODY_FLAG_FAST) >> BODY_FLAG_FAST_BIT;
            }
        }

        for (u32 clip = 0; clip < 2; ++clip)
        for (u32 k = 0; k < 3; ++k)
        for (u32 i = 0; i < 4; ++i)
        {
            const f32 speed = speed_scale[i]*rest[k]/h;
            const ds_TransformWorld pose = DynamicsTestPose(&pipeline, body[clip][k][i]);
            const f32 x = (f32) pose.position.x;
            const f32 y = (f32) pose.position.y;
            if (!continuous)
            {
                if (clip == 0 && i == 3 && !(back < x && y - bound[k] < edge_y))
                {
                    fprintf(stderr, "CCD corner, no CCD: clipping %s at %g m/s ends at (%g, %g), not through the wall\n", shape_id[k], (f64) speed, (f64) x, (f64) y);
                    TEST_FAILURE;
                }
                continue;
            }

            if (clip == 1)
            {
                const struct ds_Body *b = ds_BodyLookup(&pipeline, body[clip][k][i]).address;
                const v3 v = pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf[b->sim].linear_velocity;
                const f32 v_free = speed*v_scale;
                const f32 dy = y - start_y[clip][k][i];
                const f32 dv = v.x - v_free;
                if (!fast[clip][k][i] || !(back + 1.0f < x) || !(-1e-4f <= dy && dy <= 1e-4f) || !(F32Abs(dv) <= 1e-5f*v_free))
                {
                    fprintf(stderr, "CCD corner, clearing %s at %g m/s: fast %u, end (%g, %g), start height %g, speed %g (free flight %g)\n", shape_id[k], (f64) speed, fast[clip][k][i], (f64) x, (f64) y, (f64) start_y[clip][k][i], (f64) v.x, (f64) v_free);
                    TEST_FAILURE;
                }
                continue;
            }

            const u32 held = (x < front);
            const u32 over = (y - bound[k] > edge_y);
            if (!fast[clip][k][i] || !(held || over))
            {
                fprintf(stderr, "CCD corner, clipping %s at %g m/s: fast %u, end (%g, %g), through the wall\n", shape_id[k], (f64) speed, fast[clip][k][i], (f64) x, (f64) y);
                TEST_FAILURE;
            }
        }

        ds_DynamicsConfigPop(&pipeline);
        ds_DynamicsDealloc(&pipeline);
        c_ShapeDBDealloc(&cshape_db);
        ArenaFree(&mem);
    }

    return output;
}

/*
CCD metrics, the baseline that speculative contacts are compared against (printed; asserted: no body tunnels, the run
is deterministic (two runs end bit-identical) and finite; left is a body kicked off a floor too small for the
impact). 100 bodies per floor, seeded (fixed seed, local generator), at 10 m spacing on the 120 x 120 m mesh floor
(DynamicsTestFloorAdd, 10 m cells) and a static hull slab (120 x 0.1 x 120 m), 5 s with gravity. Each draws its shape
(box 0.5 m, sphere r 0.25, capsule r 0.15 half height 0.3, stick 4 x 0.2 x 0.2, plate 1 x 0.04 x 1), its downward
speed (half the bodies 0.3 to 1, half 1 to 20 times its min extent per tick), its spin (0 to 30 rad/s about a random
axis) and a random orientation; it starts 1 to 3 m above the floor with its bounding sphere. Per floor and shape:
    held / tunnelled / left: at the end its center is above the floor / below it / it is off the floor's footprint
    (kicked away);
    on floor (held bodies): at the end its lowest point is within [-2 slop, slop] of the floor (resting, rolling or
    sliding on it);
    sink (held bodies): the deepest its lowest point went below the floor, mean and max;
    hover: ticks spent 0 to 1.25 slop above the floor while moving into it faster than 1 m/s (where CCD leaves a body
    with no contact yet), and the bodies with any.
*/
static struct test_Output DynamicsCCDMetricsTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    static const char *kind_id[5] = { "box", "sphere", "capsule", "stick", "plate" };
    static const char *target_id[2] = { "mesh", "hull slab" };
    const enum c_ShapeType type[5] = { C_SHAPE_CONVEX_HULL, C_SHAPE_SPHERE, C_SHAPE_CAPSULE, C_SHAPE_CONVEX_HULL, C_SHAPE_CONVEX_HULL };
    const v3 hw[5] = { V3(0.25f, 0.25f, 0.25f), V3Zero(), V3Zero(), V3(2.0f, 0.1f, 0.1f), V3(0.5f, 0.02f, 0.5f) };
    const f32 radius[5] = { 0.0f, 0.25f, 0.15f, 0.0f, 0.0f };
    const f32 half_height = 0.3f;
    const f32 min_extent[5] = { 0.25f, 0.25f, 0.15f, 0.1f, 0.02f };
    const f32 bound[5] = { V3Length(hw[0]), 0.25f, 0.45f, V3Length(hw[3]), V3Length(hw[4]) };
    const u64 seed = 2026112403;
    const u32 tick_count = 300;

    ds_TransformWorld end_pose[2][200];
    for (u32 run = 0; run < 2; ++run)
    {
        struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
        struct c_ShapeDB cshape_db = { 0 };
        c_ShapeDBAlloc(NULL, &cshape_db, 256, GROWABLE);
        const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
        struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
        ds_DynamicsConfigPush(&pipeline);
        DynamicsTestFloorAdd(&mem, &pipeline, &cshape_db, 10.0f);
        SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(60.0f, 0.05f, 60.0f), 0.0f, 0.0f, V3(200.0f, -0.05f, 60.0f), QIdentity(), 0, 0.8f, 1000);

        const f32 slop = pipeline.config.solver.linear_slop;
        const f32 h = pipeline.timestep;
        struct rng rng;
        RngLocalInit(&rng, seed);

        ds_BodyId body[200];
        u32 kind[200];
        f32 sink[200];
        f32 gap_end[200];
        u32 hover[200];
        u32 fast[200];
        for (u32 n = 0; n < 200; ++n)
        {
            const u32 target = n / 100;
            const u32 cell = n % 100;
            f32 u[10];
            for (u32 j = 0; j < 10; ++j)
            {
                u[j] = (f32) (RngLocalU64(&rng) >> 40) / 16777216.0f;
            }
            kind[n] = (u32) RngLocalU64Range(&rng, 0, 4);

            const u32 k = kind[n];
            const f32 scale = (u[0] < 0.5f) ? 0.3f + 1.4f*u[0] : 1.0f + 38.0f*(u[0] - 0.5f);
            const v3 axis = V3Normalize(V3(2.0f*u[1] - 1.0f, 2.0f*u[2] - 1.0f, 2.0f*u[3] - 1.0f));
            const q rotation = QNormalize(Q(2.0f*u[4] - 1.0f, 2.0f*u[5] - 1.0f, 2.0f*u[6] - 1.0f, 2.0f*u[7] - 1.0f));
            const v3 position = V3(15.0f + 10.0f*(f32) (cell % 10) + 140.0f*(f32) target, bound[k] + 1.0f + 2.0f*u[9], 15.0f + 10.0f*(f32) (cell / 10));
            body[n] = SlideWarmAdd(&mem, &pipeline, &cshape_db, type[k], hw[k], radius[k], half_height, position, rotation, 1, 0.8f, 1 + n);
            const struct ds_Body *b = ds_BodyLookup(&pipeline, body[n]).address;
            struct ds_BodyCompute *compute = pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf + b->sim;
            compute->linear_velocity = V3(0.0f, -scale*min_extent[k]/h, 0.0f);
            compute->angular_velocity = V3Scale(axis, 30.0f*u[8]);
            sink[n] = 0.0f;
            gap_end[n] = 0.0f;
            hover[n] = 0;
            fast[n] = 0;
        }

        for (u32 t = 0; t < tick_count; ++t)
        {
            ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
            for (u32 n = 0; n < 200; ++n)
            {
                const u32 k = kind[n];
                const struct ds_Body *b = ds_BodyLookup(&pipeline, body[n]).address;
                const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
                const q r = sim->world.rotation;
                f32 support = radius[k];
                if (type[k] == C_SHAPE_CAPSULE)
                {
                    support += half_height*F32Abs(QUnitRotate(r, V3(0.0f, 1.0f, 0.0f)).y);
                }
                else if (type[k] == C_SHAPE_CONVEX_HULL)
                {
                    support = hw[k].x*F32Abs(QUnitRotate(r, V3(1.0f, 0.0f, 0.0f)).y) + hw[k].y*F32Abs(QUnitRotate(r, V3(0.0f, 1.0f, 0.0f)).y) + hw[k].z*F32Abs(QUnitRotate(r, V3(0.0f, 0.0f, 1.0f)).y);
                }

                v3 v = V3Zero();
                if (b->set == SOLVER_SET_ACTIVE)
                {
                    v = pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf[b->sim].linear_velocity;
                }

                const f32 gap = (f32) sim->world.position.y - support;
                sink[n] = F32Max(sink[n], -gap);
                if (0.0f < gap && gap <= 1.25f*slop && v.y < -1.0f)
                {
                    hover[n] += 1;
                }
                fast[n] |= (sim->flags & BODY_FLAG_FAST) >> BODY_FLAG_FAST_BIT;
                gap_end[n] = gap;
            }
        }

        for (u32 n = 0; n < 200; ++n)
        {
            end_pose[run][n] = DynamicsTestPose(&pipeline, body[n]);
        }

        if (run == 0)
        {
            fprintf(stdout, "\tCCD metrics (seed %llu, 100 bodies per floor, %u ticks):\n", (long long unsigned int) seed, tick_count);
            for (u32 target = 0; target < 2; ++target)
            for (u32 k = 0; k < 5; ++k)
            {
                u32 count = 0;
                u32 fast_count = 0;
                u32 held = 0;
                u32 tunnelled = 0;
                u32 left = 0;
                u32 on_floor = 0;
                f32 sink_sum = 0.0f;
                f32 sink_max = 0.0f;
                u32 hover_ticks = 0;
                u32 hover_bodies = 0;
                for (u32 n = 100*target; n < 100*target + 100; ++n)
                {
                    if (kind[n] != k)
                    {
                        continue;
                    }

                    const f64 x = end_pose[run][n].position.x - 140.0*(f64) target;
                    const f64 y = end_pose[run][n].position.y;
                    const f64 z = end_pose[run][n].position.z;
                    count += 1;
                    fast_count += fast[n];
                    hover_ticks += hover[n];
                    hover_bodies += (hover[n] > 0);
                    if (!(0.0 <= x && x <= 120.0 && 0.0 <= z && z <= 120.0))
                    {
                        left += 1;
                        continue;
                    }

                    if (y < 0.0)
                    {
                        tunnelled += 1;
                        continue;
                    }

                    held += 1;
                    sink_sum += sink[n];
                    sink_max = F32Max(sink_max, sink[n]);
                    on_floor += (-2.0f*slop <= gap_end[n] && gap_end[n] <= slop);
                }

                const f32 sink_mean = (held) ? sink_sum / (f32) held : 0.0f;
                fprintf(stdout, "\t  %-9s %-7s n %2u fast %2u | held %2u tunnelled %2u left %2u | on floor %2u | sink mean %.4f max %.4f | hover ticks %3u bodies %2u\n", target_id[target], kind_id[k], count, fast_count, held, tunnelled, left, on_floor, (f64) sink_mean, (f64) sink_max, hover_ticks, hover_bodies);
                if (tunnelled)
                {
                    fprintf(stderr, "CCD metrics: %u of the %s bodies on the %s tunnelled\n", tunnelled, kind_id[k], target_id[target]);
                    TEST_FAILURE;
                }
            }
        }

        ds_DynamicsConfigPop(&pipeline);
        ds_DynamicsDealloc(&pipeline);
        c_ShapeDBDealloc(&cshape_db);
        ArenaFree(&mem);
    }

    for (u32 n = 0; n < 200; ++n)
    {
        const ds_TransformWorld p0 = end_pose[0][n];
        const ds_TransformWorld p1 = end_pose[1][n];
        const u32 finite = (p0.position.x - p0.position.x == 0.0) && (p0.position.y - p0.position.y == 0.0) && (p0.position.z - p0.position.z == 0.0) && F32FiniteCheck(p0.rotation.x) && F32FiniteCheck(p0.rotation.y) && F32FiniteCheck(p0.rotation.z) && F32FiniteCheck(p0.rotation.w);
        const u32 same = (p0.position.x == p1.position.x) && (p0.position.y == p1.position.y) && (p0.position.z == p1.position.z) && (p0.rotation.x == p1.rotation.x) && (p0.rotation.y == p1.rotation.y) && (p0.rotation.z == p1.rotation.z) && (p0.rotation.w == p1.rotation.w);
        if (!finite || !same)
        {
            fprintf(stderr, "CCD metrics: body %u ends at (%g, %g, %g) and (%g, %g, %g) in two runs\n", n, p0.position.x, p0.position.y, p0.position.z, p1.position.x, p1.position.y, p1.position.z);
            TEST_FAILURE;
        }
    }

    return output;
}

#define EDGE_HANG_TEST_RUNS 36

/*
Edge hang (printed only, no bounds): a box (1 x 0.5 x 1 m) lands tilted about z near the +x edge of a static hull
slab (6 x 0.1 x 120 m, top at y = 0, edge at x = 3), its low corners first, and tips over them. 36 runs 3 m apart
along z, 2 s, sleeping off: tilt 0.2 and 0.5 rad; impact speed 2, 6 and 11 m/s; sideways speed towards the edge 0
and 3 m/s; the low corners land 0.2, 0.5 and 0.8 m inside the edge. Per run:
    hang ticks: ticks in which the slab's top face (|n.y| > 0.9) pushed (normal impulse > 0) a point of the box that
    ends the tick more than linear_slop past the edge, over nothing;
    off: the box ends below the slab (center below -1 m).
Printed: the runs with hang ticks, the totals, and every run's outcome (o off, . on the slab).
*/
static struct test_Output DynamicsEdgeHangTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    const f32 tilt[2] = { 0.2f, 0.5f };
    const f32 impact_speed[3] = { 2.0f, 6.0f, 11.0f };
    const f32 side_speed[2] = { 0.0f, 3.0f };
    const f32 inside[3] = { 0.2f, 0.5f, 0.8f };
    const v3 hw = V3(0.5f, 0.25f, 0.5f);
    const f32 edge = 3.0f;
    const f32 gap = 0.1f;
    const u32 tick_count = 120;

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(edge, 0.05f, 60.0f), 0.0f, 0.0f, V3(0.0f, -0.05f, 0.0f), QIdentity(), 0, 0.8f, 0);

    const f32 slop = pipeline.config.solver.linear_slop;
    const f32 g = -pipeline.config.solver.gravity.y;
    ds_BodyId body[EDGE_HANG_TEST_RUNS];
    u32 body_index[EDGE_HANG_TEST_RUNS];
    u32 hang[EDGE_HANG_TEST_RUNS];
    ds_TransformWorld start[EDGE_HANG_TEST_RUNS];
    for (u32 n = 0; n < EDGE_HANG_TEST_RUNS; ++n)
    {
        const u32 ti = n / 18;
        const u32 si = (n / 6) % 3;
        const u32 vi = (n / 3) % 2;
        const u32 ii = n % 3;
        const q rotation = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), tilt[ti]);
        /* the low corners (-hw.x, -hw.y, +-hw.z) start gap above the slab and land inside[ii] inside the edge */
        const v3 low = QUnitRotate(rotation, V3(-hw.x, -hw.y, 0.0f));
        const f32 v0 = F32Sqrt(impact_speed[si]*impact_speed[si] - 2.0f*g*gap);
        const f32 fall = (impact_speed[si] - v0) / g;
        const v3 position = V3(edge - inside[ii] - side_speed[vi]*fall - low.x, gap - low.y, -52.5f + 3.0f*(f32) n);
        body[n] = SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, hw, 0.0f, 0.0f, position, rotation, 1, 0.8f, 1 + n);
        const struct slot slot = ds_BodyLookup(&pipeline, body[n]);
        const struct ds_Body *b = slot.address;
        pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf[b->sim].linear_velocity = V3(side_speed[vi], -v0, 0.0f);
        body_index[n] = slot.index;
        hang[n] = 0;
    }

    for (u32 t = 0; t < tick_count; ++t)
    {
        for (u32 n = 0; n < EDGE_HANG_TEST_RUNS; ++n)
        {
            start[n] = DynamicsTestPose(&pipeline, body[n]);
        }

        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);

        u32 hung[EDGE_HANG_TEST_RUNS] = { 0 };
        for (u32 i = 0; i < pipeline.contact_pool.count_max; ++i)
        {
            const struct ds_Contact *c = pipeline.contact_pool.buf + i;
            if (!ds_PoolSlotAllocated(c))
            {
                continue;
            }

            /* every contact is a box's with the slab: the boxes never meet */
            u32 n = EDGE_HANG_TEST_RUNS;
            u32 box_slot = 0;
            for (u32 k = 0; k < EDGE_HANG_TEST_RUNS; ++k)
            {
                if (c->body[0] == body_index[k] || c->body[1] == body_index[k])
                {
                    n = k;
                    box_slot = (c->body[1] == body_index[k]);
                }
            }

            if (n == EDGE_HANG_TEST_RUNS)
            {
                continue;
            }

            const ds_TransformWorld end = DynamicsTestPose(&pipeline, body[n]);
            const q turn = QMul(end.rotation, QConj(start[n].rotation));
            const v3 com_offset = pipeline.contact_narrow_pool.buf[i].com_offset;
            const ds_Array(ds_SolverManifold) array = ds_SolverManifoldArray(&pipeline, i);
            for (u32 j = 0; j < array.length; ++j)
            {
                const struct ds_SolverManifold *m = array.buf + j;
                for (u32 p = 0; p < m->point_count; ++p)
                {
                    /* the box's point relative to its center of mass at the tick's start (ds_SolverManifold) */
                    v3 r = m->anchor0[p];
                    if (box_slot == 1)
                    {
                        r = V3Sub(V3Sub(m->anchor0[p], com_offset), V3Scale(m->normal, m->depth[p]));
                    }

                    const f64 x = end.position.x + (f64) QUnitRotate(turn, r).x;
                    if (F32Abs(m->normal.y) > 0.9f && m->normal_impulse[p] > 0.0f && x > (f64) (edge + slop))
                    {
                        hung[n] = 1;
                    }
                }
            }
        }

        for (u32 n = 0; n < EDGE_HANG_TEST_RUNS; ++n)
        {
            hang[n] += hung[n];
        }
    }

    u32 hang_runs = 0;
    u32 hang_ticks = 0;
    u32 off = 0;
    char outcome[EDGE_HANG_TEST_RUNS + 1];
    for (u32 n = 0; n < EDGE_HANG_TEST_RUNS; ++n)
    {
        const ds_TransformWorld end = DynamicsTestPose(&pipeline, body[n]);
        const u32 fell = (end.position.y < -1.0);
        off += fell;
        hang_runs += (hang[n] > 0);
        hang_ticks += hang[n];
        outcome[n] = (fell) ? 'o' : '.';
        if (hang[n])
        {
            fprintf(stdout, "\tedge hang: tilt %.1f rad, impact %2.0f m/s, sideways %.0f m/s, low corners %.1f m inside: %u hang ticks, end (%.3f, %.3f)\n", (f64) tilt[n / 18], (f64) impact_speed[(n / 6) % 3], (f64) side_speed[(n / 3) % 2], (f64) inside[n % 3], hang[n], end.position.x, end.position.y);
        }
    }
    outcome[EDGE_HANG_TEST_RUNS] = '\0';
    fprintf(stdout, "\tedge hang: %u runs, %u with hang ticks (%u ticks), %u off; outcomes %s\n", EDGE_HANG_TEST_RUNS, hang_runs, hang_ticks, off, outcome);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

#define LEANING_BOX_TEST_RUNS 8

/*
Leaning box (printed only, no bounds): a box (0.5 x 1 x 0.5 m) leans against a static wall on the mesh floor
(DynamicsTestFloorAdd, 1 m cells), tilted 35 and 50 degrees about z towards the wall, its low bottom edge on the floor
across a cell (x = 2.5, crossing the cell's diagonal) and along the cells' shared edge (x = 3), either placed there or
dropped from 5 cm above. 8 runs 1.3 m apart along z, 10 s, sleeping off. Per run: the tick from which it rests (linear
speed below 1 mm/s and angular speed below 0.01 rad/s until the end), its end center and tilt, and its largest
angular speed over the last second.
*/
static struct test_Output DynamicsLeaningBoxTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    const f32 tilt[2] = { 35.0f*F32_PI/180.0f, 50.0f*F32_PI/180.0f };
    const f32 edge_x[2] = { 2.5f, 3.0f };
    const v3 hw = V3(0.25f, 0.5f, 0.25f);
    const u32 tick_count = 600;

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    DynamicsTestFloorAdd(&mem, &pipeline, &cshape_db, 1.0f);

    ds_BodyId body[LEANING_BOX_TEST_RUNS];
    u32 rest_tick[LEANING_BOX_TEST_RUNS];
    f32 w_last[LEANING_BOX_TEST_RUNS];
    for (u32 n = 0; n < LEANING_BOX_TEST_RUNS; ++n)
    {
        const q rotation = QUnitAxisAngle(V3(0.0f, 0.0f, 1.0f), -tilt[(n / 2) % 2]);
        /* the low bottom edge (+hw.x, -hw.y) on the floor at edge_x (or drop above), the top edge (+hw.x, +hw.y) against the wall */
        const v3 low = QUnitRotate(rotation, V3(hw.x, -hw.y, 0.0f));
        const v3 top = QUnitRotate(rotation, V3(hw.x, hw.y, 0.0f));
        const f32 drop = (n < 4) ? 0.0f : 0.05f;
        const f32 z = 1.5f + 1.3f*(f32) n;
        const v3 position = V3(edge_x[n % 2] - low.x, drop - low.y, z);
        SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(0.25f, 1.5f, 0.5f), 0.0f, 0.0f, V3(position.x + top.x + 0.25f, 1.5f, z), QIdentity(), 0, 0.8f, 1 + 2*n);
        body[n] = SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, hw, 0.0f, 0.0f, position, rotation, 1, 0.8f, 2 + 2*n);
        rest_tick[n] = 0;
        w_last[n] = 0.0f;
    }

    for (u32 t = 0; t < tick_count; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        for (u32 n = 0; n < LEANING_BOX_TEST_RUNS; ++n)
        {
            const struct ds_Body *b = ds_BodyLookup(&pipeline, body[n]).address;
            const struct ds_BodyCompute *compute = pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf + b->sim;
            const f32 v = V3Length(compute->linear_velocity);
            const f32 w = V3Length(compute->angular_velocity);
            if (v >= 1e-3f || w >= 1e-2f)
            {
                rest_tick[n] = t + 1;
            }

            if (t + 60 >= tick_count)
            {
                w_last[n] = F32Max(w_last[n], w);
            }
        }
    }

    for (u32 n = 0; n < LEANING_BOX_TEST_RUNS; ++n)
    {
        const ds_TransformWorld end = DynamicsTestPose(&pipeline, body[n]);
        const v3 axis_y = QUnitRotate(end.rotation, V3(0.0f, 1.0f, 0.0f));
        const f32 end_tilt = F32Acos(F32Clamp(axis_y.y, -1.0f, 1.0f)) * 180.0f / F32_PI;
        const char *start = (n < 4) ? "placed" : "dropped";
        const f64 tilt_deg = (f64) (tilt[(n / 2) % 2] * 180.0f / F32_PI);
        if (rest_tick[n] < tick_count)
        {
            fprintf(stdout, "\tleaning box: %-7s tilt %2.0f deg, edge x %.1f: rests from tick %3u, end center (%.4f, %.4f), tilt %.2f deg, |w| max last second %.2e\n", start, tilt_deg, (f64) edge_x[n % 2], rest_tick[n], end.position.x, end.position.y, (f64) end_tilt, (f64) w_last[n]);
        }
        else
        {
            fprintf(stdout, "\tleaning box: %-7s tilt %2.0f deg, edge x %.1f: still moving, end center (%.4f, %.4f), tilt %.2f deg, |w| max last second %.2e\n", start, tilt_deg, (f64) edge_x[n % 2], end.position.x, end.position.y, (f64) end_tilt, (f64) w_last[n]);
        }
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

/*
Tilted landing: a plate (1 x 0.04 x 1 m) falls one corner first at 11.2 m/s, spinning at 8.8 rad/s, onto a static
hull slab (120 x 0.1 x 120 m, top at y = 0) and onto the mesh floor (DynamicsTestFloorAdd, 10 m cells): the start
state of body 119 in DynamicsCCDMetricsTest. 2 s: its center stays above the floor (y > 0) on both. Printed: the
deepest its lowest point went below the floor, and its end height.
*/
static struct test_Output DynamicsTiltedLandingTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };
    (void) env;

    static const char *target_id[2] = { "mesh", "hull slab" };
    const v3 hw = V3(0.5f, 0.02f, 0.5f);
    const q rotation = Q(-0.502739906f, 0.59602195f, -0.55788976f, -0.284199774f);
    const u32 tick_count = 120;

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    DynamicsTestFloorAdd(&mem, &pipeline, &cshape_db, 10.0f);
    SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, V3(60.0f, 0.05f, 60.0f), 0.0f, 0.0f, V3(200.0f, -0.05f, 60.0f), QIdentity(), 0, 0.8f, 1000);

    ds_BodyId body[2];
    f32 sink[2];
    f32 lowest_center[2];
    for (u32 target = 0; target < 2; ++target)
    {
        body[target] = SlideWarmAdd(&mem, &pipeline, &cshape_db, C_SHAPE_CONVEX_HULL, hw, 0.0f, 0.0f, V3(105.0f + 140.0f*(f32) target, 2.26297951f, 25.0f), rotation, 1, 0.8f, 1 + target);
        const struct ds_Body *b = ds_BodyLookup(&pipeline, body[target]).address;
        struct ds_BodyCompute *compute = pipeline.solver_set_pool.buf[b->set].body_compute_pool.buf + b->sim;
        compute->linear_velocity = V3(0.0f, -11.2433653f, 0.0f);
        compute->angular_velocity = V3(6.17720318f, -3.19895983f, -5.48745346f);
        sink[target] = 0.0f;
        lowest_center[target] = F32_INFINITY;
    }

    for (u32 t = 0; t < tick_count; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        for (u32 target = 0; target < 2; ++target)
        {
            const ds_TransformWorld pose = DynamicsTestPose(&pipeline, body[target]);
            const q r = pose.rotation;
            const f32 support = hw.x*F32Abs(QUnitRotate(r, V3(1.0f, 0.0f, 0.0f)).y) + hw.y*F32Abs(QUnitRotate(r, V3(0.0f, 1.0f, 0.0f)).y) + hw.z*F32Abs(QUnitRotate(r, V3(0.0f, 0.0f, 1.0f)).y);
            sink[target] = F32Max(sink[target], support - (f32) pose.position.y);
            lowest_center[target] = F32Min(lowest_center[target], (f32) pose.position.y);
        }
    }

    for (u32 target = 0; target < 2; ++target)
    {
        const ds_TransformWorld end = DynamicsTestPose(&pipeline, body[target]);
        fprintf(stdout, "\ttilted landing, %-9s: sink max %.4f, lowest center %.4f, end center y %.4f\n", target_id[target], (f64) sink[target], (f64) lowest_center[target], end.position.y);
        if (!(lowest_center[target] > 0.0f))
        {
            fprintf(stderr, "tilted landing, %s: the plate's center went to y %g, below the floor\n", target_id[target], (f64) lowest_center[target]);
            TEST_FAILURE;
        }
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return output;
}

#define PROXY_TREE_ROUND_TEST_COUNT     3000
#define PROXY_TREE_ROUND_TEST_TICKS     48

/*
The wide proxy tree's rebuilds over the ticks: PROXY_TREE_ROUND_TEST_COUNT falling boxes, each its own body, 3 m
apart (no contacts; the boxes are re-inserted as they fall), more than the config's dynamics_subtree_limit holds
at its default. PROXY_TREE_ROUND_TEST_TICKS ticks; a debug build validates the tree after each. Checked:
    1. a new pipeline's walk stands at the root, moving up;
    2. a tick that starts with the walk there rebuilds the top alone: the walk is { 0 } after it;
    3. every other tick moves the walk, and the walk is back at the root after at most
       2 * (count / dynamics_leaf_rebuild_budget) + 2 of them (a re-insert may move a leaf ahead of the walk,
       where it is met again).
*/
static struct test_Output DynamicsProxyTreeRoundTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 32, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);

    const struct BVHWalk *walk = &pipeline.dbvh_walk;
    u32 ok = 1;
    if (walk->depth != 0 || walk->next != BVH_UP)
    {
        fprintf(stderr, "proxy tree rounds: a new pipeline's walk is at depth %u, next %u, expected the root, moving up\n",
            walk->depth, (u32) walk->next);
        ok = 0;
    }

    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.5f, 0.5f, 0.5f)) };
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("round_box"), &box_src).index;
    for (u32 i = 0; i < PROXY_TREE_ROUND_TEST_COUNT; ++i)
    {
        const v3 position = V3(3.0f * (f32) (i % 20), 3.0f * (f32) ((i / 20) % 15), 3.0f * (f32) (i / 300));
        SnapshotReuseTestBoxAdd(&pipeline, box_cshape, position, i);
    }

    const u32 walk_ticks_max = 2*(PROXY_TREE_ROUND_TEST_COUNT / g_config->dynamics_leaf_rebuild_budget) + 2;
    u32 walk_ticks = 0;
    u32 top_ticks = 0;
    for (u32 tick = 0; ok && tick < PROXY_TREE_ROUND_TEST_TICKS; ++tick)
    {
        const struct BVHWalk before = *walk;
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        if (before.depth == 0 && before.next == BVH_UP)
        {
            top_ticks += 1;
            walk_ticks = 0;
            if (walk->path != 0 || walk->depth != 0 || walk->next != BVH_DOWN_0)
            {
                fprintf(stderr, "proxy tree rounds: tick %u rebuilt the top and left the walk at depth %u, next %u, expected { 0 }\n",
                    tick, walk->depth, (u32) walk->next);
                ok = 0;
            }
        }
        else
        {
            walk_ticks += 1;
            const u32 moved = (walk->path != before.path || walk->depth != before.depth || walk->next != before.next);
            if (!moved || walk_ticks > walk_ticks_max)
            {
                fprintf(stderr, "proxy tree rounds: tick %u, %u ticks after the top's: walk moved %u, at most %u ticks expected\n",
                    tick, walk_ticks, moved, walk_ticks_max);
                ok = 0;
            }
        }
    }
    fprintf(stdout, "\tproxy tree rounds: %u boxes, %u ticks, %u of them rebuilt the top\n",
        PROXY_TREE_ROUND_TEST_COUNT, PROXY_TREE_ROUND_TEST_TICKS, top_ticks);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);

    TEST_TRUE(ok);

    return output;
}

#define SNAPSHOT_DAMAGE_TEST_BOXES      9
#define SNAPSHOT_DAMAGE_TEST_TICK_MAX   600

/*
 * The scene of the snapshot cut and proxy damage tests (sleep on): a terrain with a box on it; 40 m off a
 * floor, two stacks of three boxes with a distance joint between their top boxes, a kinematic box moving
 * into the first stack, a resting kinematic box, a lone box and a static sensor around the stacks. Ticked
 * until a set sleeps while the moving kinematic box has a contact; returns 0 if neither comes within
 * SNAPSHOT_DAMAGE_TEST_TICK_MAX ticks.
 */
static u32 SnapshotDamageTestScene(struct arena *mem, struct ds_Dynamics *pipeline, struct c_ShapeDB *cshape_db)
{
    pipeline->config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(pipeline);

    const struct c_Shape terrain = McTerrain(mem, 1.0f, 0.05f, NULL);
    const struct slot terrain_slot = c_ShapeDBAdd(cshape_db, Utf8Inline("damage_terrain"), &terrain);
    const struct ds_ShapePrefab terrain_prefab =
    {
        .cshape = terrain_slot.index,
        .density = 1.0f,
        .friction = 0.8f,
    };
    const struct ds_BodyPrefab static_prefab = { .motion = DS_MOTION_STATIC };
    const ds_TransformWorld t_origin = { .rotation = QIdentity(), .position = dynamics_test_origin[0] };
    const ds_Transform t_local = ds_TransformIdentity();
    const ds_BodyId terrain_body = ds_BodyAdd(pipeline, &static_prefab, &t_origin, 0);
    ds_ShapeAdd(pipeline, &terrain_prefab, &t_local, terrain_body, 0, 0, 0, DS_EXTERNAL_ID_NULL);

    /* 0: on the terrain; 1: the floor; 2-4 and 5-7: the stacks, bottom first; 8: the lone box */
    const v3 unit = V3(0.5f, 0.5f, 0.5f);
    const v3 position[SNAPSHOT_DAMAGE_TEST_BOXES] =
    {
        V3(6.0f, 1.0f, 6.0f),
        V3(40.0f, -0.5f, 0.0f),
        V3(40.0f, 0.5f, 0.0f),
        V3(40.0f, 1.5f, 0.0f),
        V3(40.0f, 2.5f, 0.0f),
        V3(43.0f, 0.5f, 0.0f),
        V3(43.0f, 1.5f, 0.0f),
        V3(43.0f, 2.5f, 0.0f),
        V3(50.0f, 0.5f, 0.0f),
    };
    ds_BodyId body[SNAPSHOT_DAMAGE_TEST_BOXES];
    for (u32 i = 0; i < SNAPSHOT_DAMAGE_TEST_BOXES; ++i)
    {
        const struct dynamics_TestBox box =
        {
            .position = position[i],
            .rotation = QIdentity(),
            .hw = (i == 1) ? V3(12.0f, 0.5f, 6.0f) : unit,
            .dynamic = (i != 1),
            .friction = 0.8f,
        };
        body[i] = DynamicsTestBoxAdd(mem, pipeline, cshape_db, &box, dynamics_test_origin[0], 1 + i);
    }

    struct ds_DistanceJointPrefab joint_prefab;
    ds_DistanceJointPrefab(&joint_prefab, 3.0f, ds_BreakageOptionNone());
    ds_DistanceJointAdd(pipeline, &joint_prefab, body[4], &t_local, body[7], &t_local, 100);

    /* 0: moves into the first stack's bottom box; 1: rests */
    const struct c_Shape unit_box = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(mem, unit) };
    const struct slot unit_slot = c_ShapeDBAdd(cshape_db, Utf8Inline("damage_kinematic"), &unit_box);
    const struct ds_ShapePrefab unit_prefab =
    {
        .cshape = unit_slot.index,
        .density = 1.0f,
        .friction = 0.8f,
    };
    const struct ds_BodyPrefab kinematic_prefab = { .motion = DS_MOTION_KINEMATIC };
    const v3 kinematic_position[2] = { V3(38.8f, 0.5f, 0.0f), V3(46.0f, 0.5f, 4.0f) };
    ds_BodyId kinematic[2];
    for (u32 i = 0; i < 2; ++i)
    {
        const v3f64 at = V3F64Add(dynamics_test_origin[0], V3Promote(kinematic_position[i]));
        const ds_TransformWorld t_kinematic = { .rotation = QIdentity(), .position = at };
        kinematic[i] = ds_BodyAdd(pipeline, &kinematic_prefab, &t_kinematic, 200 + i);
        ds_ShapeAdd(pipeline, &unit_prefab, &t_local, kinematic[i], 0, 0, 0, 210 + i);
    }
    ds_BodyVelocitySet(pipeline, kinematic[0], V3(0.25f, 0.0f, 0.0f), V3(0.0f, 0.0f, 0.0f));

    const struct c_Shape zone = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(mem, V3(3.0f, 3.0f, 3.0f)) };
    const struct slot zone_slot = c_ShapeDBAdd(cshape_db, Utf8Inline("damage_zone"), &zone);
    const struct ds_ShapePrefab zone_prefab =
    {
        .cshape = zone_slot.index,
        .density = 1.0f,
        .friction = 0.8f,
        .pool_flags = DS_SHAPE_SENSOR | DS_SENSOR_EMIT_SHAPE_OVERLAP | DS_SENSOR_EMIT_BODY_OVERLAP,
    };
    const v3f64 zone_at = V3F64Add(dynamics_test_origin[0], V3Promote(V3(41.5f, 1.5f, 0.0f)));
    const ds_TransformWorld t_zone = { .rotation = QIdentity(), .position = zone_at };
    const ds_BodyId zone_body = ds_BodyAdd(pipeline, &static_prefab, &t_zone, 300);
    ds_ShapeAdd(pipeline, &zone_prefab, &t_local, zone_body, 0, 0, 0, 301);

    for (u32 t = 0; t < SNAPSHOT_DAMAGE_TEST_TICK_MAX; ++t)
    {
        SnapshotTestTick(pipeline);
        u32 kinematic_contacts = 0;
        for (u32 i = 0; i < pipeline->contact_pool.count_max; ++i)
        {
            const struct ds_Contact *c = pipeline->contact_pool.buf + i;
            kinematic_contacts += (ds_PoolSlotAllocated(c) && ds_ContactMotion(c) == DS_MOTION_KINEMATIC);
        }

        if (kinematic_contacts && SnapshotTestSleepingSetCount(pipeline))
        {
            return 1;
        }
    }

    return 0;
}

#define SNAPSHOT_CUT_TEST_BLOCKS     96      /* the stream after its fixed header: a random cut per block */

/*
 * Truncations of the damage scene's snapshot (pools of 2 slots at the start, so each has grown): every cut
 * inside the first bytes and inside the three fields after the config, and a random cut in each of
 * SNAPSHOT_CUT_TEST_BLOCKS equal blocks of the rest. ds_DynamicsTryDeserialize returns 0 and leaves the
 * stream position and the arena as they were.
 */
static u32 SnapshotCutTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_DynamicsConfig config = ds_DynamicsConfigDefault();
    config.initial_size = 2;
    struct ds_Dynamics pipeline = ds_DynamicsAlloc(&config, &external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = SnapshotDamageTestScene(&mem, &pipeline, &cshape_db);
    if (!success)
    {
        fprintf(stdout, "    the scene holds no sleeping set beside a kinematic contact\n");
    }

    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    ds_DynamicsSerialize(&snap, &pipeline);
    const u64 after_config = 2*sizeof(u64) + ds_DynamicsConfigSerializeBitPackedSize(&pipeline.config) / 8;
    const u64 after_config_size = sizeof(u64) + 2*sizeof(u32);
    const u64 fixed = 3*sizeof(u64) + 2*sizeof(u32);
    const u64 block = (size - fixed) / SNAPSHOT_CUT_TEST_BLOCKS;
    u32 kept = 0;
    u32 tried = 0;
    for (u64 k = 0; k < fixed + after_config_size + SNAPSHOT_CUT_TEST_BLOCKS; ++k)
    {
        u64 cut = k;
        if (k >= fixed + after_config_size)
        {
            cut = fixed + (k - fixed - after_config_size)*block + RngU64Range(0, block - 1);
        }
        else if (k >= fixed)
        {
            cut = after_config + (k - fixed);
        }

        tried += 1;
        ArenaPushRecord(&mem);
        struct SS view = snap;
        view.bit_index = 0;
        view.bit_count = 8*cut;
        const u64 mem_left = mem.mem_left;
        struct ds_Dynamics copy;
        const u32 restored = ds_DynamicsTryDeserialize(&mem, &view, &copy, &external);
        const u32 clean = (!restored && view.bit_index == 0 && mem.mem_left == mem_left);
        if (restored)
        {
            ds_DynamicsDealloc(&copy);
        }

        if (!clean && kept < 8)
        {
            fprintf(stdout, "    cut at %llu B: restored %u, stream at bit %llu, arena %lld B off\n",
                (unsigned long long) cut, restored, (unsigned long long) view.bit_index,
                (long long) (mem_left - mem.mem_left));
        }

        kept += !clean;
        ArenaPopRecord(&mem);
    }

    fprintf(stdout, "  %llu B at frame %llu, %u bodies, %u contacts, %u sleeping sets: ",
        (unsigned long long) size, (unsigned long long) pipeline.frames_completed, pipeline.body_pool.count,
        pipeline.contact_pool.count, SnapshotTestSleepingSetCount(&pipeline));
    fprintf(stdout, "%u of %u truncations not rejected cleanly\n", kept, tried);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success && kept == 0;
}

/* truncated snapshots are rejected (SnapshotCutTestRun) */
static struct test_Output DynamicsSnapshotCutTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SnapshotCutTestRun());

	return output;
}

/* The first two allocated shapes of the motion's tree (sensors left out); returns how many were found */
static u32 SnapshotProxyDamageTestShapes(u32 shape[2], const struct ds_Dynamics *pipeline, const u32 motion)
{
    u32 count = 0;
    for (u32 i = 0; i < pipeline->shape_pool.count_max && count < 2; ++i)
    {
        const struct ds_Shape *s = pipeline->shape_pool.buf + i;
        if (ds_PoolSlotAllocated(s) && ds_ShapeMotion(s) == motion && !ds_ShapeSensorCheck(s))
        {
            shape[count] = i;
            count += 1;
        }
    }

    return count;
}

/*
 * A shape's proxy index damaged in the damage scene's snapshot, a shape of each tree in turn: an index
 * beyond the tree's leaf pool, the pool's first never-used slot and another shape's leaf.
 * ds_DynamicsTryDeserialize returns 0 and leaves the stream position and the arena as they were.
 */
static u32 SnapshotProxyDamageTestRun(void)
{
    struct arena mem = ArenaAlloc(NULL, 128*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_DynamicsConfig config = ds_DynamicsConfigDefault();
    config.initial_size = 2;
    struct ds_Dynamics pipeline = ds_DynamicsAlloc(&config, &external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    u32 success = SnapshotDamageTestScene(&mem, &pipeline, &cshape_db);
    if (!success)
    {
        fprintf(stdout, "    the scene holds no sleeping set beside a kinematic contact\n");
    }

    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    struct SS snap = SSAlloc(&mem, size);
    u32 tried = 0;
    u32 accepted = 0;
    for (u32 motion = DS_MOTION_STATIC; motion <= DS_MOTION_KINEMATIC; ++motion)
    {
        u32 shape[2];
        if (SnapshotProxyDamageTestShapes(shape, &pipeline, motion) != 2)
        {
            fprintf(stdout, "    the scene holds fewer than two shapes of motion %u\n", motion);
            success = 0;
            continue;
        }

        const struct BVH *bvh = pipeline.bvh + motion;
        struct ds_Shape *damaged = pipeline.shape_pool.buf + shape[0];
        const u32 proxy = damaged->proxy;
        const u32 damage[3] = { U32_MAX >> 1, bvh->leaf.count_max, pipeline.shape_pool.buf[shape[1]].proxy };
        for (u32 k = 0; k < 3; ++k)
        {
            damaged->proxy = damage[k];
            snap.bit_index = 0;
            ds_DynamicsSerialize(&snap, &pipeline);
            damaged->proxy = proxy;

            ArenaPushRecord(&mem);
            snap.bit_index = 0;
            const u64 mem_left = mem.mem_left;
            struct ds_Dynamics copy;
            const u32 restored = ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external);
            if (restored)
            {
                ds_DynamicsDealloc(&copy);
            }
            else if (snap.bit_index != 0 || mem.mem_left != mem_left)
            {
                fprintf(stdout, "    motion %u, damage %u: rejected, stream at bit %llu, arena %lld B off\n",
                    motion, k, (unsigned long long) snap.bit_index, (long long) (mem_left - mem.mem_left));
                success = 0;
            }

            tried += 1;
            accepted += restored;
            ArenaPopRecord(&mem);
        }
    }

    fprintf(stdout, "  %u of %u snapshots with a damaged proxy index accepted\n", accepted, tried);
    success = success && accepted == 0;

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return success;
}

/* snapshots with a damaged proxy index are rejected (SnapshotProxyDamageTestRun) */
static struct test_Output DynamicsSnapshotProxyDamageTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    TEST_TRUE(SnapshotProxyDamageTestRun());

	return output;
}

#define BROADPHASE_TEST_SIDE         4       /* the dynamic boxes: a lattice of SIDE^3 */
#define BROADPHASE_TEST_SHAPE_MAX    128
#define BROADPHASE_TEST_TICKS        240

/*
Every two proxies that overlap have a contact, and no contact outlives its overlap. A static ground with four
static posts, a lattice of dynamic boxes dropped onto it (each off its lattice point by up to 0.1 m, from a fixed
integer sequence) and two kinematic boxes driven through the pile; sleeping is off. After each tick, for every
two shapes of different bodies, one of them dynamic, with their boxes in the trees:
    1. a contact means the boxes overlap;
    2. boxes that overlapped after the tick before and overlap now have a contact (a pair that began to overlap
       in this tick gets its contact in the next one's broadphase).
The run must have had contacts of a dynamic box with a static, a dynamic and a kinematic shape.
*/
static struct test_Output DynamicsBroadphaseCompleteTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 16, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);

    const struct c_Shape ground_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(20.0f, 0.5f, 20.0f)) };
    const struct c_Shape post_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.25f, 1.0f, 0.25f)) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f)) };
    const u32 ground_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("broad_ground"), &ground_src).index;
    const u32 post_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("broad_post"), &post_src).index;
    const u32 box_cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("broad_box"), &box_src).index;
    struct ds_ShapePrefab prefab =
    {
        .cshape = ground_cshape,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const ds_Transform t_identity = ds_TransformIdentity();
    u64 id = 1;

    const ds_BodyId ground = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(0.0f, -0.5f, 0.0f), id);
    ds_ShapeAdd(&pipeline, &prefab, &t_identity, ground, 0, 0, 0, id);
    prefab.cshape = post_cshape;
    for (u32 i = 0; i < 4; ++i)
    {
        id += 1;
        const v3 position = V3((i & 1) ? 1.5f : -1.5f, 1.0f, (i & 2) ? 1.5f : -1.5f);
        const ds_BodyId post = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, position, id);
        ds_ShapeAdd(&pipeline, &prefab, &t_identity, post, 0, 0, 0, id);
    }

    prefab.cshape = box_cshape;
    u32 sequence = 12345;
    for (u32 i = 0; i < BROADPHASE_TEST_SIDE*BROADPHASE_TEST_SIDE*BROADPHASE_TEST_SIDE; ++i)
    {
        f32 offset[3];
        for (u32 k = 0; k < 3; ++k)
        {
            sequence = sequence*1664525u + 1013904223u;
            offset[k] = 0.2f*((f32) (sequence >> 16) / 65535.0f - 0.5f);
        }

        const u32 ix = i % BROADPHASE_TEST_SIDE;
        const u32 iy = (i / BROADPHASE_TEST_SIDE) % BROADPHASE_TEST_SIDE;
        const u32 iz = i / (BROADPHASE_TEST_SIDE*BROADPHASE_TEST_SIDE);
        const v3 position = V3(0.6f*(f32) ix - 0.9f + offset[0], 1.0f + 0.7f*(f32) iy + offset[1], 0.6f*(f32) iz - 0.9f + offset[2]);
        id += 1;
        const ds_BodyId box = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, position, id);
        ds_ShapeAdd(&pipeline, &prefab, &t_identity, box, 0, 0, 0, id);
    }

    for (u32 i = 0; i < 2; ++i)
    {
        const f32 side = (i == 0) ? -1.0f : 1.0f;
        id += 1;
        const ds_BodyId kinematic = SensorFetchTestBody(&pipeline, DS_MOTION_KINEMATIC, V3(4.0f*side, 0.3f, 0.4f*side), id);
        ds_ShapeAdd(&pipeline, &prefab, &t_identity, kinematic, 0, 0, 0, id);
        ds_BodyVelocitySet(&pipeline, kinematic, V3(-side, 0.0f, 0.0f), V3(0.0f, 0.0f, 0.0f));
    }

    const u32 shape_count = pipeline.shape_pool.count_max;
    ds_Assert(shape_count <= BROADPHASE_TEST_SHAPE_MAX);
    struct aabb box_before[BROADPHASE_TEST_SHAPE_MAX];
    struct aabb box_now[BROADPHASE_TEST_SHAPE_MAX];
    u32 partner_contacts[3] = { 0 };    /* [motion]: contacts of a dynamic shape with a shape of that motion, over the run */
    u32 failures = 0;
    for (u32 tick = 0; tick < BROADPHASE_TEST_TICKS; ++tick)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        ds_PoolFlush(pipeline.event_pool);
        DLLFlush(pipeline.event_list);

        for (u32 i = 0; i < shape_count; ++i)
        {
            const struct ds_Shape *shape = pipeline.shape_pool.buf + i;
            box_now[i] = pipeline.bvh[ds_ShapeMotion(shape)].leaf.buf[shape->proxy].bbox;
        }

        for (u32 i = 0; i < shape_count; ++i)
        {
            const struct ds_Shape *shape_i = pipeline.shape_pool.buf + i;
            for (u32 j = i + 1; j < shape_count; ++j)
            {
                const struct ds_Shape *shape_j = pipeline.shape_pool.buf + j;
                const u32 one_dynamic = ds_ShapeMotion(shape_i) == DS_MOTION_DYNAMIC || ds_ShapeMotion(shape_j) == DS_MOTION_DYNAMIC;
                if (shape_i->body == shape_j->body || !one_dynamic)
                {
                    continue;
                }

                const u32 contact = ds_ContactKeyLookup(&pipeline, ds_ContactKeyCanonical(i, j)).address != NULL;
                const u32 overlap = AabbTest(box_now + i, box_now + j);
                const u32 overlap_before = tick > 0 && AabbTest(box_before + i, box_before + j);
                if (contact)
                {
                    const struct ds_Shape *partner = (ds_ShapeMotion(shape_i) == DS_MOTION_DYNAMIC) ? shape_j : shape_i;
                    partner_contacts[ds_ShapeMotion(partner)] += 1;
                }

                if ((contact && !overlap) || (overlap && overlap_before && !contact))
                {
                    if (failures < 8)
                    {
                        fprintf(stderr, "broadphase: tick %u, shapes %u (motion %u) and %u (motion %u): contact %u, overlap %u, overlap the tick before %u\n",
                            tick, i, ds_ShapeMotion(shape_i), j, ds_ShapeMotion(shape_j), contact, overlap, overlap_before);
                    }

                    failures += 1;
                }
            }
        }

        memcpy(box_before, box_now, shape_count*sizeof(struct aabb));
    }
    fprintf(stdout, "\tbroadphase: %u shapes, %u ticks; contacts of a dynamic shape, summed over the ticks: %u static, %u dynamic, %u kinematic\n",
        shape_count, BROADPHASE_TEST_TICKS, partner_contacts[DS_MOTION_STATIC], partner_contacts[DS_MOTION_DYNAMIC], partner_contacts[DS_MOTION_KINEMATIC]);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);

    TEST_TRUE(failures == 0);
    TEST_TRUE(partner_contacts[DS_MOTION_STATIC] > 0 && partner_contacts[DS_MOTION_DYNAMIC] > 0 && partner_contacts[DS_MOTION_KINEMATIC] > 0);

    return output;
}

#define STATIC_TREE_TEST_SIDE    6       /* the static boxes: a lattice of SIDE^3, added row by row */
#define STATIC_TREE_TEST_COUNT   (STATIC_TREE_TEST_SIDE*STATIC_TREE_TEST_SIDE*STATIC_TREE_TEST_SIDE)

/* BVHCost of a copy of bvh (through its serialization) after BVHSubtreeRebuild from its root; -1 if the copy fails */
static f32 StaticTreeTestRebuiltCost(struct arena *mem, const struct BVH *bvh)
{
    ArenaPushRecord(mem);
    struct SS ss = SSAlloc(mem, BVHSerializeSize(bvh));
    BVHSerialize(&ss, bvh);
    ss.bit_index = 0;
    struct BVH copy;
    f32 cost = -1.0f;
    if (BVHTryDeserialize(NULL, &ss, &copy, 4096, g_config->thread_count, GROWABLE))
    {
        BVHSubtreeRebuild(mem, &copy, BVH_ROOT);
        BVHValidate(&copy);
        cost = BVHCost(&copy);
        BVHFree(&copy);
    }
    ArenaPopRecord(mem);

    return cost;
}

/* 1 if the pipeline's flag is set; then a tick, and 1 if the flag is clear and the static tree's cost is expected. Prints what failed. */
static u32 StaticTreeTestTick(struct ds_Dynamics *pipeline, const char *what, const f32 expected)
{
    const u32 was_dirty = pipeline->static_bvh_dirty;
    SnapshotTestTick(pipeline);
    const struct BVH *bvh = pipeline->bvh + DS_MOTION_STATIC;
    BVHValidate(bvh);
    const f32 cost = BVHCost(bvh);
    if (was_dirty != 1 || pipeline->static_bvh_dirty != 0 || cost != expected)
    {
        fprintf(stderr, "static tree, %s: flag %u before the tick and %u after, cost %f, a whole rebuild's %f\n",
            what, was_dirty, pipeline->static_bvh_dirty, (f64) cost, (f64) expected);
        return 0;
    }

    return 1;
}

/*
The static tree is rebuilt whole by the first tick after a static shape was added or removed (static_bvh_dirty).
A lattice of static boxes of mixed sizes added row by row, a static sensor box and a dynamic box:
    1. a new pipeline's flag is clear, and a dynamic shape leaves it clear, added or removed;
    2. the static adds set it, and a snapshot taken then carries it; the tick clears it and leaves the tree a
       whole rebuild gives: the BVHCost of a copy of the inserted tree rebuilt from its root, which is another
       than the inserted tree's. The snapshot's copy does the same in its first tick;
    3. a tick without a static change leaves the flag clear;
    4. a static sensor added leaves the flag clear and the tree as it was; then every second static body removed:
       the flag, and the next tick's tree is a whole rebuild's again;
    5. every static body removed: the flag, and the next tick leaves an empty tree.
*/
static struct test_Output DynamicsStaticTreeRebuildTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 32*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 16, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    const struct BVH *bvh = pipeline.bvh + DS_MOTION_STATIC;
    u32 ok = 1;

    const v3 half[3] = { V3(0.25f, 0.25f, 0.25f), V3(0.75f, 0.25f, 0.5f), V3(0.4f, 0.9f, 0.3f) };
    u32 cshape[3];
    cshape[0] = c_ShapeDBAdd(&cshape_db, Utf8Inline("static_tree_0"), &(struct c_Shape) { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, half[0]) }).index;
    cshape[1] = c_ShapeDBAdd(&cshape_db, Utf8Inline("static_tree_1"), &(struct c_Shape) { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, half[1]) }).index;
    cshape[2] = c_ShapeDBAdd(&cshape_db, Utf8Inline("static_tree_2"), &(struct c_Shape) { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, half[2]) }).index;
    struct ds_ShapePrefab prefab =
    {
        .cshape = cshape[0],
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const ds_Transform t_identity = ds_TransformIdentity();
    u64 id = 1;

    /* 1. */
    const u32 dirty_new = pipeline.static_bvh_dirty;
    const ds_BodyId dynamic = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(-50.0f, 0.0f, 0.0f), id);
    ds_ShapeAdd(&pipeline, &prefab, &t_identity, dynamic, 0, 0, 0, id);
    const u32 dirty_dynamic_added = pipeline.static_bvh_dirty;
    ds_BodyRemove(&mem, &pipeline, dynamic);
    if (dirty_new || dirty_dynamic_added || pipeline.static_bvh_dirty)
    {
        fprintf(stderr, "static tree: the flag is %u in a new pipeline, %u after a dynamic shape's add, %u after its removal\n",
            dirty_new, dirty_dynamic_added, pipeline.static_bvh_dirty);
        ok = 0;
    }

    /* 2. */
    ds_BodyId body[STATIC_TREE_TEST_COUNT];
    u32 sequence = 2463534242u;
    for (u32 i = 0; i < STATIC_TREE_TEST_COUNT; ++i)
    {
        const u32 ix = i % STATIC_TREE_TEST_SIDE;
        const u32 iy = (i / STATIC_TREE_TEST_SIDE) % STATIC_TREE_TEST_SIDE;
        const u32 iz = i / (STATIC_TREE_TEST_SIDE*STATIC_TREE_TEST_SIDE);
        sequence = sequence*1664525u + 1013904223u;
        prefab.cshape = cshape[(sequence >> 16) % 3];
        id += 1;
        body[i] = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(2.0f*(f32) ix, 2.0f*(f32) iy, 2.0f*(f32) iz), id);
        ds_ShapeAdd(&pipeline, &prefab, &t_identity, body[i], 0, 0, 0, id);
    }

    const f32 cost_inserted = BVHCost(bvh);
    f32 cost_rebuilt = StaticTreeTestRebuiltCost(&mem, bvh);
    if (cost_rebuilt == cost_inserted || bvh->leaf.count != STATIC_TREE_TEST_COUNT)
    {
        fprintf(stderr, "static tree: %u leaves; the inserted tree costs %f and a whole rebuild of it %f: the test needs them to differ\n",
            bvh->leaf.count, (f64) cost_inserted, (f64) cost_rebuilt);
        ok = 0;
    }

    struct SS snap = SSAlloc(&mem, ds_DynamicsSerializeSize(&pipeline));
    ds_DynamicsSerialize(&snap, &pipeline);
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    if (!ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external))
    {
        fprintf(stderr, "static tree: the snapshot did not restore\n");
        ok = 0;
    }
    else
    {
        ok = StaticTreeTestTick(&copy, "the snapshot's copy", cost_rebuilt) && ok;
        ds_DynamicsDealloc(&copy);
    }

    ds_DynamicsConfigPush(&pipeline);
    ok = StaticTreeTestTick(&pipeline, "the lattice added", cost_rebuilt) && ok;

    /* 3. */
    SnapshotTestTick(&pipeline);
    if (pipeline.static_bvh_dirty || BVHCost(bvh) != cost_rebuilt)
    {
        fprintf(stderr, "static tree: a tick without a static change: flag %u, cost %f, before it %f\n",
            pipeline.static_bvh_dirty, (f64) BVHCost(bvh), (f64) cost_rebuilt);
        ok = 0;
    }

    /* 4. */
    prefab.cshape = cshape[0];
    prefab.pool_flags = DS_SHAPE_SENSOR;
    id += 1;
    const ds_BodyId sensor = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(-3.0f, 0.0f, 0.0f), id);
    const u32 leaves = bvh->leaf.count;
    ds_ShapeAdd(&pipeline, &prefab, &t_identity, sensor, 0, 0, 0, id);
    if (pipeline.static_bvh_dirty || bvh->leaf.count != leaves)
    {
        fprintf(stderr, "static tree, a static sensor added: flag %u, %u leaves, before it %u\n", pipeline.static_bvh_dirty, bvh->leaf.count, leaves);
        ok = 0;
    }

    for (u32 i = 0; i < STATIC_TREE_TEST_COUNT; i += 2)
    {
        ds_BodyRemove(&mem, &pipeline, body[i]);
    }
    cost_rebuilt = StaticTreeTestRebuiltCost(&mem, bvh);
    ok = StaticTreeTestTick(&pipeline, "every second body removed", cost_rebuilt) && ok;

    /* 5. */
    ds_BodyRemove(&mem, &pipeline, sensor);
    for (u32 i = 1; i < STATIC_TREE_TEST_COUNT; i += 2)
    {
        ds_BodyRemove(&mem, &pipeline, body[i]);
    }
    ok = StaticTreeTestTick(&pipeline, "every body removed", 0.0f) && ok;
    if (bvh->leaf.count != 0 || bvh->node.buf[BVH_ROOT].count != 0)
    {
        fprintf(stderr, "static tree: every body removed: %u leaves in the pool, %u below the root\n", bvh->leaf.count, bvh->node.buf[BVH_ROOT].count);
        ok = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);

    TEST_TRUE(ok);

    return output;
}

/* 1 if the pipeline's flag is set; then a tick, and 1 if the flag is clear and the kinematic tree's cost is expected. Prints what failed. */
static u32 KinematicTreeTestTick(struct ds_Dynamics *pipeline, const char *what, const f32 expected)
{
    const u32 was_dirty = pipeline->kinematic_bvh_dirty;
    SnapshotTestTick(pipeline);
    const struct BVH *bvh = pipeline->bvh + DS_MOTION_KINEMATIC;
    BVHValidate(bvh);
    const f32 cost = BVHCost(bvh);
    if (was_dirty != 1 || pipeline->kinematic_bvh_dirty != 0 || cost != expected)
    {
        fprintf(stderr, "kinematic tree, %s: flag %u before the tick and %u after, cost %f, a whole rebuild's %f\n",
            what, was_dirty, pipeline->kinematic_bvh_dirty, (f64) cost, (f64) expected);
        return 0;
    }

    return 1;
}

/*
The kinematic tree is rebuilt whole by the first tick after a kinematic shape was added, removed or re-inserted
(kinematic_bvh_dirty). A lattice of resting kinematic boxes of mixed sizes added row by row, a kinematic sensor
box, a dynamic box and a static box:
    1. a new pipeline's flag is clear, and a dynamic or a static shape leaves it clear, added or removed;
    2. the kinematic adds set it, and a snapshot taken then carries it; the tick clears it and leaves the tree a
       whole rebuild gives: the BVHCost of a copy of the inserted tree rebuilt from its root, which is another
       than the inserted tree's. The snapshot's copy does the same in its first tick;
    3. a tick in which no kinematic body moves leaves the flag clear and the tree as it was;
    4. one body moved out of its proxy by a tick: that tick's re-insert sets the flag. The body stopped, the
       next tick clears it and leaves a whole rebuild's tree;
    5. a kinematic sensor added leaves the flag clear and the tree as it was; then every second kinematic body
       removed: the flag, and the next tick's tree is a whole rebuild's again;
    6. every kinematic body removed: the flag, and the next tick leaves an empty tree.
*/
static struct test_Output DynamicsKinematicTreeRebuildTest(struct test_Environment *env)
{
    struct test_Output output = { .success = 1, .id = __func__ };

    struct arena mem = ArenaAlloc(NULL, 32*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 16, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    const struct BVH *bvh = pipeline.bvh + DS_MOTION_KINEMATIC;
    u32 ok = 1;

    const v3 half[3] = { V3(0.25f, 0.25f, 0.25f), V3(0.75f, 0.25f, 0.5f), V3(0.4f, 0.9f, 0.3f) };
    u32 cshape[3];
    cshape[0] = c_ShapeDBAdd(&cshape_db, Utf8Inline("kinematic_tree_0"), &(struct c_Shape) { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, half[0]) }).index;
    cshape[1] = c_ShapeDBAdd(&cshape_db, Utf8Inline("kinematic_tree_1"), &(struct c_Shape) { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, half[1]) }).index;
    cshape[2] = c_ShapeDBAdd(&cshape_db, Utf8Inline("kinematic_tree_2"), &(struct c_Shape) { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, half[2]) }).index;
    struct ds_ShapePrefab prefab =
    {
        .cshape = cshape[0],
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const ds_Transform t_identity = ds_TransformIdentity();
    u64 id = 1;

    /* 1. */
    const u32 dirty_new = pipeline.kinematic_bvh_dirty;
    const ds_BodyId dynamic = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(-50.0f, 0.0f, 0.0f), id);
    ds_ShapeAdd(&pipeline, &prefab, &t_identity, dynamic, 0, 0, 0, id);
    id += 1;
    const ds_BodyId fixed = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(-60.0f, 0.0f, 0.0f), id);
    ds_ShapeAdd(&pipeline, &prefab, &t_identity, fixed, 0, 0, 0, id);
    const u32 dirty_others_added = pipeline.kinematic_bvh_dirty;
    ds_BodyRemove(&mem, &pipeline, dynamic);
    ds_BodyRemove(&mem, &pipeline, fixed);
    if (dirty_new || dirty_others_added || pipeline.kinematic_bvh_dirty)
    {
        fprintf(stderr, "kinematic tree: the flag is %u in a new pipeline, %u after a dynamic and a static shape's add, %u after their removal\n",
            dirty_new, dirty_others_added, pipeline.kinematic_bvh_dirty);
        ok = 0;
    }

    /* 2. */
    ds_BodyId body[STATIC_TREE_TEST_COUNT];
    u32 sequence = 2463534242u;
    for (u32 i = 0; i < STATIC_TREE_TEST_COUNT; ++i)
    {
        const u32 ix = i % STATIC_TREE_TEST_SIDE;
        const u32 iy = (i / STATIC_TREE_TEST_SIDE) % STATIC_TREE_TEST_SIDE;
        const u32 iz = i / (STATIC_TREE_TEST_SIDE*STATIC_TREE_TEST_SIDE);
        sequence = sequence*1664525u + 1013904223u;
        prefab.cshape = cshape[(sequence >> 16) % 3];
        id += 1;
        body[i] = SensorFetchTestBody(&pipeline, DS_MOTION_KINEMATIC, V3(2.0f*(f32) ix, 2.0f*(f32) iy, 2.0f*(f32) iz), id);
        ds_ShapeAdd(&pipeline, &prefab, &t_identity, body[i], 0, 0, 0, id);
    }

    const f32 cost_inserted = BVHCost(bvh);
    f32 cost_rebuilt = StaticTreeTestRebuiltCost(&mem, bvh);
    if (cost_rebuilt == cost_inserted || bvh->leaf.count != STATIC_TREE_TEST_COUNT)
    {
        fprintf(stderr, "kinematic tree: %u leaves; the inserted tree costs %f and a whole rebuild of it %f: the test needs them to differ\n",
            bvh->leaf.count, (f64) cost_inserted, (f64) cost_rebuilt);
        ok = 0;
    }

    struct SS snap = SSAlloc(&mem, ds_DynamicsSerializeSize(&pipeline));
    ds_DynamicsSerialize(&snap, &pipeline);
    snap.bit_index = 0;
    struct ds_Dynamics copy;
    if (!ds_DynamicsTryDeserialize(&mem, &snap, &copy, &external))
    {
        fprintf(stderr, "kinematic tree: the snapshot did not restore\n");
        ok = 0;
    }
    else
    {
        ok = KinematicTreeTestTick(&copy, "the snapshot's copy", cost_rebuilt) && ok;
        ds_DynamicsDealloc(&copy);
    }

    ds_DynamicsConfigPush(&pipeline);
    ok = KinematicTreeTestTick(&pipeline, "the lattice added", cost_rebuilt) && ok;

    /* 3. */
    SnapshotTestTick(&pipeline);
    if (pipeline.kinematic_bvh_dirty || BVHCost(bvh) != cost_rebuilt)
    {
        fprintf(stderr, "kinematic tree: a tick without a kinematic change: flag %u, cost %f, before it %f\n",
            pipeline.kinematic_bvh_dirty, (f64) BVHCost(bvh), (f64) cost_rebuilt);
        ok = 0;
    }

    /* 4. 3 m in the tick, out of the lattice on its far side */
    const ds_BodyId mover = body[STATIC_TREE_TEST_COUNT - 1];
    ds_BodyVelocitySet(&pipeline, mover, V3(180.0f, 0.0f, 0.0f), V3Zero());
    SnapshotTestTick(&pipeline);
    BVHValidate(bvh);
    if (pipeline.kinematic_bvh_dirty != 1)
    {
        fprintf(stderr, "kinematic tree: a body moved out of its proxy: flag %u after the tick\n", pipeline.kinematic_bvh_dirty);
        ok = 0;
    }

    ds_BodyVelocitySet(&pipeline, mover, V3Zero(), V3Zero());
    cost_rebuilt = StaticTreeTestRebuiltCost(&mem, bvh);
    ok = KinematicTreeTestTick(&pipeline, "a body re-inserted", cost_rebuilt) && ok;

    /* 5. */
    prefab.cshape = cshape[0];
    prefab.pool_flags = DS_SHAPE_SENSOR;
    id += 1;
    const ds_BodyId sensor = SensorFetchTestBody(&pipeline, DS_MOTION_KINEMATIC, V3(-3.0f, 0.0f, 0.0f), id);
    const u32 leaves = bvh->leaf.count;
    ds_ShapeAdd(&pipeline, &prefab, &t_identity, sensor, 0, 0, 0, id);
    if (pipeline.kinematic_bvh_dirty || bvh->leaf.count != leaves)
    {
        fprintf(stderr, "kinematic tree, a kinematic sensor added: flag %u, %u leaves, before it %u\n", pipeline.kinematic_bvh_dirty, bvh->leaf.count, leaves);
        ok = 0;
    }

    for (u32 i = 0; i < STATIC_TREE_TEST_COUNT; i += 2)
    {
        ds_BodyRemove(&mem, &pipeline, body[i]);
    }
    cost_rebuilt = StaticTreeTestRebuiltCost(&mem, bvh);
    ok = KinematicTreeTestTick(&pipeline, "every second body removed", cost_rebuilt) && ok;

    /* 6. */
    ds_BodyRemove(&mem, &pipeline, sensor);
    for (u32 i = 1; i < STATIC_TREE_TEST_COUNT; i += 2)
    {
        ds_BodyRemove(&mem, &pipeline, body[i]);
    }
    ok = KinematicTreeTestTick(&pipeline, "every body removed", 0.0f) && ok;
    if (bvh->leaf.count != 0 || bvh->node.buf[BVH_ROOT].count != 0)
    {
        fprintf(stderr, "kinematic tree: every body removed: %u leaves in the pool, %u below the root\n", bvh->leaf.count, bvh->node.buf[BVH_ROOT].count);
        ok = 0;
    }

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);

    TEST_TRUE(ok);

    return output;
}

#define GROUP_STATIC_TEST_TICKS 60

/* a run of GroupStaticTestRun */
struct group_TestStatic
{
    u64 digest;                 /* 2. the thrown box's poses over the run                       */
    u32 paired;                 /* 1. the static pairing made the contact                       */
    u32 fast_ticks;             /* 2. ticks the thrown box was flagged fast                     */
    f32 height;                 /* 2. the thrown box's centre above the slab's top face, at the end */
};

/*
 * One run of DynamicsGroupStaticTest; every shape is of group.
 *   1. a dynamic box of half width 0.25 in the air, then a static box around it: whether ds_ShapeAdd paired them;
 *      both bodies are removed after;
 *   2. a dynamic box of half width 0.25 thrown down at 60 m/s (1 m per tick), then, with_slab, a static slab
 *      0.1 m thick with its top face 6 m below the box's centre; GROUP_STATIC_TEST_TICKS ticks. The slab is added
 *      last, so the box has the same indices with and without it.
 */
static struct group_TestStatic GroupStaticTestRun(const i32 group, const u32 with_slab)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.enable_continuous = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);
    struct group_TestStatic result = { .digest = 0xcbf29ce484222325ull };

    const struct c_Shape slab_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(3.0f, 0.05f, 3.0f)) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f)) };
    const struct ds_ShapePrefab slab_prefab =
    {
        .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("group_slab"), &slab_src).index,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("group_box"), &box_src).index,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const ds_Transform t_identity = ds_TransformIdentity();

    /* 1. */
    const ds_BodyId lone = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(10.0f, 3.0f, 0.0f), 1);
    const ds_ShapeId lone_shape = ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, lone, 0, 0, group, 2);
    const ds_BodyId block = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(10.0f, 3.0f, 0.0f), 3);
    const ds_ShapeId block_shape = ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, block, 0, 0, group, 4);
    const struct ds_ContactKey key = ds_ContactKeyCanonical(ds_ShapeIdIndex(lone_shape), ds_ShapeIdIndex(block_shape));
    result.paired = (ds_ContactKeyLookup(&pipeline, key).address != NULL);
    ds_BodyRemove(&mem, &pipeline, lone);
    ds_BodyRemove(&mem, &pipeline, block);

    /* 2. */
    const ds_BodyId box = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(0.0f, 6.0f, 0.0f), 5);
    ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, box, 0, 0, group, 6);
    ds_BodyVelocitySet(&pipeline, box, V3(0.0f, -60.0f, 0.0f), V3Zero());
    if (with_slab)
    {
        const ds_BodyId slab = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(0.0f, -0.05f, 0.0f), 7);
        ds_ShapeAdd(&pipeline, &slab_prefab, &t_identity, slab, 0, 0, group, 8);
    }

    for (u32 t = 0; t < GROUP_STATIC_TEST_TICKS; ++t)
    {
        SnapshotTestTick(&pipeline);
        result.digest = SensorPassTestPoseDigest(result.digest, &pipeline, box);
        const struct ds_Body *b = ds_BodyLookup(&pipeline, box).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
        result.fast_ticks += (sim->flags & BODY_FLAG_FAST) >> BODY_FLAG_FAST_BIT;
    }
    result.height = (f32) (DynamicsTestPose(&pipeline, box).position.y - dynamics_test_origin[0].y);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return result;
}

/*
 * The static queries honour the group (GroupStaticTestRun at group 0 and at group -1). At group 0 the static box
 * is paired with the box inside it when it is added, and the thrown box is flagged fast and ends on the slab. At
 * group -1 there is no such contact, and the thrown box is flagged fast and its poses over the run are, bit for
 * bit, those of the run without the slab: neither the continuous stage nor a contact touched it.
 */
static struct test_Output DynamicsGroupStaticTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const struct group_TestStatic none = GroupStaticTestRun(0, 1);
    const struct group_TestStatic apart = GroupStaticTestRun(-1, 1);
    const struct group_TestStatic alone = GroupStaticTestRun(-1, 0);
    if (!none.paired || !none.fast_ticks || F32Abs(none.height - 0.25f) > 0.02f)
    {
        fprintf(stdout, "    group 0: paired %u, fast ticks %u, the box ends at %f (0.25 expected)\n", none.paired, none.fast_ticks, none.height);
        output.success = 0;
    }

    if (apart.paired || !apart.fast_ticks || apart.digest != alone.digest)
    {
        fprintf(stdout, "    group -1: paired %u, fast ticks %u, pose digest %016llx with the slab, %016llx without\n", apart.paired, apart.fast_ticks, (unsigned long long) apart.digest, (unsigned long long) alone.digest);
        output.success = 0;
    }

	return output;
}

#define JOINT_SWEEP_TEST_TICKS  60

/* a run of JointSweepTestRun */
struct joint_TestSweep
{
    u64 digest;                 /* the thrown box's poses over the run                          */
    u32 fast_ticks;             /* ticks the thrown box was flagged fast                        */
    f32 height;                 /* the thrown box's centre above the slab's top face, at the end */
};

/*
 * One run of DynamicsJointSweepTest: a dynamic box of half width 0.25 thrown down at 60 m/s (1 m per tick); a
 * static body with, with_slab, a slab 0.1 m thick whose top face is 6 m below the box's centre; a distance joint
 * with collide_connected and the range [1, 1000] m between the box and a point 20 m beside the slab, so that it
 * never pulls; JOINT_SWEEP_TEST_TICKS ticks. The box is added first, so it has the same indices in every run.
 */
static struct joint_TestSweep JointSweepTestRun(const u32 collide_connected, const u32 with_slab)
{
    struct arena mem = ArenaAlloc(NULL, 16*1024*1024);
    struct c_ShapeDB cshape_db = { 0 };
    c_ShapeDBAlloc(NULL, &cshape_db, 64, GROWABLE);
    const struct ds_DynamicsExternal external = { .cshape_db = &cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.enable_continuous = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);
    struct joint_TestSweep result = { .digest = 0xcbf29ce484222325ull };

    const struct c_Shape slab_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(3.0f, 0.05f, 3.0f)) };
    const struct c_Shape box_src = { .type = C_SHAPE_CONVEX_HULL, .hull = DcelBox(&mem, V3(0.25f, 0.25f, 0.25f)) };
    const struct ds_ShapePrefab slab_prefab =
    {
        .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("joint_sweep_slab"), &slab_src).index,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const struct ds_ShapePrefab box_prefab =
    {
        .cshape = c_ShapeDBAdd(&cshape_db, Utf8Inline("joint_sweep_box"), &box_src).index,
        .density = 1.0f,
        .restitution = 0.0f,
        .friction = 0.8f,
    };
    const ds_Transform t_identity = ds_TransformIdentity();

    const ds_BodyId box = SensorFetchTestBody(&pipeline, DS_MOTION_DYNAMIC, V3(0.0f, 6.0f, 0.0f), 1);
    ds_ShapeAdd(&pipeline, &box_prefab, &t_identity, box, 0, 0, 0, 2);
    ds_BodyVelocitySet(&pipeline, box, V3(0.0f, -60.0f, 0.0f), V3Zero());
    const ds_BodyId frame = SensorFetchTestBody(&pipeline, DS_MOTION_STATIC, V3(0.0f, -0.05f, 0.0f), 3);
    if (with_slab)
    {
        ds_ShapeAdd(&pipeline, &slab_prefab, &t_identity, frame, 0, 0, 0, 4);
    }

    struct ds_DistanceJointPrefab joint_prefab;
    ds_DistanceJointPrefabRange(&joint_prefab, Intv(1.0f, 1000.0f), ds_BreakageOptionNone());
    joint_prefab.collide_connected = collide_connected;
    const ds_Transform beside = { .rotation = QIdentity(), .position = V3(20.0f, 0.0f, 0.0f) };
    ds_DistanceJointAdd(&pipeline, &joint_prefab, box, &t_identity, frame, &beside, 5);

    for (u32 t = 0; t < JOINT_SWEEP_TEST_TICKS; ++t)
    {
        SnapshotTestTick(&pipeline);
        result.digest = SensorPassTestPoseDigest(result.digest, &pipeline, box);
        const struct ds_Body *b = ds_BodyLookup(&pipeline, box).address;
        const struct ds_BodySim *sim = pipeline.solver_set_pool.buf[b->set].body_sim_pool.buf + b->sim;
        result.fast_ticks += (sim->flags & BODY_FLAG_FAST) >> BODY_FLAG_FAST_BIT;
    }
    result.height = (f32) (DynamicsTestPose(&pipeline, box).position.y - dynamics_test_origin[0].y);

    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    c_ShapeDBDealloc(&cshape_db);
    ArenaFree(&mem);
    return result;
}

/*
 * The static sweep honours joints (JointSweepTestRun). With collide_connected the box is flagged fast and ends on
 * the slab. Without it the box is flagged fast and its poses over the run are, bit for bit, those of the run
 * without the slab: neither the continuous stage nor a contact touched it.
 */
static struct test_Output DynamicsJointSweepTest(struct test_Environment *env)
{
	struct test_Output output = { .success = 1, .id = __func__ };

    const struct joint_TestSweep allowed = JointSweepTestRun(1, 1);
    const struct joint_TestSweep suppressed = JointSweepTestRun(0, 1);
    const struct joint_TestSweep alone = JointSweepTestRun(0, 0);
    if (!allowed.fast_ticks || F32Abs(allowed.height - 0.25f) > 0.02f)
    {
        fprintf(stdout, "    collide_connected: fast ticks %u, the box ends at %f (0.25 expected)\n", allowed.fast_ticks, allowed.height);
        output.success = 0;
    }

    if (!suppressed.fast_ticks || suppressed.digest != alone.digest)
    {
        fprintf(stdout, "    no collide_connected: fast ticks %u, pose digest %016llx with the slab, %016llx without\n", suppressed.fast_ticks, (unsigned long long) suppressed.digest, (unsigned long long) alone.digest);
        output.success = 0;
    }

	return output;
}

static struct test_Output (*dynamics_tests[])(struct test_Environment *) =
{
    DynamicsAllocConfigTest,
    DynamicsRestingBoxTest,
    DynamicsRestingStackTest,
    DynamicsRestingSlopeTest,
    DynamicsSnapshotTest,
    DynamicsSnapshotMeshTest,
    DynamicsSnapshotKinematicTest,
    DynamicsExternalTest,
    DynamicsSnapshotReuseTest,
    DynamicsSensorTest,
    DynamicsSensorPhaseTest,
    DynamicsSensorManyTest,
    DynamicsSensorPassTest,
    DynamicsSensorMassTest,
    DynamicsSensorSleepTest,
    DynamicsSensorSweepTest,
    DynamicsSensorFetchTest,
    DynamicsSensorEventTest,
    DynamicsSensorFilterTest,
    DynamicsSensorTreeTest,
    DynamicsSensorElevatorTest,
    DynamicsSensorCrateTest,
    DynamicsSensorBallTest,
    DynamicsSensorShapeTest,
    DynamicsSensorTurnTest,
    DynamicsSensorCrowdTest,
    DynamicsSensorMeshTest,
    DynamicsMeshMotionTest,
    DynamicsSensorCCDTest,
    DynamicsSensorStaticSweepTest,
    DynamicsSnapshotCacheMaxTest,
    DynamicsMeshArrayStatsTest,
    DynamicsShapeTest,
    DynamicsBodyTest,
    DynamicsBodyExtentTest,
    DynamicsGravityScaleTest,
    DynamicsFastCheckTest,
    DynamicsContactTest,
    DynamicsIslandTest,
    DynamicsSleepTest,
    DynamicsWakeByContactTest,
    DynamicsParkingTest,
    DynamicsSleepToggleTest,
    DynamicsStaticShapeAddTest,
    DynamicsGraphTest,
    DynamicsJointTest,
    DynamicsJointIslandTest,
    DynamicsJointCollisionTest,
    DynamicsPendulumTest,
    DynamicsSlackRopeTest,
    DynamicsSpringTest,
    DynamicsRangeSpringTest,
    DynamicsCoincidentAnchorsTest,
    DynamicsJointSleepTest,
    DynamicsMouseJointTest,
    DynamicsMouseJointSleepTest,
    DynamicsMassRejectTest,
    DynamicsIslandSplitTest,
    DynamicsJointBreakingTest,
    DynamicsSlideTest,
    DynamicsBounceTest,
    DynamicsRestingBounceTest,
    DynamicsVelocityCapTest,
    DynamicsSpeculativeSphereTest,
    DynamicsSpeculativeHullTest,
    DynamicsFirstTickTest,
    DynamicsFlushTest,
    DynamicsNumericsConfigTest,
    DynamicsSlideWarmTest,
    DynamicsWarmStartMetricsTest,
    DynamicsMeshOneSidedTest,
    DynamicsMeshThinPlateTest,
    DynamicsSpeculativeMeshTest,
    DynamicsCCDFloorTest,
    DynamicsCCDSpinTest,
    DynamicsCCDCornerTest,
    DynamicsCCDMetricsTest,
    DynamicsEdgeHangTest,
    DynamicsLeaningBoxTest,
    DynamicsTiltedLandingTest,
    DynamicsProxyTreeRoundTest,
    DynamicsSnapshotCutTest,
    DynamicsSnapshotProxyDamageTest,
    DynamicsBroadphaseCompleteTest,
    DynamicsStaticTreeRebuildTest,
    DynamicsKinematicTreeRebuildTest,
    DynamicsGroupStaticTest,
    DynamicsJointSweepTest,
};

struct suite_Correctness m_dynamics_suite =
{
	.id = "dynamics",
	.unit_test = dynamics_tests,
	.unit_test_count = sizeof(dynamics_tests) / sizeof(dynamics_tests[0]),
};

struct suite_Correctness *dynamics_correctness_suite = &m_dynamics_suite;

/********************************** Performance **********************************/

#ifdef DS_PERFORMANCE_MEASUREMENT_API

/*
Contact prep (ds_ContactConstraintInitRange) on a settled box pyramid: the real function, every color's full
range on the main thread, per repetition. Inputs are the post-tick state (sims, computes, manifolds), constant
across repetitions; the prep only writes its constraints on the main thread's frame, popped back per repetition.
Checksum: the sum of every point's effective masses.
*/

#define DYNAMICS_PERF_PYRAMID_LAYERS    5
#define DYNAMICS_PERF_SETTLE_TICKS      240

struct dynamics_PerfPrep
{
    struct arena            mem;
    struct c_ShapeDB        cshape_db;
    struct ds_DynamicsExternal external;
    ds_SDB(ds_BodyPrefab)   prefab_db;
    struct ds_Dynamics      pipeline;
    struct arena *          frame;          /* the main thread's worker frame */
    u32                     contact_count;
    u32                     manifold_count;
    u32                     point_count;
    f64                     checksum;
};

static void *DynamicsPerfPrepInit(void)
{
    struct dynamics_PerfPrep *in = malloc(sizeof(struct dynamics_PerfPrep));
    memset(in, 0, sizeof(*in));
    in->mem = ArenaAlloc(NULL, 64*1024*1024);
    c_ShapeDBAlloc(NULL, &in->cshape_db, 256, GROWABLE);
    ds_SDBAlloc(NULL, in->prefab_db, 32, GROWABLE);
    in->external = (struct ds_DynamicsExternal) { .cshape_db = &in->cshape_db };
    in->pipeline = ds_DynamicsAllocDefault(&in->external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&in->pipeline);
    in->pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&in->pipeline);

    const u32 layers = DYNAMICS_PERF_PYRAMID_LAYERS;
    u32 index = 0;
    const struct dynamics_TestBox floor = { .position = V3(0.0f, -0.5f, 0.0f), .rotation = QIdentity(), .hw = V3((f32) layers + 2.0f, 0.5f, (f32) layers + 2.0f), .dynamic = 0, .friction = 0.8f };
    DynamicsTestBoxAdd(&in->mem, &in->pipeline, &in->cshape_db, &floor, V3F64(0.0, 0.0, 0.0), index++);
    for (u32 k = 0; k < layers; ++k)
    {
        const u32 n = layers - k;
        const f32 offset = -0.5f * (f32) (n - 1);
        for (u32 i = 0; i < n; ++i)
        {
            for (u32 j = 0; j < n; ++j)
            {
                const struct dynamics_TestBox box = { .position = V3(offset + (f32) i, (f32) k + 0.5f, offset + (f32) j), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.8f };
                DynamicsTestBoxAdd(&in->mem, &in->pipeline, &in->cshape_db, &box, V3F64(0.0, 0.0, 0.0), index++);
            }
        }
    }

    for (u32 t = 0; t < DYNAMICS_PERF_SETTLE_TICKS; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &in->pipeline, NSEC_PER_SEC / 60);
        ds_PoolFlush(in->pipeline.event_pool);
        DLLFlush(in->pipeline.event_list);
    }

    for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
    {
        const struct ds_CGraphColor *color = in->pipeline.cgraph.color + ci;
        for (u32 i = 0; i < color->contact_pool.count; ++i)
        {
            const ds_Array(ds_SolverManifold) manifold = ds_SolverManifoldArray(&in->pipeline, color->contact_pool.buf[i]);
            in->contact_count += 1;
            in->manifold_count += manifold.length;
            for (u32 m = 0; m < manifold.length; ++m)
            {
                in->point_count += manifold.buf[m].point_count;
            }
        }
    }
    fprintf(stdout, "\tbodies %u, contacts %u, manifolds %u, points %u; sizes: contact %u, compute %u, manifold %u, constraint %u, point %u, sim %u, bcomp %u, shape %u\n",
            index, in->contact_count, in->manifold_count, in->point_count,
            (u32) sizeof(struct ds_Contact), (u32) sizeof(struct ds_ContactCompute), (u32) sizeof(struct ds_SolverManifold),
            (u32) sizeof(struct ds_ContactConstraint), (u32) sizeof(struct ds_ContactConstraintPoint),
            (u32) sizeof(struct ds_BodySim), (u32) sizeof(struct ds_BodyCompute), (u32) sizeof(struct ds_Shape));

    in->frame = in->pipeline.runtime.worker[ds_ThreadSelfIndex()].frame;
    ArenaPushRecord(in->frame);
    return in;
}

static void DynamicsPerfPrepReset(void *args)
{
    struct dynamics_PerfPrep *in = args;
    ArenaPopRecord(in->frame);
    ArenaPushRecord(in->frame);
}

static void DynamicsPerfPrepTest(void *args)
{
    struct dynamics_PerfPrep *in = args;
    for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
    {
        ds_ContactConstraintInitRange(&in->pipeline, ci, 0, in->pipeline.cgraph.color[ci].contact_pool.count);
    }
}

static void DynamicsPerfPrepFree(void *args)
{
    struct dynamics_PerfPrep *in = args;
    for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
    {
        const struct ds_CGraphColor *color = in->pipeline.cgraph.color + ci;
        for (u32 i = 0; i < color->contact_pool.count; ++i)
        {
            const struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + i;
            for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
            {
                const struct ds_ContactConstraint *cc = ccomp->cc + cci;
                for (u32 p = 0; p < cc->ccp_count; ++p)
                {
                    in->checksum += cc->ccp[p].normal_mass + cc->ccp[p].tangent_mass[0] + cc->ccp[p].tangent_mass[1];
                }
            }
        }
    }
    fprintf(stdout, "\tchecksum %.9e\n", in->checksum);

    ArenaPopRecord(in->frame);
    in->pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&in->pipeline);
    ds_DynamicsDealloc(&in->pipeline);
    ds_SDBDealloc(in->prefab_db);
    c_ShapeDBDealloc(&in->cshape_db);
    ArenaFree(&in->mem);
    free(in);
}

/*
Solver stage baselines on a serialized scene: ns per constraint point of the contact velocity iterate and the
position iterate, per colour group (static colours, dynamic colours, the serial colour), the real range functions
on the main thread. A scene is built and settled once, serialized, and every test deserializes the same bytes:
every stage, group and variant sees identical data. The init then runs the tick's stages up to the measured one
(body update, contact init, warm start; for the position stage also the velocity iterations, the velocity
integration and the position init) and snapshots the compute pool; a repetition restores it (memcpy), then runs
the measured stage over the group's colours, full ranges. Checksum: the sum of the velocities (velocity stage) or
of the position deltas and rotations (position stage) after the last repetition. The bytes line printed by the
init is the data a repetition touches (constraints and both bodies' sim and compute state per contact).
Variants (dynamics_perf_iterate / dynamics_perf_position): the functions compared on the same ranges; adding
one is a table entry. 2026-10-25: the static-colour stages measured 10-12 % (velocity) and 26 % (position) below
the generic ones per point, a dynamic-colour copy without the dummy select nothing (agent_notes/solver_perf.txt).
*/

#define DYNAMICS_PERF_TERRAIN_CELL      2.0f
#define DYNAMICS_PERF_TERRAIN_RELIEF    0.5f
#define DYNAMICS_PERF_TERRAIN_BOXES     8       /* per side */

enum dynamics_PerfScene { DYNAMICS_PERF_SCENE_PYRAMID, DYNAMICS_PERF_SCENE_TERRAIN, DYNAMICS_PERF_SCENE_COUNT };
enum dynamics_PerfStage { DYNAMICS_PERF_STAGE_VELOCITY, DYNAMICS_PERF_STAGE_POSITION };
enum dynamics_PerfGroup { DYNAMICS_PERF_GROUP_STATIC, DYNAMICS_PERF_GROUP_DYNAMIC, DYNAMICS_PERF_GROUP_SERIAL };

typedef void (*dynamics_PerfStageRange)(struct ds_Dynamics *, const u32, const u32, const u32);

struct dynamics_PerfVariant
{
    const char *            id;
    dynamics_PerfStageRange range;
};

/* the generic stage runs on any colour; the static stage only on the static colours (one static body per contact) */
enum dynamics_PerfVariantIndex { DYNAMICS_PERF_VARIANT_GENERIC, DYNAMICS_PERF_VARIANT_STATIC };

static const struct dynamics_PerfVariant dynamics_perf_iterate[] =
{
    { .id = "generic", .range = &ds_ContactConstraintIterateRange },
    { .id = "static",  .range = &ds_ContactConstraintIterateStaticRange },
};

static const struct dynamics_PerfVariant dynamics_perf_position[] =
{
    { .id = "generic", .range = &ds_PositionConstraintIterateRange },
    { .id = "static",  .range = &ds_PositionConstraintIterateStaticRange },
};

struct dynamics_PerfSnapshot
{
    struct arena            mem;
    struct c_ShapeDB        cshape_db;
    struct ds_DynamicsExternal external;
    ds_SDB(ds_BodyPrefab)   prefab_db;
    struct SS               ss;
    u32                     built;
};

static struct dynamics_PerfSnapshot dynamics_perf_snapshot[DYNAMICS_PERF_SCENE_COUNT];

static void DynamicsPerfSnapshotBuild(const enum dynamics_PerfScene scene)
{
    struct dynamics_PerfSnapshot *snap = dynamics_perf_snapshot + scene;
    if (snap->built)
    {
        return;
    }
    snap->built = 1;
    snap->mem = ArenaAlloc(NULL, 64*1024*1024);
    c_ShapeDBAlloc(NULL, &snap->cshape_db, 256, GROWABLE);
    ds_SDBAlloc(NULL, snap->prefab_db, 32, GROWABLE);

    struct arena mem = ArenaAlloc(NULL, 64*1024*1024);
    snap->external = (struct ds_DynamicsExternal) { .cshape_db = &snap->cshape_db };
    struct ds_Dynamics pipeline = ds_DynamicsAllocDefault(&snap->external, NSEC_PER_SEC / 60);
    ds_DynamicsConfigPush(&pipeline);
    pipeline.config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(&pipeline);
    /* the terrain's relief draws random numbers: the same scene whatever ran before */
    ThreadXoshiro256InitSequence(1000 + scene);

    u32 index = 0;
    if (scene == DYNAMICS_PERF_SCENE_PYRAMID)
    {
        const u32 layers = DYNAMICS_PERF_PYRAMID_LAYERS;
        const struct dynamics_TestBox floor = { .position = V3(0.0f, -0.5f, 0.0f), .rotation = QIdentity(), .hw = V3((f32) layers + 2.0f, 0.5f, (f32) layers + 2.0f), .dynamic = 0, .friction = 0.8f };
        DynamicsTestBoxAdd(&snap->mem, &pipeline, &snap->cshape_db, &floor, V3F64(0.0, 0.0, 0.0), index++);
        for (u32 k = 0; k < layers; ++k)
        {
            const u32 n = layers - k;
            const f32 offset = -0.5f * (f32) (n - 1);
            for (u32 i = 0; i < n; ++i)
            {
                for (u32 j = 0; j < n; ++j)
                {
                    const struct dynamics_TestBox box = { .position = V3(offset + (f32) i, (f32) k + 0.5f, offset + (f32) j), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.8f };
                    DynamicsTestBoxAdd(&snap->mem, &pipeline, &snap->cshape_db, &box, V3F64(0.0, 0.0, 0.0), index++);
                }
            }
        }
    }
    else
    {
        /* the terrain mesh on a static body at the origin (mesh shapes sit at the body origin, unrotated) */
        const utf8 id = Utf8Inline("terrain");
        const struct c_Shape terrain = McTerrain(&snap->mem, DYNAMICS_PERF_TERRAIN_CELL, DYNAMICS_PERF_TERRAIN_RELIEF, NULL);
        const struct slot slot = c_ShapeDBAdd(&snap->cshape_db, id, &terrain);
        const struct ds_BodyPrefab body_prefab = { .motion = DS_MOTION_STATIC };
        const ds_TransformWorld t_world = { .rotation = QIdentity(), .position = V3F64(0.0, 0.0, 0.0) };
        const ds_BodyId body = ds_BodyAdd(&pipeline, &body_prefab, &t_world, index++);
        const struct ds_ShapePrefab shape_prefab = { .cshape = slot.index, .density = 1.0f, .restitution = 0.0f, .friction = 0.8f };
        const ds_Transform t_local = ds_TransformIdentity();
        ds_ShapeAdd(&pipeline, &shape_prefab, &t_local, body, 0, 0, 0, DS_EXTERNAL_ID_NULL);

        /* a grid of boxes dropped onto it, inside the grid's extent */
        const f32 extent = DYNAMICS_PERF_TERRAIN_CELL * 12.0f;
        const f32 spacing = (extent - 4.0f) / (f32) (DYNAMICS_PERF_TERRAIN_BOXES - 1);
        for (u32 i = 0; i < DYNAMICS_PERF_TERRAIN_BOXES; ++i)
        {
            for (u32 j = 0; j < DYNAMICS_PERF_TERRAIN_BOXES; ++j)
            {
                const struct dynamics_TestBox box = { .position = V3(2.0f + spacing * (f32) i, 4.0f, 2.0f + spacing * (f32) j), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.8f };
                DynamicsTestBoxAdd(&snap->mem, &pipeline, &snap->cshape_db, &box, V3F64(0.0, 0.0, 0.0), index++);
            }
        }
    }

    for (u32 t = 0; t < DYNAMICS_PERF_SETTLE_TICKS; ++t)
    {
        ds_DynamicsTick(DynamicsTestTickArena(), &pipeline, NSEC_PER_SEC / 60);
        ds_PoolFlush(pipeline.event_pool);
        DLLFlush(pipeline.event_list);
    }

    const u64 size = ds_DynamicsSerializeSize(&pipeline);
    snap->ss = SSAlloc(&snap->mem, size);
    ds_DynamicsSerialize(&snap->ss, &pipeline);
    ds_Assert(snap->ss.bit_index == 8*size);
    snap->ss.bit_count = snap->ss.bit_index;
    fprintf(stdout, "\tscene %u: %u bodies, %llu snapshot bytes\n", scene, index, (unsigned long long) size);

    pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&pipeline);
    ds_DynamicsConfigPop(&pipeline);
    ds_DynamicsDealloc(&pipeline);
    ArenaFree(&mem);
}

struct dynamics_PerfSolve
{
    struct arena            mem;
    struct ds_Dynamics      pipeline;
    struct arena *          frame;          /* the main thread's worker frame */
    enum dynamics_PerfScene scene;
    enum dynamics_PerfStage stage;
    enum dynamics_PerfGroup group;
    u32                     variant;
    u32                     color_first;
    u32                     color_last;
    struct ds_BodyCompute * snapshot;       /* the compute pool before the measured stage */
    struct ds_ContactConstraint *cc_snapshot;/* every colour's constraints before the measured stage (the velocity
                                               iterate accumulates impulses in them), in colour and contact order */
    u32                     cc_total;
    u32                     body_count;
    u32                     contact_count;
    u32                     manifold_count;
    u32                     point_count;
};

/* to_snapshot: the colours' constraints into snapshot; else snapshot back into them (same order both ways) */
static void DynamicsPerfSolveConstraintsCopy(struct ds_ContactConstraint *snapshot, struct ds_Dynamics *pipeline, const u32 to_snapshot)
{
    u32 n = 0;
    for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
    {
        const struct ds_CGraphColor *color = pipeline->cgraph.color + ci;
        for (u32 i = 0; i < color->contact_pool.count; ++i)
        {
            const struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + i;
            const u64 bytes = ccomp->cc_count*sizeof(struct ds_ContactConstraint);
            if (to_snapshot)
            {
                memcpy(snapshot + n, ccomp->cc, bytes);
            }
            else
            {
                memcpy(ccomp->cc, snapshot + n, bytes);
            }
            n += ccomp->cc_count;
        }
    }
}

static void *DynamicsPerfSolveInit(const enum dynamics_PerfScene scene, const enum dynamics_PerfStage stage, const enum dynamics_PerfGroup group, const u32 variant)
{
    DynamicsPerfSnapshotBuild(scene);
    struct dynamics_PerfSnapshot *snap = dynamics_perf_snapshot + scene;

    struct dynamics_PerfSolve *in = malloc(sizeof(struct dynamics_PerfSolve));
    memset(in, 0, sizeof(*in));
    in->mem = ArenaAlloc(NULL, 64*1024*1024);
    in->scene = scene;
    in->stage = stage;
    in->group = group;
    in->variant = variant;

    struct SS view = snap->ss;
    view.bit_index = 0;
    const u32 restored = ds_DynamicsTryDeserialize(&in->mem, &view, &in->pipeline, &snap->external);
    ds_Assert(restored);
    if (!restored)
    {
        fprintf(stdout, "\tdeserialize failed\n");
        return in;
    }
    struct ds_Dynamics *pipeline = &in->pipeline;
    pipeline->config_pending.solver.sleep_enabled = 0;
    ds_DynamicsConfigUpdatePending(pipeline);
    ds_DynamicsConfigPush(pipeline);
    in->frame = pipeline->runtime.worker[ds_ThreadSelfIndex()].frame;
    ArenaPushRecord(in->frame);

    /* the tick's stages up to the measured one, every colour's full range on this thread */
    struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    in->body_count = active->body_sim_pool.count;
    ds_BodyUpdateSolverDataRange(pipeline, 0, in->body_count);
    for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
    {
        ds_ContactConstraintInitRange(pipeline, ci, 0, pipeline->cgraph.color[ci].contact_pool.count);
    }
    ds_BodyIntegrateExternalForcesRange(pipeline, 0, in->body_count);
    if (pipeline->config.solver.warmup_solver)
    {
        for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
        {
            ds_ContactConstraintWarmupRange(pipeline, ci, 0, pipeline->cgraph.color[ci].contact_pool.count);
        }
    }
    if (stage == DYNAMICS_PERF_STAGE_POSITION)
    {
        for (u32 i = 0; i < pipeline->config.solver.pgs_iteration_count; ++i)
        {
            for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
            {
                ds_ContactConstraintIterateRange(pipeline, ci, 0, pipeline->cgraph.color[ci].contact_pool.count);
            }
        }
        ds_BodyIntegrateVelocitiesRange(pipeline, 0, in->body_count);
        for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
        {
            ds_PositionConstraintInitAndCacheImpulsesRange(pipeline, ci, 0, pipeline->cgraph.color[ci].contact_pool.count);
        }
    }

    in->snapshot = ArenaPushAligned(&in->mem, in->body_count*sizeof(struct ds_BodyCompute), DS_CACHE_LINE);
    memcpy(in->snapshot, active->body_compute_pool.buf, in->body_count*sizeof(struct ds_BodyCompute));
    for (u32 ci = 0; ci < CG_COLOR_COUNT; ++ci)
    {
        const struct ds_CGraphColor *color = pipeline->cgraph.color + ci;
        for (u32 i = 0; i < color->contact_pool.count; ++i)
        {
            in->cc_total += color->contact_compute_pool.buf[i].cc_count;
        }
    }
    in->cc_snapshot = ArenaPush(&in->mem, in->cc_total*sizeof(struct ds_ContactConstraint));
    DynamicsPerfSolveConstraintsCopy(in->cc_snapshot, pipeline, 1);

    switch (group)
    {
        case DYNAMICS_PERF_GROUP_STATIC:    in->color_first = CG_STATIC_COLOR_FIRST;    in->color_last = CG_STATIC_COLOR_LAST;  break;
        case DYNAMICS_PERF_GROUP_DYNAMIC:   in->color_first = CG_DYNAMIC_COLOR_FIRST;   in->color_last = CG_DYNAMIC_COLOR_LAST; break;
        default:                            in->color_first = CG_SERIAL_COLOR;          in->color_last = CG_SERIAL_COLOR;       break;
    }

    u64 bytes = 0;
    for (u32 ci = in->color_first; ci <= in->color_last; ++ci)
    {
        const struct ds_CGraphColor *color = pipeline->cgraph.color + ci;
        for (u32 i = 0; i < color->contact_pool.count; ++i)
        {
            const struct ds_ContactCompute *ccomp = color->contact_compute_pool.buf + i;
            in->contact_count += 1;
            in->manifold_count += ccomp->cc_count;
            bytes += sizeof(struct ds_ContactCompute) + ccomp->cc_count*sizeof(struct ds_ContactConstraint) + 2*(sizeof(struct ds_BodySim) + sizeof(struct ds_BodyCompute));
            for (u32 cci = 0; cci < ccomp->cc_count; ++cci)
            {
                in->point_count += ccomp->cc[cci].ccp_count;
            }
        }
    }
    fprintf(stdout, "\tscene %u, stage %u, group %u, variant %s: %u active bodies, %u contacts, %u manifolds, %u points, %llu bytes per repetition\n",
            scene, stage, group, (stage == DYNAMICS_PERF_STAGE_VELOCITY) ? dynamics_perf_iterate[variant].id : dynamics_perf_position[variant].id,
            in->body_count, in->contact_count, in->manifold_count, in->point_count, (unsigned long long) bytes);
    return in;
}

static void DynamicsPerfSolveReset(void *args)
{
    struct dynamics_PerfSolve *in = args;
    struct ds_SolverSet *active = in->pipeline.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    memcpy(active->body_compute_pool.buf, in->snapshot, in->body_count*sizeof(struct ds_BodyCompute));
    DynamicsPerfSolveConstraintsCopy(in->cc_snapshot, &in->pipeline, 0);
}

static void DynamicsPerfSolveTest(void *args)
{
    struct dynamics_PerfSolve *in = args;
    const dynamics_PerfStageRange range = (in->stage == DYNAMICS_PERF_STAGE_VELOCITY)
        ? dynamics_perf_iterate[in->variant].range
        : dynamics_perf_position[in->variant].range;
    for (u32 ci = in->color_first; ci <= in->color_last; ++ci)
    {
        range(&in->pipeline, ci, 0, in->pipeline.cgraph.color[ci].contact_pool.count);
    }
}

static void DynamicsPerfSolveFree(void *args)
{
    struct dynamics_PerfSolve *in = args;
    const struct ds_SolverSet *active = in->pipeline.solver_set_pool.buf + SOLVER_SET_ACTIVE;
    f64 checksum = 0.0;
    for (u32 i = 0; i < in->body_count; ++i)
    {
        const struct ds_BodyCompute *bcomp = active->body_compute_pool.buf + i;
        if (in->stage == DYNAMICS_PERF_STAGE_VELOCITY)
        {
            checksum += bcomp->linear_velocity.x + bcomp->linear_velocity.y + bcomp->linear_velocity.z
                      + bcomp->angular_velocity.x + bcomp->angular_velocity.y + bcomp->angular_velocity.z;
        }
        else
        {
            checksum += bcomp->delta_position.x + bcomp->delta_position.y + bcomp->delta_position.z
                      + bcomp->rotation.x + bcomp->rotation.y + bcomp->rotation.z + bcomp->rotation.w;
        }
    }
    fprintf(stdout, "\tchecksum %.9e (%u points)\n", checksum, in->point_count);

    ArenaPopRecord(in->frame);
    ds_DynamicsConfigPop(&in->pipeline);
    in->pipeline.config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(&in->pipeline);
    ds_DynamicsDealloc(&in->pipeline);
    ArenaFree(&in->mem);
    free(in);
}

#define DYNAMICS_PERF_SOLVE_INIT(name, scene, stage, group)                                 \
    static void *name(void) { return DynamicsPerfSolveInit(scene, stage, group, DYNAMICS_PERF_VARIANT_GENERIC); }
#define DYNAMICS_PERF_SOLVE_INIT_SPECIAL(name, scene, stage, group, variant)                \
    static void *name(void) { return DynamicsPerfSolveInit(scene, stage, group, variant); }
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfIterateStaticPyramidInit,   DYNAMICS_PERF_SCENE_PYRAMID, DYNAMICS_PERF_STAGE_VELOCITY, DYNAMICS_PERF_GROUP_STATIC)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfIterateDynamicPyramidInit,  DYNAMICS_PERF_SCENE_PYRAMID, DYNAMICS_PERF_STAGE_VELOCITY, DYNAMICS_PERF_GROUP_DYNAMIC)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfIterateSerialPyramidInit,   DYNAMICS_PERF_SCENE_PYRAMID, DYNAMICS_PERF_STAGE_VELOCITY, DYNAMICS_PERF_GROUP_SERIAL)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfPositionStaticPyramidInit,  DYNAMICS_PERF_SCENE_PYRAMID, DYNAMICS_PERF_STAGE_POSITION, DYNAMICS_PERF_GROUP_STATIC)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfPositionDynamicPyramidInit, DYNAMICS_PERF_SCENE_PYRAMID, DYNAMICS_PERF_STAGE_POSITION, DYNAMICS_PERF_GROUP_DYNAMIC)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfPositionSerialPyramidInit,  DYNAMICS_PERF_SCENE_PYRAMID, DYNAMICS_PERF_STAGE_POSITION, DYNAMICS_PERF_GROUP_SERIAL)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfIterateStaticTerrainInit,   DYNAMICS_PERF_SCENE_TERRAIN, DYNAMICS_PERF_STAGE_VELOCITY, DYNAMICS_PERF_GROUP_STATIC)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfIterateDynamicTerrainInit,  DYNAMICS_PERF_SCENE_TERRAIN, DYNAMICS_PERF_STAGE_VELOCITY, DYNAMICS_PERF_GROUP_DYNAMIC)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfIterateSerialTerrainInit,   DYNAMICS_PERF_SCENE_TERRAIN, DYNAMICS_PERF_STAGE_VELOCITY, DYNAMICS_PERF_GROUP_SERIAL)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfPositionStaticTerrainInit,  DYNAMICS_PERF_SCENE_TERRAIN, DYNAMICS_PERF_STAGE_POSITION, DYNAMICS_PERF_GROUP_STATIC)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfPositionDynamicTerrainInit, DYNAMICS_PERF_SCENE_TERRAIN, DYNAMICS_PERF_STAGE_POSITION, DYNAMICS_PERF_GROUP_DYNAMIC)
DYNAMICS_PERF_SOLVE_INIT(DynamicsPerfPositionSerialTerrainInit,  DYNAMICS_PERF_SCENE_TERRAIN, DYNAMICS_PERF_STAGE_POSITION, DYNAMICS_PERF_GROUP_SERIAL)

DYNAMICS_PERF_SOLVE_INIT_SPECIAL(DynamicsPerfIterateStaticPyramidSpecInit,   DYNAMICS_PERF_SCENE_PYRAMID, DYNAMICS_PERF_STAGE_VELOCITY, DYNAMICS_PERF_GROUP_STATIC,  DYNAMICS_PERF_VARIANT_STATIC)
DYNAMICS_PERF_SOLVE_INIT_SPECIAL(DynamicsPerfPositionStaticPyramidSpecInit,  DYNAMICS_PERF_SCENE_PYRAMID, DYNAMICS_PERF_STAGE_POSITION, DYNAMICS_PERF_GROUP_STATIC,  DYNAMICS_PERF_VARIANT_STATIC)
DYNAMICS_PERF_SOLVE_INIT_SPECIAL(DynamicsPerfIterateStaticTerrainSpecInit,   DYNAMICS_PERF_SCENE_TERRAIN, DYNAMICS_PERF_STAGE_VELOCITY, DYNAMICS_PERF_GROUP_STATIC,  DYNAMICS_PERF_VARIANT_STATIC)
DYNAMICS_PERF_SOLVE_INIT_SPECIAL(DynamicsPerfPositionStaticTerrainSpecInit,  DYNAMICS_PERF_SCENE_TERRAIN, DYNAMICS_PERF_STAGE_POSITION, DYNAMICS_PERF_GROUP_STATIC,  DYNAMICS_PERF_VARIANT_STATIC)


#define DYNAMICS_PERF_SOLVE_TEST(name, init)                                                                    \
    { .id = name, .size = 1, .test = &DynamicsPerfSolveTest, .test_init = &init, .test_reset = &DynamicsPerfSolveReset, .test_free = &DynamicsPerfSolveFree }

/* bytes per repetition: filled in from the first run's counts (see the report in agent_notes) */
#define DYNAMICS_PERF_PREP_BYTES    1

/*
 * A sleeping pile: a ground box carrying a grid of box columns 2 cm apart, ticked until every body sleeps. One
 * repetition is one tick of the sleeping pipeline; the columns' non-touching contacts are what the narrowphase
 * walks (active set) or skips (disabled set).
 */
#define DYNAMICS_PERF_PILE_SIDE     24
#define DYNAMICS_PERF_PILE_HEIGHT   4

struct dynamics_PerfSleepingPile
{
    struct arena                mem;
    struct c_ShapeDB            cshape_db;
    struct ds_DynamicsExternal  external;
    struct ds_Dynamics          pipeline;
};

static f64 DynamicsPerfSleepingPileChecksum(const struct ds_Dynamics *pipeline)
{
    f64 sum = 0.0;
    for (u32 i = 0; i < pipeline->body_pool.count_max; ++i)
    {
        const struct ds_Body *body = pipeline->body_pool.buf + i;
        if (ds_PoolSlotAllocated(body) && ds_BodyDynamicCheck(body))
        {
            const struct ds_SolverSet *set = pipeline->solver_set_pool.buf + body->set;
            const struct ds_BodySim *sim = set->body_sim_pool.buf + body->sim;
            sum += sim->world.position.x + 2.0*sim->world.position.y + 3.0*sim->world.position.z;
        }
    }
    return sum;
}

static void DynamicsPerfSleepingPileReport(const char *when, const struct ds_Dynamics *pipeline)
{
    const struct ds_SolverSet *active = pipeline->solver_set_pool.buf + SOLVER_SET_ACTIVE;
    const struct ds_SolverSet *disabled = pipeline->solver_set_pool.buf + SOLVER_SET_DISABLED;
    u32 graph = 0;
    for (u32 i = 0; i < CG_COLOR_COUNT; ++i)
    {
        graph += pipeline->cgraph.color[i].contact_pool.count;
    }
    fprintf(stdout, "\t%s: %u awake bodies, %u contacts (%u active set, %u disabled set, %u graph), checksum %.17g\n",
            when, active->body_sim_pool.count, pipeline->contact_pool.count, active->contact_pool.count,
            disabled->contact_pool.count, graph, DynamicsPerfSleepingPileChecksum(pipeline));
}

static void *DynamicsPerfSleepingPileInit(void)
{
    struct dynamics_PerfSleepingPile *in = malloc(sizeof(*in));
    memset(in, 0, sizeof(*in));
    in->mem = ArenaAlloc(NULL, 256*1024*1024);
    c_ShapeDBAlloc(NULL, &in->cshape_db, 32, GROWABLE);
    in->external = (struct ds_DynamicsExternal) { .cshape_db = &in->cshape_db };
    in->pipeline = ds_DynamicsAllocDefault(&in->external, NSEC_PER_SEC / 60);
    struct ds_Dynamics *pipeline = &in->pipeline;
    ds_DynamicsConfigPush(pipeline);
    pipeline->config_pending.solver.sleep_enabled = 1;
    ds_DynamicsConfigUpdatePending(pipeline);

    const f32 pitch = 1.02f;
    const f32 offset = -0.5f*pitch*(f32) (DYNAMICS_PERF_PILE_SIDE - 1);
    const struct dynamics_TestBox ground = { .position = V3(0.0f, -1.0f, 0.0f), .rotation = QIdentity(), .hw = V3(32.0f, 1.0f, 32.0f), .dynamic = 0, .friction = 0.6f };
    u32 index = 0;
    DynamicsTestBoxAdd(&in->mem, pipeline, &in->cshape_db, &ground, (v3f64) { 0 }, index++);
    for (u32 i = 0; i < DYNAMICS_PERF_PILE_SIDE; ++i)
    {
        for (u32 j = 0; j < DYNAMICS_PERF_PILE_SIDE; ++j)
        {
            for (u32 k = 0; k < DYNAMICS_PERF_PILE_HEIGHT; ++k)
            {
                const struct dynamics_TestBox box = { .position = V3(offset + pitch*(f32) i, 0.5f + (f32) k, offset + pitch*(f32) j), .rotation = QIdentity(), .hw = V3(0.5f, 0.5f, 0.5f), .dynamic = 1, .friction = 0.6f };
                DynamicsTestBoxAdd(&in->mem, pipeline, &in->cshape_db, &box, (v3f64) { 0 }, index++);
            }
        }
    }

    u32 t;
    for (t = 0; t < 3000 && pipeline->solver_set_pool.buf[SOLVER_SET_ACTIVE].body_sim_pool.count; ++t)
    {
        SnapshotTestTick(pipeline);
    }
    fprintf(stdout, "\t%u boxes, settled for %u ticks\n", index - 1, t);
    DynamicsPerfSleepingPileReport("asleep", pipeline);
    return in;
}

static void DynamicsPerfSleepingPileReset(void *args)
{
    struct dynamics_PerfSleepingPile *in = args;
    ds_DynamicsConfigPush(&in->pipeline);
    ds_PoolFlush(in->pipeline.event_pool);
    DLLFlush(in->pipeline.event_list);
}

static void DynamicsPerfSleepingPileTest(void *args)
{
    struct dynamics_PerfSleepingPile *in = args;
    ds_DynamicsTick(DynamicsTestTickArena(), &in->pipeline, NSEC_PER_SEC / 60);
}

static void DynamicsPerfSleepingPileFree(void *args)
{
    struct dynamics_PerfSleepingPile *in = args;
    DynamicsPerfSleepingPileReport("after the repetitions", &in->pipeline);
    ds_DynamicsConfigPop(&in->pipeline);
    ds_DynamicsDealloc(&in->pipeline);
    c_ShapeDBDealloc(&in->cshape_db);
    ArenaFree(&in->mem);
    free(in);
}

struct test_PerformanceSerial dynamics_serial_test[] =
{
    { .id = "contact_prep_pyramid", .size = DYNAMICS_PERF_PREP_BYTES, .test = &DynamicsPerfPrepTest, .test_init = &DynamicsPerfPrepInit, .test_reset = &DynamicsPerfPrepReset, .test_free = &DynamicsPerfPrepFree },
    DYNAMICS_PERF_SOLVE_TEST("iterate_static_pyramid",         DynamicsPerfIterateStaticPyramidInit),
    DYNAMICS_PERF_SOLVE_TEST("iterate_static_pyramid_static",  DynamicsPerfIterateStaticPyramidSpecInit),
    DYNAMICS_PERF_SOLVE_TEST("iterate_dynamic_pyramid",        DynamicsPerfIterateDynamicPyramidInit),
    DYNAMICS_PERF_SOLVE_TEST("iterate_serial_pyramid",         DynamicsPerfIterateSerialPyramidInit),
    DYNAMICS_PERF_SOLVE_TEST("position_static_pyramid",        DynamicsPerfPositionStaticPyramidInit),
    DYNAMICS_PERF_SOLVE_TEST("position_static_pyramid_static", DynamicsPerfPositionStaticPyramidSpecInit),
    DYNAMICS_PERF_SOLVE_TEST("position_dynamic_pyramid",       DynamicsPerfPositionDynamicPyramidInit),
    DYNAMICS_PERF_SOLVE_TEST("position_serial_pyramid",        DynamicsPerfPositionSerialPyramidInit),
    DYNAMICS_PERF_SOLVE_TEST("iterate_static_terrain",         DynamicsPerfIterateStaticTerrainInit),
    DYNAMICS_PERF_SOLVE_TEST("iterate_static_terrain_static",  DynamicsPerfIterateStaticTerrainSpecInit),
    DYNAMICS_PERF_SOLVE_TEST("iterate_dynamic_terrain",        DynamicsPerfIterateDynamicTerrainInit),
    DYNAMICS_PERF_SOLVE_TEST("iterate_serial_terrain",         DynamicsPerfIterateSerialTerrainInit),
    DYNAMICS_PERF_SOLVE_TEST("position_static_terrain",        DynamicsPerfPositionStaticTerrainInit),
    DYNAMICS_PERF_SOLVE_TEST("position_static_terrain_static", DynamicsPerfPositionStaticTerrainSpecInit),
    DYNAMICS_PERF_SOLVE_TEST("position_dynamic_terrain",       DynamicsPerfPositionDynamicTerrainInit),
    DYNAMICS_PERF_SOLVE_TEST("position_serial_terrain",        DynamicsPerfPositionSerialTerrainInit),
    { .id = "sleeping_pile_tick", .size = 1, .test = &DynamicsPerfSleepingPileTest, .test_init = &DynamicsPerfSleepingPileInit, .test_reset = &DynamicsPerfSleepingPileReset, .test_free = &DynamicsPerfSleepingPileFree },
};

struct suite_Performance m_dynamics_performance_suite =
{
    .id = "dynamics",
    .serial_test = dynamics_serial_test,
    .serial_test_count = sizeof(dynamics_serial_test) / sizeof(dynamics_serial_test[0]),
};

struct suite_Performance *dynamics_performance_suite = &m_dynamics_performance_suite;

#endif /* DS_PERFORMANCE_MEASUREMENT_API */
