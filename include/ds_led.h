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

#ifndef __LED_PUBLIC_H__
#define __LED_PUBLIC_H__

#ifdef __cplusplus
extern "C" { 
#endif

#include "ds_base.h"
#include "ds_dynamics.h"
#include "ds_server.h"
#include "ds_hash_map.h"
#include "ds_list.h"
#include "cmd.h"
#include "ds_renderer.h"
#include "ds_ui.h"
#include "ds_hierarchy.h"

/*
led_Node
========
level editor fat struct node that interfaces with all sub-systems.
*/

#define LED_FLAG_NONE		((u64) 0)
#define LED_ANONYMOUS       ((u64) 1 << 0)  /* Non-identifiable led_Node; usually the case when node spawn nodes */
#define LED_PROXY3D         ((u64) 1 << 16)
#define LED_BODY_PREFAB     ((u64) 1 << 32)
#define LED_SHAPE_PREFAB    ((u64) 1 << 33)


/* bytes of the new-project name buffer (utf8_new_project; the popup writes at most this many) */
#define LED_PROJECT_NAME_BUFSIZE    (32*sizeof(u32))
#define LED_NODE_ROOT       2

typedef struct led_Node
{
    HI_NODE;
    u32 pool_flags;
    ds_Id           tagged_id;      /* Generational identifier */
	u64			    flags;
	utf8			id;             /* User-provided identifier */

    ds_TransformWorld transform;    /* Transform relative to parent (or world origin if no parent) */
    v3              linear_velocity;
    v3              angular_velocity;

	u32			    body_prefab; 
    u32             shape_prefab;

    u32             proxy;
	v4			color;
    f32             blend;

    //TODO only used by shit joint on init temporarily
    ds_BodyId  body;
} led_Node;
DEFINE_HI(led_Node);



/* Add a new node on success. If the parent_id is not empty, the new node will be a child of the parent node. 
 * If the allocation failed, return the null id. */
ds_Id               led_NodeAdd(struct led *led, const utf8 id, const utf8 parent_id);
/* Remove the node and its subhierarchy, and release all of their resources, if the node exist. Otherwise no-op. */
void                led_NodeRemoveId(struct led *led, const utf8 id);
/* Remove the node and its subhierarchy, and release all of their resources, if the node exist. Otherwise no-op. */
void                led_NodeRemove(struct led *led, const ds_Id id);
/* Return node with the given id if it exist; otherwise return (NULL, U32_MAX).  */
struct slot         led_NodeLookupId(struct led *led, const utf8 id);
/* Return node with the given ds_Id if it exist; otherwise return (NULL, U32_MAX).  */
struct slot         led_NodeLookup(struct led *led, const ds_Id id);
/* Set node position if it exist. */
void		        led_NodeSetPositionId(struct led *led, const utf8 id, const v3f64 position);
/* Set node position if it exist. */
void		        led_NodeSetColor(struct led *led, const ds_Id id, const v4 color, const f32 blend);
/* Set node color and blend factor if it exist. */
void		        led_NodeSetColorId(struct led *led, const utf8 id, const v4 color, const f32 blend);
/* Set node color and blend factor if it exist. */
void		        led_NodeSetPosition(struct led *led, const ds_Id id, const v3f64 position);
void		        led_NodeSetVelocity(struct led *led, const ds_Id id, const v3 linear_velocity, const v3 angular_velocity);
/* Set node to contain a rigid body if the node and the prefab exist */
void		        led_NodeAttachRigidBodyPrefabId(struct led *led, const utf8 id, const utf8 prefab);
/* Set node to contain a rigid body if the node and the prefab exist */
void		        led_NodeAttachRigidBodyPrefab(struct led *led, const ds_Id id, const utf8 prefab);
/* Detach any existing rigid body from the node. If the node does not exist, or have no body attached, no-op. */
void		        led_NodeDetachRigidBodyPrefabId(struct led *led, const utf8 id);
/* Detach any existing rigid body from the node. If the node does not exist, or have no body attached, no-op. */
void		        led_NodeDetachRigidBodyPrefab(struct led *led, const ds_Id id);

/*******************************************/
/*                 led_init.c              */
/*******************************************/

/* project navigation menu */
struct led_ProjectMenu
{
	u32		window;

	utf8	selected_path;		        /* selected path in menu, or empty string */

	u32		projects_folder_allocated; /* Boolean : Is directory contents allocated */
	u32		projects_folder_refresh;    /* Boolean : on main entry, refresh projects folder contents */

	struct directoryNavigator	dir_nav;
	struct ui_List			    dir_list;
	
	struct ui_Popup		        popup_new_project;
	struct ui_Popup		        popup_new_project_extra;
	utf8			            utf8_new_project;
	struct ui_TextInput 	    input_line_new_project;
};

struct led_project
{
	u32			    initialized;	/* is project setup/loaded and initialized? 	*/	
	struct file		folder;		    /* project folder 				*/
	struct file		file;		    /* project main file 				*/
};

struct led_Joint
{
    struct ds_DistanceJointPrefab   prefab;
    ds_Id                           id[2];
    ds_Transform                    local_frame[2];
};
DEFINE_CPOOL_STRUCT(led_Joint);

/*
 * The viewport's drag: a left press on a dynamic body adds a mouse joint at the hit point, held while the button
 * is down. The target follows the point at the hit's distance along the current pick ray (the cursor, or the
 * view direction while the cursor is locked) with a short lag, so moving the mouse or the camera moves the body
 * and the hand's jitter, which the pick ray scales by the distance, does not.
 */
struct led_Grab
{
    u32         active;         /* TODO(Remove/Refactor) a body is held: the joint is LED_GRAB_ENTITY's */
    u32         pending;        /* TODO(Remove/Refactor) the add is in this frame's batch: no joint yet */
    f32         distance;       /* pick ray parameter of the hit at the press            */
    v3f64       target;         /* the joint's target, lagging behind the ray's point    */
};

/*
led
===
level editor main structure
 */
struct led
{
	u32			            window;
	struct file		        root_folder;

	struct arena		    mem_persistent;

	struct led_project	    project;
	struct led_ProjectMenu  project_menu;

	struct r_Camera		    cam;
	f32			            cam_left_velocity;
	f32			            cam_forward_velocity;
		
	u64			            ns;		/* current time in ns */
	u64			            ns_delta;
	f32			            ns_delta_modifier;
	u32			            running;

	u64			            ns_engine_running;

	u32			            pending_engine_paused;
	u32			            pending_engine_running;
	u32			            pending_engine_initalized;

	u32			            engine_paused;
	u32			            engine_running;		
	u32			            engine_initalized;

	utf8		           	viewport_id;
	v2		           	viewport_position;
	v2		           	viewport_size;

    //TODO tmp
    ds_CPool(led_Joint)     joint_pool;
    struct led_Grab         grab;
    ds_CPool(ds_SimCmd)     cmds;                   /* TODO(Remove/Refactor) the frame's commands: a payload before the server tick */
    u32                     mover_spawn_enabled;    /* TODO(Remove/Refactor) the scene spawns the game's mover at mover_spawn */
    v3f64                   mover_spawn;
    u32                     mover_cshape;           /* TODO(Remove/Refactor) the mover's capsule in cs_db, drawn while spawned */
    u32                     play;                   /* TODO(Remove/Refactor) P: WASD and the mouse drive the mover, the camera follows */
    u32                     play_first_person;      /* TODO(Remove/Refactor) 1: third person, 2: first person */
    v2                      play_throttle;          /* TODO(Remove/Refactor) the frame's WASD throttle, while the viewport has focus */
    u32                     play_jump;              /* TODO(Remove/Refactor) space was pressed this frame */
    u32                     jingle_entity;          /* TODO(Remove/Refactor) kinematic scene: the slab led_Core reverses every 30 ticks (0: none) */
    u32                     jingle_half_second;     /* TODO(Remove/Refactor) the 30-tick period the slab's direction was last sent for */
    u32                     elevator_entity;        /* TODO(Remove/Refactor) sensor scene: the lift (0: none) */
    u32                     elevator_at_b;          /* TODO(Remove/Refactor) the lift's end: 0 low, 1 high */
    u32                     elevator_moving;        /* TODO(Remove/Refactor) the lift is between its ends */
    u32                     crate_entity;           /* TODO(Remove/Refactor) sensor scene: the crate (0: none) */
    u32                     bowl_entity;            /* TODO(Remove/Refactor) sensor scene: the bowl (0: none) */
    u32                     gate_entity;            /* TODO(Remove/Refactor) sensor scene: the gate (0: none) */
    u32                     gate_begin_count;       /* TODO(Remove/Refactor) the gate's BODY_BEGIN events */
    u32                     arm_entity;             /* TODO(Remove/Refactor) sensor scene: the spinning arm (0: none) */
    u32                     arm_begin_count;        /* TODO(Remove/Refactor) the arm sensor's SHAPE_BEGIN events */

	/* TODO move stuff into led project/led_Core or something */
	struct arena 		    frame;
	struct ui_List 		    brush_list;

	struct ds_Server        srv;
	ds_SimId                sim;                    /* the editor's one hosted simulation */
	struct ds_Dynamics *    physics;                /* its dynamics: what the editor inspects and draws */
    struct c_ShapeDB 		        cs_db;
    struct ds_DynamicsExternal      dynamics_external;      /* TODO(Remove/Refactor) the simulation's external resources: cs_db */
	struct DLL				cs_shape_list;		/* the shapes added to cs_db, in order (c_Shape.led_shape_node) */
	struct ui_List 		    cs_list;
	struct ui_DropdownMenu  cs_mesh_menu;
	struct ui_DropdownMenu  shape_color_mode_menu;      /* draw_config.shape_color_mode */
	struct ui_DropdownMenu  point_color_mode_menu;      /* draw_config.point_color_mode */

	ds_SDB(ds_ShapePrefab)       shape_prefab_db;
    ds_Pool(ds_ShapePrefabInstance) shape_prefab_instance_pool;    

	ds_SDB(ds_BodyPrefab)   body_prefab_db;
	struct ui_List 		    body_prefab_list;
	struct ui_DropdownMenu  body_prefab_mesh_menu;

    ds_SDB(r_Mesh)			    render_mesh_db;

	struct ds_HashMap 		node_map;
	HI(led_Node)		        node_hierarchy;

	struct DLL		    node_selected_list;
	struct ui_List		    node_ui_list;
	struct ui_List		    node_selected_ui_list;

	/* debug */
	enum rigidBodyColorMode	pending_body_color_mode;
	enum rigidBodyColorMode	body_color_mode;
	v4			        collision_color;
	v4			        static_color;
	v4			        sleep_color;
	v4			        awake_color;

	v4			        manifold_color;
    

    v3f64                   scene_origin;   /* world position the setup scenes are built around (default 0); set before the first led_Main */
};

extern const char **shape_color_mode_str;               /* [DRAW_COLOR_MODE_COUNT] */
extern const char **point_color_mode_str;               /* [DRAW_POINT_COLOR_MODE_COUNT] */

extern u32	cmd_led_compile;
extern u32	cmd_led_run;
extern u32	cmd_led_pause;
extern u32	cmd_led_stop;

/*
 * Allocate initial led resources. The paths are the command line's (g_argv): empty when not given. A record
 * path runs the editor's simulation in RECORD mode, a replay path in REPLAY mode (its scene and grab come from
 * the record, the editor pushes no commands until it ends), neither in NONE; a hash path writes (RECORD) or
 * compares (REPLAY) the tick hashes. simulation_path: TODO (an initial simulation state), unused.
 */
struct led *led_Alloc(const utf8 simulation_path, const utf8 record_path, const utf8 replay_path, const utf8 hash_path);
/* deallocate led resources */
void		led_Dealloc(struct led *led);

/*******************************************/
/*                 led_utility.c           */
/*******************************************/

u32		led_FilenameValid(const utf8 filename);

/*******************************************/
/*                 led_Main.c              */
/*******************************************/

/* level editor entrypoint; handle ui interactions and update led state */
void		led_Main(struct led *led, const u64 ns_delta);

/*******************************************/
/*                 led_ui.c                */
/*******************************************/


/* level editor ui entrypoint */
void 		led_UiMain(struct led *led);

#ifdef __cplusplus
} 
#endif

#endif
