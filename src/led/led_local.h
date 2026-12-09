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

#ifndef __LED_LOCAL_H__
#define __LED_LOCAL_H__

#include "ds_led.h"
#include "ds_renderer.h"
#include "ds_ui.h"

#define LED_ROOT_FOLDER_PATH	"../asset_components/led_projects"

/*******************************************/
/*                 led_visual.c            */
/*******************************************/

struct led_Visual
{
	//TODO seperate cameras for seperate modes 
	struct r_Camera	cam;	

	/* general visual aspects */
	v4    unit_grid_color;
	f32		unit_grid_equidistance;
	u32		unit_grid_lines_per_axis;
	u32		unit_grid_draw;			/* Boolean */
	u32		unit_r_handle;

	u32		axes_draw;
	u32		axes_r_handle;

	v4	border_color;
	v4	background_color;
	v4	background_highlight_color;
	v4	background_invalid_color;
	v4	text_color;
	i32		border_size;
	f32		edge_softness;
	f32		corner_radius;
};

extern struct led_Visual *	g_visual;

/* init led visual defaults */
void 	                led_VisualInitDefaults(const u32 window);


/*******************************************/
/*                 led_init.c              */
/*******************************************/

/* Allocate initial project menu resources */
struct led_ProjectMenu	led_ProjectMenuAlloc(void);
/* release project menu resources */
void			        led_ProjectMenuDealloc(struct led_ProjectMenu *menu);

/*******************************************/
/*                 led_Main.c              */
/*******************************************/

/* main entrypoint */
void			        led_ProjectMenuMain(struct led *led);

/*******************************************/
/*                 led_ui.c                */
/*******************************************/

/*******************************************/
/*                 led_Core.c              */
/*******************************************/

/* TODO: tmp, until we implenent cvars or something */
extern struct led *g_editor;

/* initate global commands and identifers */
void 		led_CoreInitCommands(void);
/* run level editor systems */
void 		led_Core(struct led *led);

/* Refresh led_Node resources (grab updates) */
void 		led_Refresh(struct led *led);
/* compile level editor map */
void		led_Compile(struct led *led);
/* run level editor map, and  */
void		led_Run(struct led *led);
/* pause running level editor map */
void		led_Pause(struct led *led);
/* stop running level editor map */
void		led_Stop(struct led *led);

/*
led c_Shape API
===============
*/
/* Add and return a default collision shape. On failure, return (NULL, U32_MAX) */
struct slot led_CollisionShapeDefaultAdd(struct led *led, const utf8 id);
/* Add and return a dcel collision box with sides 2*hw[i]. On failure, return (NULL, U32_MAX) */
struct slot led_CollisionBoxAdd(struct led *led, const utf8 id, const v3 hw);
/* Add and return a collision sphere. On failure, return (NULL, U32_MAX) */
struct slot led_CollisionSphereAdd(struct led *led, const utf8 id, const f32 radius);
/* Add and return a collision capsule. On failure, return (NULL, U32_MAX) */
struct slot led_CollisionCapsuleAdd(struct led *led, const utf8 id, const f32 radius, const f32 half_height);
/* Add and return a collision dcel. On failure, return (NULL, U32_MAX) */
struct slot led_CollisionDcelAdd(struct led *led, const utf8 id, struct dcel *dcel);
/* Add and return a collision mesh. On failure, return (NULL, U32_MAX) */
struct slot led_CollisionMeshAdd(struct led *led, const utf8 id, struct mesh *mesh);
/* Remove the collision shape if it exists and is not being referenced; otherwise no-op.  */
void 		led_CollisionShapeRemove(struct led *led, const utf8 id);
/* Return the collsiion shape with the given id if it exist; otherwise return valid slot (STUB_ADDRESS, STUB_INDEX).*/
struct slot led_CollisionShapeLookup(struct led *led, const utf8 id);

/*
led ds_ShapePrefab API
======================
*/
/* Allocate prefab with the given id. Returns (NULL, U32_MAX) on failure. */
struct slot	led_ShapePrefabAdd(struct led *led, const utf8 id, const utf8 c_shape, const f32 density, const f32 restitution, const f32 friction);
/* Remove prefab if it exists and is not being referenced; otherwise no-op.  */
void 		led_ShapePrefabRemove(struct led *led, const utf8 id);
/* Return prefab with the given id if it exist; otherwise return (STUB_ADDRESS, STUB_INDEX).  */
struct slot led_ShapePrefabLookup(struct led *led, const utf8 id);
/* Detach any exist mesh and attach the new mesh onto the given shape. If shape or mesh does not exist, no-op. */
void        led_ShapePrefabAttachRenderMesh(struct led *led, const utf8 id, const utf8 render_mesh);
/* Detach any exist mesh of given shape. If shape or mesh does not exist, no-op. */
void        led_ShapePrefabDetachRenderMesh(struct led *led, const utf8 id);

/*
led ds_BodyPrefab API
==========================
*/
/* Allocate prefab with the given id and motion (DS_MOTION_STATIC, DS_MOTION_DYNAMIC or DS_MOTION_KINEMATIC). On failure, return (NULL, U32_MAX). */
struct slot led_RigidBodyPrefabAdd(struct led *led, const utf8 id, const u32 motion);
/* Remove prefab if it exists and is not being referenced; otherwise no-op.  */
void        led_RigidBodyPrefabRemove(struct led *led, const utf8 id);
/* Return prefab with the given id if it exist; otherwise return (STUB_ADDRESS, STUB_INDEX).  */
struct slot led_RigidBodyPrefabLookup(struct led *led, const utf8 id);
/* Create and attach a shape prefab instance to the given body prefab if the body and shape exist; 
 * otherwise no-op. The body's local instance of the shape can be identified by local_shape_id, and
 * the shape is added with the given category, filter and group.  */
void        led_RigidBodyPrefabAttachShape(struct led *led, const utf8 rb_id, const utf8 shape_id, const utf8 local_shape_id, const ds_Transform *t_local, const u32 category, const u32 filter, const i32 group);
/* Detach any shape prefab instace of the given body with local identifier local_id. On failure 
 * to lookup body or the local instance, the call results in a no-op. */
void        led_RigidBodyPrefabDetachShape(struct led *led, const utf8 rb_id, const utf8 local_id);
/* Return shape instance with the given id local_shape_id if the body prefab rb_id exists
 * and contains a shape instance with the given local_shape_id. Otherwise return (NULL, U32_MAX).  */
struct slot led_RigidBodyPrefabLookupShape(struct led *led, const utf8 rb_id, const utf8 local_shape_id);

/*
led r_Mesh API
==============
*/
/* Allocate node with the given id. Returns (NULL, U32_MAX) on failure. */
struct slot	led_RenderMeshAdd(struct led *led, const utf8 id, const utf8 shape);
/* Remove render mesh if it exists and is not being referenced; otherwise no-op.  */
void 		led_RenderMeshRemove(struct led *led, const utf8 id);
/* Return node with the given id if it exist; otherwise return (STUB_ADDRESS, STUB_INDEX).  */
struct slot led_RenderMeshLookup(struct led *led, const utf8 id);


#endif
