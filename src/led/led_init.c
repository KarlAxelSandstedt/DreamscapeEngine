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

#include <string.h>
#include "led_local.h"
#include "ds_init.h"

struct led g_editor_storage = { 0 };
struct led *g_editor = &g_editor_storage;

struct led_ProjectMenu led_ProjectMenuAlloc(void)
{
	struct led_ProjectMenu menu =
	{
		.projects_folder_allocated = 0,
		.projects_folder_refresh = 0,
		.selected_path = Utf8Empty(),
		.dir_nav = DirectoryNavigatorAlloc(16384, 64, 64),
		.dir_list = ui_ListInit(AXIS_2_Y, 200.0f, 24.0f, UI_SELECTION_UNIQUE),
		.window = HI_ROOT,
		.popup_new_project = ui_PopupNull(),
		.utf8_new_project = Utf8Empty(),
		.input_line_new_project = ui_TextInputEmpty(),
	};

	return menu;	
}

void led_ProjectMenuDealloc(struct led_ProjectMenu *menu)
{
	DirectoryNavigatorDealloc(&menu->dir_nav);
}

const char *shape_color_mode_str_buf[DRAW_COLOR_MODE_COUNT] =
{
	"DRAW_COLOR_UNIFORM",
	"DRAW_COLOR_RANDOM",
	"DRAW_COLOR_ISLAND",
	"DRAW_COLOR_SLEEP",
	"DRAW_COLOR_BODY_TYPE",
	"DRAW_COLOR_VELOCITY",
	"DRAW_COLOR_TOUCHING",
	"DRAW_COLOR_FAST",
	"DRAW_COLOR_SENSOR",
};
const char **shape_color_mode_str = shape_color_mode_str_buf;

const char *point_color_mode_str_buf[DRAW_POINT_COLOR_MODE_COUNT] =
{
	"DRAW_POINT_UNIFORM",
	"DRAW_POINT_GRAPH_COLOR",
};
const char **point_color_mode_str = point_color_mode_str_buf;


struct led *led_Alloc(const utf8 simulation_path, const utf8 record_path, const utf8 replay_path, const utf8 hash_path)
{
	ds_Assert(!(record_path.size && replay_path.size));
	ds_Assert(!simulation_path.size);     /* TODO an initial simulation state, with record only */

	if (g_config->headless)
	{
		LogString(T_SYSTEM, S_FATAL, "led_Alloc: the editor needs a window (headless: 1)");
		FatalCleanupAndExit();
	}

	led_CoreInitCommands();
	g_editor->mem_persistent = ArenaAlloc(NULL,64*1024*1024);

	g_editor->window = ds_RootWindowAlloc("Level Editor", V2U32(400, 400), V2U32(1280, 720));

	g_editor->frame = ArenaAlloc(NULL, 16*1024*1024);
	g_editor->project_menu = led_ProjectMenuAlloc();
	g_editor->running = 1;
	g_editor->ns = ds_TimeNs();
	g_editor->root_folder = FileNull();

	//const vec3 position = {-40.0f, 3.0f, -30.0f};
	//const vec3 left = {0.0f, 0.0f, 1.0f};
	//const vec3 up = {0.0f, 1.0f, 0.0f};
	//const vec3 dir = {1.0f, 0.0f, 0.0f};
	
	const v3f64 position = V3F64(10.0, 1.0, 5.0);
	//const v3 position = V3(3.0f, 1.0f, -3.0f);
	const v3 left = V3(1.0f, 0.0f, 0.0f);
	const v3 up = V3(0.0f, 1.0f, 0.0f);
	const v3 dir = V3(0.0f, 0.0f, 1.0f);
	const v2 size = V2(1280.0f, 720.0f);
	r_CameraConstruct(&g_editor->cam, 
			position, 
			left,
			up,
			dir,
			0.0f,
			0.0f,
			0.0250f,
			1024.0f,
			(f32) size.x / size.y,
			2.0f * F32_PI / 3.0f );

	g_editor->cam_left_velocity = 0.0f;
	g_editor->cam_forward_velocity = 0.0f;
	g_editor->ns_delta = 0;
	g_editor->ns_delta_modifier = 1.0f;

	g_editor->project.initialized = 0;
	g_editor->project.folder = FileNull();
	g_editor->project.file = FileNull();

	struct ds_Window *sys_win = ds_WindowAddress(g_editor->window);
	enum fsError err; 
	if ((err = DirectoryTryCreateAtCwd(&sys_win->mem_persistent, &g_editor->root_folder, LED_ROOT_FOLDER_PATH)) != FS_SUCCESS)
	{
		if ((err = DirectoryTryOpenAtCwd(&sys_win->mem_persistent, &g_editor->root_folder, LED_ROOT_FOLDER_PATH)) != FS_SUCCESS)
		{
			LogString(T_SYSTEM, S_FATAL, "Failed to open projects folder, exiting.");
			FatalCleanupAndExit();
		}
	}
	
	g_editor->viewport_id = Utf8Format(&sys_win->mem_persistent, "viewport_%u", g_editor->window);
	HIAlloc(NULL, g_editor->node_hierarchy, 16384, GROWABLE);
	g_editor->node_map = ds_HashMapAlloc(NULL, 16384, 16384, GROWABLE);
	//g_editor->node_selected_list = dll2_Init(struct led_Node);
	ds_SDBAlloc(NULL, g_editor->render_mesh_db, 32, GROWABLE);
	ds_SDBAlloc(NULL, g_editor->shape_prefab_db, 32, GROWABLE);
    ds_PoolAlloc(NULL, g_editor->shape_prefab_instance_pool, 16384, GROWABLE);
	ds_SDBAlloc(NULL, g_editor->body_prefab_db, 32, GROWABLE);
	c_ShapeDBAlloc(NULL, &g_editor->cs_db, 32, GROWABLE);
	DLLFlush(g_editor->cs_shape_list);
	ds_ServerAlloc(&g_editor->srv, g_config->server_framesize, 1);
	struct ds_SimConfig sim_config = ds_SimConfigDefault();
	sim_config.dynamics.initial_size = 1024;
	const enum ds_SimMode mode = (record_path.size) ? SIM_MODE_RECORD : (replay_path.size) ? SIM_MODE_REPLAY : SIM_MODE_NONE;
	const char *record_cstr = (mode == SIM_MODE_RECORD) ? CstrUtf8(&g_editor->mem_persistent, record_path)
	                        : (mode == SIM_MODE_REPLAY) ? CstrUtf8(&g_editor->mem_persistent, replay_path) : NULL;
	const char *hash_cstr = (hash_path.size) ? CstrUtf8(&g_editor->mem_persistent, hash_path) : NULL;
	g_editor->dynamics_external = (struct ds_DynamicsExternal) { .cshape_db = &g_editor->cs_db, .body_prefab_db = &g_editor->body_prefab_db, .shape_prefab_db = &g_editor->shape_prefab_db };
	g_editor->sim = ds_SimHostAdd(&g_editor->srv, (mode == SIM_MODE_REPLAY) ? NULL : &sim_config, mode, record_cstr, hash_cstr, &g_editor->dynamics_external);
	if (ds_SimIdNullCheck(g_editor->sim))
	{
		LogString(T_SYSTEM, S_FATAL, "led_Alloc: the simulation could not be hosted (its record or hash file)");
		FatalCleanupAndExit();
	}
	struct ds_SimHost *host = ds_SimHostLookup(&g_editor->srv, g_editor->sim).address;
	host->speed = 0.0;
	g_editor->physics = &host->sim.dynamics;
	/* the editor's queries and prefab constructors between ticks read the pushed config */
	ds_DynamicsConfigPush(g_editor->physics);
    ds_CPoolAlloc(NULL, g_editor->joint_pool, 256, GROWABLE);
    ds_CPoolAlloc(NULL, g_editor->cmds, 64, GROWABLE);
    g_editor->grab.active = 0;

	g_editor->pending_engine_running = 0;
	g_editor->pending_engine_initalized = 0;
	g_editor->pending_engine_paused = 0;
	g_editor->engine_running = 0;
	g_editor->engine_initalized = 0;
	g_editor->engine_paused = 0;
	g_editor->ns_engine_running = 0;

	struct r_Mesh *r_mesh_stub = g_editor->render_mesh_db.pool.buf + SDB_STUB;
	r_MeshStubBox(r_mesh_stub);

    struct ds_ShapePrefab *shape_stub = g_editor->shape_prefab_db.pool.buf + SDB_STUB;
    shape_stub->cshape = c_ShapeDBReference(&g_editor->cs_db, Utf8Empty()).index;
	shape_stub->density = 1.0f;
	shape_stub->restitution = 0.0f;
	shape_stub->friction = 0.0f;
	shape_stub->pool_flags = 0;
    shape_stub->render_mesh = ds_SDBReference(g_editor->render_mesh_db, Utf8Empty()).index;

    struct slot slot = ds_PoolAdd(g_editor->shape_prefab_instance_pool);
    const u32 instance_index = slot.index;
    struct ds_ShapePrefabInstance *instance = slot.address;
    instance->id = Utf8Cstr(&g_editor->mem_persistent, "Stub");
	instance->shape_prefab = ds_SDBReference(g_editor->shape_prefab_db, Utf8Empty()).index;
    instance->t_local = ds_TransformIdentity();
    instance->category = DS_CATEGORY_SENSOR_UNDETECTABLE;
    instance->filter = 0;
    instance->group = 0;

	struct ds_BodyPrefab *prefab_stub = g_editor->body_prefab_db.pool.buf + SDB_STUB;
	prefab_stub->motion = DS_MOTION_DYNAMIC;
    prefab_stub->gravity_scale = 1.0f;
    DLLFlush(prefab_stub->shape_list);
    DLLAppend(prefab_stub->shape_list, g_editor->shape_prefab_instance_pool.buf, instance_index, body_shape);

    slot = HIAdd(g_editor->node_hierarchy, HI_ROOT);
    ds_Assert(slot.index == LED_NODE_ROOT);

	g_editor->body_color_mode = RB_COLOR_MODE_BODY;
	g_editor->pending_body_color_mode = RB_COLOR_MODE_ISLAND;
	g_editor->collision_color = V4(1.0f, 0.1f, 0.1f, 0.5f);
	g_editor->static_color = V4(0.6f, 0.6f, 0.6f, 0.5f);
	g_editor->sleep_color = V4(113.0f/256.0f, 241.0f/256.0f, 157.0f/256.0f, 0.7f);
	g_editor->awake_color = V4(255.0f/256.0f, 36.0f/256.0f, 48.0f/256.0f, 0.7f);
	g_editor->manifold_color = V4(0.6f, 0.6f, 0.9f, 1.0f);


	g_editor->scene_origin = V3F64(0.0, 0.0, 0.0);

	return g_editor;
}

void led_Dealloc(struct led *led)
{
	ds_ServerDealloc(&g_editor->srv);
	led_ProjectMenuDealloc(&led->project_menu);
    ds_PoolDealloc(led->shape_prefab_instance_pool);
    ds_CPoolDealloc(g_editor->joint_pool);
	ds_HashMapDealloc(&led->node_map);
	HIDealloc(led->node_hierarchy);
	ArenaFree(&led->frame);
	ArenaFree(&led->mem_persistent);
}
