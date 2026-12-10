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

#include "led_local.h"

static void led_ProjectMenuUi(struct led *led, const struct ui_Visual *visual)
{
	struct led_ProjectMenu *menu = &led->project_menu;

	ds_WindowSetGlobal(menu->window);
	CmdQueueExecute();

	struct ds_Window *win = ds_WindowAddress(menu->window);
	ui_FrameBegin(win->size, visual);

	ui_TextAlignX(ALIGN_LEFT)
	ui_ChildLayoutAxis(AXIS_2_Y)
	ui_Parent(ui_NodeAllocF(UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "###window_%u", menu->window).index)
	ui_Flags(UI_DRAW_ROUNDED_CORNERS | UI_TEXT_ALLOW_OVERFLOW)
	ui_ChildLayoutAxis(AXIS_2_X)
	ui_Height(ui_SizePixel(32.0f, 1.0f))
	{
		ui_Pad();

		ui_Parent(ui_NodeAllocF(UI_FLAG_NONE, "###cur_fld_row").index)
		ui_Width(ui_SizePixel(20.0f, 1.0f))
		{
			ui_Sprite(SPRITE_LED_FOLDER)
			ui_NodeAllocF(UI_DRAW_SPRITE, "###cur_fld_spr");

			ui_Pad();

			ui_Width(ui_SizeText(F32_INFINITY, 0.0f))
			ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BORDER, "%k###cur_fld_path", &led->root_folder.path);

			ui_PadFill();
			ui_Pad();

			ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
			if (ui_ButtonF(UI_DRAW_TEXT | UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_DRAW_ROUNDED_CORNERS, "Refresh###ref") & UI_INTER_LEFT_CLICK)
			{
				menu->projects_folder_refresh = 1;
			}

			ui_Pad();
		}

		ui_Pad();

		const u32 file_count = menu->dir_nav.files.count;
		ui_Height(ui_SizePixel(20.0f, 1.0f))
		ui_list(&menu->dir_list, "###p", &menu->dir_list)
		for (u32 f = 0; f < file_count; ++f)
		{
			const struct file *file = menu->dir_nav.files.buf + f;
			const enum spriteId spr = (file->type == FILE_DIRECTORY)
				? SPRITE_LED_FOLDER
				: SPRITE_LED_FILE;

			struct slot entry = ui_ListEntryAllocF(&menu->dir_list, "###%p_%u", &menu->dir_list, f);
			if (entry.address)
			ui_Parent(entry.index)
			{
				ui_Pad();

				ui_Sprite(spr)
				ui_Width(ui_SizePixel(20.0f, 1.0f))
				ui_NodeAllocNonHashed(UI_DRAW_BORDER | UI_DRAW_SPRITE);

				ui_Pad();

				ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
				ui_NodeAllocF(UI_DRAW_TEXT, "%k##%u", &file->path, f);
			}
		}
		ui_Pad();

		ui_Parent(ui_NodeAllocF(UI_FLAG_NONE, "search_bar_row").index)
		{
			ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
			ui_NodeAllocF(UI_DRAW_TEXT, "search:##bar");
			
			const utf8 tmp = Utf8Inline("Text Window (TODO)");
			ui_Width(ui_SizeText(F32_INFINITY, 0.0f))
			ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BORDER, "%k##_bar", &tmp);
		}
		
		ui_Pad();

		ui_Parent(ui_NodeAllocF(UI_FLAG_NONE, "buttons_row").index)
		ui_Width(ui_SizeText(F32_INFINITY, 0.0f))
		{
			ui_Pad();

			if ((ui_ButtonF(UI_DRAW_TEXT | UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_DRAW_ROUNDED_CORNERS, "New Project") & UI_INTER_LEFT_CLICK) && menu->popup_new_project.state == UI_POPUP_STATE_NULL)
			{
				ui_PopupUtf8Input(&menu->popup_new_project, &menu->utf8_new_project, &menu->input_line_new_project, LED_PROJECT_NAME_BUFSIZE, Utf8Inline("Please enter the new project's name"), Utf8Inline("New Project:"), "New Project", visual);
			} 
			else if (menu->popup_new_project.state == UI_POPUP_STATE_PENDING_VERIFICATION)
			{
				ui_PopupTryDestroyAndSetToNull(&menu->popup_new_project_extra);
				menu->popup_new_project.state = UI_POPUP_STATE_COMPLETED;

				const char *error_string = NULL;

				if (menu->utf8_new_project.len == 0 || !led_FilenameValid(menu->utf8_new_project))
				{
					error_string = "Invalid project name!";
				}
				else
				{
					struct ds_Window *project_window = ds_WindowAddress(led->window);
					enum fsError err;

					const char *cstr_project_name = CstrUtf8(g_ui->mem_frame, menu->utf8_new_project);
					err = DirectoryTryCreate(&project_window->mem_persistent, &led->project.folder, cstr_project_name, &led->root_folder);
					if (err != FS_SUCCESS)
					{
						switch (err)
						{
							case FS_ALREADY_EXISTS: { error_string = "Project already exists!"; } break;
							default: { error_string = "Unexpected error in creating project folder!"; } break;
						}
					}
					else
					{
						err = FileTryCreate(&project_window->mem_persistent, &led->project.file, cstr_project_name, &led->project.folder, FILE_FLAGS_NONE);
						if (err != FS_SUCCESS)
						{
							switch (err)
							{
								default: { error_string = "Unexpected error in creating main project file!"; } break;
							}
						}
					}
				}
				
				if (error_string)
				{
					ui_PopupUtf8Display(&menu->popup_new_project_extra, Utf8Cstr(g_ui->mem_frame, error_string), "Error Message", visual);
					menu->popup_new_project.state = UI_POPUP_STATE_RUNNING;
				}
			}

			ui_Pad();

			if (ui_ButtonF(UI_DRAW_TEXT | UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_DRAW_ROUNDED_CORNERS, "Load") & UI_INTER_LEFT_CLICK)
			{
				fprintf(stderr, "Load!\n");
			}

			ui_Pad();

			if (ui_ButtonF(UI_DRAW_TEXT | UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_DRAW_ROUNDED_CORNERS, "Delete") & UI_INTER_LEFT_CLICK)
			{
				fprintf(stderr, "Delete!\n");
			}
		}
	}

	ds_WindowEventHandler(win);
	ui_FrameEnd();
}

static void led_UiTest(struct led *led, const struct ui_Visual *visual)
{
	ds_WindowSetGlobal(led->window);
	CmdQueueExecute();

	struct ds_Window *win = ds_WindowAddress(led->window);
	ui_FrameBegin(win->size, visual);

	ui_TextAlignX(ALIGN_LEFT)
	ui_ChildLayoutAxis(AXIS_2_Y)
	ui_Parent(ui_NodeAllocF(UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "###window_%u", led->window).index)
	ui_Flags(UI_DRAW_ROUNDED_CORNERS | UI_TEXT_ALLOW_OVERFLOW)
	ui_ChildLayoutAxis(AXIS_2_X)
	ui_Height(ui_SizePixel(32.0f, 1.0f))
	/* Testbed for ui features*/
	{
		win->cmd_console->visible = 1;
		ui_Width(ui_SizePerc(1.0f))
		if (win->cmd_console->visible)
		{
			ui_CmdConsoleF(win->cmd_console, "###console_%p", win->ui);
		};


		for (u32 r = 0; r < 5; ++r)
		{
			ui_Height(ui_SizePerc(0.1f))
			ui_Parent(ui_NodeAllocF(UI_FLAG_NONE, "###row_%u", r).index)
			{
				ui_SpriteColor(V4(0.4f, 0.15f, 0.75f, 0.7f))
				ui_Sprite(SPRITE_LED_FOLDER)
				ui_BackgroundColor(V4(204.0f/256.0f, 48.0f/256.0f, 110.0f/256.0f, 0.7f))
				ui_IntvViewableX(Intv(100.0f, 200.0f))	
				for (u32 i = 0; i <= 10; ++i)
				{
					ui_Width(ui_SizeUnit(Intv(95.0f + i*10.0f, 105.0f + i*10.0f)))
					ui_Height(ui_SizePerc(1.0f))
					(i % 2) 
						? ui_NodeAllocF(UI_DRAW_BACKGROUND | UI_DRAW_GRADIENT | UI_DRAW_BORDER | UI_DRAW_ROUNDED_CORNERS, "###box_%u_%u", r, i)
						: ui_NodeAllocF(UI_DRAW_SPRITE, "###box_%u_%u", r, i);
				}
			}
		}
	
		ui_Height(ui_SizePerc(0.1f))
		ui_Parent(ui_NodeAllocF(UI_FLAG_NONE, "###row_%u", 6).index)
		{
			ui_Height(ui_SizePerc(1.0f))
			{
				for (u32 i = 0; i < 8; ++i)
				{
					ui_Width(ui_SizePixel(400, 1.0f / (2 << i)))
					ui_BackgroundColor(V4((214.0f - i*30.0f)/256.0f, (48.0f + i*30.0f)/256.0f, (44.0f + i*30.0f)/256.0f, 0.7f))
					ui_NodeAllocF(UI_DRAW_BACKGROUND, "###box_%u_%u", 6, i);
				}

				ui_Width(ui_SizePixel(400, 1.0f / (2 << 8)))
				ui_BackgroundColor(V4((204.0f- 8*20.0f)/256.0f, (48.0f + 8*20.0f)/256.0f, (110.0f + 8*10.0f)/256.0f, 0.7f))
				ui_NodeAllocF(UI_DRAW_BACKGROUND, "###box_%u_%u", 6, 8);
			}
		}
		
		ui_Height(ui_SizePerc(0.1f))
		ui_Parent(ui_NodeAllocF(UI_FLAG_NONE, "###row_%u", 5).index)
		{
			ui_Height(ui_SizePerc(1.0f))
			ui_Parent(ui_NodeAllocF(UI_FLAG_NONE, "###row_%u", 7).index)
			{
				ui_Width(ui_SizePixel(80, 1.0f))
				ui_Height(ui_SizePixel(80, 1.0f))
				ui_FixedX(220.0f)
				ui_FixedY(220.0f)
				ui_BackgroundColor(V4(0.1f, 0.3f, 0.6f, 0.7f))
				ui_NodeAllocF(UI_DRAW_BACKGROUND, "###box_%u_%u", 7, 0);
			}
		}

		ui_Height(ui_SizePerc(0.1f))
		ui_SpriteColor(V4(1.0f, 1.0f, 1.0f, 1.0f))
		ui_Parent(ui_NodeAllocF(UI_FLAG_NONE, "###row_%u", 8).index)
		{
			ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
			ui_Height(ui_SizePerc(1.0f))
			ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "text centering!###box_%u_%u", 8, 0);

			ui_Flags(UI_TEXT_ALLOW_OVERFLOW)
			ui_Width(ui_SizePixel(110.0f, 1.0f))
			ui_Height(ui_SizePerc(1.0f))
			{
				ui_TextAlignX(ALIGN_LEFT)
				ui_TextAlignY(ALIGN_BOTTOM)
				ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "LB###box_%u_%u", 8, 1);
				ui_TextAlignX(ALIGN_LEFT)
				ui_TextAlignY(ALIGN_Y_CENTER)
				ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "LC###box_%u_%u", 8, 2);
				ui_TextAlignX(ALIGN_LEFT)
				ui_TextAlignY(ALIGN_TOP)
				ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "LT###box_%u_%u", 8, 3);
				ui_TextAlignX(ALIGN_X_CENTER)
				ui_TextAlignY(ALIGN_BOTTOM)
				ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "CB###box_%u_%u", 8, 4);
				ui_TextAlignX(ALIGN_X_CENTER)
				ui_TextAlignY(ALIGN_Y_CENTER)
				ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "CC###box_%u_%u", 8, 5);
				ui_TextAlignX(ALIGN_X_CENTER)
				ui_TextAlignY(ALIGN_TOP)
				ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "CT###box_%u_%u", 8, 6);
				ui_TextAlignX(ALIGN_RIGHT)
				ui_TextAlignY(ALIGN_BOTTOM)
				ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "RB###box_%u_%u", 8, 7);
				ui_TextAlignX(ALIGN_RIGHT)
				ui_TextAlignY(ALIGN_Y_CENTER)
				ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "RC###box_%u_%u", 8, 8);
				ui_TextAlignX(ALIGN_RIGHT)
				ui_TextAlignY(ALIGN_TOP)
				ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "RT###box_%u_%u", 8, 9);
			}
		}

		ui_Height(ui_SizePerc(0.1f))
		ui_SpriteColor(V4(1.0f, 1.0f, 1.0f, 1.0f))
		ui_Font(FONT_DEFAULT_SMALL)
		ui_Parent(ui_NodeAllocF(UI_FLAG_NONE, "###row_%u", 9).index)
		{
			ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
			ui_Height(ui_SizePerc(1.0f))
			ui_BackgroundColor(V4(0.2f, 0.2, 0.4f, 0.7f))
			ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "###box_%u_%u", 9, 0);

			ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
			ui_Height(ui_SizePerc(1.0f))
			ui_BackgroundColor(V4(0.2f, 0.2, 0.4f, 0.7f))
			ui_NodeAllocF(UI_DRAW_TEXT | UI_DRAW_BACKGROUND | UI_DRAW_BORDER, "awd###box_%u_%u", 9, 1);
		}
	}

	ds_WindowEventHandler(win);
	ui_FrameEnd();
}

/* the grab's hand: 3 Hz critically damped, a pull of 10 weights, spin braking of half a weight times the lever */
#define LED_GRAB_HERTZ          3.0f
#define LED_GRAB_DAMPING_RATIO  1.0f
#define LED_GRAB_FORCE_SCALE    10.0f
#define LED_GRAB_TORQUE_SCALE   0.5f
/* the target's lag behind the ray's point, seconds: a first order filter, a = dt / (dt + lag) per frame */
#define LED_GRAB_LAG            0.1f
#define LED_GRAB_ENTITY         0xFFFFFFF0u     /* TODO(Remove/Refactor) the editor's one hand's joint entity */

/* the pick ray through a window pixel of the viewport */
static struct rayWorld led_ViewportPickRay(const struct led *led, const struct ui_Node *viewport, const v2 pointer)
{
	const v2 pixel = V2(pointer.x - viewport->pixel_position.x, pointer.y - viewport->pixel_position.y);
	const v3f64 pixel_world = WindowSpaceToWorldSpace(pixel, viewport->pixel_size, &led->cam);
	v3 dir = V3F64Demote(V3F64Sub(pixel_world, led->cam.position));
	dir = V3Scale(dir, 1.0f / V3Length(dir));
	return (struct rayWorld) { .origin = led->cam.position, .dir = dir };
}

/* grab the body under the ray at its hit: the joint pulls the hit point, and the target starts there */
static void led_GrabBegin(struct led *led, const struct rayWorld *ray, const u32f32 hit)
{
	const struct ds_Shape *shape = led->physics->shape_pool.buf + hit.u;
	const struct ds_Body *body = led->physics->body_pool.buf + shape->body;
	const struct ds_SimHost *host = ds_SimHostLookup(&led->srv, led->sim).address;
	if (!ds_BodyDynamicCheck(body) || host->record_mode == SIM_MODE_REPLAY)
	{
		return;
	}

	const v3f64 target = V3F64Add(ray->origin, V3Promote(V3Scale(ray->dir, hit.f)));
	const struct ds_SimCmd cmd = { .type = SIM_CMD_MOUSE_JOINT_ADD, .mouse_joint_add = { .joint_entity = LED_GRAB_ENTITY, .entity = (u32) led->physics->body_external_pool.buf[shape->body].id, .target = target, .hertz = LED_GRAB_HERTZ, .damping_ratio = LED_GRAB_DAMPING_RATIO, .force_scale = LED_GRAB_FORCE_SCALE, .torque_scale = LED_GRAB_TORQUE_SCALE } };
	ds_CPoolPushValue(led->cmds, cmd);
	led->grab.active = 1;
	led->grab.pending = 1;
	led->grab.distance = hit.f;
	led->grab.target = target;
}

/* while the left button is held the target follows the ray's point at the grab's distance, lagging; a release, or a joint that is gone, ends the grab */
static void led_GrabUpdate(struct led *led, const struct rayWorld *ray)
{
	if (!led->grab.active)
	{
		return;
	}

	const struct ds_SimHost *host = ds_SimHostLookup(&led->srv, led->sim).address;
	const struct ds_Sim *sim = &host->sim;
	const u32 exists = !ds_JointIdNullCheck(ds_GameJointByEntity(&sim->game, &sim->dynamics, LED_GRAB_ENTITY));
	if (!g_ui->inter.button_pressed[MOUSE_BUTTON_LEFT] || (!exists && !led->grab.pending))
	{
		if (exists)
		{
			const struct ds_SimCmd cmd = { .type = SIM_CMD_JOINT_REMOVE, .joint_remove = { .joint_entity = LED_GRAB_ENTITY } };
			ds_CPoolPushValue(led->cmds, cmd);
		}
		led->grab.active = 0;
		return;
	}

	led->grab.pending = 0;
	if (exists)
	{
		const v3f64 point = V3F64Add(ray->origin, V3Promote(V3Scale(ray->dir, led->grab.distance)));
		const f32 dt = (f32) led->ns_delta / NSEC_PER_SEC;
		const f32 a = dt / (dt + LED_GRAB_LAG);
		led->grab.target = V3F64Add(led->grab.target, V3Promote(V3Scale(V3F64Demote(V3F64Sub(point, led->grab.target)), a)));
		const struct ds_SimCmd cmd = { .type = SIM_CMD_MOUSE_JOINT_TARGET_SET, .mouse_joint_target_set = { .joint_entity = LED_GRAB_ENTITY, .target = led->grab.target } };
		ds_CPoolPushValue(led->cmds, cmd);
	}
}

static void led_InputHandler(struct led *led, struct ui_Node *viewport)
{
	viewport->border_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
	struct ds_Window *sys_win = ds_WindowAddress(led->window);

	for (i32 i = sys_win->ui->event_list.first; i != DLL_SENTINEL; )
	{
		struct ds_Event *event = sys_win->ui->event_pool.buf + i;
		const i32 next = event->node.next;
		u32 event_consumed = 1;
		if (event->type == DS_KEY_PRESSED)
		{
			switch (event->scancode)
			{
				case DS_MINUS:
				{
					led->ns_delta_modifier *= 0.8f;
				} break;

				case DS_PLUS:
				{
					led->ns_delta_modifier *= 1.25f;
				} break;

				case DS_R:
				{
					led->ns_delta_modifier *= 1.0f;
				} break;

				case DS_P:
				{
					if (led->mover_spawn_enabled)
					{
						led->play = !led->play;
						if (!led->play)
						{
							const struct ds_SimCmd stop = { .type = SIM_CMD_MOVER_INPUT, .mover_input = { .throttle = V2(0.0f, 0.0f), .yaw = led->cam.yaw } };
							ds_CPoolPushValue(led->cmds, stop);
						}
					}
				} break;

				case DS_1:
				{
					led->play_first_person = 0;
				} break;

				case DS_2:
				{
					led->play_first_person = 1;
				} break;

				case DS_SPACE:
				{
					led->play_jump = led->play;
				} break;

				default:
				{
					event_consumed = 0;
				} break;
			}
		}

		if (event_consumed)
		{
			DLLRemove(sys_win->ui->event_list, sys_win->ui->event_pool.buf, i, node);
			ds_PoolRemove(sys_win->ui->event_pool, i);
		}
		i = next;
	}

	if (led->play)
	{
		const f32 right = (f32) sys_win->ui->inter.key_pressed[DS_D] - (f32) sys_win->ui->inter.key_pressed[DS_A];
		const f32 forward = (f32) sys_win->ui->inter.key_pressed[DS_W] - (f32) sys_win->ui->inter.key_pressed[DS_S];
		led->play_throttle = V2(right, forward);
	}
	else
	{
		if (sys_win->ui->inter.key_pressed[DS_W])
		{
		    	led->cam_forward_velocity += 9.0f; 
		} 

		if (sys_win->ui->inter.key_pressed[DS_S])
		{
		    	led->cam_forward_velocity -= 9.0f; 
		} 

		if (sys_win->ui->inter.key_pressed[DS_A])
		{
			led->cam_left_velocity += 9.0f; 
		} 

		if (sys_win->ui->inter.key_pressed[DS_D])
		{
		    	led->cam_left_velocity -= 9.0f; 
		} 
	}

	r_CameraUpdateAngles(&led->cam, -sys_win->ui->inter.cursor_delta.x / 300.0f, -sys_win->ui->inter.cursor_delta.y / 300.0f);
	r_CameraUpdateAxes(&led->cam);

	sys_win->ui->inter.cursor_delta.x = 0.0f;
	sys_win->ui->inter.cursor_delta.y = 0.0f;
}

static void led_Ui(struct led *led, const struct ui_Visual *visual)
{
    struct arena *mem_tmp = ArenaPushScratch();

	ds_WindowSetGlobal(led->window);
	CmdQueueExecute();

	struct ds_Window *win = ds_WindowAddress(led->window);
	ui_FrameBegin(win->size, visual);

	static u32 count = 0;
	static u32 once = 1;

	if (once)
	{
		once = 0;

		led->node_ui_list = ui_ListInit(AXIS_2_Y, 256.0f, 24.0f, UI_SELECTION_MULTI); 
		led->node_selected_ui_list = ui_ListInit(AXIS_2_Y, 512.0f, 24.0f + 3*24.0f + 12.0f, UI_SELECTION_NONE);
		led->cs_list = ui_ListInit(AXIS_2_Y, 200.0f, 24.0f, UI_SELECTION_UNIQUE);
		led->cs_mesh_menu = ui_DropdownMenuInit(150.0f, V2(110.0f, 24.0f), UI_DROPDOWN_BELOW);

		//led->rb_prefab_list = ui_ListInit(AXIS_2_Y, 200.0f, 24.0f, UI_SELECTION_UNIQUE);
		//led->rb_prefab_mesh_menu = ui_DropdownMenuInit(150.0f, Vec2Inline(110.0f, 24.0f), UI_DROPDOWN_ABOVE);
		
		led->shape_color_mode_menu = ui_DropdownMenuInit(120.0f, V2(196.0f, 24.0f), UI_DROPDOWN_BELOW);
		led->point_color_mode_menu = ui_DropdownMenuInit(120.0f, V2(196.0f, 24.0f), UI_DROPDOWN_BELOW);
	}

	ui_TextAlignX(ALIGN_LEFT)
	ui_TextAlignY(ALIGN_BOTTOM)
	ui_ChildLayoutAxis(AXIS_2_X)
	ui_Parent(ui_NodeAllocF(UI_DRAW_BORDER, "###window_%u", led->window).index)
	{
		ui_ChildLayoutAxis(AXIS_2_Y)
		ui_Parent(ui_NodeAllocNonHashed(0).index)
		ui_Width(ui_SizePerc(1.0f))
		{
			ui_Height(ui_SizePixel(32.0f, 1.0f))
			ui_ChildLayoutAxis(AXIS_2_X)
			ui_Parent(ui_NodeAllocNonHashed(UI_DRAW_BACKGROUND | UI_DRAW_BORDER).index)
			{
				ui_PadFill();

				ui_BackgroundColor(V4(0.0f, 0.125f, 0.125f, 1.0f))
				ui_Flags(UI_DRAW_BACKGROUND)
				{
					struct ui_Node *button;
					ui_Width(ui_SizePixel(32.0f, 1.0f))
					ui_Flags(UI_DRAW_SPRITE)
					ui_BackgroundColor(V4(0.5f, 0.5f, 0.5f, 0.5f))
					ui_SpriteColor(V4(0.0f, 0.0f, 0.0f, 0.1f))
					ui_Sprite(SPRITE_LED_PLAY)
					if (ui_ButtonF(UI_DRAW_BACKGROUND | UI_DRAW_SPRITE, "###play") & UI_INTER_LEFT_CLICK)
					{
						//ui_BackgroundColor(V4(0.0f, 0.5f, 0.5f, 0.5f))
						CmdSubmitFormat(g_ui->mem_frame, "led_Compile");
						CmdSubmitFormat(g_ui->mem_frame, "led_Run");
					}
					
					ui_Pad();

					ui_Width(ui_SizePixel(32.0f, 1.0f))
					ui_Flags(UI_DRAW_SPRITE)
					ui_SpriteColor(V4(0.0f, 0.0f, 0.0f, 0.1f))
					ui_Sprite(SPRITE_LED_PAUSE)
					if (ui_ButtonF(UI_DRAW_SPRITE, "###pause") & UI_INTER_LEFT_CLICK)
					{
						CmdSubmitFormat(g_ui->mem_frame, "led_Pause");
					}

					ui_Pad();

					ui_Width(ui_SizePixel(32.0f, 1.0f))
					ui_Flags(UI_DRAW_SPRITE)
					ui_SpriteColor(V4(0.0f, 0.0f, 0.0f, 0.1f))
					ui_Sprite(SPRITE_LED_STOP)
					if (ui_ButtonF(UI_DRAW_SPRITE, "###stop") & UI_INTER_LEFT_CLICK)
					{
						CmdSubmitFormat(g_ui->mem_frame, "led_Stop");
					}
				}

				ui_PadFill();
			}

			ui_Height(ui_SizePerc(1.0f))
			ui_TextAlignY(ALIGN_TOP)
			{
				struct slot slot;
				const utf32 external_text = Utf32Cstr(g_ui->mem_frame, "Viewport");

				slot = ui_NodeAlloc(UI_DRAW_BORDER | UI_INTER_FLAGS, &led->viewport_id);
				if (slot.index != HI_ORPHAN)
				ui_Parent(slot.index)
				{
					struct ui_Node *node = slot.address;
					/* locked cursor: the pointer is the viewport's centre (the view direction), drawn as a crosshair */
					const u32 locked = ds_CursorLockedCheck(win);
					const v2 pointer = (locked)
						? V2(node->pixel_position.x + 0.5f * node->pixel_size.x, node->pixel_position.y + 0.5f * node->pixel_size.y)
						: g_ui->inter.cursor_position;
					if (locked)
					{
						ui_BackgroundColor(V4(0.9f, 0.9f, 0.9f, 0.8f))
						{
							ui_FixedX(pointer.x - 8.0f)
							ui_FixedY(pointer.y - 1.0f)
							ui_Width(ui_SizePixel(16.0f, 1.0f))
							ui_Height(ui_SizePixel(2.0f, 1.0f))
							ui_NodeAllocNonHashed(UI_DRAW_BACKGROUND);

							ui_FixedX(pointer.x - 1.0f)
							ui_FixedY(pointer.y - 8.0f)
							ui_Width(ui_SizePixel(2.0f, 1.0f))
							ui_Height(ui_SizePixel(16.0f, 1.0f))
							ui_NodeAllocNonHashed(UI_DRAW_BACKGROUND);
						}
					}

					/* TODO(Remove/Refactor) sensor scene: the crate's and the bowl's body counts, top left */
					const struct ds_Dynamics *physics = led->physics;
					const struct ds_SimHost *host = ds_SimHostLookup(&led->srv, led->sim).address;
					const u32 counted[2] = { led->crate_entity, led->bowl_entity };
					const char *label[2] =
					{
						"crate: %u bodies###crate_count",
						"bowl: %u bodies###bowl_count",
					};
					for (u32 li = 0; li < 2; ++li)
					{
						const ds_BodyId counted_id = ds_GameBodyByEntity(&host->sim.game, physics, counted[li]);
						const struct ds_Body *body = ds_BodyLookup(physics, counted_id).address;
						if (!counted[li] || !body)
						{
							continue;
						}

						ds_ShapeId sensor = { 0 };
						const struct ds_Shape *shape = NULL;
						for (i32 si = body->shape_list.first; si != DLL_SENTINEL; si = shape->body_shape.next)
						{
							shape = physics->shape_pool.buf + si;
							if (ds_ShapeSensorCheck(shape))
							{
								sensor = shape->id;
							}
						}

						struct arena *mem = g_ui->mem_frame;
						const u64 ns_sim = physics->frames_completed * physics->ns_tick;
						const u32 count = ds_SensorFetchBodyData(mem, physics, sensor, ns_sim).length;
						const u64 text = UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW | UI_SKIP_HOVER_SEARCH;
						const u64 box = UI_DRAW_BORDER | UI_DRAW_BACKGROUND;
						ui_FixedX(node->pixel_position.x + 8.0f)
						ui_FixedY(node->pixel_position.y + node->pixel_size.y - 32.0f - 28.0f * (f32) li)
						ui_Width(ui_SizeText(128.0f, 1.0f))
						ui_Height(ui_SizePixel(24.0f, 1.0f))
						ui_NodeAllocF(text | box, label[li], count);
					}

					/* TODO(Remove/Refactor) sensor scene: the gate's and the arm's begin counts, under the bowl's */
					const u32 begun[2] = { led->gate_entity, led->arm_entity };
					const u32 begin_count[2] = { led->gate_begin_count, led->arm_begin_count };
					const char *begin_label[2] =
					{
						"gate: %u begins###gate_count",
						"arm: %u begins###arm_count",
					};
					for (u32 li = 0; li < 2; ++li)
					{
						if (!begun[li])
						{
							continue;
						}

						const u64 text = UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW | UI_SKIP_HOVER_SEARCH;
						const u64 box = UI_DRAW_BORDER | UI_DRAW_BACKGROUND;
						ui_FixedX(node->pixel_position.x + 8.0f)
						ui_FixedY(node->pixel_position.y + node->pixel_size.y - 32.0f - 28.0f * (f32) (2 + li))
						ui_Width(ui_SizeText(128.0f, 1.0f))
						ui_Height(ui_SizePixel(24.0f, 1.0f))
						ui_NodeAllocF(text | box, begin_label[li], begin_count[li]);
					}

					const struct rayWorld ray = led_ViewportPickRay(led, node, pointer);
					if (node->inter & UI_INTER_HOVER)
					{
						const u32f32 hit = ds_DynamicsRayCastParameter(led->physics, &ray, 0);
						if (hit.f < F32_INFINITY)
						{
							const struct ds_Shape *shape = led->physics->shape_pool.buf + hit.u;	
							const u32 entity_index = (u32) led->physics->body_external_pool.buf[shape->body].id;
							const struct led_Node *entity = led->node_hierarchy.pool.buf + entity_index;
							const char *body_id = CstrUtf8(g_ui->mem_frame, entity->id);

							ui_FixedX(pointer.x)
							ui_FixedY(pointer.y)
							ui_Width(ui_SizeText(128.0f, 1.0f))
							ui_Height(ui_SizePixel(24.0f, 1.0f))
							ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW | UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_SKIP_HOVER_SEARCH, "%k##%u", &entity->id, entity_index);

							/* the click that focuses the viewport only focuses: the pointer moves to the centre on the next frame */
							if ((node->inter & UI_INTER_LEFT_CLICK) && !(node->inter & UI_INTER_FOCUS_IN) && !led->grab.active)
							{
								led_GrabBegin(led, &ray, hit);
							}
						}
					}

					led_GrabUpdate(led, &ray);

					if (node->inter & UI_INTER_FOCUS)
					{	
						const v2 pos = V2(
							node->pixel_position.x,
							node->pixel_position.y + node->pixel_size.y);
						ds_CursorSetRectangle(win, pos, node->pixel_size);
						led_InputHandler(led, node);
					}

					if (node->inter & UI_INTER_FOCUS_IN)
					{
						ds_CursorLock(win);	
					}

					if (node->inter & UI_INTER_FOCUS_OUT)
					{
						ds_CursorUnlock(win);	
					}
				}
			}

			u32 shape_selected = U32_MAX;
			ui_Height(ui_SizePixel(192.0f, 1.0f))
			ui_ChildLayoutAxis(AXIS_2_X)
			ui_Parent(ui_NodeAllocNonHashed(UI_DRAW_BACKGROUND | UI_DRAW_BORDER).index)
			ui_Height(ui_SizePerc(1.0f))
			{
				ui_Pad();

				ui_Width(ui_SizePixel(226.0f, 1.0f))
				ui_ChildLayoutAxis(AXIS_2_Y)
				ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
				ui_Height(ui_SizePixel(24.0f, 1.0f))
				ui_Width(ui_SizePixel(218.0f, 1.0f))
				{
					ui_Pad();

					utf8 new_shape_id;
					new_shape_id = ui_FieldUtf8F("Add Collision Shape...###new_shape");
					if (new_shape_id.len)
					{
						Utf8DebugPrint(new_shape_id);
						g_queue->cmd_exec->arg[0].utf8 = new_shape_id;
						CmdSubmitFormat(g_ui->mem_frame, "collision_shape_add \"%k\"", &new_shape_id);
					}

					ui_Pad();

					const struct c_Shape *shape;
					ui_list(&led->cs_list, "###%p", &led->cs_list)
					for (i32 i = led->cs_shape_list.first; i != DLL_SENTINEL; i = shape->led_shape_node.next)
					{
						shape = c_ShapeDBShape(&led->cs_db, i);
						struct slot entry = ui_ListEntryAllocF(&led->cs_list, "###%p_%u", &led->cs_list, i);
						if (entry.index)
						ui_Parent(entry.index)
						{
							if (entry.index == led->cs_list.last_selected)
							{
								shape_selected = i;
							}
							ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "%k##%u", &shape->id, i);
						}
					}

					ui_PadFill();
				}

				ui_Width(ui_SizePixel(192.0f, 1.0f))
				ui_ChildLayoutAxis(AXIS_2_X)
				ui_Parent(ui_NodeAllocNonHashed(UI_DRAW_BORDER).index)
				if (led->cs_list.last_selection_happened == g_ui->frame)
				{
					ui_Pad();

					ui_ChildLayoutAxis(AXIS_2_Y)
					ui_Width(ui_SizePixel(180.0f, 1.0f))
					ui_Parent(ui_NodeAllocNonHashed(0).index)
					{
						ui_Pad();

						struct c_Shape *shape = c_ShapeDBShape(&led->cs_db, shape_selected);
						ui_Height(ui_SizePixel(24.0f, 1.0f))
						ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW | UI_DRAW_BORDER, "%k##shape_selected", &shape->id);

						ui_Pad();

						switch (shape->type)
						{
							case C_SHAPE_SPHERE:
							{
								ui_Height(ui_SizePixel(24.0f, 1.0f))
								ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "type: SPHERE");

								ui_Pad();

								ui_Height(ui_SizePixel(24.0f, 1.0f))
								ui_ChildLayoutAxis(AXIS_2_X)
								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Width(ui_SizePixel(64.0f, 1.0f))
									ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "radius: ###sph_rad");

									ui_Width(ui_SizePerc(1.0f))
									shape->sphere.radius = ui_FieldF32F(shape->sphere.radius, Intv(0.0125f, 100.0f), "%f###sph_rad_in", shape->sphere.radius);
								}

							} break;

							case C_SHAPE_CAPSULE:
							{
								ui_Height(ui_SizePixel(24.0f, 1.0f))
								ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "type: CAPSULE");

								ui_Pad();

								ui_Height(ui_SizePixel(24.0f, 1.0f))
								ui_ChildLayoutAxis(AXIS_2_X)
								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Width(ui_SizePixel(64.0f, 1.0f))
									ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "height: ###cap_height");
									ui_Width(ui_SizePerc(1.0f))
									shape->capsule.half_height = ui_FieldF32F(shape->capsule.half_height, Intv(0.0125f, 100.0f), "%f###cap_height_in", shape->capsule.half_height);
									//ui_ChildLayoutAxis(AXIS_2_Y)
									//ui_Height(ui_SizePerc(1.0f))
									//ui_Width(ui_SizePerc(1.0f))
									//ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
									//{
									//	shape->capsule.radius = ui_FieldF32F(shape->capsule.radius, Intv(0.0125f, 100.0f), "%f###cap_rad", shape->capsule.radius);
									//	shape->capsule.half_height = ui_FieldF32F(shape->capsule.half_height, Intv(0.0125f, 100.0f), "%f###cap_height", shape->capsule.half_height);

									//}
								}

								ui_Height(ui_SizePixel(24.0f, 1.0f))
								ui_ChildLayoutAxis(AXIS_2_X)
								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Width(ui_SizePixel(64.0f, 1.0f))
									ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "radius: ###cap_rad");
									ui_Width(ui_SizePerc(1.0f))
									shape->capsule.radius = ui_FieldF32F(shape->capsule.radius, Intv(0.0125f, 100.0f), "%f###cap_rad_in", shape->capsule.radius);
								}

							} break;

							case C_SHAPE_CONVEX_HULL:
							{
								ui_Height(ui_SizePixel(24.0f, 1.0f))
								ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "type: CONVEX HULL");
							} break;
			
							case C_SHAPE_TRI_MESH:
							{
								ui_Height(ui_SizePixel(24.0f, 1.0f))
								ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "type: TRIANGLE MESH");
							} break;
						}

						ui_PadFill();
					}

					ui_Pad();
				}

				ui_Pad();

				u32 prefab_selected = U32_MAX;
				ui_Width(ui_SizePixel(226.0f, 1.0f))
				ui_ChildLayoutAxis(AXIS_2_Y)
				ui_Parent(ui_NodeAllocNonHashed(UI_DRAW_BORDER).index)
				ui_Height(ui_SizePixel(24.0f, 1.0f))
				ui_Width(ui_SizePixel(218.0f, 1.0f))
				{
					ui_Pad();

					utf8 new_prefab_id;
					new_prefab_id = ui_FieldUtf8F("Add Rigid BodyBody Prefab...###new_prefab");
					if (new_prefab_id.len)
					{
						g_queue->cmd_exec->arg[0].utf8 = new_prefab_id;
						CmdSubmitFormat(g_ui->mem_frame, "rigid_body_prefab_add \"%k\" \"c_box\" 1.0 0.0 0.0 0", &new_prefab_id);
					}

					ui_Pad();

					//const struct ds_BodyPrefab *prefab;
					//ui_list(&led->rb_prefab_list, "###%p", &led->rb_prefab_list)
					//for (u32 i = led->rb_prefab_db.allocated_dll.first; i != DLL_NULL; i = strdb_Next(prefab))
					//{
					//	prefab = strdb_Address(&led->rb_prefab_db, i);
					//	struct slot entry = ui_ListEntryAllocF(&led->rb_prefab_list, "###%p_%u", &led->rb_prefab_list, i);
					//	if (entry.index)
					//	ui_Parent(entry.index)
					//	{
					//		if (entry.index == led->rb_prefab_list.last_selected)
					//		{
					//			prefab_selected = i;
					//		}
					//		ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "%k##%u", &prefab->id, i);
					//	}
					//}

					ui_PadFill();
				}

				//ui_Width(ui_SizePixel(256.0f, 1.0f))
				//ui_ChildLayoutAxis(AXIS_2_X)
				//ui_Parent(ui_NodeAllocNonHashed(UI_DRAW_BORDER).index)
				//if (led->rb_prefab_list.last_selection_happened == g_ui->frame)
				//{
				//	ui_Pad();

				//	ui_ChildLayoutAxis(AXIS_2_Y)
				//	ui_Width(ui_SizePixel(240.0f, 1.0f))
				//	ui_Parent(ui_NodeAllocNonHashed(0).index)
				//	{
				//		ui_Pad();

				//		struct ds_BodyPrefab *prefab = strdb_Address(&led->rb_prefab_db, prefab_selected);
				//		struct c_Shape *shape = NULL;
				//		ui_Height(ui_SizePixel(24.0f, 1.0f))
				//		ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW | UI_DRAW_BORDER, "%k##prefab_selected", &prefab->id);

				//		ui_Pad();

				//		//const f32 density_prev = prefab->density;
				//		//const u32 shape_prev = prefab->shape;

				//		ui_Height(ui_SizePixel(24.0f, 1.0f))
				//		ui_ChildLayoutAxis(AXIS_2_X)
				//		{
				//			ui_Parent(ui_NodeAllocNonHashed(0).index)
				//			{
				//				ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
				//				ui_NodeAllocF(UI_DRAW_TEXT, "density: ");
				//
				//				ui_PadFill();

				//				//ui_Flags(UI_DRAW_BORDER)
				//				//ui_Width(ui_SizePixel(110.0f, 1.0f))
				//				//prefab->density = ui_FieldF32F(prefab->density, Intv(0.00125f, 1000000.0f), "%f###s_density", prefab->density);
				//			}
				//			
				//			ui_Pad();

				//			ui_Parent(ui_NodeAllocNonHashed(0).index)
				//			{
				//				ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
				//				ui_NodeAllocF(UI_DRAW_TEXT, "restitution: ");
				//
				//				ui_PadFill();

				//				//ui_Flags(UI_DRAW_BORDER)
				//				//ui_Width(ui_SizePixel(110.0f, 1.0f))
				//				//prefab->restitution = ui_FieldF32F(prefab->restitution, Intv(0.0f, 1.0f), "%f###s_restitution", prefab->restitution);
				//			}
				//			
				//			ui_Pad();

				//			ui_Parent(ui_NodeAllocNonHashed(0).index)
				//			{
				//				ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
				//				ui_NodeAllocF(UI_DRAW_TEXT, "friction: ");
				//
				//				ui_PadFill();

				//				//ui_Flags(UI_DRAW_BORDER)
				//				//ui_Width(ui_SizePixel(110.0f, 1.0f))
				//				//prefab->friction = ui_FieldF32F(prefab->friction, Intv(0.0f, 1.0f), "%f###s_friction", prefab->friction);
				//			}
				//			
				//			ui_Pad();

				//			ui_Parent(ui_NodeAllocNonHashed(0).index)
				//			{
				//				ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
				//				ui_NodeAllocF(UI_DRAW_TEXT, "dynamic: ");
				//
				//				ui_PadFill();

				//				ui_Flags(UI_DRAW_BORDER)
				//				ui_Width(ui_SizePixel(110.0f, 1.0f))
				//				prefab->dynamic = (u32) ui_FieldU64F(prefab->dynamic, Intvu64(0, 1), "%u###s_dynamic", prefab->dynamic);
				//			}

				//			ui_Pad();

				//			ui_Parent(ui_NodeAllocNonHashed(0).index)
				//			{
				//				ui_Width(ui_SizeText(F32_INFINITY, 1.0f))
				//				ui_NodeAllocF(UI_DRAW_TEXT, "shape: ");
				//
				//				ui_PadFill();

				//				//shape = strdb_Address(&led->cs_db, prefab->shape);
				//				//ui_Width(ui_SizePixel(110.0f, 1.0f))
				//				//if (ui_DropdownMenuF(&led->rb_prefab_mesh_menu, "%k###%p_sel", &shape->id, &led->rb_prefab_mesh_menu))
				//				//{
				//				//	ui_DropdownMenuPush(&led->rb_prefab_mesh_menu);

				//				//	const struct c_Shape *s;
				//				//	for (u32 i = led->cs_db.allocated_dll.first; i != DLL_NULL; i = strdb_Next(s))
				//				//	{
				//				//		s = strdb_Address(&led->cs_db, i);
				//				//		struct ui_Node *drop;
				//				//		ui_Flags(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW)
				//				//		drop = ui_DropdownMenuEntryF(&led->rb_prefab_mesh_menu, "%k##%p_%u", &s->id, &led->rb_prefab_mesh_menu, i).address;
				//				//		if (drop->inter & UI_INTER_SELECT)
				//				//		{
				//				//			strdb_Dereference(&led->cs_db, prefab->shape);
				//				//			prefab->shape = strdb_Reference(&led->cs_db, s->id).index;
				//				//		}
				//				//	}

				//				//	ui_DropdownMenuPop(&led->rb_prefab_mesh_menu);
				//				//}
				//			}
				//		}

				//		//if (prefab->density != density_prev || prefab->shape != shape_prev)
				//		//{
                //        //    ds_AssertString(0, "TODO");
				//		//}

				//		ui_PadFill();
				//	}

				//	ui_Pad();
				//}

				ui_ChildLayoutAxis(AXIS_2_Y)
				ui_Width(ui_SizePixel(690.0f, 1.0f))
				ui_Parent(ui_NodeAllocNonHashed(UI_DRAW_BACKGROUND).index)
				ui_Flags(UI_DRAW_ROUNDED_CORNERS | UI_TEXT_ALLOW_OVERFLOW)
				{
					if (ui_DropdownMenuF(&led->shape_color_mode_menu, "%s###%p_shape_color_mode", shape_color_mode_str[led->physics->runtime.draw_config.shape_color_mode], &led->shape_color_mode_menu))
					{
						ui_DropdownMenuPush(&led->shape_color_mode_menu);

						for (u32 i = 0; i < DRAW_COLOR_MODE_COUNT; ++i)
						{
							struct ui_Node *drop;
							ui_Flags(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW)
							drop = ui_DropdownMenuEntryF(&led->shape_color_mode_menu, "%s###%p_%u", 
									shape_color_mode_str[i], 
									&led->shape_color_mode_menu, 
									i).address;
							if (drop->inter & UI_INTER_SELECT)
							{
								led->physics->runtime.draw_config.shape_color_mode = i;
							}
						}

						ui_DropdownMenuPop(&led->shape_color_mode_menu);
					}

					ui_Pad();

					if (ui_DropdownMenuF(&led->point_color_mode_menu, "%s###%p_point_color_mode", point_color_mode_str[led->physics->runtime.draw_config.point_color_mode], &led->point_color_mode_menu))
					{
						ui_DropdownMenuPush(&led->point_color_mode_menu);

						for (u32 i = 0; i < DRAW_POINT_COLOR_MODE_COUNT; ++i)
						{
							struct ui_Node *drop;
							ui_Flags(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW)
							drop = ui_DropdownMenuEntryF(&led->point_color_mode_menu, "%s###%p_%u", 
									point_color_mode_str[i], 
									&led->point_color_mode_menu, 
									i).address;
							if (drop->inter & UI_INTER_SELECT)
							{
								led->physics->runtime.draw_config.point_color_mode = i;
							}
						}

						ui_DropdownMenuPop(&led->point_color_mode_menu);
					}

					ui_Pad(); 

					/* TODO: Make checkbox one-lines */
					/* TODO: Make center one-lines */
					struct ui_Node *node;
					/* three columns of checkboxes, the world and shapes, the forces, the joints; as tall as the longest column (strict, or the panel shrinks it) */
					ui_Height(ui_SizePixel(6.0f*24.0f, 1.0f))
					ui_ChildLayoutAxis(AXIS_2_X)
					ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
					{
						ui_ChildLayoutAxis(AXIS_2_Y)
						ui_Width(ui_SizePixel(230.0f, 1.0f))
						ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
						{
							ui_Height(ui_SizePixel(24.0f, 1.0f))
							ui_ChildLayoutAxis(AXIS_2_X)
							{
								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_0").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw DBVT");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_dbvh = !led->physics->runtime.draw_config.draw_dbvh;
									}

									if (led->physics->runtime.draw_config.draw_dbvh)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_1").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw SBVT");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_sbvh = !led->physics->runtime.draw_config.draw_sbvh;
									}

									if (led->physics->runtime.draw_config.draw_sbvh)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_12").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw KBVT");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_kbvh = !led->physics->runtime.draw_config.draw_kbvh;
									}

									if (led->physics->runtime.draw_config.draw_kbvh)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_2").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw bounding boxes");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_bounds = !led->physics->runtime.draw_config.draw_bounds;
									}

									if (led->physics->runtime.draw_config.draw_bounds)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_3").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw shapes");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_shapes = !led->physics->runtime.draw_config.draw_shapes;
									}

									if (led->physics->runtime.draw_config.draw_shapes)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_4").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw mesh BVHs");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_mesh_bvh = !led->physics->runtime.draw_config.draw_mesh_bvh;
									}

									if (led->physics->runtime.draw_config.draw_mesh_bvh)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}
							}
						}

						ui_ChildLayoutAxis(AXIS_2_Y)
						ui_Width(ui_SizePixel(230.0f, 1.0f))
						ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
						{
							ui_Height(ui_SizePixel(24.0f, 1.0f))
							ui_ChildLayoutAxis(AXIS_2_X)
							{
								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_5").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw contact forces");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_contact_forces = !led->physics->runtime.draw_config.draw_contact_forces;
									}

									if (led->physics->runtime.draw_config.draw_contact_forces)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_6").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw joint forces");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_joint_forces = !led->physics->runtime.draw_config.draw_joint_forces;
									}

									if (led->physics->runtime.draw_config.draw_joint_forces)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_7").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw constraint points");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_constraint_points = !led->physics->runtime.draw_config.draw_constraint_points;
									}

									if (led->physics->runtime.draw_config.draw_constraint_points)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_8").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw on top");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_on_top = !led->physics->runtime.draw_config.draw_on_top;
									}

									if (led->physics->runtime.draw_config.draw_on_top)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_9").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw body axes");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_body_axes = !led->physics->runtime.draw_config.draw_body_axes;
									}

									if (led->physics->runtime.draw_config.draw_body_axes)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}

								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_10").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw joints");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_joints = !led->physics->runtime.draw_config.draw_joints;
									}

									if (led->physics->runtime.draw_config.draw_joints)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}
							}
						}

						ui_ChildLayoutAxis(AXIS_2_Y)
						ui_Width(ui_SizePixel(230.0f, 1.0f))
						ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
						{
							ui_Height(ui_SizePixel(24.0f, 1.0f))
							ui_ChildLayoutAxis(AXIS_2_X)
							{
								ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
								{
									ui_Pad();
									ui_Width(ui_SizePixel(24.0f, 1.0f))
									node = ui_NodeAllocF(UI_DRAW_BORDER | UI_DRAW_BACKGROUND | UI_INTER_LEFT_CLICK, "###draw_11").address;
									ui_Pad();
									ui_NodeAllocF(UI_DRAW_TEXT, "draw joint breakage");
									if (node->inter & UI_INTER_LEFT_CLICK)
									{
										led->physics->runtime.draw_config.draw_joint_breakage = !led->physics->runtime.draw_config.draw_joint_breakage;
									}

									if (led->physics->runtime.draw_config.draw_joint_breakage)
									{
										node->background_color = V4(0.9f, 0.9f, 0.9f, 1.0f);
									}

									if (node->inter & UI_INTER_HOVER)
									{
										node->background_color = V4(0.3f, 0.3f, 0.4f, 1.0f);
									}
								}
							}
						}
					}

					ui_Pad();

					ui_Height(ui_SizePixel(24.0f, 1.0f))
					ui_ChildLayoutAxis(AXIS_2_X)
					ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
					{
						ui_Pad();
						ui_Width(ui_SizePixel(80.0f, 1.0f))
						led->physics->runtime.draw_config.force_scale = ui_FieldF32F(led->physics->runtime.draw_config.force_scale, Intv(0.0001f, 100.0f), "%f###force_scale_in", led->physics->runtime.draw_config.force_scale);
						ui_Pad();
						ui_NodeAllocF(UI_DRAW_TEXT, "force scale (m/N)");
					}

					//struct led_Node *node = NULL;
					//ui_Height(ui_SizePixel(256.0f, 1.0f))
					//ui_list(&led->node_ui_list, "###%p", &led->node_ui_list)
					//for (u32 i = led->node_non_marked_list.first; i != DLL_NULL; i = dll_Next(node))
					//{
					//	node = hi_Address(&led->node_hierarchy, i);
					//	ui_ChildLayoutAxis(AXIS_2_X)
					//	node->cache = ui_ListEntryAllocCached(&led->node_ui_list, 
					//			       	node->id,
					//				node->cache);

					//	if (node->cache.frame_node)
					//	ui_Parent(node->cache.index)
					//	{
					//		ui_Pad(); 

					//		ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "%k##%u", &node->id, i);
					//	}

					//	struct ui_Node *ui_node = node->cache.frame_node;
					//	if (ui_node->inter & UI_INTER_SELECT)
					//	{
					//		if (!dll2_InList(node))
					//		{
					//			dll_Append(&led->node_selected_list, led->node_hierarchy.pool.buf, i);
					//		}
					//	}
					//	else
					//	{
					//		if (dll2_InList(node))
					//		{
					//			dll_Remove(&led->node_selected_list, led->node_hierarchy.pool.buf, i);
					//		}
					//	}
					//}

					//ui_list(&led->node_selected_ui_list, "###%p", &led->node_selected_ui_list)
					//for (u32 i = led->node_selected_list.first; i != DLL_NULL; i = dll2_Next(node))
					//{
					//	node = hi_Address(&led->node_hierarchy, i);
					//	ui_ChildLayoutAxis(AXIS_2_Y)
					//	ui_Parent(ui_ListEntryAllocF(&led->node_selected_ui_list, "###%p_%u", &led->node_selected_ui_list, i).index)
					//	{
					//		ui_Height(ui_SizePixel(24.0f, 1.0f))
					//		ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "%k##sel_%u", &node->id, i);
					//		ui_Height(ui_SizePixel(3*24.0f + 12.0f, 1.0f))
					//		ui_ChildLayoutAxis(AXIS_2_X)
					//		ui_Parent(ui_NodeAllocNonHashed(UI_DRAW_BORDER).index)
					//		ui_ChildLayoutAxis(AXIS_2_Y)
					//		{
					//			ui_TextAlignY(ALIGN_TOP)	
					//			ui_Width(ui_SizePixel(128.0f, 0.0f))
					//			ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
					//			ui_Height(ui_SizePixel(24.0f, 1.0f))
					//			{
					//				ui_PadPixel(6.0f);

					//				ui_Height(ui_SizePixel(3*24.0f, 1.0f))
					//				ui_NodeAllocF(UI_DRAW_TEXT | UI_TEXT_ALLOW_OVERFLOW, "position##%u", i);
					//				ui_PadPixel(6.0f);
					//			}

					//			ui_Parent(ui_NodeAllocNonHashed(UI_FLAG_NONE).index)
					//			ui_Height(ui_SizePixel(24.0f, 1.0f))
					//			{
					//				ui_PadPixel(6.0f);
					//				
					//				vec3 p;
					//				Vec3Copy(p, node->position);
					//				node->position[0] = ui_FieldF32F(node->position[0], Intv(-1000000.0f, 1000000.0f), "%f###field_x_%u", node->position[0], i);
					//				node->position[1] = ui_FieldF32F(node->position[1], Intv(-1000000.0f, 1000000.0f), "%f###field_y_%u", node->position[1], i);
					//				node->position[2] = ui_FieldF32F(node->position[2], Intv(-1000000.0f, 1000000.0f), "%f###field_z_%u", node->position[2], i);

					//				if (p[0] != node->position[0] || p[1] != node->position[1] || p[2] != node->position[2])
					//				{
					//					vec3 zero = { 0 };
					//					r_Proxy3dLinearSpeculationSet(node->position
					//							, node->rotation
					//							, zero 
					//							, zero 
					//							, led->ns
					//							, node->proxy);
					//	
					//				}


					//				ui_PadPixel(6.0f);
					//			}

					//			ui_PadFill();
					//		}
					//	}
					//}

					ui_PadFill();
				}
			}

			win->cmd_console->visible = 1;
			ui_Height(ui_SizePixel(32.0f, 1.0f))
			if (win->cmd_console->visible)
			{
				ui_CmdConsoleF(win->cmd_console, "###console_%p", win->ui);
			};
		}	
	}

	ds_WindowEventHandler(win);
	ui_FrameEnd();

	struct ui_Node *node = ui_NodeLookup(&led->viewport_id).address;
	led->viewport_position.x = node->pixel_position.x;
	led->viewport_position.y = node->pixel_position.y;
	led->viewport_size.x = node->pixel_size.x;
	led->viewport_size.y = node->pixel_size.y;

	const f32 delta = (f32) led->ns_delta / NSEC_PER_SEC;
	led->cam.position.x += delta * (led->cam_left_velocity * led->cam.left.x + led->cam_forward_velocity * led->cam.forward.x);
	led->cam.position.y += delta * (led->cam_left_velocity * led->cam.left.y + led->cam_forward_velocity * led->cam.forward.y);
	led->cam.position.z += delta * (led->cam_left_velocity * led->cam.left.z + led->cam_forward_velocity * led->cam.forward.z);
	led->cam.aspect_ratio =  (f32) led->viewport_size.x / led->viewport_size.y;

	led->cam_left_velocity = 0.0f;
	led->cam_forward_velocity = 0.0f;

	/* play: the frame's input to the mover; the camera follows the capsule where the renderer will draw it */
	if (led->play)
	{
		const struct ds_SimCmd input = { .type = SIM_CMD_MOVER_INPUT, .mover_input = { .throttle = led->play_throttle, .yaw = led->cam.yaw, .jump = led->play_jump } };
		ds_CPoolPushValue(led->cmds, input);
		led->play_throttle = V2(0.0f, 0.0f);
		led->play_jump = 0;

		const struct ds_SimHost *host = ds_SimHostLookup(&led->srv, led->sim).address;
		const v3f64 eye = V3F64Add(host->sim.game.mover.position, V3F64(0.0, 0.6, 0.0));
		if (led->play_first_person)
		{
			led->cam.position = eye;
		}
		else
		{
			led->cam.position = V3F64Sub(eye, V3Promote(V3Scale(led->cam.forward, 5.0f)));
		}
	}

	if (win->tagged_for_destruction) 
	{
		led->running = 0;
	}

    ArenaPopScratch();
}

void led_UiMain(struct led *led)
{
	ProfZone;

	const v4 bg = V4(0.0625f, 0.0625f, 0.0625f, 1.0f);
	const v4 br = V4(0.0f, 0.15f, 0.25f, 1.0f);
	const v4 gr[BOX_CORNER_COUNT] = 
	{
		V4(0.0f, 0.15f, 0.8f, 0.8f),
		V4(0.0f, 0.7f, 0.25f, 0.8f),
		V4(0.0f, 0.7f, 0.25f, 0.8f),
		V4(0.0f, 0.15f, 0.8f, 0.8f),
	};
	const v4 sp = V4(0.9f, 0.9f, 0.9f, 1.0f);

	const f32 pad = 8.0f;
	const f32 edge_softness = 0.0f;
	const f32 corner_radius = 3.0f;
	const f32 border_size = 1.0f;	
	const f32 text_pad_x = 4.0f;
	const f32 text_pad_y = 4.0f;

	const struct ui_Visual visual = ui_VisualInit(bg, br, gr, sp, pad, edge_softness, corner_radius, border_size, FONT_DEFAULT_SMALL, ALIGN_X_CENTER, ALIGN_Y_CENTER, text_pad_x, text_pad_y);

	//led_UiTest(led, &visual);
	led_Ui(led, &visual);

	if (led->project_menu.window)
	{
		led_ProjectMenuUi(led, &visual);
	}

	ProfZoneEnd;
}
