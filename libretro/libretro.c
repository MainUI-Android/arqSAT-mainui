/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The libretro core. */
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <dirent.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <zlib.h>

#include "archive.h"
#include "cdb_lle.h"
#include "bup.h"
#include "cheat.h"
#include "controls.h"
#include "disc.h"
#include "game.h"
#include "files.h"
#include "libretro.h"
#include "options.h"
#include "osk.h"
#include "vdp1_gl.h"
#include "gfx-gl.h"
#include "gfx-vulkan.h"
#include <sys/stat.h>
#include "parts.h"
#include "stv.h"
#include "vdp2_render.h"

static retro_environment_t environ_cb;
static retro_video_refresh_t video_cb;
static retro_audio_sample_batch_t audio_batch_cb;
static retro_input_poll_t input_poll_cb;
static retro_input_state_t input_state_cb;
static retro_log_printf_t log_cb;

static bool loaded;
static bool pal;
// 4/3 when the game's widescreen codes are on (the picture shown at 16:9), else 1.
static float wide = 1;
static unsigned rotation;
// The picture's lines (in fields), from the options.
static int shownLines = 240;
// 0 weave, 1 bob, 2 blend.
static int deinterlace;
static bool wideOn;
static void cheatsApplied(void);
static char gamePath[4096];
// The disc's image: the game's path, or the image in its archive (Arqulators' archive.h), as the
// Archives option says
static char imagePath[8300];
static struct Archive* archive;
static char cartPath[4096];  // the cartridge's backup memory file
static struct Disc* disc;
// The discs: the .m3u's (or the one disc) first, then those the frontend added.
static int discs, discIndex, listed;
static char added[8][4096];
static bool trayOpen;
static struct SatGame game;
static int cartFlushCountdown;
static bool backupPending;
// The console's backup memory kept by the core, in one file for every game.
static bool sharedSystem;

// The emulator draws into this (up to 704x576), the frontend gets out (lines widened to one width).
static uint32_t* pixels;
static int32_t* lineWidths;
static uint32_t* out;
static uint32_t* overWhite;  // keyboardOver's (made when first needed)
static int16_t sound[2 * 4096];
static int lastW, lastH;
// The picture's resolution: the GPU renderer's, or the software renderer's (cpuScaled: its sprites and
// polygons drawn again by the CPU at that size).
static int glScale = 1;
static struct retro_hw_render_callback hw;
static bool cpuScaled;

static void aheadWait(void);
static void aheadDrop(void);
static void aheadStop(void);

static void logNone(enum retro_log_level level, const char* fmt, ...)
{
	(void) level, (void) fmt;
}

unsigned retro_api_version(void)
{
	return RETRO_API_VERSION;
}

void retro_get_system_info(struct retro_system_info* info)
{
	memset(info, 0, sizeof(*info));
	info->library_name = "arqSAT";
	info->library_version = "1.2";
	info->valid_extensions = "cue|chd|m3u|zip|7z|ccd|iso|mds|ecm";
	info->need_fullpath = true;
	info->block_extract = true;
}

// As Beetle Saturn shows it: 352 dots over 6/7 of a 4:3 screen's width, for a picture lines high (in
// fields), on its side when it's turned.
static float aspect(int lines)
{
	const float a = 352.0f / (pal ? 256.0f : 240.0f) * 6.0f / 7.0f * wide * (pal ? 288.0f : 240.0f) / lines;
	return (rotation & 1) ? 1.0f / a : a;
}

void retro_get_system_av_info(struct retro_system_av_info* info)
{
	info->geometry.base_width = 330;
	info->geometry.base_height = pal ? 288 : 240;
	info->geometry.max_width = 704 * glScale;
	info->geometry.max_height = 576 * glScale;
	info->geometry.aspect_ratio = aspect(shownLines);
	// Mednafen's frame rates (Beetle Saturn's notes explain the NTSC one).
	info->timing.fps = pal ? 49.92012779552716 : 59.82650314089141;
	info->timing.sample_rate = 44100;
}

// ---- Discs: the discs of an .m3u, swapped with the tray open

static bool setEject(bool eject)
{
	aheadWait();
	trayOpen = eject;
	if (!loaded) {
		return true;
	}
	if (eject) {
		CDB_SetDisc(true, NULL);
	} else {
		discClose(disc);
		disc = discIndex < listed ? discOpenIndex(imagePath, discIndex) : added[discIndex - listed][0] ? discOpen(added[discIndex - listed]) : NULL;
		CDB_SetDisc(false, disc);
	}
	return true;
}

static bool getEject(void)
{
	return trayOpen;
}

static unsigned getImageIndex(void)
{
	return discIndex;
}

static bool setImageIndex(unsigned index)
{
	if (!trayOpen || (int) index >= discs) {
		return false;
	}
	discIndex = index;
	return true;
}

static unsigned getNumImages(void)
{
	return discs;
}

static bool replaceImage(unsigned index, const struct retro_game_info* info)
{
	if ((int) index < listed || (int) index >= discs) {
		return false;
	}
	snprintf(added[index - listed], sizeof(added[0]), "%s", info && info->path ? info->path : "");
	return true;
}

static bool addImage(void)
{
	if (discs - listed >= 8) {
		return false;
	}
	added[discs++ - listed][0] = 0;
	return true;
}

#define CHOICES(...) { __VA_ARGS__, { NULL, NULL } }
static struct retro_core_option_v2_category categories[] = {
	{ "system", "System", "The console: its mode, region and BIOS." },
	{ "system_performance", "System: Performance", "Speed at the cost of accuracy or lag." },
	{ "video", "Video", "The picture." },
	{ "input", "Input", "The controllers." },
	{ "media", "Media and Saves", "Discs, the cartridge slot, backup memory and save files." },
	{ NULL, NULL, NULL },
};

static struct retro_core_option_v2_definition optionDefinitions[] = {
	{ "arq_sat_mode", "Mode", NULL,
		"Exact follows the hardware's timing. Balanced and Fast loosen it for speed. Turbo is inaccurate: it drops "
		"timing the others keep. Applies when a game next starts.",
		NULL, "system", CHOICES({ "Exact", NULL }, { "Balanced", NULL }, { "Fast", NULL }, { "Fastest", "Turbo" }), "Fast" },
	{ "arq_sat_cpu_clock", "CPU Clock", NULL,
		"The speed of the console's two main CPUs. Above 100%, games that slow down may run smoother, but need a "
		"faster device. Below it, they may slow down more. Some games misbehave at anything but 100%. Everyone in "
		"netplay needs the same.",
		NULL, "system", CHOICES({ "25%", NULL }, { "50%", NULL }, { "75%", NULL }, { "100%", NULL }, { "125%", NULL }, { "150%", NULL }, { "175%", NULL }, { "200%", NULL },
			{ "225%", NULL }, { "250%", NULL }, { "275%", NULL }, { "300%", NULL }, { "325%", NULL }, { "350%", NULL }, { "375%", NULL }, { "400%", NULL }), "100%" },
	{ "arq_sat_region", "System Region", "Region", "Auto takes the disc's. Applies when a game next starts.",
		NULL, "system", CHOICES({ "Auto", NULL }, { "Japan", NULL }, { "North America", NULL }, { "Europe", NULL }), "Auto" },
	{ "arq_sat_bios", "BIOS", NULL,
		"Auto uses the BIOS file in the system folder, or arqSAT's own open BIOS when there's none. Applies when a "
		"game next starts.",
		NULL, "system", CHOICES({ "Auto", NULL }, { "Open BIOS", NULL }), "Auto" },
	{ "arq_sat_fast_boot", "Fast Boot", NULL, "Skips the BIOS's intro. Applies when a game next starts.",
		NULL, "system", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_language", "BIOS Language", NULL, "Set with the clock, from the host's, when a game starts.",
		NULL, "system", CHOICES({ "English", NULL }, { "German", NULL }, { "French", NULL }, { "Spanish", NULL }, { "Italian", NULL }, { "Japanese", NULL }), "English" },
	{ "arq_sat_video_delay", "One Frame Late", NULL,
		"Faster when drawing is what slows the game down, for one frame more input lag: the CPU doesn't wait for the "
		"backgrounds to finish drawing. Software renderer only.",
		NULL, "system_performance", CHOICES({ "Off", NULL }, { "1 Frame", "On" }), "Off" },
	{ "arq_sat_frame_ahead", "Work a Frame Ahead", NULL,
		"On runs the console on a thread of its own, a frame ahead of what is shown, so quick frames make up for "
		"slow ones: steadier on slow devices, at a frame more lag. Takes One Frame Late's place, and Mid-frame Input "
		"does nothing with it. Software renderer only. Applies when a game next starts.",
		NULL, "system_performance", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_renderer", "Renderer", NULL,
		"Software draws everything on the CPU. OpenGL and Vulkan draw the sprites and polygons on the GPU too, at the "
		"Resolution below; backgrounds other than rotating ones keep their own. Applies when a game next starts.",
		NULL, "video", CHOICES({ "Software", NULL }, { "OpenGL", NULL }, { "Vulkan", NULL }), "Software" },
	{ "arq_sat_resolution", "Resolution", NULL, "How many times the console's resolution the OpenGL and Vulkan renderers draw the sprites and polygons at. Applies when a game next starts.",
		NULL, "video", CHOICES({ "1x", NULL }, { "2x", NULL }, { "3x", NULL }, { "4x", NULL }, { "5x", NULL }, { "6x", NULL }, { "7x", NULL }, { "8x", NULL }), "2x" },
	{ "arq_sat_soft_resolution", "Software Resolution", NULL,
		"How many times the console's resolution the software renderer draws the sprites and polygons at. Above 1x "
		"costs much more CPU. Applies when a game next starts.",
		NULL, "video", CHOICES({ "1x", NULL }, { "2x", NULL }, { "3x", NULL }, { "4x", NULL }), "1x" },
	{ "arq_sat_rbg_resolution", "Rotating Background Resolution", NULL,
		"How many times the console's resolution the rotating backgrounds (turning and zooming floors, skies and walls) "
		"are drawn at when the picture is larger, at most the picture's. 1x enlarges them as they are; higher is sharper "
		"but costs more CPU.",
		NULL, "video", CHOICES({ "1x", NULL }, { "2x", NULL }, { "4x", NULL }), "2x" },
	{ "arq_sat_widescreen", "Widescreen", NULL,
		"On widens the view in the games arqSAT has widescreen codes for: their 3D is drawn narrower and the "
		"picture shown at 16:9, so 2D parts look stretched. Other games stay 4:3. Applies when a game next starts.",
		NULL, "video", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_h_overscan", "Horizontal Overscan", NULL, "Show keeps the picture's side borders; Crop cuts them.",
		NULL, "video", CHOICES({ "Show", NULL }, { "Crop", NULL }), "Show" },
	{ "arq_sat_h_blend", "Horizontal Blend", NULL, "Softens dithering by blending neighbouring pixels.",
		NULL, "video", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_deinterlace", "Deinterlacing", NULL,
		"For interlaced high-resolution pictures. Weave shows both fields together, sharp but combed where things "
		"move; Bob shows the latest field with its lines doubled; Blend mixes the two fields.",
		NULL, "video", CHOICES({ "Weave", NULL }, { "Bob", NULL }, { "Blend", NULL }), "Weave" },
	{ "arq_sat_first_line", "First Line (NTSC)", NULL, "The top line shown of a 60 Hz picture.", NULL, "video", { { NULL, NULL } }, "0" },
	{ "arq_sat_last_line", "Last Line (NTSC)", NULL, "The bottom line shown of a 60 Hz picture.", NULL, "video", { { NULL, NULL } }, "239" },
	{ "arq_sat_first_line_pal", "First Line (PAL)", NULL, "The top line shown of a 50 Hz picture.", NULL, "video", { { NULL, NULL } }, "0" },
	{ "arq_sat_last_line_pal", "Last Line (PAL)", NULL, "The bottom line shown of a 50 Hz picture.", NULL, "video", { { NULL, NULL } }, "287" },
	{ "arq_sat_mesh", "Transparent Meshes", NULL,
		"On draws meshed sprites and polygons (often shadows and see-through parts) half-transparent instead of as a "
		"checkerboard where they're over other sprites or polygons. Over backgrounds they stay a checkerboard.",
		NULL, "video", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_tessellation", "Quad Tessellation", NULL,
		"How finely the OpenGL and Vulkan renderers split distorted sprites and polygons. Off draws each as two "
		"triangles, the fastest, but a distorted texture bends along its diagonal. High follows the Saturn more "
		"closely on large ones.",
		NULL, "video", CHOICES({ "Off", NULL }, { "On", NULL }, { "High", NULL }), "On" },
	{ "arq_sat_fine_shading", "Fine Shading", NULL,
		"On shades polygons and sprites in finer steps than the Saturn's, without its bands. OpenGL and Vulkan renderers "
		"at 2x and up; at 2x it applies when a game next starts.",
		NULL, "video", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_wireframe", "Wireframe", NULL,
		"On draws polygons, distorted sprites and sprites smaller than most of the screen as outlines. The VDP1 takes "
		"less time to draw outlines, so some games run slightly differently.",
		NULL, "video", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_rotate", "Screen Rotation", NULL, "Turns the picture, for games that can be played on a screen stood on its side.",
		NULL, "video", { { "0", "Off" }, { "90", "90°" }, { "180", "180°" }, { "270", "270°" }, { NULL, NULL } }, "0" },
	{ "arq_sat_multitap_1", "Multitap (Port 1)", NULL, "Six players on the first port. Applies when a game next starts.",
		NULL, "input", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_multitap_2", "Multitap (Port 2)", NULL, "Six players on the second port. Applies when a game next starts.",
		NULL, "input", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_3dpad_mode", "3D Control Pad Mode", NULL,
		"The mode a 3D Control Pad starts in; Select switches it. Some games only see analog if it's on when they start.",
		NULL, "input", CHOICES({ "Analog", NULL }, { "Digital", NULL }), "Analog" },
	{ "arq_sat_stick_dpad", "Stick as D-Pad", NULL,
		"The stick that presses the D-pad too: on the Control Pad, and on the 3D Control Pad the right stick, or "
		"the left while it's digital. Off leaves the sticks to the frontend.",
		NULL, "input", CHOICES({ "Left Stick", NULL }, { "Right Stick", NULL }, { "Off", NULL }), "Left Stick" },
	{ "arq_sat_deadzone", "Analog Deadzone", NULL, "How far a stick moves before it counts.",
		NULL, "input", CHOICES({ "0%", NULL }, { "5%", NULL }, { "10%", NULL }, { "15%", NULL }, { "20%", NULL }, { "25%", NULL }, { "30%", NULL }), "15%" },
	{ "arq_sat_sensitivity", "Analog Sensitivity", NULL,
		"How far the sticks' movement counts, for a stick that doesn't reach all the way: at 115%, 87% of the way is all the way.",
		NULL, "input", CHOICES({ "100%", NULL }, { "105%", NULL }, { "110%", NULL }, { "115%", NULL }, { "120%", NULL }, { "125%", NULL }, { "130%", NULL }, { "140%", NULL }, { "150%", NULL }), "100%" },
	{ "arq_sat_mouse_sensitivity", "Mouse Sensitivity", NULL, NULL,
		NULL, "input", CHOICES({ "25%", NULL }, { "50%", NULL }, { "75%", NULL }, { "100%", NULL }, { "125%", NULL }, { "150%", NULL }, { "200%", NULL }), "100%" },
	{ "arq_sat_gun_input", "Gun Input", NULL, "Light Gun takes the frontend's light gun; Touchscreen aims where the screen is touched.",
		NULL, "input", CHOICES({ "Light Gun", NULL }, { "Touchscreen", NULL }), "Light Gun" },
	{ "arq_sat_crosshair", "Gun Crosshair", NULL, "A crosshair where each gun points, in its player's colour. Software renderer.",
		NULL, "input", CHOICES({ "On", NULL }, { "Off", NULL }), "On" },
	{ "arq_sat_osk", "On-Screen Keyboard", NULL,
		"With a keyboard as a player's controller, L3 opens one on the screen, typed on with the sticks, L2 and R2, the "
		"D-pad and A, or by touch.",
		NULL, "input", CHOICES({ "On", NULL }, { "Off", NULL }), "On" },
	{ "arq_sat_osk_thumbs", "Two-Thumb Typing", NULL,
		"How two thumbs type on the on-screen keyboard. Sticks: each moves over its half, L2 and R2 press. Buttons: the "
		"D-pad moves over the left half, A B X Y over the right one, L and R press.",
		NULL, "input", CHOICES({ "Sticks", NULL }, { "Buttons", NULL }), "Sticks" },
	{ "arq_sat_osk_type", "Keyboard Typing Buttons", NULL,
		"Which buttons press the on-screen keyboard's highlighted keys. Auto is L2 and R2 with the sticks, L and R with "
		"Two-Thumb Typing on Buttons. The other two then do what these did.",
		NULL, "input", CHOICES({ "auto", "Auto" }, { "l_r", "L and R" }, { "l2_r2", "L2 and R2" }), "auto" },
	{ "arq_sat_osk_opacity", "Keyboard Opacity", NULL, "How much of the picture the on-screen keyboard's keys hide.",
		NULL, "input", CHOICES(OSK_OPACITY_VALUES), "50" },
	{ "arq_sat_osk_place", "Keyboard Position", NULL, "Where on the picture the on-screen keyboard opens. While it's open, R3 or its arrow moves it to the other end.",
		NULL, "input", CHOICES({ "bottom", "Bottom" }, { "top", "Top" }), "bottom" },
	{ "arq_sat_midframe_input", "Mid-frame Input", NULL,
		"On reads the controllers again in each frame's vertical blank, as Mednafen does: a little less lag in some games.",
		NULL, "input", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_archives", "Archives", NULL,
		"How a disc in a .zip or .7z is read. In Place reads it from the archive as it is (a .7z, or a CHD "
		"inside, goes to RAM). RAM refuses a disc it has no room for; Compressed RAM needs about a quarter "
		"less. Applies when a game next starts.",
		NULL, "media", { { "In Place", NULL }, { "RAM", NULL }, { "RAM, compressed", "Compressed RAM" }, { "Storage", NULL }, { NULL, NULL } }, "In Place" },
	{ "arq_sat_cd_block", "CD Block", NULL,
		"High-level models the CD block. Low-level runs the CD block's own firmware, closer to the console and much "
		"slower; it needs cdb105.bin, cdb106.bin or ygr022.bin in the system folder, or MAME's satcdb.zip there "
		"or in mame/bios. Applies when a game next starts.",
		NULL, "media", CHOICES({ "High-level", NULL }, { "Low-level", NULL }), "High-level" },
	{ "arq_sat_cart", "Cartridge", NULL, "Auto gives a game the cartridge it's known to need, else backup memory. Applies when a game next starts.",
		NULL, "media", CHOICES({ "Auto", NULL }, { "None", NULL }, { "Backup Memory", NULL }, { "1 MB RAM", NULL }, { "4 MB RAM", NULL }, { "16 MB RAM", NULL }), "Auto" },
	{ "arq_sat_backup_size", "Backup Cartridge Size", NULL,
		"The backup memory cartridge's size. Each size keeps its own file. Applies when a game next starts.",
		NULL, "media", CHOICES({ "512 KB", NULL }, { "1 MB", NULL }, { "2 MB", NULL }, { "4 MB", NULL }), "512 KB" },
	{ "arq_sat_shared_system", "Shared System Memory", NULL,
		"On keeps the console's own backup memory in one file for every game, arqSAT.bkr in the saves folder, "
		"instead of each game's save file. Applies when a game next starts.",
		NULL, "media", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_shared_cart", "Shared Cartridge Memory", NULL,
		"On keeps the backup cartridge in one file for every game, arqSAT.bcr in the saves folder, instead of "
		"one for each game. Applies when a game next starts.",
		NULL, "media", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_export_saves", "Export Saves", NULL,
		"On writes each save as a .BUP file, when it changes, to arqSAT/Export in the saves folder.",
		NULL, "media", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ "arq_sat_import_saves", "Import Saves", NULL,
		"On adds the .BUP saves in arqSAT/Import in the saves folder when a game starts, those whose names "
		"aren't in backup memory yet: to the console's memory, or the cartridge's when it's full.",
		NULL, "media", CHOICES({ "Off", NULL }, { "On", NULL }), "Off" },
	{ NULL, NULL, NULL, NULL, NULL, NULL, { { NULL, NULL } }, NULL },
};
static struct retro_core_options_v2 options = { categories, optionDefinitions };

// A line option's choices: from to to.
static void lineChoices(const char* key, int from, int to)
{
	static char numbers[288][4];
	for (int n = from; n <= to; n++) {
		snprintf(numbers[n], sizeof(numbers[n]), "%d", n);
	}
	for (struct retro_core_option_v2_definition* d = optionDefinitions; d->key; d++) {
		if (!strcmp(d->key, key)) {
			for (int n = from; n <= to; n++) {
				d->values[n - from] = (struct retro_core_option_value) { numbers[n], NULL };
			}
			d->values[to - from + 1] = (struct retro_core_option_value) { NULL, NULL };
		}
	}
}

void retro_set_environment(retro_environment_t cb)
{
	environ_cb = cb;
	lineChoices("arq_sat_first_line", 0, 40);
	lineChoices("arq_sat_last_line", 210, 239);
	lineChoices("arq_sat_first_line_pal", 0, 60);
	lineChoices("arq_sat_last_line_pal", 230, 287);
	static struct retro_log_callback logging;
	log_cb = cb(RETRO_ENVIRONMENT_GET_LOG_INTERFACE, &logging) ? logging.log : logNone;
	// Without a disc the open BIOS (or the console's) shows its saves screen; discs go in through disc
	// control.
	bool noGame = true;
	cb(RETRO_ENVIRONMENT_SET_SUPPORT_NO_GAME, &noGame);
	static struct retro_disk_control_callback diskControl = {
		setEject, getEject, getImageIndex, setImageIndex, getNumImages, replaceImage, addImage,
	};
	cb(RETRO_ENVIRONMENT_SET_DISK_CONTROL_INTERFACE, &diskControl);
	controlsEnvironment(cb);
	optionsGive(cb, &options);
}

void retro_set_video_refresh(retro_video_refresh_t cb) { video_cb = cb; }
void retro_set_audio_sample(retro_audio_sample_t cb) { (void) cb; }
void retro_set_audio_sample_batch(retro_audio_sample_batch_t cb) { audio_batch_cb = cb; }
void retro_set_input_poll(retro_input_poll_t cb)
{
	input_poll_cb = cb;
	controlsCallbacks(environ_cb, input_poll_cb, input_state_cb);
}

void retro_set_input_state(retro_input_state_t cb)
{
	input_state_cb = cb;
	controlsCallbacks(environ_cb, input_poll_cb, input_state_cb);
}

void retro_set_controller_port_device(unsigned port, unsigned device)
{
	aheadWait();
	controlsSetDevice(port, device);
}
void retro_init(void) {}
void retro_deinit(void) {}

static const char* option(const char* key)
{
	return optionValue(environ_cb, key);
}

static bool optionOn(const char* key, const char* value)
{
	return optionIs(environ_cb, key, value);
}

static bool hasExtension(const char* path, const char* ext)
{
	size_t n = strlen(path), e = strlen(ext);
	return n > e && !strcasecmp(path + n - e, ext);
}

static uint8_t* readFile(const char* path, size_t* size)
{
	FILE* f = fopen(path, "rb");
	if (!f) {
		return NULL;
	}
	fseek(f, 0, SEEK_END);
	long n = ftell(f);
	fseek(f, 0, SEEK_SET);
	uint8_t* data = n > 0 ? malloc(n) : NULL;
	if (data && fread(data, 1, n, f) != (size_t) n) {
		free(data);
		data = NULL;
	}
	fclose(f);
	*size = data ? (size_t) n : 0;
	return data;
}

// A file from the system folder.
static uint8_t* readSystemFile(const char* name, size_t* size)
{
	const char* dir = NULL;
	if (!environ_cb(RETRO_ENVIRONMENT_GET_SYSTEM_DIRECTORY, &dir) || !dir) {
		return NULL;
	}
	char path[4096];
	snprintf(path, sizeof(path), "%s/%s", dir, name);
	return readFile(path, size);
}

// A .zip's members, from its central directory.
struct ZipEntry {
	char name[128];
	unsigned method;
	uint32_t packed, unpacked, local;
};

static int zipList(FILE* f, struct ZipEntry* out, int room)
{
	uint8_t tail[65536 + 22];
	if (fseek(f, 0, SEEK_END)) {
		return -1;
	}
	const long size = ftell(f);
	const long n = size < (long) sizeof tail ? size : (long) sizeof tail;
	if (n < 22 || fseek(f, size - n, SEEK_SET) || fread(tail, 1, n, f) != (size_t) n) {
		return -1;
	}
	long e = n - 22;
	while (e >= 0 && !(tail[e] == 'P' && tail[e + 1] == 'K' && tail[e + 2] == 5 && tail[e + 3] == 6)) {
		e--;
	}
	if (e < 0) {
		return -1;
	}
	const unsigned count = tail[e + 10] | tail[e + 11] << 8;
	const uint32_t cdSize = tail[e + 12] | tail[e + 13] << 8 | tail[e + 14] << 16 | (uint32_t) tail[e + 15] << 24;
	const uint32_t cdAt = tail[e + 16] | tail[e + 17] << 8 | tail[e + 18] << 16 | (uint32_t) tail[e + 19] << 24;
	uint8_t* cd = malloc(cdSize ? cdSize : 1);
	if (!cd || fseek(f, cdAt, SEEK_SET) || fread(cd, 1, cdSize, f) != cdSize) {
		free(cd);
		return -1;
	}
	int got = 0;
	for (uint32_t at = 0, i = 0; i < count && at + 46 <= cdSize && got < room; i++) {
		const uint8_t* h = cd + at;
		if (h[0] != 'P' || h[1] != 'K' || h[2] != 1 || h[3] != 2) {
			break;
		}
		const unsigned nameLen = h[28] | h[29] << 8, extraLen = h[30] | h[31] << 8, commentLen = h[32] | h[33] << 8;
		if (at + 46 + nameLen > cdSize) {
			break;
		}
		struct ZipEntry* z = &out[got];
		z->method = h[10] | h[11] << 8;
		z->packed = h[20] | h[21] << 8 | h[22] << 16 | (uint32_t) h[23] << 24;
		z->unpacked = h[24] | h[25] << 8 | h[26] << 16 | (uint32_t) h[27] << 24;
		z->local = h[42] | h[43] << 8 | h[44] << 16 | (uint32_t) h[45] << 24;
		if (nameLen < sizeof z->name) {
			memcpy(z->name, h + 46, nameLen);
			z->name[nameLen] = 0;
			got++;
		}
		at += 46 + nameLen + extraLen + commentLen;
	}
	free(cd);
	return got;
}

// A member's bytes, stored or deflated.
static bool zipExtract(FILE* f, const struct ZipEntry* z, uint8_t* out)
{
	uint8_t h[30];
	if ((z->method != 0 && z->method != 8) || fseek(f, z->local, SEEK_SET) || fread(h, 1, 30, f) != 30 ||
	    h[0] != 'P' || h[1] != 'K' || h[2] != 3 || h[3] != 4 || fseek(f, (h[26] | h[27] << 8) + (h[28] | h[29] << 8), SEEK_CUR)) {
		return false;
	}
	if (z->method == 0) {
		return fread(out, 1, z->unpacked, f) == z->unpacked;
	}
	uint8_t* packed = malloc(z->packed ? z->packed : 1);
	bool ok = packed && fread(packed, 1, z->packed, f) == z->packed;
	if (ok) {
		z_stream s;
		memset(&s, 0, sizeof s);
		s.next_in = packed;
		s.avail_in = z->packed;
		s.next_out = out;
		s.avail_out = z->unpacked;
		ok = inflateInit2(&s, -MAX_WBITS) == Z_OK && inflate(&s, Z_FINISH) == Z_STREAM_END && s.total_out == z->unpacked;
		inflateEnd(&s);
	}
	free(packed);
	return ok;
}

static const struct ZipEntry* zipFind(const struct ZipEntry* list, int n, const char* name)
{
	for (int i = 0; i < n; i++) {
		if (!strcasecmp(list[i].name, name)) {
			return &list[i];
		}
	}
	return NULL;
}

// A member of a .zip; NULL when the archive or the member isn't there.
static uint8_t* readZipMember(const char* path, const char* member, size_t* size)
{
	static struct ZipEntry list[512];
	FILE* f = fopen(path, "rb");
	if (!f) {
		return NULL;
	}
	const int n = zipList(f, list, 512);
	const struct ZipEntry* z = n > 0 ? zipFind(list, n, member) : NULL;
	uint8_t* out = z ? malloc(z->unpacked ? z->unpacked : 1) : NULL;
	if (out && !zipExtract(f, z, out)) {
		free(out);
		out = NULL;
	}
	fclose(f);
	*size = out ? z->unpacked : 0;
	return out;
}

// The CD block's firmware, 64 KB: a file of its own in the system folder, or MAME's satcdb.zip.
static uint8_t* readCdBlockRom(void)
{
	static const char* const names[] = { "cdb105.bin", "cdb106.bin", "ygr022.bin", "cdb104.bin", NULL };
	static const char* const zips[] = { "satcdb.zip", "mame/bios/satcdb.zip", NULL };
	const char* dir = NULL;
	if (!environ_cb(RETRO_ENVIRONMENT_GET_SYSTEM_DIRECTORY, &dir) || !dir) {
		return NULL;
	}
	for (const char* const* n = names; *n; n++) {
		size_t size = 0;
		uint8_t* rom = readSystemFile(*n, &size);
		for (const char* const* z = zips; *z && !rom; z++) {
			char path[4096];
			snprintf(path, sizeof(path), "%s/%s", dir, *z);
			rom = readZipMember(path, *n, &size);
		}
		if (rom && size == 0x10000) {
			return rom;
		}
		free(rom);
	}
	return NULL;
}

// ---- ST-V games, as MAME's sets: a clone's zip has only its own files, and the rest come from its
// parent's zip in the same folder.

enum { STV_ZIPS = 2, STV_ZIP_ENTRIES = 64 };
static struct StvZip {
	char path[4096];
	struct ZipEntry list[STV_ZIP_ENTRIES];
	int n;
} stvZips[STV_ZIPS];
static int stvZipCount;
static char stvEepPath[4096];

static bool stvRead(void* ctx, const char* name, uint8_t* buffer, uint32_t size)
{
	(void) ctx;
	for (int i = 0; i < stvZipCount; i++) {
		const struct ZipEntry* z = zipFind(stvZips[i].list, stvZips[i].n, name);
		if (!z || z->unpacked != size) {
			continue;
		}
		FILE* f = fopen(stvZips[i].path, "rb");
		const bool ok = f && zipExtract(f, z, buffer);
		if (f) {
			fclose(f);
		}
		if (ok) {
			return true;
		}
	}
	log_cb(RETRO_LOG_ERROR, "arqSAT: the ST-V game's %s (%u bytes) isn't in its zip or its parent's\n", name, size);
	return false;
}

static bool stvZipAdd(const char* path)
{
	if (stvZipCount == STV_ZIPS) {
		return false;
	}
	struct StvZip* z = &stvZips[stvZipCount];
	FILE* f = fopen(path, "rb");
	z->n = f ? zipList(f, z->list, STV_ZIP_ENTRIES) : -1;
	if (f) {
		fclose(f);
	}
	if (z->n <= 0) {
		return false;
	}
	snprintf(z->path, sizeof z->path, "%s", path);
	stvZipCount++;
	return true;
}

// Whether the first zip's member starts with the bytes whose CRC the table gives, for the games
// whose files share names.
static bool stvHeadMatches(const struct ZipEntry* z, uint32_t crc)
{
	uint8_t* data = malloc(z->unpacked ? z->unpacked : 1);
	FILE* f = fopen(stvZips[0].path, "rb");
	const bool ok = data && f && zipExtract(f, z, data) && crc32(0, data, z->unpacked < 128 ? z->unpacked : 128) == crc;
	if (f) {
		fclose(f);
	}
	free(data);
	return ok;
}

// The game whose files the zip holds most of, or NULL when it holds none of any game's. A clone's
// parent zip beside it is noted for stvRead.
static const struct StvGame* stvIdentify(const char* path)
{
	stvZipCount = 0;
	if (!stvZipAdd(path)) {
		return NULL;
	}
	size_t count;
	const struct StvGame* games = stvGames(&count);
	const struct StvGame* best = NULL;
	int bestScore = 0;
	for (size_t g = 0; g < count; g++) {
		int score = 0;
		for (unsigned i = 0; i < 16 && games[g].rom_layout[i].size; i++) {
			const struct StvRom* r = &games[g].rom_layout[i];
			const struct ZipEntry* z = zipFind(stvZips[0].list, stvZips[0].n, r->fname);
			if (r->head_crc32 && (!z || !stvHeadMatches(z, r->head_crc32))) {
				score = 0;
				break;
			}
			score += z != NULL;
		}
		if (score > bestScore) {
			best = &games[g];
			bestScore = score;
		}
	}
	if (!best) {
		return NULL;
	}
	if (best->parent) {
		char parent[4096];
		const char* slash = strrchr(path, '/');
		snprintf(parent, sizeof parent, "%.*s%s.zip", slash ? (int) (slash - path + 1) : 0, path, best->parent);
		stvZipAdd(parent);
	}
	return best;
}

// The ST-V BIOS for the area: a file of its own in the system folder, or MAME's stvbios.zip.
static uint8_t* readStvBios(unsigned area, size_t* size)
{
	const char* name = area == SMPC_AREA_JP || area == SMPC_AREA_ASIA_NTSC ? "epr-20091.ic8" :
	                   area == SMPC_AREA_NA || area == SMPC_AREA_CSA_NTSC || area == SMPC_AREA_CSA_PAL ? "epr-17952a.ic8" : "epr-17954a.ic8";
	static const char* const zips[] = { "stvbios.zip", "mame/bios/stvbios.zip", NULL };
	const char* dir = NULL;
	if (!environ_cb(RETRO_ENVIRONMENT_GET_SYSTEM_DIRECTORY, &dir) || !dir) {
		return NULL;
	}
	uint8_t* bios = readSystemFile(name, size);
	for (const char* const* z = zips; *z && !bios; z++) {
		char path[4096];
		snprintf(path, sizeof(path), "%s/%s", dir, *z);
		bios = readZipMember(path, name, size);
	}
	if (bios && *size != 524288) {
		free(bios);
		bios = NULL;
	}
	if (!bios) {
		log_cb(RETRO_LOG_ERROR, "arqSAT: ST-V games need the BIOS %s, or MAME's stvbios.zip, in the system folder\n", name);
	}
	return bios;
}

// The cabinet's EEPROM: <saves>/<game>.eep.
static void stvEepromLoad(void)
{
	size_t n;
	uint8_t* data = stvEepPath[0] ? readFile(stvEepPath, &n) : NULL;
	if (data && n == 128) {
		stvEepromSet(data);
	}
	free(data);
}

static void stvEepromSave(void)
{
	uint8_t data[128];
	if (!stvGame || !stvEepPath[0]) {
		return;
	}
	stvEepromGet(data);
	FILE* f = fopen(stvEepPath, "wb");
	if (f) {
		fwrite(data, 1, sizeof data, f);
		fclose(f);
	}
}

// ---- A frame ahead (arq_sat_frame_ahead): the console's frames run on a thread of their own, and retro_run
// starts one and shows the one before. Between two retro_runs a frame may be running, so everything else that
// touches the machine waits for it first (aheadWait). After n retro_runs the machine has run n frames, as
// without it: only what is shown is a frame behind, and none of this is in the states.

struct Shown {
	uint32_t* pixels;  // what the frame is drawn into, and its lines' widths
	int32_t* lineWidths;
	uint32_t* out;     // for a picture that can't be shown from there (made when first needed)
	const uint32_t* picture;
	size_t pitch;
	int w, h, scale;
	bool interlaced;
	int16_t sound[2 * 4096];
	int soundFrames;
};

// The frames after a start or a loaded state shown at once: loads come every frame with rewind, run-ahead and
// netplay, and each would leave a frame that must not be shown.
enum { AHEAD_SETTLE = 30 };
static bool aheadAsked;
// The work RAM as the last whole frame left it, for a frontend that reads it between retro_runs (achievements).
static uint8_t (*aheadRam)[sizeof(WorkRAMH)];  // low, high
_Static_assert(sizeof(WorkRAML) == sizeof(WorkRAMH), "aheadRam");
static int aheadSettle;
static struct Shown shown[2];
static int aheadSlot;       // the one the thread's frame goes in
static bool aheadPending;   // the last frame run hasn't been shown
static bool aheadBusy, aheadQuit, aheadStarted;
static atomic_int aheadCopies;  // the halves of aheadRam still to be copied
static pthread_t aheadThread;
static pthread_mutex_t aheadLock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t aheadGo = PTHREAD_COND_INITIALIZER, aheadDone = PTHREAD_COND_INITIALIZER;

static bool aheadOn(void)
{
	return aheadAsked && hw.context_type == RETRO_HW_CONTEXT_NONE;
}

static void aheadWait(void)
{
	if (!aheadStarted) {
		return;
	}
	pthread_mutex_lock(&aheadLock);
	while (aheadBusy) {
		pthread_cond_wait(&aheadDone, &aheadLock);
	}
	pthread_mutex_unlock(&aheadLock);
}

// The on-screen keyboard over the GPU's lines. The picture shows through its keys but not through their edges
// and letters, so it's drawn over black and over white: the difference is how much each pixel lets through.
static void keyboardOver(int w, int h, GfxTexture* target)
{
	if (!overWhite) {
		overWhite = malloc((size_t) 704 * 576 * glScale * glScale * sizeof(uint32_t));
		if (!overWhite) {
			return;
		}
	}
	const size_t pixelCount = (size_t) w * h;
	memset(out, 0, pixelCount * sizeof(uint32_t));
	memset(overWhite, 0xFF, pixelCount * sizeof(uint32_t));
	oskDraw32(overWhite, w, w, h);
	const int edge = (int) oskDraw32(out, w, w, h);
	const int first = oskIsAtTop() ? 0 : edge, end = oskIsAtTop() ? edge : h;
	for (size_t i = (size_t) first * w; i < (size_t) end * w; i++) {
		const uint32_t through = (overWhite[i] >> 8 & 0xFF) - (out[i] >> 8 & 0xFF);
		out[i] = (out[i] & 0xFFFFFF) | (0xFF - through) << 24;
	}
	vdp1GlShowOver(out, w, h, first, end, target);
}

// The rows of the last field drawn, which an interlaced picture shows between the next one's: where they are,
// at any scale. (Set by the thread that runs the machine; read with it waiting.)
static struct {
	const uint32_t* pixels;  // NULL: the last picture wasn't interlaced
	const int32_t* lineWidths;
	int pitch, scale, field;
} lastField;

static void fieldDrawn(const struct SatFrame* f)
{
	lastField.pixels = f->interlaced ? f->pixels : NULL;
	lastField.lineWidths = f->lineWidths;
	lastField.pitch = f->pitch;
	lastField.scale = f->scale > 1 ? f->scale : 1;
	lastField.field = f->field;
}

// Those rows at 1x, after the machine in a save state. Without them the first interlaced picture after a load
// would have rows from before it.
enum { FIELD_ROWS = 288, FIELD_WIDTH = 704, FIELD_NONE = -1, FIELD_NOT_KEPT = -2 };
struct FieldState {
	char magic[8];
	int32_t field;  // 0 or 1, or FIELD_*
	int32_t widths[FIELD_ROWS];
	uint32_t rows[FIELD_ROWS][FIELD_WIDTH];
};
static const char fieldMagic[8] = "arqFLD1";

static void fieldSave(uint8_t* out, bool kept, bool blank)
{
	struct FieldState* const st = (struct FieldState*) out;
	int32_t head[1 + FIELD_ROWS] = { kept ? (lastField.pixels ? lastField.field : FIELD_NONE) : FIELD_NOT_KEPT };
	memcpy(st->magic, fieldMagic, sizeof(fieldMagic));
	if (blank || head[0] >= 0) {
		memset(out + offsetof(struct FieldState, rows), 0, sizeof(st->rows));
	}
	const int s = lastField.scale;
	for (int l = 0; head[0] >= 0 && l < FIELD_ROWS; l++) {
		const size_t row = (size_t) (l * 2 + lastField.field) * s;
		const int width = MIN(lastField.lineWidths[row] / s, FIELD_WIDTH);
		const uint32_t* const from = lastField.pixels + row * lastField.pitch;
		head[1 + l] = width;
		uint8_t* const to = out + offsetof(struct FieldState, rows) + (size_t) l * sizeof(st->rows[0]);
		if (s == 1) {
			memcpy(to, from, sizeof(st->rows[0]));
			continue;
		}
		uint32_t line[FIELD_WIDTH];
		for (int x = 0; x < FIELD_WIDTH; x++) {
			line[x] = from[x * s];
		}
		memcpy(to, line, sizeof(line));
	}
	memcpy(out + offsetof(struct FieldState, field), head, sizeof(head));
}

// Into a picture the next frame is drawn in or takes the other field's rows from. No field (< 0) in the state:
// the rows there are from before the load (with no width, the new field's are shown in their place).
static void fieldPut(const uint8_t* st, int field, const int32_t* widths, uint32_t* to, int32_t* toWidths, int scale)
{
	if (field < 0) {
		memset(toWidths, 0, (size_t) 576 * scale * sizeof(int32_t));
		return;
	}
	const size_t pitch = (size_t) 704 * scale;
	for (int l = 0; l < FIELD_ROWS; l++) {
		uint32_t line[FIELD_WIDTH];
		memcpy(line, st + offsetof(struct FieldState, rows) + (size_t) l * sizeof(line), sizeof(line));
		for (int r = 0; r < scale; r++) {
			const size_t row = (size_t) (l * 2 + field) * scale + r;
			toWidths[row] = widths[l] * scale;
			for (size_t x = 0; x < pitch; x++) {
				to[row * pitch + x] = line[x / scale];
			}
		}
	}
}

// The machine is somewhere else now: the frame not shown yet isn't to be.
static void aheadDrop(void)
{
	aheadWait();
	aheadPending = false;
	aheadSettle = AHEAD_SETTLE;
}

static void readAgain(void)
{
	input_poll_cb();
	controlsRead();
}

static void applyInputOptions(void)
{
	controlsCallbacks(environ_cb, input_poll_cb, input_state_cb);
	controlsApply();
	// (The frontend's input is only read on its own thread.)
	satMidFrameInput = optionOn("arq_sat_midframe_input", "On") && !aheadOn() ? readAgain : NULL;
}

static int optionNumber(const char* key, int otherwise)
{
	const char* v = option(key);
	return v ? atoi(v) : otherwise;
}

static void applyClock(void)
{
	satClock = MIN(MAX(optionNumber("arq_sat_cpu_clock", 100) / 25, 1), 16);
}

static void applyVideoOptions(void)
{
	const int first = optionNumber(pal ? "arq_sat_first_line_pal" : "arq_sat_first_line", 0);
	const int last = optionNumber(pal ? "arq_sat_last_line_pal" : "arq_sat_last_line", pal ? 287 : 239);
	shownLines = MAX(first, last) - first + 1;
	VDP2REND_SetVideoParams(true, first, MAX(first, last), !optionOn("arq_sat_h_overscan", "Crop"), optionOn("arq_sat_h_blend", "On"));
	VDP2REND_SetFrameDelay(optionOn("arq_sat_video_delay", "1 Frame") && !aheadOn());
	VDP2REND_SetRotationScale(optionNumber("arq_sat_rbg_resolution", 2));
	VDP1_SetMeshBlend(optionOn("arq_sat_mesh", "On"));
	VDP1_SetWireframe(optionOn("arq_sat_wireframe", "On"));
	vdp1GlSetFineShading(optionOn("arq_sat_fine_shading", "On"));
	vdp1GlSetTessellation(optionOn("arq_sat_tessellation", "Off") ? 0 : optionOn("arq_sat_tessellation", "High") ? 2 : 1);
	deinterlace = optionOn("arq_sat_deinterlace", "Bob") ? 1 : optionOn("arq_sat_deinterlace", "Blend") ? 2 : 0;
	const unsigned turned = (unsigned) optionNumber("arq_sat_rotate", 0) / 90 & 3;
	if (turned != rotation) {
		rotation = turned;
		environ_cb(RETRO_ENVIRONMENT_SET_ROTATION, &rotation);
		lastW = lastH = 0;
	}
}

// <saves>/name, or "" without a saves folder.
static void savesPath(char* path, size_t room, const char* name)
{
	const char* dir = NULL;
	if (!environ_cb(RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY, &dir) || !dir || snprintf(path, room, "%s/%s", dir, name) >= (int) room) {
		path[0] = 0;
	}
}

// The cartridge's backup memory to and from <saves>/<game>.bcr (<game>.1mb.bcr and so on for the larger
// ones), or arqSAT.bcr when it's shared.
static void cartBackupPath(void)
{
	static const char* const sizes[] = { "", ".1mb", ".2mb", ".4mb" };
	const int type = CART_Type();
	const char* size = type >= CART_BACKUP_MEM && type <= CART_BACKUP_MEM_4M ? sizes[type - CART_BACKUP_MEM] : "";
	char name[1024];
	const char* base = strrchr(gamePath, '/');
	const bool shared = optionOn("arq_sat_shared_cart", "On") || !gamePath[0];
	snprintf(name, sizeof(name), "%s", shared ? "arqSAT" : base ? base + 1 : gamePath);
	char* dot = strrchr(name, '.');
	if (dot && !shared) {
		*dot = 0;
	}
	strncat(name, size, sizeof(name) - strlen(name) - 1);
	strncat(name, ".bcr", sizeof(name) - strlen(name) - 1);
	savesPath(cartPath, sizeof(cartPath), name);
}

static bool backupFormat(uint8_t* mem, size_t size, const char* name);

static void cartBackupLoad(void)
{
	size_t size, n;
	uint8_t* mem = CART_BackupMemory(&size);
	if (!mem || !cartPath[0]) {
		return;
	}
	uint8_t* data = readFile(cartPath, &n);
	if (data && n == size) {
		memcpy(mem, data, size);
		const char* slash = strrchr(cartPath, '/');
		backupFormat(mem, size, slash ? slash + 1 : cartPath);
	}
	free(data);
	CART_GetClearNVDirty();
}

static void cartBackupSave(void)
{
	size_t size;
	uint8_t* mem = CART_BackupMemory(&size);
	if (!mem || !cartPath[0]) {
		return;
	}
	FILE* f = fopen(cartPath, "wb");
	if (f) {
		fwrite(mem, 1, size, f);
		fclose(f);
	}
}

// The console's own backup memory, shared: <saves>/arqSAT.bkr.
static void systemBackupLoad(void)
{
	char path[4096];
	size_t n;
	savesPath(path, sizeof(path), "arqSAT.bkr");
	uint8_t* data = path[0] ? readFile(path, &n) : NULL;
	if (data && n == sizeof(BackupRAM)) {
		memcpy(BackupRAM, data, n);
		backupFormat(BackupRAM, n, "arqSAT.bkr");
	}
	free(data);
}

static void systemBackupSave(void)
{
	char path[4096];
	savesPath(path, sizeof(path), "arqSAT.bkr");
	FILE* f = path[0] ? fopen(path, "wb") : NULL;
	if (f) {
		fwrite(BackupRAM, 1, sizeof(BackupRAM), f);
		fclose(f);
	}
}

// <saves>/arqSAT/folder (made), or "".
static void savesFolder(char* path, size_t room, const char* folder)
{
	char name[256];
	savesPath(path, room, "arqSAT");
	if (path[0]) {
		mkdir(path, 0755);
		snprintf(name, sizeof(name), "arqSAT/%s", folder);
		savesPath(path, room, name);
		mkdir(path, 0755);
	}
}

// Backup memory a game can't use (not formatted) is formatted as a new console's; anything it held is kept
// first as <saves>/arqSAT/Unformatted/name.
static bool backupFormat(uint8_t* mem, size_t size, const char* name)
{
	if (bupFormatted(mem, size)) {
		return false;
	}
	if (!bupBlank(mem, size)) {
		char path[4200];
		savesFolder(path, sizeof(path), "Unformatted");
		if (path[0]) {
			strncat(path, "/", sizeof(path) - strlen(path) - 1);
			strncat(path, name, sizeof(path) - strlen(path) - 1);
			FILE* f = fopen(path, "wb");
			if (f) {
				fwrite(mem, 1, size, f);
				fclose(f);
			}
		}
		log_cb(RETRO_LOG_WARN, "arqSAT: %s wasn't formatted; formatted it, its old contents in the saves folder's arqSAT/Unformatted\n", name);
	}
	bupFormat(mem, size);
	return true;
}

// Each save to <saves>/arqSAT/Export/<memory>/<save's name>.BUP, where it differs from what's there.
static void exportOne(const struct BupFile* f, void* folder)
{
	char name[16], path[4200];
	size_t i = 0;
	for (; i < 11 && f->name[i]; i++) {
		const char c = f->name[i];
		name[i] = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' ? c : '_';
	}
	name[i] = 0;
	snprintf(path, sizeof(path), "%s/%s.BUP", (const char*) folder, i ? name : "_");
	uint8_t* file = NULL;
	const size_t n = bupToFile(f, &file);
	size_t had;
	uint8_t* old = readFile(path, &had);
	if (n && (!old || had != n || memcmp(old, file, n))) {
		FILE* out = fopen(path, "wb");
		if (out) {
			fwrite(file, 1, n, out);
			fclose(out);
		}
	}
	free(old);
	free(file);
}

static void exportSaves(void)
{
	char path[4096];
	savesFolder(path, sizeof(path), "Export");
	if (!path[0]) {
		return;
	}
	char folder[4200];
	snprintf(folder, sizeof(folder), "%s/System", path);
	mkdir(folder, 0755);
	bupList(BackupRAM, sizeof(BackupRAM), exportOne, folder);
	size_t size;
	uint8_t* cart = CART_BackupMemory(&size);
	if (cart) {
		snprintf(folder, sizeof(folder), "%s/Cartridge", path);
		mkdir(folder, 0755);
		bupList(cart, size, exportOne, folder);
	}
}

// The saves in <saves>/arqSAT/Import whose names aren't in backup memory, added to it.
static void importSaves(void)
{
	char path[4096];
	savesFolder(path, sizeof(path), "Import");
	DIR* dir = path[0] ? opendir(path) : NULL;
	if (!dir) {
		return;
	}
	size_t cartSize;
	uint8_t* cart = CART_BackupMemory(&cartSize);
	int added = 0, full = 0;
	for (struct dirent* e; (e = readdir(dir));) {
		char file[4400];
		size_t n;
		struct BupFile f;
		snprintf(file, sizeof(file), "%s/%s", path, e->d_name);
		uint8_t* data = e->d_name[0] != '.' ? readFile(file, &n) : NULL;
		if (data && bupFromFile(data, n, &f) && f.name[0] && !bupHas(BackupRAM, sizeof(BackupRAM), f.name) &&
		    !(cart && bupHas(cart, cartSize, f.name))) {
			if (bupAdd(BackupRAM, sizeof(BackupRAM), &f)) {
				BackupRAM_Dirty = true;
				added++;
			} else if (cart && bupAdd(cart, cartSize, &f)) {
				added++;
			} else {
				full++;
			}
		}
		free(data);
	}
	closedir(dir);
	if (added || full) {
		char text[128];
		snprintf(text, sizeof(text), full ? "Imported %d saves (%d didn't fit)" : "Imported %d saves", added, full);
		struct retro_message message = { text, 300 };
		environ_cb(RETRO_ENVIRONMENT_SET_MESSAGE, &message);
		cartBackupSave();
		if (sharedSystem) {
			systemBackupSave();
		}
	}
}

// What changed in backup memory, written out.
static void savesWritten(void)
{
	cartBackupSave();
	stvEepromSave();
	if (sharedSystem) {
		systemBackupSave();
	}
	if (optionOn("arq_sat_export_saves", "On")) {
		exportSaves();
	}
}

// ---- The GPU renderer: Arqulators' gfx on the frontend's OpenGL context or Vulkan device, the VDP1 drawn
// there (vdp1_gl.c), and the picture drawn straight into the frontend's

static const struct retro_hw_render_interface_vulkan* vulkan;
static GfxDevice* gpu;
// Compiled programs (GL program binaries, Vulkan pipelines) are kept in system/arqSAT/cache, so a game started
// again doesn't compile them again.
static char cacheDir[4096];

static void gfxSaid(void* user, const char* message)
{
	(void) user;
	struct retro_log_callback log;
	if (environ_cb(RETRO_ENVIRONMENT_GET_LOG_INTERFACE, &log) && log.log) {
		log.log(RETRO_LOG_WARN, "arqSAT: gfx: %s\n", message);
	}
}

static void* glProc(const char* name)
{
	return (void*) hw.get_proc_address(name);
}

static void gpuStop(void)
{
	vdp1GlShutdown();
	if (gpu) {
		gfxDestroy(gpu);
	}
	gpu = NULL;
}

// The renderer on the device the frontend's context gave, or why there's none.
static void gpuStart(GfxDevice* device, const char* error)
{
	gpu = device;
	char why[256] = "";
	if (!device || !vdp1GlInit(device, glScale, why, sizeof(why))) {
		struct retro_log_callback log;
		if (environ_cb(RETRO_ENVIRONMENT_GET_LOG_INTERFACE, &log) && log.log) {
			log.log(RETRO_LOG_ERROR, "arqSAT: GPU renderer: %s; the software renderer's picture is shown\n", device ? why : error);
		}
		return;
	}
	VDP1_GpuSync(0);
}

static void glReset(void)
{
	char error[256] = "";
	gpuStop();
	struct GfxGlOptions const options = { .getProcAddress = glProc, .log = gfxSaid, .cacheDirectory = cacheDir[0] ? cacheDir : NULL };
	gpuStart(gfxGlCreate(&options, error, sizeof(error)), error);
}

static void vulkanReset(void)
{
	char error[256] = "the frontend's Vulkan interface is missing or of another version";
	gpuStop();
	vulkan = NULL;
	if (!environ_cb(RETRO_ENVIRONMENT_GET_HW_RENDER_INTERFACE, (void*) &vulkan) || !vulkan ||
	    vulkan->interface_type != RETRO_HW_RENDER_INTERFACE_VULKAN || vulkan->interface_version != RETRO_HW_RENDER_INTERFACE_VULKAN_VERSION) {
		vulkan = NULL;
		gpuStart(NULL, error);
		return;
	}
	struct GfxVkOptions const options = { .log = gfxSaid, .cacheDirectory = cacheDir[0] ? cacheDir : NULL };
	gpuStart(gfxVkCreateLibretro(vulkan, &options, error, sizeof(error)), error);
}

static void contextDestroy(void)
{
	gpuStop();
	vulkan = NULL;
}

// The app's cache folder for compiled programs, or system/arqSAT/cache under other frontends.
static void cacheFolder(void)
{
	const char* const folder = arqCacheDirectory(environ_cb, "arqSAT");
	snprintf(cacheDir, sizeof(cacheDir), "%s", folder ? folder : "");
}

// A context like the frontend's: GLES 3.0, or a 3.3 core profile (both run gfx's GLSL).
static bool askContext(void)
{
	cacheFolder();
	unsigned preferred = RETRO_HW_CONTEXT_NONE;
	environ_cb(RETRO_ENVIRONMENT_GET_PREFERRED_HW_RENDER, &preferred);
	const bool core = preferred == RETRO_HW_CONTEXT_OPENGL_CORE || preferred == RETRO_HW_CONTEXT_OPENGL;
	hw = (struct retro_hw_render_callback) { 0 };
	hw.context_type = core ? RETRO_HW_CONTEXT_OPENGL_CORE : RETRO_HW_CONTEXT_OPENGLES3;
	hw.version_major = 3;
	hw.version_minor = core ? 3 : 0;
	hw.context_reset = glReset;
	hw.context_destroy = contextDestroy;
	hw.bottom_left_origin = true;
	if (environ_cb(RETRO_ENVIRONMENT_SET_HW_RENDER, &hw)) {
		return true;
	}
	hw.context_type = core ? RETRO_HW_CONTEXT_OPENGLES3 : RETRO_HW_CONTEXT_OPENGL_CORE;
	hw.version_minor = core ? 0 : 3;
	if (environ_cb(RETRO_ENVIRONMENT_SET_HW_RENDER, &hw)) {
		return true;
	}
	hw.context_type = RETRO_HW_CONTEXT_NONE;
	return false;
}

// The frontend's Vulkan device. Where the frontend lets the core have a say in making it, gfx asks for what it
// draws better with.
static bool askVulkan(void)
{
	cacheFolder();
	hw = (struct retro_hw_render_callback) { 0 };
	hw.context_type = RETRO_HW_CONTEXT_VULKAN;
	hw.version_major = VK_API_VERSION_1_0;
	hw.context_reset = vulkanReset;
	hw.context_destroy = contextDestroy;
	if (!environ_cb(RETRO_ENVIRONMENT_SET_HW_RENDER, &hw)) {
		hw.context_type = RETRO_HW_CONTEXT_NONE;
		return false;
	}
	struct retro_hw_render_context_negotiation_interface support = { RETRO_HW_RENDER_CONTEXT_NEGOTIATION_INTERFACE_VULKAN, 0 };
	if (environ_cb(RETRO_ENVIRONMENT_GET_HW_RENDER_CONTEXT_NEGOTIATION_INTERFACE_SUPPORT, &support) && support.interface_version >= 2) {
		static const VkApplicationInfo app = { VK_STRUCTURE_TYPE_APPLICATION_INFO, NULL, "arqSAT", 1, "arqSAT", 1, VK_API_VERSION_1_1 };
		environ_cb(RETRO_ENVIRONMENT_SET_HW_RENDER_CONTEXT_NEGOTIATION_INTERFACE, (void*) gfxVkNegotiation(&app));
	}
	return true;
}

// The frontend's picture for this frame, w x h: with GL its frame buffer, drawn bottom row first as GL shows it;
// with Vulkan the image set_image hands over (pictureGiven).
static GfxTexture* pictureTarget(int w, int h)
{
	if (!gpu) {
		return NULL;
	}
	if (hw.context_type == RETRO_HW_CONTEXT_VULKAN) {
		return gfxVkPicture(gpu, w, h, GFX_FORMAT_RGBA8);
	}
	return gfxGlScreen(gpu, (unsigned) hw.get_current_framebuffer(), w, h);
}

static void pictureGiven(GfxTexture* picture)
{
	if (hw.context_type == RETRO_HW_CONTEXT_VULKAN) {
		gfxVkShow(gpu, picture);
	} else {
		gfxGlPresent(gpu);
	}
}

static bool skipIntro;  // Fast Boot with a BIOS file

bool retro_load_game(const struct retro_game_info* info)
{
	const bool noDisc = !info || !info->path || !info->path[0];
	enum retro_pixel_format format = RETRO_PIXEL_FORMAT_XRGB8888;
	if (!environ_cb(RETRO_ENVIRONMENT_SET_PIXEL_FORMAT, &format)) {
		return false;
	}
	snprintf(gamePath, sizeof(gamePath), "%s", noDisc ? "" : info->path);
	snprintf(imagePath, sizeof(imagePath), "%s", gamePath);
	stvUnload();
	stvEepPath[0] = 0;
	discs = listed = discIndex = 0;
	const struct StvGame* stv = !noDisc && hasExtension(info->path, ".zip") ? stvIdentify(info->path) : NULL;
	if (stv) {
		log_cb(RETRO_LOG_INFO, "arqSAT: ST-V game %s\n", stv->name);
		if (!stvLoad(stv, stvRead, NULL)) {
			return false;
		}
		memset(&game, 0, sizeof game);
		disc = NULL;
		discs = listed = 1;
	} else if (noDisc) {
		memset(&game, 0, sizeof game);
		disc = NULL;
	} else {
	if (archiveIs(info->path)) {
		const char* where = option("arq_sat_archives");
		enum ArchiveMode mode = !where || !strcmp(where, "In Place") ? ARCHIVE_IN_PLACE : !strcmp(where, "RAM, compressed") ? ARCHIVE_RAM_COMPRESSED :
		                        !strcmp(where, "Storage") ? ARCHIVE_STORAGE : ARCHIVE_RAM;
		const char* folder = NULL;
		if (mode == ARCHIVE_STORAGE && (!environ_cb(RETRO_ENVIRONMENT_GET_SAVE_DIRECTORY, &folder) || !folder)) {
			folder = NULL;
		}
		char text[512];
		archive = archiveOpen(info->path, mode, folder, text, sizeof(text));
		if (archive) {
			snprintf(imagePath, sizeof(imagePath), "%s", archiveImage(archive));
			archiveDescribe(archive, text, sizeof(text));
		}
		struct retro_message message = { text, 600 };
		environ_cb(RETRO_ENVIRONMENT_SET_MESSAGE, &message);
		log_cb(archive ? RETRO_LOG_INFO : RETRO_LOG_ERROR, "arqSAT: %s\n", text);
		if (!archive) {
			return false;
		}
	}
	discs = listed = hasExtension(imagePath, ".m3u") ? discCount(imagePath) : 1;
	disc = discOpenIndex(imagePath, 0);
	if (!disc) {
		log_cb(RETRO_LOG_ERROR, "arqSAT: can't read %s\n", info->path);
		archiveClose(archive);
		archive = NULL;
		return false;
	}
	satIdentify(disc, &game);
	log_cb(RETRO_LOG_INFO, "arqSAT: product %s, areas %s\n", game.sgid, game.sgarea);
	}

	unsigned area = stv ? stv->area : game.saturn ? game.area : SMPC_AREA_NA;
	const char* region = option("arq_sat_region");
	if (region && !strcmp(region, "Japan")) {
		area = SMPC_AREA_JP;
	} else if (region && !strcmp(region, "North America")) {
		area = SMPC_AREA_NA;
	} else if (region && !strcmp(region, "Europe")) {
		area = SMPC_AREA_EU_PAL;
	}
	pal = (area & SMPC_AREA__PAL_MASK) != 0;

	// Japan and Asia: the Japanese BIOS; elsewhere the North American/European one.
	const bool jpBios = area == SMPC_AREA_JP || area == SMPC_AREA_ASIA_NTSC || area == SMPC_AREA_ASIA_PAL || area == SMPC_AREA_KR;
	static const char* const jpNames[] = { "sega_101.bin", "sega_100.bin", "sega1003.bin", NULL };
	static const char* const usNames[] = { "mpr-17933.bin", "sega_100a.bin", NULL };
	size_t biosSize = 0;
	uint8_t* bios = NULL;
	const bool open = optionOn("arq_sat_bios", "Open BIOS") && !stv;
	if (stv && !(bios = readStvBios(area, &biosSize))) {
		stvUnload();
		return false;
	}
	for (const char* const* n = jpBios ? jpNames : usNames; *n && !bios && !open; n++) {
		bios = readSystemFile(*n, &biosSize);
		if (bios && biosSize != 524288) {
			free(bios);
			bios = NULL;
		}
	}
	// (A BIOS file ends its intro itself, and starts the game, when X, Y, Z, L or R is pressed; at the others it opens its menu.)
	skipIntro = bios && !stv && game.saturn && optionOn("arq_sat_fast_boot", "On");
	if (!bios) {
		// arqSAT's own (bios/), its intro left out for Fast Boot.
		if (!open) {
			log_cb(RETRO_LOG_INFO, "arqSAT: no BIOS in the system folder (%s); using the open BIOS\n", jpBios ? "sega_101.bin" : "mpr-17933.bin");
		}
		biosSize = 524288;
		bios = malloc(biosSize);
		if (!bios) {
			return false;
		}
		satOpenBios(bios);
		if (optionOn("arq_sat_fast_boot", "On")) {
			bios[OPEN_BIOS_FLAGS] |= 1;
		}
	}

	int cart = game.cartKnown ? game.cartType : CART_BACKUP_MEM;
	const char* c = option("arq_sat_cart");
	if (c && !strcmp(c, "None")) {
		cart = CART_NONE;
	} else if (c && !strcmp(c, "Backup Memory")) {
		cart = CART_BACKUP_MEM;
	} else if (c && !strcmp(c, "1 MB RAM")) {
		cart = CART_EXTRAM_1M;
	} else if (c && !strcmp(c, "4 MB RAM")) {
		cart = CART_EXTRAM_4M;
	} else if (c && !strcmp(c, "16 MB RAM")) {
		cart = CART_CS1RAM_16M;
	}
	if (cart == CART_BACKUP_MEM) {
		const int mb = optionNumber("arq_sat_backup_size", 512);
		cart += mb == 4 ? 3 : mb == 2 ? 2 : mb == 1 ? 1 : 0;
	}
	size_t romSize = 0;
	uint8_t* rom = NULL;
	if (cart == CART_ROM_18811 || cart == CART_ROM_19367) {
		const char* name = cart == CART_ROM_18811 ? "mpr-18811-mx.ic1" : "mpr-19367-mx.ic1";
		rom = readSystemFile(name, &romSize);
		if (!rom) {
			log_cb(RETRO_LOG_ERROR, "arqSAT: this disc needs its ROM cartridge, %s, in the system folder\n", name);
			free(bios);
			return false;
		}
	}
	satMode = option("arq_sat_mode") ? satModeNamed(option("arq_sat_mode")) : SAT_MODE_FAST;
	CDBLLE_Active = false;
	if (optionOn("arq_sat_cd_block", "Low-level")) {
		uint8_t* cdbRom = readCdBlockRom();
		if (cdbRom) {
			CDBLLE_Start(cdbRom);
			free(cdbRom);
		} else {
			log_cb(RETRO_LOG_WARN, "arqSAT: the low-level CD block needs cdb105.bin, cdb106.bin or ygr022.bin, or "
			       "satcdb.zip, in the system folder; using the high-level one\n");
		}
	}
	const bool ok = satInit(bios, biosSize, area, cart, rom, romSize, game.hacks);
	free(bios);
	free(rom);
	if (!ok) {
		return false;
	}
	if (skipIntro) {
		satAwaitDisc();
	}
	static const char* const languages[] = { "English", "German", "French", "Spanish", "Italian", "Japanese" };
	uint8_t lang = 0;
	const char* l = option("arq_sat_language");
	for (uint8_t i = 0; l && i < 6; i++) {
		if (!strcmp(l, languages[i])) {
			lang = i;
		}
	}
	time_t now = time(NULL);
	struct tm ht;
	localtime_r(&now, &ht);
	SMPC_SetRTC(&ht, lang);
	applyInputOptions();
	trayOpen = false;
	CDB_SetDisc(false, disc);
	cartBackupPath();
	cartBackupLoad();
	if (stv) {
		char name[1024];
		const char* base = strrchr(gamePath, '/');
		snprintf(name, sizeof(name), "%s", base ? base + 1 : gamePath);
		char* dot = strrchr(name, '.');
		if (dot) {
			*dot = 0;
		}
		strncat(name, ".eep", sizeof(name) - strlen(name) - 1);
		savesPath(stvEepPath, sizeof(stvEepPath), name);
		stvEepromLoad();
	}
	// (With no disc the frontend keeps no save file, so the shared one is used.)
	sharedSystem = optionOn("arq_sat_shared_system", "On") || !gamePath[0];
	if (sharedSystem) {
		systemBackupLoad();
	}
	BackupRAM_Dirty = false;
	backupPending = true;
	applyClock();
	applyVideoOptions();
	// The picture's buffers, for the OpenGL renderer's resolution when the frontend gives a context.
	glScale = 1;
	hw.context_type = RETRO_HW_CONTEXT_NONE;
	if (optionOn("arq_sat_renderer", "OpenGL") || optionOn("arq_sat_renderer", "Vulkan")) {
		const char* r = option("arq_sat_resolution");
		glScale = r ? atoi(r) : 2;
		glScale = glScale < 1 ? 1 : glScale > 8 ? 8 : glScale;
		const bool got = optionOn("arq_sat_renderer", "Vulkan") && askVulkan();
		if (!got && !(optionOn("arq_sat_renderer", "OpenGL") && askContext())) {
			glScale = 1;
		}
	} else {
		const char* r = option("arq_sat_soft_resolution");
		glScale = r ? atoi(r) : 1;
		glScale = glScale < 1 ? 1 : glScale > 4 ? 4 : glScale;
		cpuScaled = glScale > 1 && vdp1GlInitCpu(glScale);
		glScale = cpuScaled ? glScale : 1;
	}
	// The VDP2's mixing: on the GPU from 3x up, where mixing that many pixels on the CPU costs more than
	// the GPU's pass does, and at 2x for fine shading (ARQ_SAT_GPUMIX=1 or 0 says which, for testing).
	{
		const char* const mix = getenv("ARQ_SAT_GPUMIX");
		const bool gpu = glScale >= 3 || (glScale == 2 && optionOn("arq_sat_fine_shading", "On"));
		VDP2REND_SetCompose(hw.context_type != RETRO_HW_CONTEXT_NONE && (mix ? atoi(mix) != 0 : gpu));
	}
	aheadAsked = optionOn("arq_sat_frame_ahead", "On");
	// (Again, now that it and the renderer are known.)
	applyVideoOptions();
	applyInputOptions();
	aheadDrop();
	lastField.pixels = NULL;
	free(pixels);
	free(out);
	free(overWhite);
	overWhite = NULL;
	for (int i = 0; i < 2; i++) {
		free(shown[i].pixels);
		free(shown[i].lineWidths);
		free(shown[i].out);
		shown[i].pixels = NULL;
		shown[i].lineWidths = NULL;
		shown[i].out = NULL;
	}
	free(lineWidths);
	pixels = calloc((size_t) 704 * 576 * glScale * glScale, sizeof(uint32_t));
	out = calloc((size_t) 704 * 576 * glScale * glScale, sizeof(uint32_t));
	lineWidths = calloc((size_t) 576 * glScale, sizeof(int32_t));
	lastW = lastH = 0;
	if (cpuScaled) {
		VDP1_GpuSync(0);
	}
	free(aheadRam);
	aheadRam = aheadOn() ? calloc(2, sizeof(*aheadRam)) : NULL;
	static struct retro_memory_descriptor workRam[] = {
		{ RETRO_MEMDESC_SYSTEM_RAM, WorkRAML, 0, 0x00200000, 0, 0, sizeof(WorkRAML), "Work RAM Low" },
		{ RETRO_MEMDESC_SYSTEM_RAM, WorkRAMH, 0, 0x06000000, 0, 0, sizeof(WorkRAMH), "Work RAM High" },
	};
	workRam[0].ptr = aheadRam ? (void*) aheadRam[0] : (void*) WorkRAML;
	workRam[1].ptr = aheadRam ? (void*) aheadRam[1] : (void*) WorkRAMH;
	struct retro_memory_map map = { workRam, 2 };
	environ_cb(RETRO_ENVIRONMENT_SET_MEMORY_MAPS, &map);
	bool achievements = true;
	environ_cb(RETRO_ENVIRONMENT_SET_SUPPORT_ACHIEVEMENTS, &achievements);
	loaded = true;
	wideOn = optionOn("arq_sat_widescreen", "On");
	cheatsApplied();
	return true;
}

bool retro_load_game_special(unsigned type, const struct retro_game_info* info, size_t num)
{
	(void) type, (void) info, (void) num;
	return false;
}

void retro_unload_game(void)
{
	if (!loaded) {
		return;
	}
	aheadStop();
	savesWritten();
	satMidFrameInput = NULL;
	if (rotation) {
		rotation = 0;
		environ_cb(RETRO_ENVIRONMENT_SET_ROTATION, &rotation);
	}
	SOUND_Close();
	VDP1_Close();
	VDP2REND_Close();
	if (cpuScaled) {
		vdp1GlShutdown();
		cpuScaled = false;
	}
	wideOn = false;
	cheatsApplied();
	discClose(disc);
	disc = NULL;
	archiveClose(archive);
	archive = NULL;
	stvUnload();
	oskUse(NULL, 0);
	loaded = false;
}

unsigned retro_get_region(void)
{
	return pal ? RETRO_REGION_PAL : RETRO_REGION_NTSC;
}

// A row of the frame at width (stretched from its own), or black where it has none (false).
static bool pictureRow(const struct SatFrame* f, int row, uint32_t* dst, int width)
{
	const uint32_t* src = f->pixels + row * f->pitch + f->x;
	const int lw = f->lineWidths[row];
	if (lw == width) {
		memcpy(dst, src, width * sizeof(uint32_t));
	} else if (lw > 4) {
		for (int x = 0; x < width; x++) {
			dst[x] = src[x * lw / width];
		}
	} else {
		memset(dst, 0, width * sizeof(uint32_t));
		return false;
	}
	return true;
}

// The lines of the displayed rectangle at one width (the widest; narrower ones stretched).
// (copy false: only its size.)
static void picture(const struct SatFrame* f, uint32_t* out, int* w, int* h, bool copy)
{
	int width = 0;
	for (int y = f->y; y < f->y + f->h; y++) {
		width = MAX(width, f->lineWidths[y]);
	}
	if (width <= 4) {
		width = 330;
	}
	*w = width;
	*h = f->h;
	if (!copy) {
		return;
	}
	static uint32_t other[704 * 8];
	const int s = f->scale > 1 ? f->scale : 1;
	for (int y = 0; y < f->h; y++) {
		uint32_t* dst = out + y * width;
		int row = f->y + y;
		if (!f->interlaced) {
			pictureRow(f, row, dst, width);
			continue;
		}
		// The line's two fields' rows: the current field's first.
		const int line = row / s, r = row % s;
		const int mine = ((line & ~1) | f->field) * s + r, theirs = ((line & ~1) | !f->field) * s + r;
		if (deinterlace == 1) {
			row = mine;
		}
		const bool drawn = pictureRow(f, row, dst, width);
		if (!drawn && deinterlace != 1) {
			pictureRow(f, row == mine ? theirs : mine, dst, width);
		} else if (drawn && deinterlace == 2 && width <= 704 * 8 && pictureRow(f, row == mine ? theirs : mine, other, width)) {
			for (int x = 0; x < width; x++) {
				dst[x] = ((dst[x] + other[x]) - ((dst[x] ^ other[x]) & 0x01010101)) >> 1;
			}
		}
	}
}

// The displayed rectangle where it stands in the frame, if every row of it is shown as it is there at
// width: the frontend can read it from there. NULL: a picture has to be made of it.
static const uint32_t* pictureAsIs(const struct SatFrame* f, int width)
{
	if (f->interlaced && deinterlace) {
		return NULL;
	}
	for (int y = f->y; y < f->y + f->h; y++) {
		if (f->lineWidths[y] != width) {
			return NULL;
		}
	}
	return f->pixels + (size_t) f->y * f->pitch + f->x;
}

// The console's backup memory once the frontend has filled it from the game's save file: a blank one
// formatted as a new console's, then the saves to import added.
static void backupReady(void)
{
	if (!sharedSystem) {
		char name[1024];
		const char* base = strrchr(gamePath, '/');
		snprintf(name, sizeof(name), "%s", base ? base + 1 : gamePath);
		char* dot = strrchr(name, '.');
		if (dot) {
			*dot = 0;
		}
		strncat(name, ".srm", sizeof(name) - strlen(name) - 1);
		if (backupFormat(BackupRAM, sizeof(BackupRAM), name)) {
			BackupRAM_Dirty = true;
		}
	}
	if (optionOn("arq_sat_import_saves", "On")) {
		importSaves();
	}
}

static void geometryShown(int w, int h, int scale, bool interlaced)
{
	if (w != lastW || h != lastH) {
		struct retro_game_geometry g = { w, h, 704 * glScale, 576 * glScale, aspect((interlaced ? h / 2 : h) / scale) };
		environ_cb(RETRO_ENVIRONMENT_SET_GEOMETRY, &g);
		lastW = w;
		lastH = h;
	}
}

// Backup memory written out a few seconds after it last changed.
static void savesWatched(void)
{
	const bool systemChanged = BackupRAM_Dirty;
	BackupRAM_Dirty = false;
	if (CART_GetClearNVDirty() || systemChanged) {
		cartFlushCountdown = 180;
	} else if (cartFlushCountdown && !--cartFlushCountdown) {
		savesWritten();
	}
}

// Each half of the work RAM's copy by one of the two threads; both done before either goes on.
static void aheadCopy(const int half)
{
	if (!aheadRam) {
		return;
	}
	memcpy(aheadRam[half], half ? WorkRAMH : WorkRAML, sizeof(WorkRAML));
	atomic_fetch_sub_explicit(&aheadCopies, 1, memory_order_acq_rel);
	while (atomic_load_explicit(&aheadCopies, memory_order_acquire) > 0) {
		sched_yield();
	}
}

// The other field's rows from the frame before (s has only the ones just drawn).
static void aheadWeave(const struct SatFrame* f, const struct Shown* before)
{
	const int s = f->scale > 1 ? f->scale : 1;
	for (int row = f->y; row < f->y + f->h; row++) {
		if (((row / s) & 1) == f->field) {
			continue;
		}
		// (The first line has no other field's row (its width is 0): this field's is shown there.)
		const bool first = row < s && !f->lineWidths[row];
		const uint32_t* const from = first ? f->pixels + (size_t) (row + s) * f->pitch : before->pixels + (size_t) row * f->pitch;
		const int lw = f->lineWidths[row] = first ? f->lineWidths[row + s] : before->lineWidths[row];
		const int n = MIN(f->x + lw, f->pitch);
		if (n > 0) {
			memcpy(f->pixels + (size_t) row * f->pitch, from, n * sizeof(uint32_t));
		}
	}
}

static void aheadFrame(struct Shown* s)
{
	const int scale = vdp1GlOn() ? vdp1GlScale() : 1;
	struct SatFrame f = { s->pixels, 704 * scale, s->lineWidths, 0, 0, 0, 0, s->sound, 4096, 0, false, false, scale };
	satEmulateFrame(&f);
	if (f.interlaced && deinterlace != 1) {
		aheadWeave(&f, s == shown ? &shown[1] : &shown[0]);
	}
	fieldDrawn(&f);
	picture(&f, NULL, &s->w, &s->h, false);
	s->picture = pictureAsIs(&f, s->w);
	s->pitch = f.pitch * sizeof(uint32_t);
	if (!s->picture) {
		if (!s->out) {
			s->out = malloc((size_t) 704 * 576 * glScale * glScale * sizeof(uint32_t));
		}
		if (s->out) {
			picture(&f, s->out, &s->w, &s->h, true);
		}
		s->picture = s->out;
		s->pitch = s->w * sizeof(uint32_t);
	}
	s->scale = scale;
	s->interlaced = f.interlaced;
	s->soundFrames = f.soundFrames;
}

static void* aheadEntry(void* arg)
{
	(void) arg;
	pthread_mutex_lock(&aheadLock);
	for (;;) {
		while (!aheadBusy && !aheadQuit) {
			pthread_cond_wait(&aheadGo, &aheadLock);
		}
		if (aheadQuit) {
			break;
		}
		struct Shown* const s = &shown[aheadSlot];
		pthread_mutex_unlock(&aheadLock);
		aheadCopy(1);
		aheadFrame(s);
		pthread_mutex_lock(&aheadLock);
		aheadBusy = false;
		pthread_cond_signal(&aheadDone);
	}
	pthread_mutex_unlock(&aheadLock);
	return NULL;
}

// The thread and its pictures, made when first needed. False: there's no room for them.
static bool aheadReady(void)
{
	for (int i = 0; i < 2; i++) {
		if (!shown[i].pixels) {
			shown[i].pixels = calloc((size_t) 704 * 576 * glScale * glScale, sizeof(uint32_t));
		}
		if (!shown[i].lineWidths) {
			shown[i].lineWidths = calloc((size_t) 576 * glScale, sizeof(int32_t));
		}
		if (!shown[i].pixels || !shown[i].lineWidths) {
			return false;
		}
	}
	if (!aheadStarted) {
		aheadQuit = false;
		aheadStarted = pthread_create(&aheadThread, NULL, aheadEntry, NULL) == 0;
	}
	return aheadStarted;
}

static void aheadStop(void)
{
	aheadDrop();
	if (aheadStarted) {
		pthread_mutex_lock(&aheadLock);
		aheadQuit = true;
		pthread_cond_signal(&aheadGo);
		pthread_mutex_unlock(&aheadLock);
		pthread_join(aheadThread, NULL);
		aheadStarted = false;
	}
}

static void aheadShow(const struct Shown* s)
{
	geometryShown(s->w, s->h, s->scale, s->interlaced);
	if (oskOpen()) {
		// (On a copy: the next picture may take rows from this one.)
		for (int y = 0; y < s->h; y++) {
			memcpy(out + (size_t) y * s->w, (const uint8_t*) s->picture + (size_t) y * s->pitch, s->w * sizeof(uint32_t));
		}
		oskDraw32(out, s->w, s->w, s->h);
		video_cb(out, s->w, s->h, s->w * sizeof(uint32_t));
	} else {
		video_cb(s->picture, s->w, s->h, s->pitch);
	}
	if (s->soundFrames > 0) {
		audio_batch_cb(s->sound, s->soundFrames);
	}
}

// retro_run with the frame before waited for and the input read: the next one started, and that one shown.
static void aheadRun(void)
{
	const struct Shown* const before = aheadPending ? &shown[aheadSlot] : NULL;
	aheadSlot ^= 1;
	pthread_mutex_lock(&aheadLock);
	aheadBusy = true;
	atomic_store_explicit(&aheadCopies, 2, memory_order_relaxed);
	pthread_cond_signal(&aheadGo);
	pthread_mutex_unlock(&aheadLock);
	aheadCopy(0);
	if (before) {
		aheadShow(before);
	} else if (aheadSettle) {
		aheadSettle--;
		aheadWait();
		aheadShow(&shown[aheadSlot]);
		return;
	} else {
		// The step ahead: the last picture once more.
		video_cb(NULL, lastW, lastH, 0);
	}
	aheadPending = true;
}

// The frames run since a state was saved that wasn't run-ahead's or netplay's, up to SAVES_APART.
enum { SAVES_APART = 60 };
static int framesSinceSave = SAVES_APART;

void retro_run(void)
{
	aheadWait();
	framesSinceSave = MIN(framesSinceSave + 1, SAVES_APART);
	if (backupPending) {
		backupPending = false;
		backupReady();
	}
	bool updated = false;
	if (environ_cb(RETRO_ENVIRONMENT_GET_VARIABLE_UPDATE, &updated) && updated) {
		applyClock();
		applyVideoOptions();
		applyInputOptions();
	}
	input_poll_cb();
	controlsKeyboard();
	controlsRead();
	if (aheadOn() && aheadReady()) {
		savesWatched();
		aheadRun();
		return;
	}
	// (The larger picture only while the GPU's VDP1 is up; the buffers are sized for it either way.)
	const int scale = vdp1GlOn() ? vdp1GlScale() : 1;
	struct SatFrame f = { pixels, 704 * scale, lineWidths, 0, 0, 0, 0, sound, 4096, 0, false, false, scale };
	// (The frontend has drawn in its GL context since the last frame, and the VDP1 draws during it.)
	if (gpu && hw.context_type != RETRO_HW_CONTEXT_VULKAN) {
		gfxGlForget(gpu);
	}
	satEmulateFrame(&f);
	fieldDrawn(&f);
	// Which of its lines the GPU mixes (all of them, most often: then nothing is copied or uploaded).
	const struct Vdp2Compose* const comp = hw.context_type != RETRO_HW_CONTEXT_NONE && vdp1GlOn() ? VDP2REND_Compose() : NULL;
	bool onCpu = !comp, onGpu = false;
	for (int line = f.y / scale; comp && line < (f.y + f.h) / scale; line++) {
		if (line < COMPOSE_LINES && comp->kind[line] == 1) {
			onGpu = true;
		} else {
			onCpu = true;
		}
	}
	int w, h;
	picture(&f, NULL, &w, &h, false);
	geometryShown(w, h, scale, f.interlaced);
	// Into the frontend's picture: the lines mixed on the CPU first, then the GPU's lines over them.
	GfxTexture* const target = hw.context_type != RETRO_HW_CONTEXT_NONE ? pictureTarget(w, h) : NULL;
	const uint32_t* const asIs = target || oskOpen() ? NULL : pictureAsIs(&f, w);
	if (onCpu && !asIs) {
		picture(&f, out, &w, &h, true);
		if (!onGpu) {
			oskDraw32(out, w, w, h);
		}
	}
	if (target && vdp1GlOn()) {
		if (onCpu) {
			vdp1GlShow(out, w, h, target);
		}
		if (onGpu) {
			vdp2GlCompose(comp, w, h, target, onCpu);
			if (oskOpen()) {
				keyboardOver(w, h, target);
			}
		}
		pictureGiven(target);
		video_cb(RETRO_HW_FRAME_BUFFER_VALID, w, h, 0);
	} else if (target && vdp1GlShow(out, w, h, target)) {
		pictureGiven(target);
		video_cb(RETRO_HW_FRAME_BUFFER_VALID, w, h, 0);
	} else if (asIs) {
		video_cb(asIs, w, h, f.pitch * sizeof(uint32_t));
	} else {
		video_cb(out, w, h, w * sizeof(uint32_t));
	}
	if (f.soundFrames > 0) {
		audio_batch_cb(sound, f.soundFrames);
	}
	savesWatched();
}

void retro_reset(void)
{
	aheadDrop();
	if (skipIntro) {
		satAwaitDisc();
	}
	SS_Reset(false);
}

static void fieldLoad(const uint8_t* st, size_t size)
{
	int32_t head[1 + FIELD_ROWS] = { FIELD_NONE };
	if (size >= sizeof(struct FieldState) && !memcmp(st, fieldMagic, sizeof(fieldMagic))) {
		memcpy(head, st + offsetof(struct FieldState, field), sizeof(head));
	}
	if (head[0] == FIELD_NOT_KEPT) {
		return;
	}
	if (head[0] < 0 || head[0] > 1) {
		head[0] = FIELD_NONE;
	}
	for (int l = 1; l <= FIELD_ROWS; l++) {
		head[l] = head[l] < 0 || head[l] > FIELD_WIDTH ? 0 : head[l];
	}
	const int scale = vdp1GlOn() ? vdp1GlScale() : 1;
	fieldPut(st, head[0], head + 1, pixels, lineWidths, scale);
	for (int i = 0; i < 2; i++) {
		if (shown[i].pixels && shown[i].lineWidths) {
			fieldPut(st, head[0], head + 1, shown[i].pixels, shown[i].lineWidths, scale);
		}
	}
	const struct SatFrame f = { .pixels = pixels, .pitch = 704 * scale, .lineWidths = lineWidths, .interlaced = head[0] >= 0, .field = head[0] == 1, .scale = scale };
	fieldDrawn(&f);
}

// Save states: the machine's whole state (its size is the same every time), then the last field's rows.
size_t retro_serialize_size(void)
{
	if (!loaded) {
		return 0;
	}
	aheadWait();
	struct StateMem sm = { NULL, 0, 0, false, false, 0 };
	satStateAction(&sm, false);
	return sm.pos + sizeof(struct FieldState) + OSK_STATE_SIZE;
}

bool retro_serialize(void* data, size_t size)
{
	aheadWait();
	struct StateMem sm = { data, size, 0, false, false, 0 };
	if (!loaded) {
		return false;
	}
	// (Run-ahead's and netplay's states are loaded again soon, or must be the same from both players.)
	int context = RETRO_SAVESTATE_CONTEXT_NORMAL;
	const bool kept = !environ_cb(RETRO_ENVIRONMENT_GET_SAVESTATE_CONTEXT, &context) || context == RETRO_SAVESTATE_CONTEXT_NORMAL;
	// (Reading the GPU's picture back takes milliseconds: not for rewind's, which come one after another.)
	if (kept && framesSinceSave >= SAVES_APART) {
		VDP1_GpuSaveBegin();
	}
	framesSinceSave = kept ? 0 : framesSinceSave;
	const bool saved = satStateAction(&sm, false);
	VDP1_GpuSaveEnd();
	if (!saved) {
		return false;
	}
	VDP1_GpuSaved(stateKey(&sm));
	if (sm.pos <= size && size - sm.pos >= sizeof(struct FieldState)) {
		fieldSave((uint8_t*) data + sm.pos, kept, context != RETRO_SAVESTATE_CONTEXT_RUNAHEAD_SAME_INSTANCE);
		if (size - sm.pos - sizeof(struct FieldState) >= OSK_STATE_SIZE) {
			oskSave((uint8_t*) data + sm.pos + sizeof(struct FieldState));
		}
	}
	return true;
}

bool retro_unserialize(const void* data, size_t size)
{
	aheadDrop();
	struct StateMem sm = { (uint8_t*) data, size, 0, false, false, 0 };
	// (A narrow one is told by its size, with the keyboard or from before that was kept.)
	const size_t full = retro_serialize_size();
	sm.narrow = size == full - STATE_NARROW || size == full - STATE_NARROW - OSK_STATE_SIZE;
	if (!loaded || !satStateAction(&sm, true)) {
		return false;
	}
	backupPending = false;
	VDP1_GpuSync(stateKey(&sm));
	const size_t rest = sm.pos <= size ? size - sm.pos : 0;
	fieldLoad(sm.data + sm.pos, rest);
	const bool keyboard = rest >= sizeof(struct FieldState) + OSK_STATE_SIZE;
	oskLoad(keyboard ? sm.data + sm.pos + sizeof(struct FieldState) : NULL, keyboard ? OSK_STATE_SIZE : 0);
	return true;
}

// The frontend's cheats (Action Replay codes), by its index, with the widescreen codes.
static char** userCheats;
static unsigned userCheatCount;
enum { USER_CHEATS_MOST = 1 << 16 };  // (an index past this is taken for a mistake)

static void cheatsApplied(void)
{
	cheatClear();
	wide = wideOn && cheatWidescreen(game.sgid) ? 4.0f / 3.0f : 1;
	for (unsigned i = 0; i < userCheatCount; i++) {
		if (userCheats[i] && !cheatAdd(userCheats[i]) && log_cb) {
			log_cb(RETRO_LOG_WARN, "arqSAT: cheat %u isn't Action Replay codes (XXXXXXXX YYYY)\n", i);
		}
	}
}

void retro_cheat_reset(void)
{
	aheadWait();
	for (unsigned i = 0; i < userCheatCount; i++) {
		free(userCheats[i]);
	}
	free(userCheats);
	userCheats = NULL;
	userCheatCount = 0;
	cheatsApplied();
}

void retro_cheat_set(unsigned index, bool enabled, const char* code)
{
	if (index >= USER_CHEATS_MOST) {
		return;
	}
	aheadWait();
	if (index >= userCheatCount) {
		char** const more = realloc(userCheats, (index + 1) * sizeof(*userCheats));
		if (!more) {
			return;
		}
		memset(more + userCheatCount, 0, (index + 1 - userCheatCount) * sizeof(*more));
		userCheats = more;
		userCheatCount = index + 1;
	}
	free(userCheats[index]);
	userCheats[index] = enabled && code ? strdup(code) : NULL;
	cheatsApplied();
}

// The console's own backup memory as the frontend's save file; work RAM for achievements.
void* retro_get_memory_data(unsigned id)
{
	aheadWait();
	switch (id) {
	case RETRO_MEMORY_SAVE_RAM:
		return sharedSystem ? NULL : BackupRAM;
	case RETRO_MEMORY_SYSTEM_RAM:
		return aheadRam ? (void*) aheadRam[1] : (void*) WorkRAMH;
	}
	return NULL;
}

size_t retro_get_memory_size(unsigned id)
{
	switch (id) {
	case RETRO_MEMORY_SAVE_RAM:
		return sharedSystem ? 0 : sizeof(BackupRAM);
	case RETRO_MEMORY_SYSTEM_RAM:
		return sizeof(WorkRAMH);
	}
	return 0;
}
