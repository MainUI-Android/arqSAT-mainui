/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The frontend's controllers as the Saturn's (periph.h): the pad's buttons where Beetle Saturn puts them, and
 * its device numbers, so a player's remaps carry over. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "controls.h"
#include "options.h"
#include "osk.h"
#include "periph.h"
#include "stv.h"
#include "vdp2_render.h"

#define DEVICE_3DPAD RETRO_DEVICE_SUBCLASS(RETRO_DEVICE_ANALOG, 0)
#define DEVICE_WHEEL RETRO_DEVICE_SUBCLASS(RETRO_DEVICE_ANALOG, 1)
#define DEVICE_MISSION RETRO_DEVICE_SUBCLASS(RETRO_DEVICE_ANALOG, 2)
#define DEVICE_DMISSION RETRO_DEVICE_SUBCLASS(RETRO_DEVICE_ANALOG, 3)
#define DEVICE_MOUSE RETRO_DEVICE_SUBCLASS(RETRO_DEVICE_MOUSE, 0)
#define DEVICE_GUN RETRO_DEVICE_SUBCLASS(RETRO_DEVICE_LIGHTGUN, 0)
#define DEVICE_KEYBOARD RETRO_DEVICE_SUBCLASS(RETRO_DEVICE_KEYBOARD, 0)
#define DEVICE_JPKEYBOARD RETRO_DEVICE_SUBCLASS(RETRO_DEVICE_KEYBOARD, 1)

enum { PLAYERS = 12 };

static retro_environment_t environ_cb;
static retro_input_poll_t poll_cb;
static retro_input_state_t state_cb;

static unsigned device[PLAYERS] = { RETRO_DEVICE_JOYPAD, RETRO_DEVICE_JOYPAD };
static bool tap[2];
static int deadzone;           // of 32767
static int fullTravel = 32767; // where a stick counts as pushed all the way (Analog Sensitivity)
static int mouseScale = 256;   // 256 = 1:1
static int mouseRest[PLAYERS][2];
static bool gunTouch, crosshair;
// 3D pad: analog mode, and Select held last frame; mission stick: throttle latched (R3), and R3 held.
static bool analog[PLAYERS], selectHeld[PLAYERS];
static bool latched[PLAYERS], latchHeld[PLAYERS];
static int16_t latchedThrottle[PLAYERS];
static bool analogAtStart = true;
// Stick as D-Pad: the stick (RETRO_DEVICE_INDEX_ANALOG_LEFT or _RIGHT) that presses the D-pad, or -1.
static int dpadStick = RETRO_DEVICE_INDEX_ANALOG_LEFT;

// Mednafen's per-port crosshair colours (ss.input.portN.gun_chairs).
static const uint32_t crosshairColour[PLAYERS] = {
	0xFF0000, 0x00FF00, 0xFF00FF, 0xFF8000, 0xFFFF00, 0x00FFFF, 0x0080FF, 0x8000FF, 0xFF80FF, 0x00FF80, 0x8080FF, 0xFF8080,
};

void controlsCallbacks(retro_environment_t environment, retro_input_poll_t poll, retro_input_state_t state)
{
	environ_cb = environment;
	poll_cb = poll;
	state_cb = state;
}

// Names each input for the frontend's controls menu, the sticks as Stick as D-Pad has them.
static void describe(retro_environment_t cb)
{
	static const struct {
		unsigned id;
		const char* name;
	} buttons[] = {
		{ RETRO_DEVICE_ID_JOYPAD_LEFT, "D-Pad Left" }, { RETRO_DEVICE_ID_JOYPAD_UP, "D-Pad Up" },
		{ RETRO_DEVICE_ID_JOYPAD_DOWN, "D-Pad Down" }, { RETRO_DEVICE_ID_JOYPAD_RIGHT, "D-Pad Right" },
		{ RETRO_DEVICE_ID_JOYPAD_B, "A" }, { RETRO_DEVICE_ID_JOYPAD_A, "B" }, { RETRO_DEVICE_ID_JOYPAD_R, "C" },
		{ RETRO_DEVICE_ID_JOYPAD_Y, "X" }, { RETRO_DEVICE_ID_JOYPAD_X, "Y" }, { RETRO_DEVICE_ID_JOYPAD_L, "Z" },
		{ RETRO_DEVICE_ID_JOYPAD_L2, "L" }, { RETRO_DEVICE_ID_JOYPAD_R2, "R" }, { RETRO_DEVICE_ID_JOYPAD_START, "Start" },
		{ RETRO_DEVICE_ID_JOYPAD_SELECT, "Select (3D Control Pad: Analog / Digital; ST-V: Coin)" },
		{ RETRO_DEVICE_ID_JOYPAD_L3, "L3 (With a Keyboard: On-Screen Keyboard; ST-V: Test)" },
		{ RETRO_DEVICE_ID_JOYPAD_R3, "R3 (Mission Stick: Hold Throttle; ST-V: Service)" },
	};
	enum { BUTTONS = sizeof(buttons) / sizeof(*buttons) };
	const bool left = dpadStick == RETRO_DEVICE_INDEX_ANALOG_LEFT, right = dpadStick == RETRO_DEVICE_INDEX_ANALOG_RIGHT;
	const char* const sticks[4] = {
		left ? "D-Pad Left / D-Pad Right; Analog X" : "Analog X",
		left ? "D-Pad Up / D-Pad Down; Analog Y" : "Analog Y",
		right ? "D-Pad Left / D-Pad Right; Right Analog X" : "Right Analog X",
		right ? "D-Pad Up / D-Pad Down; Right Analog Y (Throttle)" : "Right Analog Y (Throttle)",
	};
	static struct retro_input_descriptor desc[2 * (BUTTONS + 4) + 1];
	unsigned n = 0;
	for (unsigned port = 0; port < 2; port++) {
		for (unsigned i = 0; i < BUTTONS; i++) {
			desc[n++] = (struct retro_input_descriptor) { port, RETRO_DEVICE_JOYPAD, 0, buttons[i].id, buttons[i].name };
		}
		for (unsigned i = 0; i < 4; i++) {
			desc[n++] = (struct retro_input_descriptor) { port, RETRO_DEVICE_ANALOG, i < 2 ? RETRO_DEVICE_INDEX_ANALOG_LEFT : RETRO_DEVICE_INDEX_ANALOG_RIGHT,
				                                          i & 1 ? RETRO_DEVICE_ID_ANALOG_Y : RETRO_DEVICE_ID_ANALOG_X, sticks[i] };
		}
	}
	desc[n] = (struct retro_input_descriptor) { 0, 0, 0, 0, NULL };
	cb(RETRO_ENVIRONMENT_SET_INPUT_DESCRIPTORS, desc);
}

void controlsEnvironment(retro_environment_t cb)
{
	static const struct retro_controller_description devices[] = {
		{ "Control Pad", RETRO_DEVICE_JOYPAD },
		{ "3D Control Pad", DEVICE_3DPAD },
		{ "Arcade Racer", DEVICE_WHEEL },
		{ "Mission Stick", DEVICE_MISSION },
		{ "Dual Mission Stick", DEVICE_DMISSION },
		{ "Shuttle Mouse", DEVICE_MOUSE },
		{ "Virtua Gun / Stunner", DEVICE_GUN },
		{ "Keyboard", DEVICE_KEYBOARD },
		{ "Keyboard (Japanese)", DEVICE_JPKEYBOARD },
		{ "None", RETRO_DEVICE_NONE },
	};
	static struct retro_controller_info ports[PLAYERS + 1];
	for (unsigned i = 0; i < PLAYERS; i++) {
		ports[i] = (struct retro_controller_info) { devices, sizeof(devices) / sizeof(*devices) };
	}
	cb(RETRO_ENVIRONMENT_SET_CONTROLLER_INFO, ports);
	describe(cb);
}

static enum PeriphType typeOf(unsigned d)
{
	switch (d) {
	case RETRO_DEVICE_JOYPAD: return PERIPH_PAD;
	case DEVICE_3DPAD: return PERIPH_3DPAD;
	case DEVICE_WHEEL: return PERIPH_WHEEL;
	case DEVICE_MISSION: return PERIPH_MISSION;
	case DEVICE_DMISSION: return PERIPH_DMISSION;
	case DEVICE_MOUSE: return PERIPH_MOUSE;
	case DEVICE_GUN: return PERIPH_GUN;
	case DEVICE_KEYBOARD: return PERIPH_KEYBOARD;
	case DEVICE_JPKEYBOARD: return PERIPH_JPKEYBOARD;
	default: return PERIPH_NONE;
	}
}

// The Japanese keyboard's own keys and those round the typing ones (it has no number pad).
static const struct OskKey jpOwn[] = {
	{ "SHIFT\n\1", 0, 0, 4, OSK_PC, RETROK_LSHIFT }, { "KANA", 0, 4, 4, OSK_PC, RETROK_MENU },
	{ "RO\n_", 0, 8, 3, OSK_PC, RETROK_OEM_102 }, { "YEN\n|", 0, 11, 3, OSK_PC, RETROK_F13 },
	{ "HENKAN", 1, 0, 7, OSK_PC, RETROK_RSUPER }, { "MUHENKAN", 1, 7, 7, OSK_PC, RETROK_LSUPER },
	{ "HOME", 2, 0, 5, OSK_PC, RETROK_HOME }, { "PGUP", 2, 5, 5, OSK_PC, RETROK_PAGEUP }, { "PRT", 2, 10, 4, OSK_PC, RETROK_PRINT },
	{ "END", 3, 0, 5, OSK_PC, RETROK_END }, { "PGDN", 3, 5, 5, OSK_PC, RETROK_PAGEDOWN }, { "PAUSE", 3, 10, 4, OSK_PC, RETROK_PAUSE },
};
static const struct OskPage jpPage = { "JAPANESE KEYS", jpOwn, sizeof(jpOwn) / sizeof(*jpOwn), NULL, NULL };

// Its typing keys are where a US keyboard's are, but some type other signs (osk.h has the labels' form).
static const struct { unsigned key; const char* label; } jpSigns[] = {
	{ RETROK_BACKQUOTE, "H/Z" }, { RETROK_2, "2\n\"" }, { RETROK_6, "6\n&" }, { RETROK_7, "7\n'" }, { RETROK_8, "8\n(" },
	{ RETROK_9, "9\n)" }, { RETROK_0, "0" }, { RETROK_MINUS, "-\n=" }, { RETROK_EQUALS, "\3\n\4" }, { RETROK_LEFTBRACKET, "@\n`" },
	{ RETROK_RIGHTBRACKET, "[\n\5" }, { RETROK_BACKSLASH, "]\n\6" }, { RETROK_SEMICOLON, ";\n+" }, { RETROK_QUOTE, ":\n*" },
};
static struct OskKey jpTyping[96];
static struct OskPage jpKeyboard;

static void jpLabels(void)
{
	jpKeyboard = oskPcKeyboard;
	jpKeyboard.keys = jpTyping;
	jpKeyboard.count = oskPcKeyboard.count < 96 ? oskPcKeyboard.count : 96;
	for (unsigned i = 0; i < jpKeyboard.count; i++) {
		jpTyping[i] = oskPcKeyboard.keys[i];
		for (unsigned j = 0; j < sizeof(jpSigns) / sizeof(*jpSigns); j++) {
			if (jpTyping[i].code == jpSigns[j].key) {
				jpTyping[i].label = jpSigns[j].label;
			}
		}
	}
}

static bool oskWanted = true;
static int oskPort = -1;  // the keyboard it types on: the first player's that has one

// On changes of the devices, taps and options.
static void oskPages(void)
{
	static const struct OskPage* const us[] = { &oskPcKeyboard, &oskPcNumbers };
	static const struct OskPage* const jp[] = { &jpKeyboard, &jpPage };
	const unsigned players = (tap[0] ? 6 : 1) + (tap[1] ? 6 : 1);
	oskPort = -1;
	for (unsigned port = 0; port < players && oskWanted && !stvGame && oskPort < 0; port++) {
		const enum PeriphType type = typeOf(device[port]);
		if (type == PERIPH_KEYBOARD || type == PERIPH_JPKEYBOARD) {
			oskPort = (int) port;
		}
	}
	jpLabels();
	oskUse(oskPort < 0 ? NULL : typeOf(device[oskPort]) == PERIPH_JPKEYBOARD ? jp : us, oskPort < 0 ? 0 : 2);
}

void controlsKeyboard(void)
{
	if (oskHas()) {
		oskUpdate(oskButtons(state_cb, 0, state_cb(0, RETRO_DEVICE_JOYPAD, 0, RETRO_DEVICE_ID_JOYPAD_L3) != 0));
	}
}

static bool keyDown(unsigned port, unsigned key)
{
	return state_cb(port, RETRO_DEVICE_KEYBOARD, 0, key) || ((int) port == oskPort && oskHeld(OSK_PC, key));
}

void controlsSetDevice(unsigned port, unsigned d)
{
	if (port >= PLAYERS) {
		return;
	}
	if (typeOf(d) == PERIPH_3DPAD && typeOf(device[port]) != PERIPH_3DPAD) {
		analog[port] = analogAtStart;
	}
	device[port] = d;
	SMPC_SetInput(port, typeOf(d));
	SMPC_SetCrosshairsColor(port, crosshair ? crosshairColour[port] : ~0u);
	oskPages();
}

void controlsApply(void)
{
	for (unsigned sp = 0; sp < 2; sp++) {
		char key[32];
		snprintf(key, sizeof(key), "arq_sat_multitap_%u", sp + 1);
		tap[sp] = optionIs(environ_cb, key, "On");
		SMPC_SetMultitap(sp, tap[sp]);
	}
	const char* v = optionValue(environ_cb, "arq_sat_deadzone");
	deadzone = (v ? atoi(v) : 15) * 32767 / 100;
	v = optionValue(environ_cb, "arq_sat_sensitivity");
	const int sensitivity = v ? atoi(v) : 100;
	fullTravel = 32767 * 100 / (sensitivity >= 100 ? sensitivity : 100);
	v = optionValue(environ_cb, "arq_sat_mouse_sensitivity");
	mouseScale = (v ? atoi(v) : 100) * 256 / 100;
	gunTouch = optionIs(environ_cb, "arq_sat_gun_input", "Touchscreen");
	crosshair = !optionIs(environ_cb, "arq_sat_crosshair", "Off");
	analogAtStart = !optionIs(environ_cb, "arq_sat_3dpad_mode", "Digital");
	v = optionValue(environ_cb, "arq_sat_stick_dpad");
	const int stick = v && !strcmp(v, "Off") ? -1 : v && !strcmp(v, "Right Stick") ? RETRO_DEVICE_INDEX_ANALOG_RIGHT : RETRO_DEVICE_INDEX_ANALOG_LEFT;
	if (stick != dpadStick) {
		dpadStick = stick;
		describe(environ_cb);
	}
	for (unsigned port = 0; port < PLAYERS; port++) {
		SMPC_SetInput(port, typeOf(device[port]));
		SMPC_SetCrosshairsColor(port, crosshair ? crosshairColour[port] : ~0u);
	}
	oskWanted = !optionIs(environ_cb, "arq_sat_osk", "Off");
	oskPadThumbs(optionIs(environ_cb, "arq_sat_osk_thumbs", "Buttons"));
	v = optionValue(environ_cb, "arq_sat_osk_opacity");
	oskOpacity(v ? (unsigned) atoi(v) : 50);
	oskAtTop(optionIs(environ_cb, "arq_sat_osk_place", "top"));
	oskTypeWith(optionIs(environ_cb, "arq_sat_osk_type", "l_r") ? OSK_TYPE_L_R :
	            optionIs(environ_cb, "arq_sat_osk_type", "l2_r2") ? OSK_TYPE_L2_R2 : OSK_TYPE_AUTO);
	oskPages();
}

static bool button(unsigned port, unsigned id)
{
	return !(port == 0 && oskTakesPad()) && state_cb(port, RETRO_DEVICE_JOYPAD, 0, id) != 0;
}

// A stick's axis (-32767..32767, the deadzone taken out and the rest up to fullTravel stretched over the
// range). Analog Sensitivity moves only the far end, so the deadzone stays where it's set.
static int axis(unsigned port, unsigned index, unsigned id)
{
	int v = port == 0 && oskTakesPad() ? 0 : state_cb(port, RETRO_DEVICE_ANALOG, index, id);
	const int mag = abs(v);
	if (mag <= deadzone) {
		return 0;
	}
	v = (v < 0 ? -1 : 1) * (int) ((int64_t) (mag - deadzone) * 32767 / (fullTravel - deadzone));
	return v < -32767 ? -32767 : v > 32767 ? 32767 : v;
}

// An analog trigger (0..65535), or the button's.
static int trigger(unsigned port, unsigned id)
{
	int v = port == 0 && oskTakesPad() ? 0 : state_cb(port, RETRO_DEVICE_ANALOG, RETRO_DEVICE_INDEX_ANALOG_BUTTON, id);
	if (!v) {
		v = button(port, id) ? 32767 : 0;
	}
	return v * 2 + (v > 0);
}

// Stick as D-Pad's stick pushed past halfway, as Up, Down, Left and Right (bits 0 to 3); none when it's
// off or stick isn't its stick.
static unsigned stickDpad(unsigned port, int stick)
{
	if (stick < 0 || stick != dpadStick || (port == 0 && oskTakesPad())) {
		return 0;
	}
	const int x = state_cb(port, RETRO_DEVICE_ANALOG, stick, RETRO_DEVICE_ID_ANALOG_X);
	const int y = state_cb(port, RETRO_DEVICE_ANALOG, stick, RETRO_DEVICE_ID_ANALOG_Y);
	return (y < -16384) | (y > 16384) << 1 | (x < -16384) << 2 | (x > 16384) << 3;
}

static void put16(uint8_t* p, unsigned v)
{
	p[0] = v & 0xFF;
	p[1] = (v >> 8) & 0xFF;
}

static unsigned buttons(unsigned port, const unsigned* ids, int n)
{
	unsigned b = 0;
	for (int i = 0; i < n; i++) {
		if (ids[i] != ~0u && button(port, ids[i])) {
			b |= 1u << i;
		}
	}
	return b;
}

static void say(const char* text)
{
	struct retro_message message = { text, 120 };
	environ_cb(RETRO_ENVIRONMENT_SET_MESSAGE, &message);
}

// A press of id (not held from the last frame) toggles *on.
static bool toggled(unsigned port, unsigned id, bool* held)
{
	const bool now = button(port, id);
	const bool edge = now && !*held;
	*held = now;
	return edge;
}

// Mednafen's US 101-key keyboard: each scancode's key.
static const struct {
	uint8_t code;
	uint16_t key;
} keys[] = {
	{ 0x01, RETROK_F9 }, { 0x03, RETROK_F5 }, { 0x04, RETROK_F3 }, { 0x05, RETROK_F1 }, { 0x06, RETROK_F2 },
	{ 0x07, RETROK_F12 }, { 0x09, RETROK_F10 }, { 0x0A, RETROK_F8 }, { 0x0B, RETROK_F6 }, { 0x0C, RETROK_F4 },
	{ 0x0D, RETROK_TAB }, { 0x0E, RETROK_BACKQUOTE }, { 0x11, RETROK_LALT }, { 0x12, RETROK_LSHIFT },
	{ 0x14, RETROK_LCTRL }, { 0x15, RETROK_q }, { 0x16, RETROK_1 }, { 0x17, RETROK_RALT }, { 0x18, RETROK_RCTRL },
	{ 0x19, RETROK_KP_ENTER }, { 0x1A, RETROK_z }, { 0x1B, RETROK_s }, { 0x1C, RETROK_a }, { 0x1D, RETROK_w },
	{ 0x1E, RETROK_2 }, { 0x21, RETROK_c }, { 0x22, RETROK_x }, { 0x23, RETROK_d }, { 0x24, RETROK_e },
	{ 0x25, RETROK_4 }, { 0x26, RETROK_3 }, { 0x29, RETROK_SPACE }, { 0x2A, RETROK_v }, { 0x2B, RETROK_f },
	{ 0x2C, RETROK_t }, { 0x2D, RETROK_r }, { 0x2E, RETROK_5 }, { 0x31, RETROK_n }, { 0x32, RETROK_b },
	{ 0x33, RETROK_h }, { 0x34, RETROK_g }, { 0x35, RETROK_y }, { 0x36, RETROK_6 }, { 0x3A, RETROK_m },
	{ 0x3B, RETROK_j }, { 0x3C, RETROK_u }, { 0x3D, RETROK_7 }, { 0x3E, RETROK_8 }, { 0x41, RETROK_COMMA },
	{ 0x42, RETROK_k }, { 0x43, RETROK_i }, { 0x44, RETROK_o }, { 0x45, RETROK_0 }, { 0x46, RETROK_9 },
	{ 0x49, RETROK_PERIOD }, { 0x4A, RETROK_SLASH }, { 0x4B, RETROK_l }, { 0x4C, RETROK_SEMICOLON },
	{ 0x4D, RETROK_p }, { 0x4E, RETROK_MINUS }, { 0x52, RETROK_QUOTE }, { 0x54, RETROK_LEFTBRACKET },
	{ 0x55, RETROK_EQUALS }, { 0x58, RETROK_CAPSLOCK }, { 0x59, RETROK_RSHIFT }, { 0x5A, RETROK_RETURN },
	{ 0x5B, RETROK_RIGHTBRACKET }, { 0x5D, RETROK_BACKSLASH }, { 0x66, RETROK_BACKSPACE }, { 0x69, RETROK_KP1 },
	{ 0x6B, RETROK_KP4 }, { 0x6C, RETROK_KP7 }, { 0x70, RETROK_KP0 }, { 0x71, RETROK_KP_PERIOD }, { 0x72, RETROK_KP2 },
	{ 0x73, RETROK_KP5 }, { 0x74, RETROK_KP6 }, { 0x75, RETROK_KP8 }, { 0x76, RETROK_ESCAPE }, { 0x77, RETROK_NUMLOCK },
	{ 0x78, RETROK_F11 }, { 0x79, RETROK_KP_PLUS }, { 0x7A, RETROK_KP3 }, { 0x7B, RETROK_KP_MINUS },
	{ 0x7C, RETROK_KP_MULTIPLY }, { 0x7D, RETROK_KP9 }, { 0x7E, RETROK_SCROLLOCK }, { 0x80, RETROK_KP_DIVIDE },
	{ 0x81, RETROK_INSERT }, { 0x82, RETROK_PAUSE }, { 0x83, RETROK_F7 }, { 0x84, RETROK_PRINT }, { 0x85, RETROK_DELETE },
	{ 0x86, RETROK_LEFT }, { 0x87, RETROK_HOME }, { 0x88, RETROK_END }, { 0x89, RETROK_UP }, { 0x8A, RETROK_DOWN },
	{ 0x8B, RETROK_PAGEUP }, { 0x8C, RETROK_PAGEDOWN }, { 0x8D, RETROK_RIGHT },
};

// The Japanese keyboard: the same scancodes without the numpad's, and its own keys on ones a host
// keyboard has (Kana, Henkan, Muhenkan, Ro, Yen).
static const struct {
	uint8_t code;
	uint16_t key;
} jpKeys[] = {
	{ 0x13, RETROK_MENU }, { 0x64, RETROK_RSUPER }, { 0x67, RETROK_LSUPER }, { 0x51, RETROK_OEM_102 }, { 0x6A, RETROK_F13 },
};

static bool numpad(uint8_t code)
{
	return code == 0x19 || code == 0x69 || (code >= 0x6B && code <= 0x6C) || (code >= 0x70 && code <= 0x75) || code == 0x77 ||
	       (code >= 0x79 && code <= 0x7D) || code == 0x80;
}

static void readGun(unsigned port, uint8_t* data)
{
	struct Vdp2GunGeometry g;
	VDP2REND_GetGunGeometry(&g);
	int x, y;
	bool off, shoot, start, reload;
	if (gunTouch) {
		x = state_cb(port, RETRO_DEVICE_POINTER, 0, RETRO_DEVICE_ID_POINTER_X);
		y = state_cb(port, RETRO_DEVICE_POINTER, 0, RETRO_DEVICE_ID_POINTER_Y);
		shoot = state_cb(port, RETRO_DEVICE_POINTER, 0, RETRO_DEVICE_ID_POINTER_PRESSED) != 0 && !oskOpen();
		off = (x == 0 && y == 0) || oskOpen();  // (The keyboard's touches then.)
		start = button(port, RETRO_DEVICE_ID_JOYPAD_START);
		reload = false;
	} else {
		x = state_cb(port, RETRO_DEVICE_LIGHTGUN, 0, RETRO_DEVICE_ID_LIGHTGUN_SCREEN_X);
		y = state_cb(port, RETRO_DEVICE_LIGHTGUN, 0, RETRO_DEVICE_ID_LIGHTGUN_SCREEN_Y);
		off = state_cb(port, RETRO_DEVICE_LIGHTGUN, 0, RETRO_DEVICE_ID_LIGHTGUN_IS_OFFSCREEN) != 0;
		shoot = state_cb(port, RETRO_DEVICE_LIGHTGUN, 0, RETRO_DEVICE_ID_LIGHTGUN_TRIGGER) != 0;
		start = state_cb(port, RETRO_DEVICE_LIGHTGUN, 0, RETRO_DEVICE_ID_LIGHTGUN_START) != 0;
		reload = state_cb(port, RETRO_DEVICE_LIGHTGUN, 0, RETRO_DEVICE_ID_LIGHTGUN_RELOAD) != 0;
	}
	// Screen coordinates (-0x7FFF..0x7FFF over the picture shown) to Mednafen's (mouse_scale/offs).
	int nx = -16384, ny = -16384;
	if (!off) {
		nx = (int) ((x + 0x7FFF) / 65534.0f * g.scaleX + g.offsX);
		ny = (int) ((y + 0x7FFF) / 65534.0f * g.lines) + g.firstLine;
	}
	put16(&data[0], (uint16_t) nx);
	put16(&data[2], (uint16_t) ny);
	data[4] = shoot | (start << 1) | ((reload || (off && shoot)) << 2);
}

static void readPlayer(unsigned port, uint8_t* data)
{
	memset(data, 0, PERIPH_DATA);
	switch (typeOf(device[port])) {
	case PERIPH_PAD: {
		// Z, Y, X, R, Up, Down, Left, Right, B, C, A, Start, -, -, -, L
		static const unsigned ids[16] = {
			RETRO_DEVICE_ID_JOYPAD_L, RETRO_DEVICE_ID_JOYPAD_X, RETRO_DEVICE_ID_JOYPAD_Y, RETRO_DEVICE_ID_JOYPAD_R2,
			RETRO_DEVICE_ID_JOYPAD_UP, RETRO_DEVICE_ID_JOYPAD_DOWN, RETRO_DEVICE_ID_JOYPAD_LEFT, RETRO_DEVICE_ID_JOYPAD_RIGHT,
			RETRO_DEVICE_ID_JOYPAD_A, RETRO_DEVICE_ID_JOYPAD_R, RETRO_DEVICE_ID_JOYPAD_B, RETRO_DEVICE_ID_JOYPAD_START,
			~0u, ~0u, ~0u, RETRO_DEVICE_ID_JOYPAD_L2,
		};
		put16(data, buttons(port, ids, 16) | stickDpad(port, dpadStick) << 4);
		break;
	}
	case PERIPH_3DPAD: {
		// Up, Down, Left, Right, B, C, A, Start, Z, Y, X
		static const unsigned ids[11] = {
			RETRO_DEVICE_ID_JOYPAD_UP, RETRO_DEVICE_ID_JOYPAD_DOWN, RETRO_DEVICE_ID_JOYPAD_LEFT, RETRO_DEVICE_ID_JOYPAD_RIGHT,
			RETRO_DEVICE_ID_JOYPAD_A, RETRO_DEVICE_ID_JOYPAD_R, RETRO_DEVICE_ID_JOYPAD_B, RETRO_DEVICE_ID_JOYPAD_START,
			RETRO_DEVICE_ID_JOYPAD_L, RETRO_DEVICE_ID_JOYPAD_X, RETRO_DEVICE_ID_JOYPAD_Y,
		};
		if (toggled(port, RETRO_DEVICE_ID_JOYPAD_SELECT, &selectHeld[port])) {
			analog[port] = !analog[port];
			char text[64];
			snprintf(text, sizeof(text), "Player %u: 3D Control Pad %s", port + 1, analog[port] ? "analog" : "digital");
			say(text);
		}
		// (Stick as D-Pad's left stick only while the pad's digital: in analog mode it's the pad's stick.)
		const unsigned stick = stickDpad(port, RETRO_DEVICE_INDEX_ANALOG_RIGHT) | (analog[port] ? 0 : stickDpad(port, RETRO_DEVICE_INDEX_ANALOG_LEFT));
		put16(&data[0], buttons(port, ids, 11) | stick | (analog[port] << 12));
		put16(&data[2], 32768 + axis(port, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_X));
		put16(&data[4], 32768 + axis(port, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_Y));
		put16(&data[6], trigger(port, RETRO_DEVICE_ID_JOYPAD_R2));
		put16(&data[8], trigger(port, RETRO_DEVICE_ID_JOYPAD_L2));
		break;
	}
	case PERIPH_WHEEL: {
		// Up (left shift), Down (right shift), -, -, B, C, A, Start, Z, Y, X
		static const unsigned ids[11] = {
			RETRO_DEVICE_ID_JOYPAD_L2, RETRO_DEVICE_ID_JOYPAD_R2, ~0u, ~0u,
			RETRO_DEVICE_ID_JOYPAD_A, RETRO_DEVICE_ID_JOYPAD_R, RETRO_DEVICE_ID_JOYPAD_B, RETRO_DEVICE_ID_JOYPAD_START,
			RETRO_DEVICE_ID_JOYPAD_L, RETRO_DEVICE_ID_JOYPAD_X, RETRO_DEVICE_ID_JOYPAD_Y,
		};
		int wheel = axis(port, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_X);
		if (!wheel) {
			wheel = (button(port, RETRO_DEVICE_ID_JOYPAD_RIGHT) - button(port, RETRO_DEVICE_ID_JOYPAD_LEFT)) * 32767;
		}
		put16(&data[0], buttons(port, ids, 11));
		put16(&data[2], 32767 + wheel);
		break;
	}
	case PERIPH_MISSION:
	case PERIPH_DMISSION: {
		// B, C, A, Start, Z, Y, X, R, -, -, -, L
		static const unsigned ids[12] = {
			RETRO_DEVICE_ID_JOYPAD_A, RETRO_DEVICE_ID_JOYPAD_R, RETRO_DEVICE_ID_JOYPAD_B, RETRO_DEVICE_ID_JOYPAD_START,
			RETRO_DEVICE_ID_JOYPAD_L, RETRO_DEVICE_ID_JOYPAD_X, RETRO_DEVICE_ID_JOYPAD_Y, RETRO_DEVICE_ID_JOYPAD_R2,
			~0u, ~0u, ~0u, RETRO_DEVICE_ID_JOYPAD_L2,
		};
		const uint32_t b = buttons(port, ids, 12);
		data[0] = b & 0xFF;
		data[1] = (b >> 8) & 0xFF;
		if (typeOf(device[port]) == PERIPH_DMISSION) {
			// The right stick first, then the left, their throttles at half.
			put16(&data[3], 32768 + axis(port, RETRO_DEVICE_INDEX_ANALOG_RIGHT, RETRO_DEVICE_ID_ANALOG_X));
			put16(&data[5], 32768 + axis(port, RETRO_DEVICE_INDEX_ANALOG_RIGHT, RETRO_DEVICE_ID_ANALOG_Y));
			put16(&data[7], 32768);
			put16(&data[9], 32768 + axis(port, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_X));
			put16(&data[11], 32768 + axis(port, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_Y));
			put16(&data[13], 32768);
		} else {
			put16(&data[3], 32768 + axis(port, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_X));
			put16(&data[5], 32768 + axis(port, RETRO_DEVICE_INDEX_ANALOG_LEFT, RETRO_DEVICE_ID_ANALOG_Y));
			// The throttle on the right stick (up opens it), held where it is with R3.
			const int16_t throttle = -axis(port, RETRO_DEVICE_INDEX_ANALOG_RIGHT, RETRO_DEVICE_ID_ANALOG_Y);
			if (toggled(port, RETRO_DEVICE_ID_JOYPAD_R3, &latchHeld[port])) {
				latched[port] = !latched[port];
				latchedThrottle[port] = throttle;
				say(latched[port] ? "Throttle held" : "Throttle let go");
			}
			put16(&data[7], 32768 + (latched[port] ? latchedThrottle[port] : throttle));
		}
		break;
	}
	case PERIPH_MOUSE: {
		for (int i = 0; i < 2; i++) {
			const int raw = state_cb(port, RETRO_DEVICE_MOUSE, 0, i ? RETRO_DEVICE_ID_MOUSE_Y : RETRO_DEVICE_ID_MOUSE_X);
			const int v = raw * mouseScale + mouseRest[port][i];
			const int whole = v >> 8;
			mouseRest[port][i] = v - (whole << 8);
			put16(&data[i * 2], (uint16_t) (int16_t) whole);
		}
		const bool start = button(port, RETRO_DEVICE_ID_JOYPAD_START) || state_cb(port, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_BUTTON_4) ||
		                   state_cb(port, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_BUTTON_5);
		data[4] = (state_cb(port, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_LEFT) != 0) | ((state_cb(port, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_RIGHT) != 0) << 1) |
		          ((state_cb(port, RETRO_DEVICE_MOUSE, 0, RETRO_DEVICE_ID_MOUSE_MIDDLE) != 0) << 2) | (start << 3);
		break;
	}
	case PERIPH_GUN:
		readGun(port, data);
		break;
	case PERIPH_KEYBOARD:
	case PERIPH_JPKEYBOARD: {
		const bool jp = typeOf(device[port]) == PERIPH_JPKEYBOARD;
		for (size_t i = 0; i < sizeof(keys) / sizeof(*keys); i++) {
			if ((!jp || !numpad(keys[i].code)) && keyDown(port, keys[i].key)) {
				data[keys[i].code >> 3] |= 1 << (keys[i].code & 7);
			}
		}
		for (size_t i = 0; jp && i < sizeof(jpKeys) / sizeof(*jpKeys); i++) {
			if (keyDown(port, jpKeys[i].key)) {
				data[jpKeys[i].code >> 3] |= 1 << (jpKeys[i].code & 7);
			}
		}
		break;
	}
	default:
		break;
	}
}

// The ST-V cabinet: two pads, a coin a press of Select, test on L3 and service on R3 (Beetle
// Saturn's buttons).
static void readCabinet(void)
{
	static bool coinHeld[2];
	for (unsigned port = 0; port < 2; port++) {
		const unsigned type = device[port];
		uint8_t data[PERIPH_DATA];
		device[port] = RETRO_DEVICE_JOYPAD;
		readPlayer(port, data);
		device[port] = type;
		SMPC_SetInputData(port, data);
		if (toggled(port, RETRO_DEVICE_ID_JOYPAD_SELECT, &coinHeld[port])) {
			stvInsertCoin();
		}
	}
	stvSetPanel((button(0, RETRO_DEVICE_ID_JOYPAD_L3) << 2) | (button(0, RETRO_DEVICE_ID_JOYPAD_R3) << 3));
}

void controlsRead(void)
{
	if (stvGame) {
		readCabinet();
		return;
	}
	const unsigned players = (tap[0] ? 6 : 1) + (tap[1] ? 6 : 1);
	const bool skip = satDiscAwaited();  // (Fast Boot with a BIOS file: X held until then.)
	for (unsigned port = 0; port < players; port++) {
		uint8_t data[PERIPH_DATA];
		readPlayer(port, data);
		if (skip && typeOf(device[port]) == PERIPH_PAD) {
			data[0] |= 1 << 2;  // X
		} else if (skip && typeOf(device[port]) == PERIPH_3DPAD) {
			data[1] |= 1 << 2;  // X
		}
		SMPC_SetInputData(port, data);
	}
}
