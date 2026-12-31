/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The frontend's controllers as the Saturn's: which device each player has, and its input each frame. */
#ifndef ARQSAT_CONTROLS_H
#define ARQSAT_CONTROLS_H

#include <stdbool.h>

#include "libretro.h"

void controlsEnvironment(retro_environment_t cb);
void controlsCallbacks(retro_environment_t environment, retro_input_poll_t poll, retro_input_state_t state);
void controlsSetDevice(unsigned port, unsigned device);
// The devices and the input options (on loading, and when the options change).
void controlsApply(void);
// The on-screen keyboard's frame, once each before controlsRead: pad 1's L3 opens it while a keyboard is connected.
void controlsKeyboard(void);
// The controllers read and given to the SMPC.
void controlsRead(void);

#endif
