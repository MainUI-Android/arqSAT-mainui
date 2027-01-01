/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Save state helpers. */
#include "parts.h"

// ---- Save states
// All of a small part, and 8 bytes of each 256 of a large one: the clocks and counters are in small ones.
static uint64_t keyOf(uint64_t key, const uint8_t* p, size_t n)
{
	const size_t step = n > 4096 ? 256 : 8;
	for (size_t at = 0; at < n; at += step) {
		uint64_t w = 0;
		memcpy(&w, p + at, n - at < 8 ? n - at : 8);
		key = (key ^ w) * 0x9E3779B97F4A7C15ull;
		key ^= key >> 32;
	}
	return key;
}

void stateBytes(struct StateMem* sm, bool load, void* p, size_t n)
{
	if (sm->failed) {
		return;
	}
	if (load) {
		if (sm->pos + n > sm->len) {
			sm->failed = true;
			return;
		}
		memcpy(p, sm->data + sm->pos, n);
		sm->key = keyOf(sm->key, sm->data + sm->pos, n);
	} else if (sm->data) {
		if (sm->pos + n > sm->len) {
			sm->failed = true;
			return;
		}
		memcpy(sm->data + sm->pos, p, n);
		sm->key = keyOf(sm->key, sm->data + sm->pos, n);
	}
	sm->pos += n;
}

void stateWithPointer(struct StateMem* sm, bool load, void* p, size_t n, size_t at, size_t narrowSize)
{
	if (!sm->narrow) {
		stateBytes(sm, load, p, n);
		return;
	}
	stateBytes(sm, load, p, at + 4);
	stateBytes(sm, load, (uint8_t*) p + at + 8, narrowSize - at - 4);
}
