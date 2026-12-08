/* Copyright (c) 2026 Magnominus
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The saves in backup memory, and save files: BUP ("Vmem"), and Ymir's "YmBP" for importing.
 *
 * Backup memory is blocks (64 bytes inside, 512 on a cartridge, 1024 on the 4 MiB one). The first holds
 * "BackUpRam Format" over and over, the second nothing. A save's first block starts 80 00 00 00, then its
 * name (11 bytes), language, comment (10), date and size (big-endian); its other blocks start 00 00 00 00.
 * After those, from its first block on, come the numbers of its other blocks (16-bit, big-endian, a 0
 * after the last), then its data. */
#include <stdlib.h>
#include <string.h>

#include "bup.h"

enum { HEAD = 0x22, MOST_BLOCKS = 4096 };

static unsigned blockSize(size_t size)
{
	return size <= 0x8000 ? 64 : size >= 0x400000 ? 1024 : 512;
}

static uint32_t be32(const uint8_t* p)
{
	return (uint32_t) p[0] << 24 | (uint32_t) p[1] << 16 | (uint32_t) p[2] << 8 | p[3];
}

static uint32_t le32(const uint8_t* p)
{
	return (uint32_t) p[3] << 24 | (uint32_t) p[2] << 16 | (uint32_t) p[1] << 8 | p[0];
}

static void put32(uint8_t* p, uint32_t v)
{
	p[0] = v >> 24;
	p[1] = v >> 16;
	p[2] = v >> 8;
	p[3] = v;
}

static bool formatted(const uint8_t* mem, size_t size)
{
	static const char header[] = "BackUpRam Format";
	const unsigned bs = blockSize(size);
	if (size < bs * 2 || size / bs > MOST_BLOCKS) {
		return false;
	}
	for (unsigned i = 0; i < bs; i++) {
		if (mem[i] != (uint8_t) header[i & 15]) {
			return false;
		}
	}
	return true;
}


bool bupFormatted(const uint8_t* mem, size_t size)
{
	return formatted(mem, size);
}

bool bupBlank(const uint8_t* mem, size_t size)
{
	if (!size || (mem[0] != 0x00 && mem[0] != 0xFF)) {
		return false;
	}
	for (size_t i = 1; i < size; i++) {
		if (mem[i] != mem[0]) {
			return false;
		}
	}
	return true;
}

static bool saveStarts(const uint8_t* block)
{
	return (block[0] & 0x80) && !block[1] && !block[2] && !block[3];
}

// The blocks of the save starting at first, in order: how many (0 if its list is broken).
static unsigned blockList(const uint8_t* mem, size_t size, unsigned first, uint16_t* list)
{
	const unsigned bs = blockSize(size), total = size / bs;
	unsigned n = 0, at = 1;
	list[n++] = first;
	size_t offset = (size_t) first * bs + HEAD;
	for (;;) {
		const unsigned next = (unsigned) mem[offset] << 8 | mem[offset + 1];
		if (!next) {
			return n;
		}
		if (next < 2 || next >= total || n == MOST_BLOCKS) {
			return 0;
		}
		list[n++] = next;
		offset += 2;
		if (offset % bs == 0) {
			if (at >= n) {
				return 0;
			}
			offset = (size_t) list[at++] * bs + 4;
		}
	}
}

// The save at block (f->data malloc'd, NULL when false: its block list is broken).
static bool bupRead(const uint8_t* mem, size_t size, unsigned block, struct BupFile* f)
{
	const unsigned bs = blockSize(size);
	uint16_t list[MOST_BLOCKS];
	const uint8_t* p = mem + (size_t) block * bs;
	memset(f, 0, sizeof(*f));
	f->language = p[0x0F];
	f->date = be32(p + 0x1A);
	f->size = be32(p + 0x1E);
	memcpy(f->name, p + 0x04, 11);
	memcpy(f->comment, p + 0x10, 10);
	const unsigned n = blockList(mem, size, block, list);
	if (!n || f->size >= size || !(f->data = calloc(f->size + 1, 1))) {
		return false;
	}
	f->blocks = n;
	// (Past the list of blocks, with its 0.)
	size_t skip = (size_t) n * 2;
	uint32_t got = 0;
	for (unsigned i = 0; i < n && got < f->size; i++) {
		size_t inner = i ? 4 : HEAD, avail = bs - inner;
		if (skip >= avail) {
			skip -= avail;
			continue;
		}
		inner += skip;
		avail -= skip;
		skip = 0;
		avail = avail < f->size - got ? avail : f->size - got;
		memcpy(f->data + got, mem + (size_t) list[i] * bs + inner, avail);
		got += avail;
	}
	return true;
}

bool bupList(const uint8_t* mem, size_t size, void (*each)(const struct BupFile* f, void* user), void* user)
{
	if (!formatted(mem, size)) {
		return false;
	}
	const unsigned bs = blockSize(size), total = size / bs;
	for (unsigned b = 2; b < total; b++) {
		struct BupFile f;
		if (!saveStarts(mem + (size_t) b * bs)) {
			continue;
		}
		if (bupRead(mem, size, b, &f)) {
			each(&f, user);
		}
		free(f.data);
	}
	return true;
}



static void usedBlocks(const uint8_t* mem, size_t size, uint8_t* used)
{
	const unsigned bs = blockSize(size), total = size / bs;
	uint16_t list[MOST_BLOCKS];
	memset(used, 0, total);
	used[0] = used[1] = 1;
	for (unsigned b = 2; b < total; b++) {
		if (saveStarts(mem + (size_t) b * bs)) {
			const unsigned n = blockList(mem, size, b, list);
			for (unsigned i = 0; i < n; i++) {
				used[list[i]] = 1;
			}
		}
	}
}



// The blocks a save of datasize bytes takes.
static unsigned bupBlocksFor(size_t size, uint32_t datasize)
{
	// The first block holds bs - HEAD of the list and data, the others bs - 4; the list takes 2 a block.
	const unsigned bs = blockSize(size);
	return (unsigned) (((uint64_t) datasize + HEAD - 4 + bs - 7) / (bs - 6));
}

void bupFormat(uint8_t* mem, size_t size)
{
	static const char header[] = "BackUpRam Format";
	const unsigned bs = blockSize(size);
	memset(mem, 0, size);
	for (unsigned i = 0; i < bs; i++) {
		mem[i] = header[i & 15];
	}
}

struct Find {
	const char* name;
	bool found;
};

static void findOne(const struct BupFile* f, void* user)
{
	struct Find* find = user;
	find->found |= !strncmp(f->name, find->name, 11);
}

bool bupHas(const uint8_t* mem, size_t size, const char* name)
{
	struct Find find = { name, false };
	bupList(mem, size, findOne, &find);
	return find.found;
}

bool bupAdd(uint8_t* mem, size_t size, const struct BupFile* f)
{
	if (!formatted(mem, size)) {
		return false;
	}
	const unsigned bs = blockSize(size), total = size / bs;
	uint8_t used[MOST_BLOCKS];
	uint16_t list[MOST_BLOCKS];
	usedBlocks(mem, size, used);
	// Enough blocks for the list of them and the data.
	const unsigned k = bupBlocksFor(size, f->size);
	if (k > total) {
		return false;
	}
	unsigned n = 0;
	for (unsigned b = 2; b < total && n < k; b++) {
		if (!used[b]) {
			list[n++] = b;
		}
	}
	if (n < k) {
		return false;
	}
	const size_t length = (size_t) k * 2 + f->size;
	uint8_t* stream = calloc(length, 1);
	if (!stream) {
		return false;
	}
	for (unsigned i = 1; i < k; i++) {
		stream[(i - 1) * 2] = list[i] >> 8;
		stream[(i - 1) * 2 + 1] = list[i];
	}
	memcpy(stream + (size_t) k * 2, f->data, f->size);
	size_t at = 0;
	for (unsigned i = 0; i < k; i++) {
		uint8_t* p = mem + (size_t) list[i] * bs;
		memset(p, 0, bs);
		size_t inner = 4;
		if (!i) {
			p[0] = 0x80;
			memcpy(p + 0x04, f->name, 11);
			p[0x0F] = f->language;
			memcpy(p + 0x10, f->comment, 10);
			put32(p + 0x1A, f->date);
			put32(p + 0x1E, f->size);
			inner = HEAD;
		}
		const size_t part = length - at < bs - inner ? length - at : bs - inner;
		memcpy(p + inner, stream + at, part);
		at += part;
	}
	free(stream);
	return true;
}

// 00 "Vmem", 10 name (12), 1C comment (11), 27 language, 28 date, 2C size, 30 blocks (16-bit), 34 date,
// 40 data; big-endian.
size_t bupToFile(const struct BupFile* f, uint8_t** out)
{
	const size_t n = 0x40 + (size_t) f->size;
	uint8_t* b = calloc(n, 1);
	if (!b) {
		return 0;
	}
	memcpy(b, "Vmem", 4);
	memcpy(b + 0x10, f->name, 11);
	memcpy(b + 0x1C, f->comment, 10);
	b[0x27] = f->language;
	put32(b + 0x28, f->date);
	put32(b + 0x2C, f->size);
	b[0x30] = f->blocks >> 8;
	b[0x31] = f->blocks;
	put32(b + 0x34, f->date);
	memcpy(b + 0x40, f->data, f->size);
	*out = b;
	return n;
}

// YmBP: 00 "YmBP", 04 name (11), 0F language, 10 comment (10), 1A date, 1E size, 22 data; little-endian.
bool bupFromFile(const uint8_t* file, size_t n, struct BupFile* f)
{
	memset(f, 0, sizeof(*f));
	if (n >= 0x40 && !memcmp(file, "Vmem", 4)) {
		memcpy(f->name, file + 0x10, 11);
		memcpy(f->comment, file + 0x1C, 10);
		f->language = file[0x27];
		f->date = be32(file + 0x28);
		f->size = be32(file + 0x2C);
		f->data = (uint8_t*) file + 0x40;
		return f->size <= n - 0x40;
	}
	if (n >= 0x22 && !memcmp(file, "YmBP", 4)) {
		memcpy(f->name, file + 0x04, 11);
		f->language = file[0x0F];
		memcpy(f->comment, file + 0x10, 10);
		f->date = le32(file + 0x1A);
		f->size = le32(file + 0x1E);
		f->data = (uint8_t*) file + 0x22;
		return f->size <= n - 0x22;
	}
	return false;
}
