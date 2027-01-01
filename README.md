# arqSAT

A Sega Saturn emulator for ARM and x86 handhelds and desktops, in progress. It follows Mednafen's
Saturn emulation for accuracy, ported to C, with Balanced and Fast modes that loosen its timing for
speed, as arqPSX has. See `docs/ROADMAP.md`.

## What comes from where

- The SH-2s (SH7095), SCU (with its DSP), SMPC, VDP1, VDP2, SCSP with its 68000, CD block and
  cartridge slot are C ports of Mednafen 1.32.1's Saturn module (GPL-2.0-or-later), with its notices
  kept. Mednafen's per-disc table (region, cartridge, workarounds) is kept by product code, without
  titles (`src/gamedb.inc`, made by `tools/gen_gamedb.py`).
- Discs are read with Arqulators' disc and archive code (from the `arqulators` submodule; `disc.h`,
  `archive.h`, shared with arqPSX): `.cue/.bin`, `.ccd/.img`, `.iso`, `.mds`, `.ecm`, `.chd` and `.m3u`,
  also in a `.zip` or `.7z`, read in place or unpacked into RAM or storage as the Archives option says.
  CHD support uses libchdr (BSD-3-Clause), in `arqulators/deps/libchdr`.
- The low-level CD block (`src/cdb_lle.c`, `src/cdbl_*.c`), which runs the CD block's own firmware,
  is a C port of LysergicWarp's CD block emulator (BSD-3-Clause).
- The ST-V arcade board (`src/stv.c`, `src/stvdb.inc`) is a C port of Mednafen 1.32.1's, as Beetle
  Saturn carries it, with Beetle's port of MAME's 315-5881 decryption (`src/stv_5881.c`).

## Building

    cmake -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build

This builds the libretro core, `arq_sat_libretro.so` (with `libretro/arq_sat_libretro.info`), and
`satrun`, a command-line runner:

    ./build/satrun mpr-17933.bin 600 [game.chd]

The core uses the BIOS for the disc's region from the frontend's system folder: `sega_101.bin`
(Japan) or `mpr-17933.bin` (North America and Europe). Without one it runs its own open BIOS, built
from the sources in [bios/](bios/README.md); the Fast Boot option skips the intro of either. Started without a
disc, or with a music CD, the open BIOS shows the saves and plays the CD; discs go in through the
frontend's disc control.

The console's backup memory is the frontend's save file; a backup memory cartridge is kept as
`<game>.bcr` in the save folder. Discs that came with a ROM cartridge need its dump
(`mpr-18811-mx.ic1` or `mpr-19367-mx.ic1`) in the system folder.
The low-level CD block needs `cdb105.bin`, `cdb106.bin` or `ygr022.bin` there, or MAME's
`satcdb.zip` there or in `mame/bios`.

ST-V games load as MAME's zips; a clone's zip finds the rest of its files in its parent's zip beside it.
They need MAME's `stvbios.zip` in the system folder or `mame/bios`. Select inserts a coin, L3 is the
test switch and R3 the service switch. The cabinet's settings are kept as `<game>.eep` in the save
folder.

## Analog sticks

Analog Deadzone and Analog Sensitivity set how the sticks move the 3D Control Pad, the Arcade Racer and
the Mission Sticks. Sensitivity (100% to 150%) is for a stick that doesn't reach all the way: at 115%,
87% of the way counts as all of it. Stick as D-Pad presses at half of the stick's own travel at any setting.

## Keyboards

With Keyboard or Keyboard (Japanese) as a player's controller, the PC's keyboard is the Saturn's, and L3
on the first pad opens one on the screen (On-Screen Keyboard). Each stick moves over its half and L2 and
R2 type; the D-pad with A, or touching the keys, works too. X deletes, Start is Enter, Y holds a key such
as Shift, and L and R change the page. Without sticks, set Two-Thumb Typing to Buttons: the D-pad and
A B X Y each move over a half, and L and R type. Keyboard Typing Buttons has L and R or L2 and R2 type
whichever way it's used. Keyboard Opacity sets how much of the picture its keys hide (10% to 100%, 50%
unless changed), and Keyboard Position whether it opens at the bottom or the top of the picture; R3, or
the arrow in its corner, moves it to the other end.

## Modes

The core's Mode option, Fast by default (it takes effect on the next start; `SATRUN_MODE` for
`satrun`, Exact by default):

- **Exact:** Mednafen's results with its instruction-cache emulation, which Mednafen turns on only
  for a list of games, on for every game: instruction fetches go through the SH-2s' cache, and the
  slave catches up with the master before each bus access (on a coroutine). The interpreter only.
- **Balanced:** instruction fetches go through the SH-2s' cache as in Exact, DMA that isn't running
  doesn't tick, the sound CPU and chip catch up every 512 cycles instead of 128, and the slave SH-2
  runs in turns of 64 cycles behind the master, on its own bus time. Once the slave has written the
  SCU's DMA registers, a master write to them waits for the slave to catch up to it, so the two
  CPUs' settings land in the order they were made. About a fifth faster than Exact on a Raspberry Pi 5.
- **Fast:** Balanced with turns of 256 cycles, and without the SH-2s' data cache for the work RAMs
  and the BIOS (reads come straight from memory). A slave SH-2 that takes one interrupt over and over,
  with a handler that only returns, is moved on to the master's time at once: such games run about a
  fifth to a third faster, with a picture now and then a frame early or late. About a quarter to a third
  faster than Exact on a Raspberry Pi 5.
- **Turbo:** Fast without the timing the other modes share. With the recompiler, an instruction
  takes one cycle whatever it would wait on, the work RAM is read and written in line (but goes
  through the bus while the CPU's own DMA runs), and an SH-2's turn ends only where a block of code
  does or where the master signals the slave. The VDP1 takes an estimate of its drawing's time (a
  command dearer than a frame is drawn the exact way, and one priced low stops after a frame), and
  with the software renderer its drawing runs on a thread of its own (`ARQ_SAT_VDP1THREAD=0` keeps it
  on the emulation's thread, with the same results). It trades accuracy for speed: its results are not checked against the
  other modes, and it is still being built.

In Fast and Turbo the sound CPU and chip run on a thread of their own, with the same results as on
the emulation's thread (`ARQ_SAT_SOUNDTHREAD=0` keeps them there). In Turbo the main CPU sees the
sound chip's interrupt, when it has enabled it, about 0.14 ms late, on the thread or not.

On AArch64 and x86-64 the SH-2s and the SCU DSP's programs are recompiled in every mode (`ARQ_SAT_JIT=0` and
`ARQ_SAT_DSPJIT=0` leave them to the interpreter). The DSP's recompiler has the interpreter's results.
Both are written for AArch64; on x86-64, `src/x64a64.h` emits x86 code for the same operations.

## License

GNU General Public License, version 2 or (at your option) any later version.
