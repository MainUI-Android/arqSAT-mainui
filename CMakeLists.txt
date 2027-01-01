cmake_minimum_required(VERSION 3.13)
project(arqSAT C)

# A Mac builds for the other kind of Mac too: the processor asked for, not this one's (one at a time)
if(APPLE AND CMAKE_OSX_ARCHITECTURES)
	if(CMAKE_OSX_ARCHITECTURES MATCHES ";")
		message(FATAL_ERROR "Build arqSAT for one kind of Mac at a time: CMAKE_OSX_ARCHITECTURES is arm64 or x86_64")
	endif()
	set(CMAKE_SYSTEM_PROCESSOR ${CMAKE_OSX_ARCHITECTURES})
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_EXTENSIONS ON)
if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
# Link-time optimisation where the compiler has it (calls between the chips' files get inlined).
option(ARQ_SAT_LTO "Link-time optimisation" ON)
include(CheckIPOSupported)
check_ipo_supported(RESULT ARQ_SAT_IPO OUTPUT ARQ_SAT_IPO_ERROR LANGUAGES C)
if(ARQ_SAT_IPO AND ARQ_SAT_LTO)
	set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter -fno-stack-protector)
if(APPLE)
	# As on other systems: Apple's compiler makes a global without an initialiser "common"
	add_compile_options(-fno-common)
endif()
# 64-bit ARM: every function starts a cache line, so that a change in one doesn't move the rest about in the small
# cores' instruction cache (it did, by 1-2% of a frame).
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
	add_compile_options(-falign-functions=64)
endif()

set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

# Arqulators, from the arqulators submodule (git submodule update --init): the discs and archives
# (disc.h, archive.h) with libchdr, libretro's pieces, gfx and the app
if(NOT EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/arqulators/CMakeLists.txt)
	message(FATAL_ERROR "arqSAT builds with the arqulators submodule: git submodule update --init")
endif()
add_subdirectory(arqulators)

add_library(arq_sat STATIC
	src/bup.c
	src/bios-image.c
	src/cart.c
	src/cdb.c
	src/cdb_lle.c
	src/cdbl_board.c
	src/cdbl_ring.c
	src/cdbl_sh1.c
	src/cdbl_sh7034.c
	src/cheat.c
	src/cores.c
	src/game.c
	src/m68k.c
	src/sat.c
	src/scsp.c
	src/scu.c
	src/scudsp_jit.c
	src/scudsp_jit/a64/backend.c
	src/scudsp_jit/x64/backend.c
	src/periph.c
	src/smpc.c
	src/stv.c
	src/stv_5881.c
	src/state.c
	src/vdp1.c
	src/vdp1_gl.c
	src/vdp2.c
	src/vdp2_render.c
)
target_include_directories(arq_sat PUBLIC src)
find_package(Threads REQUIRED)
target_link_libraries(arq_sat PUBLIC arqulators-common arqulators-disc arqulators-emit m Threads::Threads ${CMAKE_DL_LIBS})
# The SH-2s, Arqulators' (its sources built here, with src/sh2config.h); private so they're built once.
target_link_libraries(arq_sat PRIVATE arqulators-sh2)
target_include_directories(arq_sat PUBLIC arqulators/cpu/sh2)
target_compile_options(arq_sat PRIVATE -O2)
set_target_properties(arq_sat PROPERTIES C_VISIBILITY_PRESET hidden)
# The SMPC, VDP1 and CD block coroutines fall through case labels on purpose (as in Mednafen).
set_source_files_properties(src/cdb.c PROPERTIES COMPILE_OPTIONS "-Wno-implicit-fallthrough;-Wno-type-limits;-Wno-sign-compare")
set_source_files_properties(src/periph.c src/smpc.c src/vdp1.c PROPERTIES COMPILE_OPTIONS -Wno-implicit-fallthrough)
set_source_files_properties(src/stv.c PROPERTIES COMPILE_OPTIONS -Wno-missing-field-initializers)
set_source_files_properties(arqulators/deps/libco/libco.c PROPERTIES COMPILE_OPTIONS "-Wno-parentheses;-fno-lto")

# The GPU renderer (src/vdp1_gl.c) draws with Arqulators' gfx, on Vulkan or GL, and its shaders are compiled
# to SPIR-V, and to GLSL for GL, as it builds. gfx needs C++ for AMD's Vulkan Memory Allocator.
enable_language(CXX)
include(arqulators/cmake/gfx.cmake)
arqulators_gfx()
arqulators_spirv(arq_sat src/shaders/vdp1.vert src/shaders/vdp1.frag src/shaders/show.vert src/shaders/show.frag src/shaders/compose.vert
	src/shaders/compose.frag src/shaders/vdp1lines.comp src/shaders/vdp1points.vert src/shaders/vdp1points.frag src/shaders/vdp1resolve.frag)
# vdp1points.frag a second time as fetch_vdp1points.frag.h, reading the pixel it draws over (framebuffer fetch)
arqulators_spirv(arq_sat src/shaders/vdp1points.frag DEFINES FETCH PREFIX fetch_)
# vdp1.frag again as fine_vdp1.frag.h, also keeping what Gouraud shading's rounding took off
arqulators_spirv(arq_sat src/shaders/vdp1.frag DEFINES FINE PREFIX fine_)
# show.frag again as over_show.frag.h, for a picture that what's under it shows through
arqulators_spirv(arq_sat src/shaders/show.frag DEFINES OVER PREFIX over_)
# The lines' stepping and resolve again as wide_*, keeping each pixel's word with its winner in 64 bits
# (Vulkan's 64-bit atomics, where the GPU has them)
arqulators_spirv(arq_sat src/shaders/vdp1lines.comp src/shaders/vdp1resolve.frag DEFINES WIDE PREFIX wide_)
target_link_libraries(arq_sat PUBLIC arqulators-gfx)
set(ARQ_SAT_LINKER_LANGUAGE CXX)

if(NOT APPLE)
	# It profiles with Linux's timers and counters
	add_executable(satrun tests/satrun.c)
	set_target_properties(satrun PROPERTIES LINKER_LANGUAGE ${ARQ_SAT_LINKER_LANGUAGE})
	target_link_libraries(satrun arq_sat)
endif()

add_library(arq_sat_libretro SHARED libretro/libretro.c libretro/controls.c)
target_link_libraries(arq_sat_libretro arq_sat arqulators-libretro)
set_target_properties(arq_sat_libretro PROPERTIES PREFIX "" C_VISIBILITY_PRESET hidden LINKER_LANGUAGE ${ARQ_SAT_LINKER_LANGUAGE})
if(APPLE)
	# The libretro API is all the core exports: a library's name it had as well could be taken from the frontend's copy
	target_link_options(arq_sat_libretro PRIVATE -Wl,-exported_symbol,_retro_*)
else()
	target_link_options(arq_sat_libretro PRIVATE -Wl,--version-script=${ARQULATORS_LINK_SCRIPT} -Wl,--no-undefined)
endif()

# arq_sat, the standalone app: Arqulators' (arqulators/app) with the core linked in, named by app.cmake
option(ARQ_SAT_APP "Build arq_sat, the standalone SDL2 app" OFF)
if(ARQ_SAT_APP)
	set(APP_VULKAN_ARGS VULKAN_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/arqulators/deps/vulkan/include)
	arqulators_app(arq_sat-app DESCRIPTOR ${CMAKE_CURRENT_SOURCE_DIR}/app.cmake
		SOURCES libretro/libretro.c libretro/controls.c app/hooks.c INCLUDES ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/libretro
		LIBS arq_sat arqulators-libretro ${APP_VULKAN_ARGS})
	set_target_properties(arq_sat-app PROPERTIES LINKER_LANGUAGE ${ARQ_SAT_LINKER_LANGUAGE})
endif()
