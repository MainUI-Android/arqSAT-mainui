# What the standalone app (Arqulators' app/) is for this core: its names, Android package, look and the
# games it opens. CMake writes them into app-info.h for the C code.
set(APP_ID arq_sat)
set(APP_NAME arqSAT)
set(APP_WORDMARK ARQSAT)
set(APP_ACCENT Brown)
set(APP_JAVA_PACKAGE org.arq_sat.app)
set(APP_JAVA_CLASS Arq_sat)
# Its version, and how it's built: the CMake option that turns it on, and its target.
set(APP_VERSION 1.2)
set(APP_BUILD_OPTION ARQ_SAT_APP)
set(APP_BUILD_TARGET arq_sat-app)
# For the desktop: what it is, and the files it opens.
set(APP_COMMENT "Sega Saturn emulator")
set(APP_MIME application/x-cue application/x-chd application/zip application/x-7z-compressed)
# The console's screen: the window is a multiple of it before a game says its own.
set(APP_WINDOW 320 240)
# The game list's files (archives too), and what's looked for inside an archive.
set(APP_EXTENSIONS cue chd ccd iso mds ecm m3u zip 7z)
set(APP_ARCHIVED cue ccd mds chd ecm iso m3u)
# The systems: each one's key (its folder setting is <key>_folder), name, and the folder names it's
# found by in the Games folder (its key and these, any case).
set(APP_SYSTEMS saturn)
set(APP_SYSTEM_saturn "Saturn" sat segasaturn "sega saturn" saturnjp)
# The keyboard's default keys, as SDL names them (NONE for none), in libretro's order: B, Y, Select,
# Start, Up, Down, Left, Right, A, X, L, R, L2, R2, L3, R3, then the left stick's up, down, left and
# right and the right stick's. APP_BUTTON_NAMES names them in the menus, and APP_BUTTON_ORDER lists
# the buttons by libretro's numbers.
set(APP_KEYS Z A BACKSPACE RETURN UP DOWN LEFT RIGHT X S Q W 1 2 NONE NONE NONE NONE NONE NONE NONE NONE NONE NONE)
set(APP_BUTTON_NAMES A X Select Start "D-Pad Up" "D-Pad Down" "D-Pad Left" "D-Pad Right" B Y Z C L R L3 R3
	"Left Stick Up" "Left Stick Down" "Left Stick Left" "Left Stick Right" "Right Stick Up" "Right Stick Down" "Right Stick Left" "Right Stick Right")
# A, B, C, X, Y, Z, the shoulders, Start, then the D-pad.
set(APP_BUTTON_ORDER 0 8 11 1 9 10 12 13 3 4 5 6 7)
# Help texts that name the console's buttons and what the app draws over its picture.
set(APP_HELP_SWAP "Off: the bottom button is A and the right one B. On: they swap, and X and Y.")
