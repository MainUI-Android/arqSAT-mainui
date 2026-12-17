# MainUI-Android's build

The files that make [MainUI-Android](https://github.com/MainUI-Android)'s build of this emulator's
Android app: MainUI (an Android frontend) starts games in it and saves, loads and pauses them with
broadcasts (the MainUI State API, version 2), instead of pressing hotkeys with root. It installs
beside the official app as `<APP_JAVA_PACKAGE>.mainui`, "`<APP_NAME>` (MainUI)". These files are the
same in every Arqulation emulator's fork.

- `java/io/github/mainui/stateapi/MainUIStateApi.java`: the protocol, the same in every MainUI-Android fork.
- `java/io/github/mainui/stateapi/ArqStates.java`: the app's adapter. MainUI's slots 0-9 are the
  app's State slots 0-9; its resume state is `<game>.state.mainui` beside them, none of the app's
  slots. Pause is the app's own Pause (no frames, so no sound, as behind its menu); resume lifts
  only a pause it made.
- `java/io/github/mainui/stateapi/ArqLaunch.java`: how MainUI starts a game (the app's own
  activities take none): extra `ROM` (the game's path) or a file or document uri as the data.
- `mainui.c`: the native side. The app's own thread carries every command out between two passes
  of its main loop.
- `arqulators.patch`: the lines it needs in Arqulators' files: `app/main.c` calls `mainuiPass` each
  pass and `mainuiGameStarted` as a game starts; `package/android/AndroidManifest.xml.in` has the
  `.mainui` package, the label, the State API's meta-data and receiver and `ArqLaunch`;
  `package/android/build.sh` takes the Java here, and `MAINUI_VERSION_CODE` / `MAINUI_VERSION_NAME`.

The app is Arqulators', the `arqulators` submodule, which stays upstream's. MainUI's CI
(`.github/workflows/mainui.yml`) fetches Arqulation/Arqulators at the submodule's commit (its
relative url has no MainUI-Android copy), applies `arqulators.patch` to it (`git apply --3way`),
copies `mainui.c` into its `app/` (whose `.c` files the app's CMake builds), builds the APK with
`package/android/build.sh` as Arqulators' own workflow does and signs it with MainUI-Android's key.
When the submodule moves to a commit the patch doesn't apply to, the build stops with an error:
make the patch again on that commit with `git diff --full-index` (CI's clone has no file contents
until it needs them, and `--3way` can fetch only the old versions a full blob id names; for a
stable release, its `.github/mainui/stable/<tag>.patch` can carry its own `arqulators.patch`).
