// MainUI-Android's build of the app: the native side of the MainUI State API, with which MainUI (an
// Android frontend) starts a game and saves, loads and pauses it. The Java side
// (java/io/github/mainui/stateapi/ArqStates.java) asks; the app's own thread carries it out here,
// between two passes of its main loop, where nothing else touches the core, and answers. MainUI's
// CI copies this file into arqulators/app/ (the app's CMake builds every .c file there), and
// arqulators.patch has main.c call mainuiPass each pass and mainuiGameStarted as a game starts.
//
// MainUI's slots 0-9 are the app's State slots 0-9 (game.state, game.state1...), saved and loaded
// as its Save State and Load State do; MainUI's resume state is game.state.mainui beside them, none
// of the app's slots. MainUI's pause is the app's own Pause (no frames run, so no sound, as behind
// its menu); its resume lifts only a pause it made.

#include "frontend.h"

#ifdef __ANDROID__

#include <errno.h>
#include <jni.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

// ArqStates' commands, and MainUIStateApi.RESUME_SLOT.
enum { MAINUI_SAVE = 1, MAINUI_LOAD = 2, MAINUI_RESUME = -1 };
enum { ERROR_SIZE = 160, STATE_PATH_SIZE = FILE_SIZE + 16 };

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t answered = PTHREAD_COND_INITIALIZER;
// The save or load asked for (0 for none), its number, the number answered last and its answer: an
// error in words, or "" and the state's file.
static int asked, askedSlot;
static unsigned askNumber, answerNumber;
static char answerError[ERROR_SIZE];
static char answerPath[STATE_PATH_SIZE];
// The game's states without their ending (the state folder and the game's name), for slot times.
static char statesOf[FILE_SIZE];
// MainUI's pause asked for: the number of the last ask and the one the app's thread has taken.
static unsigned pauseSeen;
static atomic_uint pauseNumber;
static atomic_bool pauseWanted;
static atomic_bool askPending;
// Look for a game MainUI launched (ArqStates.takeLaunch): at the first pass, then when told.
static atomic_bool launchPending = true;
// What the app's thread saw last: a game running, ready for a state (its frames have run and its
// menu is closed), and when (CLOCK_MONOTONIC, ms).
static atomic_bool gameOn, gameReady;
static atomic_llong lastPass;

// The app's thread's own.
static bool pausedHere;
static int passesRun;
static unsigned pauseTaken;

static long long nowMs(void) {
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return (long long) t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static struct timespec deadline(int ms) {
	struct timespec t;
	clock_gettime(CLOCK_REALTIME, &t);
	t.tv_sec += ms / 1000;
	t.tv_nsec += (long) (ms % 1000) * 1000000;
	if (t.tv_nsec >= 1000000000) {
		++t.tv_sec;
		t.tv_nsec -= 1000000000;
	}
	return t;
}

// A slot's file, as play.c names the app's; MainUI's resume state is game.state.mainui.
static void slotPath(char out[STATE_PATH_SIZE], const char* states, int slot) {
	if (slot == MAINUI_RESUME) {
		snprintf(out, STATE_PATH_SIZE, "%s.state.mainui", states);
	} else if (slot == 0) {
		snprintf(out, STATE_PATH_SIZE, "%s.state", states);
	} else {
		snprintf(out, STATE_PATH_SIZE, "%s.state%d", states, slot);
	}
}

static jclass statesClass(JNIEnv* env) {
	jclass const found = (*env)->FindClass(env, "io/github/mainui/stateapi/ArqStates");
	if (!found && (*env)->ExceptionCheck(env)) {
		(*env)->ExceptionClear(env);
	}
	return found;
}

static bool saveResume(const char* path) {
	size_t const size = retro_serialize_size();
	void* const data = size ? malloc(size) : NULL;
	bool const saved = data && coreSerialize(data, size) && writeFile(path, data, size);
	free(data);
	return saved;
}

// As loadState does, without its Undo Load State (as for the app's own state loaded on start).
static bool loadResume(const char* path) {
	size_t size;
	void* const data = readFile(path, &size);
	bool const loaded = data && coreUnserialize(data, size);
	free(data);
	if (loaded) {
		undoForget();
		rewindReset();
		cheevosReset();
	}
	return loaded;
}

// A save or load, refused where the app's own Save State and Load State are.
static void carryOut(int command, int slot, char error[ERROR_SIZE], char path[STATE_PATH_SIZE]) {
	bool const save = command == MAINUI_SAVE;
	char states[FILE_SIZE];
	snprintf(states, sizeof(states), "%s/%s", stateDirectory, app.gameName);
	slotPath(path, states, slot);
	struct stat st;
	if (!app.loaded || app.noCartridge) {
		snprintf(error, ERROR_SIZE, "no game is running");
	} else if (!app.states) {
		snprintf(error, ERROR_SIZE, "%s can't save states of this game", APP_NAME);
	} else if (cheevosHardcore()) {
		snprintf(error, ERROR_SIZE, "Hardcore mode is on: save states are off");
	} else if (netRunning()) {
		snprintf(error, ERROR_SIZE, "states can't be %s during netplay", save ? "saved" : "loaded");
	} else if (slot != MAINUI_RESUME && (slot < 0 || slot >= SLOTS)) {
		snprintf(error, ERROR_SIZE, "no slot %d", slot);
	} else if (save && slot == MAINUI_RESUME && (app.hostsGame || netInHostsGame())) {
		snprintf(error, ERROR_SIZE, "%s keeps no state of the host's game", APP_NAME);
	} else if (save) {
		if (!(slot == MAINUI_RESUME ? saveResume(path) : saveState(slot))) {
			snprintf(error, ERROR_SIZE, "the state couldn't be written");
		}
	} else if (stat(path, &st)) {
		snprintf(error, ERROR_SIZE, "slot %d is empty", slot);
	} else if (!(slot == MAINUI_RESUME ? loadResume(path) : loadState(slot))) {
		snprintf(error, ERROR_SIZE, "the state didn't load");
	}
	if (!save || error[0]) {
		path[0] = '\0';
	}
}

// The game MainUI launched, if there is one: loaded as one named on the command line is.
static void takeLaunch(JNIEnv* env) {
	jclass const states = statesClass(env);
	jmethodID const take = states ? (*env)->GetStaticMethodID(env, states, "takeLaunch", "()Ljava/lang/String;") : NULL;
	jstring const game = take ? (jstring) (*env)->CallStaticObjectMethod(env, states, take) : NULL;
	if ((*env)->ExceptionCheck(env)) {
		(*env)->ExceptionClear(env);
	}
	if (states) {
		(*env)->DeleteLocalRef(env, states);
	}
	if (!game) {
		return;
	}
	const char* const path = (*env)->GetStringUTFChars(env, game, NULL);
	if (path && loadGame(path)) {
		uiCloseMenu();
	} else {
		uiOpenMenu();
	}
	if (path) {
		(*env)->ReleaseStringUTFChars(env, game, path);
	}
	(*env)->DeleteLocalRef(env, game);
}

void mainuiGameStarted(void) {
	pthread_mutex_lock(&lock);
	snprintf(statesOf, sizeof(statesOf), "%s/%s", stateDirectory, app.gameName);
	pthread_mutex_unlock(&lock);
	passesRun = 0;
	pausedHere = false;
	atomic_store(&pauseWanted, false);
	atomic_store(&gameReady, false);
	atomic_store(&gameOn, true);
	// MainUIStateApi.attach: commands go to this game from now on.
	JNIEnv* const env = SDL_AndroidGetJNIEnv();
	jclass const states = env ? statesClass(env) : NULL;
	jmethodID const started = states ? (*env)->GetStaticMethodID(env, states, "started", "()V") : NULL;
	if (started) {
		(*env)->CallStaticVoidMethod(env, states, started);
	}
	if (env && (*env)->ExceptionCheck(env)) {
		(*env)->ExceptionClear(env);
	}
	if (states) {
		(*env)->DeleteLocalRef(env, states);
	}
}

void mainuiPass(void) {
	if (atomic_exchange(&launchPending, false)) {
		JNIEnv* const env = SDL_AndroidGetJNIEnv();
		if (env) {
			takeLaunch(env);
		}
	}

	// MainUI's pause, where the game isn't paused already (by the user's Pause). Netplay runs on
	// behind MainUI's menu, as behind the app's.
	unsigned const pauseAsk = atomic_load(&pauseNumber);
	bool const on = app.loaded && !app.noCartridge;
	bool const want = on && atomic_load(&pauseWanted);
	if (want && !pausedHere && !app.paused && !netRunning()) {
		app.paused = true;
		pausedHere = true;
	} else if (!want && pausedHere) {
		pausedHere = false;
		app.paused = false;
	}
	if (pauseAsk != pauseTaken) {
		pauseTaken = pauseAsk;
		pthread_mutex_lock(&lock);
		pauseSeen = pauseAsk;
		pthread_cond_broadcast(&answered);
		pthread_mutex_unlock(&lock);
	}

	// Ready once its frames have run (this pass runs them unless it's paused or in the menu).
	if (on && passesRun < 2 && (!(app.paused || app.menuOpen) || netRunning())) {
		++passesRun;
	}
	atomic_store(&gameOn, on);
	atomic_store(&gameReady, on && !app.menuOpen && passesRun >= 2);
	atomic_store(&lastPass, nowMs());

	if (!atomic_load(&askPending)) {
		return;
	}
	pthread_mutex_lock(&lock);
	int const command = asked, slot = askedSlot;
	unsigned const number = askNumber;
	asked = 0;
	atomic_store(&askPending, false);
	pthread_mutex_unlock(&lock);
	if (!command) {
		return;
	}
	char error[ERROR_SIZE] = "";
	char path[STATE_PATH_SIZE] = "";
	carryOut(command, slot, error, path);
	pthread_mutex_lock(&lock);
	answerNumber = number;
	snprintf(answerError, sizeof(answerError), "%s", error);
	snprintf(answerPath, sizeof(answerPath), "%s", path);
	pthread_cond_broadcast(&answered);
	pthread_mutex_unlock(&lock);
}

// ArqStates' native methods, on MainUIStateApi's threads.

static void throwState(JNIEnv* env, const char* message) {
	jclass const exception = (*env)->FindClass(env, "java/lang/IllegalStateException");
	if (exception) {
		(*env)->ThrowNew(env, exception, message);
	}
}

// Asks the app's thread for a save or load and waits for its answer: the save's file, or an
// IllegalStateException with what went wrong.
JNIEXPORT jstring JNICALL Java_io_github_mainui_stateapi_ArqStates_nativeRun(JNIEnv* env, jclass cls, jint command, jint slot, jint timeoutMs) {
	(void) cls;
	char error[ERROR_SIZE] = "";
	char path[STATE_PATH_SIZE] = "";
	pthread_mutex_lock(&lock);
	unsigned const number = ++askNumber;
	asked = command;
	askedSlot = slot;
	atomic_store(&askPending, true);
	struct timespec const until = deadline(timeoutMs);
	while (answerNumber != number && pthread_cond_timedwait(&answered, &lock, &until) != ETIMEDOUT) {
	}
	bool const done = answerNumber == number;
	if (done) {
		snprintf(error, sizeof(error), "%s", answerError);
		snprintf(path, sizeof(path), "%s", answerPath);
	} else if (askNumber == number) {
		// Not taken yet: withdrawn, so it isn't carried out once no one waits for it.
		asked = 0;
	}
	pthread_mutex_unlock(&lock);
	if (!done) {
		throwState(env, "the game didn't get to it in time");
		return NULL;
	}
	if (error[0]) {
		throwState(env, error);
		return NULL;
	}
	return path[0] ? (*env)->NewStringUTF(env, path) : NULL;
}

// Asks for MainUI's pause (or its end) and waits, at most timeoutMs, for the app's thread to take it;
// one held while the app is in the background takes it as it runs again.
JNIEXPORT jboolean JNICALL Java_io_github_mainui_stateapi_ArqStates_nativePause(JNIEnv* env, jclass cls, jboolean pause, jint timeoutMs) {
	(void) env;
	(void) cls;
	pthread_mutex_lock(&lock);
	atomic_store(&pauseWanted, pause != JNI_FALSE);
	unsigned const number = atomic_fetch_add(&pauseNumber, 1) + 1;
	bool const passing = nowMs() - atomic_load(&lastPass) < 250;
	struct timespec const until = deadline(timeoutMs);
	while (passing && pauseSeen != number && pthread_cond_timedwait(&answered, &lock, &until) != ETIMEDOUT) {
	}
	bool const taken = pauseSeen == number;
	pthread_mutex_unlock(&lock);
	return taken ? JNI_TRUE : JNI_FALSE;
}

JNIEXPORT jboolean JNICALL Java_io_github_mainui_stateapi_ArqStates_nativeRunning(JNIEnv* env, jclass cls) {
	(void) env;
	(void) cls;
	return atomic_load(&gameOn) ? JNI_TRUE : JNI_FALSE;
}

// Ready, and the app's thread is passing (not held in the background, nor loading).
JNIEXPORT jboolean JNICALL Java_io_github_mainui_stateapi_ArqStates_nativeReady(JNIEnv* env, jclass cls) {
	(void) env;
	(void) cls;
	return atomic_load(&gameReady) && nowMs() - atomic_load(&lastPass) < 500 ? JNI_TRUE : JNI_FALSE;
}

// When slot was saved (ms since 1970), 0 when it's empty.
JNIEXPORT jlong JNICALL Java_io_github_mainui_stateapi_ArqStates_nativeSlotTime(JNIEnv* env, jclass cls, jint slot) {
	(void) env;
	(void) cls;
	char path[STATE_PATH_SIZE];
	pthread_mutex_lock(&lock);
	bool const known = statesOf[0] != '\0';
	slotPath(path, statesOf, slot);
	pthread_mutex_unlock(&lock);
	struct stat st;
	if (!known || stat(path, &st)) {
		return 0;
	}
	jlong const ms = (jlong) st.st_mtim.tv_sec * 1000 + st.st_mtim.tv_nsec / 1000000;
	return ms > 0 ? ms : 1;
}

// A game MainUI launched waits in ArqStates: the next pass takes it.
JNIEXPORT void JNICALL Java_io_github_mainui_stateapi_ArqStates_nativeWake(JNIEnv* env, jclass cls) {
	(void) env;
	(void) cls;
	atomic_store(&launchPending, true);
}

#else

void mainuiPass(void) {
}

void mainuiGameStarted(void) {
}

#endif
