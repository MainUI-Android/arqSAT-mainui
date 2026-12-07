package io.github.mainui.stateapi;

import android.app.Activity;
import android.content.Context;

/**
 * The Arqulation emulators' side of the MainUI State API ({@link MainUIStateApi}), the same in each:
 * their app (Arqulators' SDL app) carries every command out on its own thread, between two passes of
 * its main loop (mainui.c, these native methods), and this waits for it. MainUI's slots 0-9 are the
 * app's State slots 0-9; its resume state is a file of its own beside them (game.state.mainui).
 * Pause is the app's own Pause, which stops its frames and so its sound, as its menu does.
 */
public final class ArqStates implements MainUIStateApi.Emulator {
    static final ArqStates INSTANCE = new ArqStates();

    private static final int SAVE = 1, LOAD = 2;
    private static final int SLOTS = 10;
    /** How long a save or load waits for the app's thread. */
    private static final int TIMEOUT_MS = 30_000;
    /** How long a pause or resume waits to be taken (one held in the background is taken later). */
    private static final int PAUSE_WAIT_MS = 500;

    /** The game MainUI launched (ArqLaunch), until the app's thread takes it. */
    private static String launched;
    /** The app's activity its game started in: none of it counts once it's gone. */
    private static volatile Activity activity;

    private ArqStates() {}

    /** From the app's thread (mainui.c): a game started. */
    static void started() {
        Context c = org.libsdl.app.SDL.getContext();
        activity = c instanceof Activity ? (Activity) c : null;
        MainUIStateApi.attach(INSTANCE);
    }

    /** MainUI launched [game]: the app's thread loads it as it next passes. */
    static void launch(String game) {
        synchronized (ArqStates.class) { launched = game; }
        // (The game before it doesn't count: commands wait for this one.)
        MainUIStateApi.detach(INSTANCE);
        try {
            nativeWake();
        } catch (UnsatisfiedLinkError notYet) {
            // The app hasn't started: its first pass looks.
        }
    }

    /** From the app's thread: the game MainUI launched, once; null for none. */
    static synchronized String takeLaunch() {
        String game = launched;
        launched = null;
        return game;
    }

    @Override
    public boolean isRunning() {
        Activity a = activity;
        return a != null && a == org.libsdl.app.SDL.getContext() && !a.isFinishing() && !a.isDestroyed() && nativeRunning();
    }

    @Override
    public boolean isReady() { return isRunning() && nativeReady(); }

    @Override
    public int slotCount() { return SLOTS; }

    @Override
    public String save(int slot) { return nativeRun(SAVE, slot, TIMEOUT_MS); }

    @Override
    public void load(int slot) { nativeRun(LOAD, slot, TIMEOUT_MS); }

    @Override
    public long slotTime(int slot) { return nativeSlotTime(slot); }

    @Override
    public boolean pause() {
        nativePause(true, PAUSE_WAIT_MS);
        return true;
    }

    @Override
    public void resume() { nativePause(false, PAUSE_WAIT_MS); }

    private static native String nativeRun(int command, int slot, int timeoutMs);
    private static native boolean nativePause(boolean pause, int timeoutMs);
    private static native boolean nativeRunning();
    private static native boolean nativeReady();
    private static native long nativeSlotTime(int slot);
    private static native void nativeWake();
}
