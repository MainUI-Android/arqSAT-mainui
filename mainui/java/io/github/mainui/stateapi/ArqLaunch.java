package io.github.mainui.stateapi;

import android.app.Activity;
import android.content.Intent;
import android.net.Uri;
import android.os.Bundle;
import android.provider.DocumentsContract;

/**
 * How MainUI starts a game in the app (whose own activities take none): the game's path as the extra
 * {@link #EXTRA_ROM}, or a file or shared storage document uri as the data, and optionally
 * {@link MainUIStateApi#EXTRA_LOAD_SLOT}. The app is then started as its icon starts it, and its thread
 * loads the game (mainui.c), as one named on its command line.
 */
public final class ArqLaunch extends Activity {
    public static final String EXTRA_ROM = "ROM";

    @Override
    protected void onCreate(Bundle state) {
        super.onCreate(state);
        Intent intent = getIntent();
        String game = gameOf(intent);
        if (game != null) {
            ArqStates.launch(game);
            MainUIStateApi.onLaunch(intent, 1000);
        }
        Intent app = getPackageManager().getLaunchIntentForPackage(getPackageName());
        if (app != null) startActivity(app);
        finish();
    }

    private static String gameOf(Intent intent) {
        String rom = intent.getStringExtra(EXTRA_ROM);
        if (rom != null && !rom.isEmpty()) return rom;
        Uri data = intent.getData();
        if (data == null) return null;
        if ("file".equals(data.getScheme())) return data.getPath();
        // The shared storage's documents ("primary:ROMs/nes/game.nes"), read by their path: the app
        // has all files access.
        if ("content".equals(data.getScheme()) && "com.android.externalstorage.documents".equals(data.getAuthority())) {
            try {
                String id = DocumentsContract.getDocumentId(data);
                int colon = id.indexOf(':');
                if (colon < 0) return null;
                String volume = id.substring(0, colon);
                return ("primary".equals(volume) ? "/storage/emulated/0" : "/storage/" + volume) + "/" + id.substring(colon + 1);
            } catch (IllegalArgumentException notADocument) {
                return null;
            }
        }
        return null;
    }
}
