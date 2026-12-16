package com.anlandnext.questvr;

import android.app.Activity;
import android.os.Bundle;
import android.util.Log;
import android.view.Gravity;
import android.widget.TextView;

/**
 * Immersive host for the OpenXR bridge.
 *
 * <p>The Activity itself draws nothing: once the XR session reaches RUNNING the
 * runtime composites the projection layer we submit from native code, and this
 * window is no longer visible. If instance/session creation fails, the text
 * below stays on screen (flat panel mode) and mirrors the reason that was also
 * written to logcat under the {@code questvr} tag.
 *
 * <p>Runtime directory (where anland-xr-pose-ext / -input are written) comes
 * from the {@code anland.dir} intent extra, defaulting to the daemon's Android
 * side path {@code /data/local/tmp/awl}. The native side falls back to the app
 * private dir if that path is not writable (an unrooted app usually cannot
 * write /data/local/tmp), and reports the path it actually used.
 */
public class QuestVrActivity extends Activity {
    private static final String TAG = "questvr";
    private static final String DEFAULT_DIR = "/data/local/tmp/awl";

    static {
        System.loadLibrary("questvr");
    }

    private TextView status;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        String dir = getIntent().getStringExtra("anland.dir");
        if (dir == null || dir.isEmpty()) dir = DEFAULT_DIR;

        status = new TextView(this);
        status.setGravity(Gravity.CENTER);
        status.setTextSize(18f);
        status.setText("anland VR bridge\nstarting...\n\nruntime dir: " + dir);
        setContentView(status);

        String fallback = getFilesDir().getAbsolutePath() + "/awl";
        String startup = nativeCreate(this, dir, fallback);
        Log.i(TAG, "nativeCreate: " + startup);
        status.setText("anland VR bridge\n" + startup + "\n\nruntime dir: " + dir
                + "\n\nimmersion only starts when launched from the headset shell;"
                + " details in logcat (" + TAG + ")");
    }

    @Override
    protected void onResume() {
        super.onResume();
        nativeSetActive(true);
    }

    @Override
    protected void onPause() {
        nativeSetActive(false);
        super.onPause();
    }

    @Override
    protected void onDestroy() {
        nativeDestroy(this);
        super.onDestroy();
    }

    /** Called from the bridge thread when the runtime ended the session. */
    private void onBridgeExit() {
        runOnUiThread(this::finish);
    }

    /** Starts the OpenXR thread; returns a one-line status for the panel. */
    private static native String nativeCreate(Activity activity, String runtimeDir,
                                             String fallbackDir);

    /** Focus follow: the runtime also pauses the session, this only stops drawing. */
    private static native void nativeSetActive(boolean active);

    /** Stops the bridge, unless a newer Activity has taken it over. */
    private static native void nativeDestroy(Activity activity);
}
