package com.anlandnext.questvr;

import android.app.Activity;
import android.content.ClipData;
import android.content.ClipboardManager;
import android.content.SharedPreferences;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.SystemClock;
import android.os.Bundle;
import android.util.Log;
import android.view.Gravity;
import android.view.KeyEvent;
import android.view.Surface;
import android.widget.FrameLayout;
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
 *
 * <p>Desktop quad: when the daemon ({@code anland.host}) is running, one of its
 * windows is shown on a quad layer in front of the user and the controller ray
 * drives its pointer. Intent extras, all optional:
 * <ul>
 *   <li>{@code anland.window} (string) title substring of the window to show;
 *       default is the first nested desktop compositor, else the first window</li>
 *   <li>{@code anland.desk.w} / {@code anland.desk.h} (int) pixel size the window
 *       is resized to, default 1920x1080</li>
 *   <li>{@code anland.desk.width} (float) quad width in metres, default 2.4</li>
 *   <li>{@code anland.desk.dist} (float) distance in metres, default 2.0</li>
 *   <li>{@code anland.desk.flip} (boolean) vertical flip of the quad's image,
 *       default true (the Meta compositor shows the daemon's frames upside down
 *       otherwise)</li>
 *   <li>{@code anland.desk} (boolean) false turns the quad off</li>
 *   <li>{@code anland.audio} (string) "host:port" of the desktop's PCM stream
 *       (see {@link DesktopAudio}), "off" for none; remembered for launches
 *       without the extra (from the headset's app library)</li>
 * </ul>
 *
 * <p>Controllers on the quad: trigger = left button, A/X = right button, stick =
 * wheel, squeeze held = pick the quad up and move it (stick: distance and
 * size), Y = put it back in front of the eyes, B = system keyboard. Keys typed
 * there, and those of a paired physical keyboard, go to the window.
 *
 * <p>A panel to the right of the quad ({@link DesktopPanel}) picks what is
 * behind it — passthrough, a virtual scene or black, remembered between
 * launches — and has buttons for typing the Android clipboard into the window,
 * the system keyboard, a PC keyboard under the quad ({@link PcKeyboard}), look
 * mode and recentring, and the desktop's resolution (scaled down from
 * {@code anland.desk.w} x {@code anland.desk.h} to lighten the load; a change is
 * undone unless confirmed, a kept one is remembered).
 *
 * <p>Look mode (a game locked the pointer, or the panel's switch): right stick
 * turns the view, left stick walks with W/A/S/D and its click is Space.
 */
public class QuestVrActivity extends Activity {
    private static final String TAG = "questvr";
    private static final String DEFAULT_DIR = "/data/local/tmp/awl";

    static {
        System.loadLibrary("questvr");
    }

    private TextView status;
    private DesktopLink desktop;
    private DesktopKeys keys;
    private DesktopAudio audio;
    private DesktopPanel panel;
    private SharedPreferences prefs;
    /** Key events leave on their own thread, paced: a pasted page is thousands
     *  of oneway binder calls, more than the daemon's buffer takes at once. */
    private HandlerThread keyThread;
    private Handler keyQueue;
    private int keyCount;
    private PcKeyboard pc;
    private boolean pcShown;
    private int capture;

    /** Resolution steps, percent of the launch size. */
    private static final int[] SCALES = {100, 90, 80, 75, 67, 50};
    private int baseW, baseH;
    private int scaleIdx;        // applied now
    private int scaleBefore = -1;   // applied before a change that waits for confirmation

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        String dir = getIntent().getStringExtra("anland.dir");
        if (dir == null || dir.isEmpty()) dir = DEFAULT_DIR;

        status = new TextView(this);
        status.setGravity(Gravity.CENTER);
        status.setTextSize(18f);
        status.setText("anland VR bridge\nstarting...\n\nruntime dir: " + dir);
        FrameLayout root = new FrameLayout(this);
        root.addView(status);
        keyThread = new HandlerThread("desk-keys");
        keyThread.start();
        keyQueue = new Handler(keyThread.getLooper());
        keys = new DesktopKeys(this, this::sendKey);
        pc = new PcKeyboard(this::sendKey);
        prefs = getPreferences(MODE_PRIVATE);
        panel = new DesktopPanel(new DesktopPanel.Actions() {
            @Override
            public void environment(int mode) {
                nativeSetEnvironment(mode);
            }

            @Override
            public void paste() {
                pasteClipboard();
            }

            @Override
            public void keyboard() {
                keys.toggle();
            }

            @Override
            public void pcKeyboard() {
                pcShown = !pcShown;
                if (!pcShown) pc.releaseAll();
                nativeShowKeyboard(pcShown);
                showToggles();
            }

            @Override
            public void look() {
                // The nested KWin passes a game's pointer lock out to us only while it holds
                // the host pointer, and it takes/gives that back on a Right Ctrl tap. Once it
                // holds it the daemon reports capture mode 2 and look mode follows by itself.
                // The daemon takes evdev codes: 97 = KEY_RIGHTCTRL.
                sendKey(97, true, KeyEvent.META_CTRL_ON | KeyEvent.META_CTRL_RIGHT_ON);
                sendKey(97, false, 0);
                panel.note(capture == 2
                        ? "已发右 Ctrl：放开鼠标，扳机射线回到点选"
                        : "已发右 Ctrl：抓取鼠标。右摇杆转视角，左摇杆走路，扳机左键，A 右键；再点一次放开");
            }

            @Override
            public void resolution(int step) {
                int next = Math.max(0, Math.min(SCALES.length - 1, scaleIdx - step));
                if (next == scaleIdx) return;
                scaleBefore = scaleIdx;
                applyScale(next);
                int[] wh = size(next);
                panel.askConfirm(SCALES[next] + "%  " + wh[0] + "×" + wh[1]);
            }

            @Override
            public void confirm(boolean keep) {
                if (scaleBefore < 0) return;
                if (keep) {
                    prefs.edit().putInt("scale", SCALES[scaleIdx]).apply();
                    Log.i(TAG, "resolution: kept " + SCALES[scaleIdx] + "%");
                } else {
                    applyScale(scaleBefore);
                }
                scaleBefore = -1;
            }

            @Override
            public void enter() {
                keys.enter();
            }

            @Override
            public void recenter() {
                nativeRecenter();
            }

            @Override
            public void showGame() {
                nativeShowGame(true);
            }
        });
        nativeSetEnvironment(prefs.getInt("env", DesktopPanel.ENV_PASSTHROUGH));
        root.addView(keys, new FrameLayout.LayoutParams(1, 1));
        setContentView(root);

        if (getIntent().getBooleanExtra("anland.desk", true)) {
            desktop = new DesktopLink(new DesktopLink.Listener() {
                @Override
                public void onDesktopWindow(long id, String title) {
                    nativeDesktopWindow(id);
                }

                @Override
                public void onCapture(int mode) {
                    capture = mode;
                    nativeSetCapture(mode);
                    showToggles();
                }
            }, getIntent().getStringExtra("anland.window"));
            baseW = getIntent().getIntExtra("anland.desk.w", 1920);
            baseH = getIntent().getIntExtra("anland.desk.h", 1080);
            int saved = prefs.getInt("scale", 100);
            scaleIdx = 0;
            for (int i = 0; i < SCALES.length; i++) if (SCALES[i] == saved) scaleIdx = i;
            int[] wh = size(scaleIdx);
            showResolution();
            showToggles();
            nativeConfigureDesktop(wh[0], wh[1],
                    getIntent().getFloatExtra("anland.desk.width", 2.4f),
                    getIntent().getFloatExtra("anland.desk.dist", 2.0f),
                    getIntent().getBooleanExtra("anland.desk.flip", true));
        } else {
            nativeConfigureDesktop(0, 0, 0f, 0f, false);
        }

        String sound = getIntent().getStringExtra("anland.audio");
        if (sound != null) prefs.edit().putString("audio", sound).apply();
        else sound = prefs.getString("audio", null);
        if (desktop != null && sound != null && !sound.isEmpty() && !"off".equals(sound))
            audio = new DesktopAudio(sound);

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
        if (audio != null) audio.start();
        nativeSetActive(true);
    }

    @Override
    protected void onPause() {
        nativeSetActive(false);
        if (audio != null) audio.stop();
        super.onPause();
    }

    @Override
    protected void onDestroy() {
        nativeDestroy(this);
        if (keyThread != null) keyThread.quitSafely();
        super.onDestroy();
    }

    /** Called from the bridge thread when the runtime ended the session. */
    private void onBridgeExit() {
        runOnUiThread(this::finish);
    }

    /** Bridge thread: the quad's swapchain surface exists, find a window for it. */
    private void desktopSurfaceReady(Surface surface, int w, int h) {
        DesktopLink d = desktop;
        if (d != null) d.start(surface, w, h);
    }

    /** Bridge thread: pointer event from the controller ray (AWL_IN_PTR_*). */
    private void desktopInput(int type, int code, float x, float y, float v1, float v2) {
        DesktopLink d = desktop;
        if (d != null) d.input(type, code, x, y, v1, v2);
    }

    /** Bridge thread: the panel's swapchain surface exists. */
    private void panelSurfaceReady(Surface surface, int w, int h) {
        panel.surfaceReady(surface, w, h);
    }

    /** Bridge thread: ray on the panel (0 move, 1 click, 2 left). */
    private void panelPointer(int action, float u, float v) {
        panel.pointer(action, u, v);
    }

    /** Bridge thread: the background that is really on now. */
    /** Render thread: VR game stream 0 none, 1 connected (desktop shown), 2 game shown. */
    private void gameState(int state) {
        Log.i(TAG, "game stream state " + state);
        panel.gameState(state);
    }

    private void environmentState(int mode, boolean passthroughOk) {
        prefs.edit().putInt("env", mode).apply();
        panel.state(mode, passthroughOk);
    }

    /** UI thread: types the Android clipboard's text into the window. */
    private void pasteClipboard() {
        CharSequence text = null;
        try {
            ClipboardManager cm = (ClipboardManager) getSystemService(CLIPBOARD_SERVICE);
            ClipData clip = cm != null ? cm.getPrimaryClip() : null;
            if (clip != null && clip.getItemCount() > 0) text = clip.getItemAt(0).coerceToText(this);
        } catch (Exception e) {
            Log.w(TAG, "clipboard: " + e);
        }
        if (text == null || text.length() == 0) {
            panel.note("剪贴板是空的");
            return;
        }
        if (text.length() > 20000) text = text.subSequence(0, 20000);
        int miss = keys.type(text);
        Log.i(TAG, "clipboard: typed " + (text.length() - miss) + " of " + text.length() + " characters");
        panel.note(miss == 0 ? "已粘贴 " + text.length() + " 个字符"
                : "已粘贴 " + (text.length() - miss) + " 个，" + miss + " 个打不出");
    }

    /** Bridge thread: B was pressed, show (or hide) the system keyboard. */
    private void desktopKeyboard() {
        runOnUiThread(() -> keys.toggle());
    }

    @Override
    public boolean dispatchKeyEvent(KeyEvent ev) {
        if (desktop != null && keys != null && keys.key(ev)) return true;
        return super.dispatchKeyEvent(ev);
    }

    /** Keys of every source (system keyboard, PC keyboard, sticks) leave paced, in order. */
    private void sendKey(int code, boolean down, int meta) {
        keyQueue.post(() -> {
            DesktopLink d = desktop;
            if (d != null) d.key(code, down, meta);
            if ((++keyCount & 7) == 0) SystemClock.sleep(4);
        });
    }

    /** Bridge thread: a key from the sticks in look mode (W/A/S/D, Space). */
    private void desktopKey(int code, boolean down) {
        sendKey(code, down, pc.meta());
    }

    /** Bridge thread: the PC keyboard's swapchain surface exists. */
    private void keyboardSurfaceReady(Surface surface, int w, int h) {
        pc.surfaceReady(surface, w, h);
    }

    /** Bridge thread: ray on the PC keyboard (0 move, 2 left, 3 trigger down, 4 up). */
    private void keyboardPointer(int action, float u, float v) {
        pc.pointer(action, u, v);
    }

    /** Desktop size at a resolution step: kept to even pixels, aspect of the launch size. */
    private int[] size(int idx) {
        int w = Math.round(baseW * SCALES[idx] / 100f / 8f) * 8;
        int h = Math.round(w * (float) baseH / baseW / 2f) * 2;
        return new int[] {w, h};
    }

    private void applyScale(int idx) {
        scaleIdx = idx;
        int[] wh = size(idx);
        Log.i(TAG, "resolution: " + SCALES[idx] + "% = " + wh[0] + "x" + wh[1]);
        nativeResizeDesktop(wh[0], wh[1]);
        showResolution();
    }

    private void showResolution() {
        int[] wh = size(scaleIdx);
        panel.resolution(SCALES[scaleIdx] + "%  " + wh[0] + "×" + wh[1], scaleIdx == SCALES.length - 1,
                scaleIdx == 0);
    }

    private void showToggles() {
        panel.toggles(pcShown, capture);
    }

    /** Bridge thread: the session (and with it the swapchain) is going away. */
    private void desktopRelease() {
        DesktopLink d = desktop;
        if (d != null) d.stop();
    }

    /**
     * Desktop quad parameters; w == 0 disables it. Must run before nativeCreate.
     */
    private static native void nativeConfigureDesktop(int w, int h, float widthMetres,
                                                      float distanceMetres, boolean flip);

    /** Background behind the quad: DesktopPanel.ENV_* (any thread). */
    private static native void nativeSetEnvironment(int mode);

    /** Put the quad back in front of the eyes on the next frame (any thread). */
    private static native void nativeRecenter();

    /** true: show the VR game's picture; false: the desktop. */
    private static native void nativeShowGame(boolean on);

    /** PC keyboard quad shown or hidden (any thread). */
    private static native void nativeShowKeyboard(boolean on);

    /** Pointer capture the window asked for: 0 none, 1 confine, 2 lock (any thread). */
    private static native void nativeSetCapture(int mode);


    /** New desktop pixel size, applied by the bridge thread on its next frame. */
    private static native void nativeResizeDesktop(int w, int h);

    /** Window id now shown on the quad, 0 = none (any thread). */
    private static native void nativeDesktopWindow(long id);

    /** Starts the OpenXR thread; returns a one-line status for the panel. */
    private static native String nativeCreate(Activity activity, String runtimeDir,
                                             String fallbackDir);

    /** Focus follow: the runtime also pauses the session, this only stops drawing. */
    private static native void nativeSetActive(boolean active);

    /** Stops the bridge, unless a newer Activity has taken it over. */
    private static native void nativeDestroy(Activity activity);
}
