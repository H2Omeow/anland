package com.anlandnext.questvr;

import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.os.Handler;
import android.os.Looper;
import android.util.Log;
import android.view.KeyEvent;
import android.view.Surface;

import java.util.ArrayList;

/**
 * Full PC keyboard on a quad under the desktop. The native side owns the layer
 * and the ray; this class paints the Surface (Canvas, repainted when something
 * changes) and turns trigger presses on keys into evdev key events.
 *
 * <p>A key goes down with the trigger and comes up with it, so holding the
 * trigger holds the key (W to walk). Shift, Ctrl, Alt and Win latch instead,
 * because one ray cannot hold two keys: one click = held for the next key
 * (blue), a second click = locked until clicked again (orange). Caps Lock
 * toggles.
 *
 * <p>Layout: the 87-key "tenkeyless" board, in key units (1 u = 80 px of the
 * 1480 x 520 surface), main block 15 u wide, navigation block from 15.5 u.
 */
final class PcKeyboard {
    private static final String TAG = "questvr";

    interface Sink {
        /** evdev code, pressed/released, Android meta state. */
        void key(int code, boolean down, int meta);
    }

    private static final int W = 1480, H = 520;
    private static final float U = 80f, TOP = 20f, PAD = 4f;

    private static final int MOD_NONE = 0, MOD_SHIFT = 1, MOD_CTRL = 2, MOD_ALT = 3, MOD_WIN = 4;
    private static final int KEY_CAPSLOCK = 58;

    private static final class Key {
        final String label, upper;   // upper: shifted symbol shown small, or null
        final int code, mod;
        final RectF r;

        Key(String label, String upper, int code, int mod, float x, int row, float w) {
            this.label = label;
            this.upper = upper;
            this.code = code;
            this.mod = mod;
            float y = TOP + row * U;
            r = new RectF(x * U + PAD, y + PAD, (x + w) * U - PAD, y + U - PAD);
        }
    }

    private final ArrayList<Key> keys = new ArrayList<>();
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final Sink sink;
    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private Surface surface;
    private int w = W, h = H;

    /** Per modifier kind: 0 off, 1 held for the next key, 2 locked. */
    private final int[] modState = new int[5];
    /** Per modifier kind: the evdev code (left or right key) that is down. */
    private final int[] modCode = new int[5];
    private boolean caps;
    private Key hover, pressed;

    PcKeyboard(Sink sink) {
        this.sink = sink;
        build();
    }

    // ------------------------------------------------------------ layout --

    private float x;
    private int row;

    private void add(String label, String upper, int code, float width) {
        keys.add(new Key(label, upper, code, MOD_NONE, x, row, width));
        x += width;
    }

    private void mod(String label, int code, int kind, float width) {
        keys.add(new Key(label, null, code, kind, x, row, width));
        x += width;
    }

    /** Keys whose label is a character, with the shifted one above it. */
    private void chars(String plain, String shifted, int firstCode) {
        for (int i = 0; i < plain.length(); i++) {
            char c = plain.charAt(i);
            boolean letter = Character.isLetter(c);
            add(letter ? String.valueOf(Character.toUpperCase(c)) : String.valueOf(c),
                    letter ? null : String.valueOf(shifted.charAt(i)), firstCode + i, 1f);
        }
    }

    private void build() {
        row = 0; x = 0f;
        add("Esc", null, 1, 1f);
        x += 1f;
        for (int i = 0; i < 4; i++) add("F" + (i + 1), null, 59 + i, 1f);
        x += 0.5f;
        for (int i = 4; i < 8; i++) add("F" + (i + 1), null, 59 + i, 1f);
        x += 0.5f;
        add("F9", null, 67, 1f);
        add("F10", null, 68, 1f);
        add("F11", null, 87, 1f);
        add("F12", null, 88, 1f);
        x = 15.5f;
        add("PrtSc", null, 99, 1f);
        add("ScrLk", null, 70, 1f);
        add("Pause", null, 119, 1f);

        row = 1; x = 0f;
        add("`", "~", 41, 1f);
        chars("1234567890-=", "!@#$%^&*()_+", 2);
        add("Back", null, 14, 2f);
        x = 15.5f;
        add("Ins", null, 110, 1f);
        add("Home", null, 102, 1f);
        add("PgUp", null, 104, 1f);

        row = 2; x = 0f;
        add("Tab", null, 15, 1.5f);
        chars("qwertyuiop[]", "QWERTYUIOP{}", 16);
        add("\\", "|", 43, 1.5f);
        x = 15.5f;
        add("Del", null, 111, 1f);
        add("End", null, 107, 1f);
        add("PgDn", null, 109, 1f);

        row = 3; x = 0f;
        add("Caps", null, KEY_CAPSLOCK, 1.75f);
        chars("asdfghjkl;'", "ASDFGHJKL:\"", 30);
        add("Enter", null, 28, 2.25f);

        row = 4; x = 0f;
        mod("Shift", 42, MOD_SHIFT, 2.25f);
        chars("zxcvbnm,./", "ZXCVBNM<>?", 44);
        mod("Shift", 54, MOD_SHIFT, 2.75f);
        x = 16.5f;
        add("↑", null, 103, 1f);

        row = 5; x = 0f;
        mod("Ctrl", 29, MOD_CTRL, 1.25f);
        mod("Win", 125, MOD_WIN, 1.25f);
        mod("Alt", 56, MOD_ALT, 1.25f);
        add("Space", null, 57, 6.25f);
        mod("Alt", 100, MOD_ALT, 1.25f);
        mod("Win", 126, MOD_WIN, 1.25f);
        add("Menu", null, 127, 1.25f);
        mod("Ctrl", 97, MOD_CTRL, 1.25f);
        x = 15.5f;
        add("←", null, 105, 1f);
        add("↓", null, 108, 1f);
        add("→", null, 106, 1f);
    }

    // ------------------------------------------------------------- state --

    /** Android meta state of the modifiers that are down now (any thread reads a snapshot). */
    synchronized int meta() {
        int m = 0;
        if (modState[MOD_SHIFT] != 0) m |= KeyEvent.META_SHIFT_ON | KeyEvent.META_SHIFT_LEFT_ON;
        if (modState[MOD_CTRL] != 0) m |= KeyEvent.META_CTRL_ON | KeyEvent.META_CTRL_LEFT_ON;
        if (modState[MOD_ALT] != 0) m |= KeyEvent.META_ALT_ON | KeyEvent.META_ALT_LEFT_ON;
        if (modState[MOD_WIN] != 0) m |= KeyEvent.META_META_ON | KeyEvent.META_META_LEFT_ON;
        if (caps) m |= KeyEvent.META_CAPS_LOCK_ON;
        return m;
    }

    /** Any thread. */
    void surfaceReady(Surface s, int width, int height) {
        ui.post(() -> {
            surface = s;
            w = width;
            h = height;
            draw();
        });
    }

    /**
     * Any thread: 0 = ray moved to (u, v), 2 = ray left, 3 = trigger down at
     * (u, v), 4 = trigger up (wherever the ray is).
     */
    void pointer(int action, float u, float v) {
        ui.post(() -> {
            Key k = action == 2 || action == 4 ? hover : keyAt(u * W, v * H);
            switch (action) {
            case 0:
            case 2:
                if (action == 2) k = null;
                if (k != hover) {
                    hover = k;
                    draw();
                }
                break;
            case 3:
                if (k != null) press(k);
                break;
            case 4:
                release();
                break;
            default:
                break;
            }
        });
    }

    /** UI thread: the keyboard is being hidden, nothing may stay down. */
    void releaseAll() {
        release();
        synchronized (this) {
            for (int kind = 1; kind < modState.length; kind++) {
                if (modState[kind] == 0) continue;
                modState[kind] = 0;
                sink.key(modCode[kind], false, meta());
            }
        }
        hover = null;
        draw();
    }

    private Key keyAt(float px, float py) {
        for (Key k : keys)
            if (k.r.contains(px, py)) return k;
        return null;
    }

    private void press(Key k) {
        if (k.mod != MOD_NONE) {
            synchronized (this) {
                int st = modState[k.mod];
                if (st == 0) {
                    modState[k.mod] = 1;
                    modCode[k.mod] = k.code;
                    sink.key(k.code, true, meta());
                } else if (st == 1) {
                    modState[k.mod] = 2;
                } else {
                    modState[k.mod] = 0;
                    sink.key(modCode[k.mod], false, meta());
                }
            }
            Log.i(TAG, "pc keyboard: modifier " + k.label + " -> " + modState[k.mod]);
            draw();
            return;
        }
        if (pressed != null) release();
        pressed = k;
        if (k.code == KEY_CAPSLOCK) caps = !caps;
        sink.key(k.code, true, meta());
        draw();
    }

    /** The key held by the trigger comes up; latched (not locked) modifiers go with it. */
    private void release() {
        Key k = pressed;
        if (k == null) return;
        pressed = null;
        sink.key(k.code, false, meta());
        synchronized (this) {
            for (int kind = 1; kind < modState.length; kind++) {
                if (modState[kind] != 1) continue;
                modState[kind] = 0;
                sink.key(modCode[kind], false, meta());
            }
        }
        draw();
    }

    // -------------------------------------------------------------- draw --

    private void draw() {
        Surface s = surface;
        if (s == null || !s.isValid()) return;
        Canvas c;
        try {
            c = s.lockCanvas(null);
        } catch (Exception e) {
            Log.w(TAG, "pc keyboard: lockCanvas failed: " + e);
            return;
        }
        try {
            c.save();
            c.scale(w / (float) W, h / (float) H);
            c.drawColor(0xFF14161C);
            for (Key k : keys) {
                int fill = 0xFF242833;
                if (k.mod != MOD_NONE && modState[k.mod] == 1) fill = 0xFF2F6FED;
                if (k.mod != MOD_NONE && modState[k.mod] == 2) fill = 0xFFD9821E;
                if (k.code == KEY_CAPSLOCK && caps) fill = 0xFF2F6FED;
                if (k == pressed) fill = 0xFF5B90FF;
                paint.setStyle(Paint.Style.FILL);
                paint.setColor(fill);
                c.drawRoundRect(k.r, 10f, 10f, paint);
                if (k == hover) {
                    paint.setStyle(Paint.Style.STROKE);
                    paint.setStrokeWidth(4f);
                    paint.setColor(0xFFE6EAF2);
                    c.drawRoundRect(k.r, 10f, 10f, paint);
                }
                paint.setStyle(Paint.Style.FILL);
                paint.setTypeface(Typeface.DEFAULT_BOLD);
                paint.setTextAlign(Paint.Align.CENTER);
                paint.setColor(0xFFF2F4F8);
                boolean shiftOn = modState[MOD_SHIFT] != 0;
                if (k.upper != null) {
                    paint.setTextSize(22f);
                    paint.setColor(shiftOn ? 0xFFF2F4F8 : 0xFF8B93A7);
                    c.drawText(k.upper, k.r.centerX(), k.r.top + 28f, paint);
                    paint.setTextSize(28f);
                    paint.setColor(shiftOn ? 0xFF8B93A7 : 0xFFF2F4F8);
                    c.drawText(k.label, k.r.centerX(), k.r.bottom - 14f, paint);
                } else {
                    paint.setTextSize(k.label.length() > 3 ? 22f : 28f);
                    Paint.FontMetrics fm = paint.getFontMetrics();
                    c.drawText(k.label, k.r.centerX(), k.r.centerY() - (fm.ascent + fm.descent) / 2f,
                            paint);
                }
            }
            c.restore();
        } finally {
            try {
                s.unlockCanvasAndPost(c);
            } catch (Exception e) {
                Log.w(TAG, "pc keyboard: post failed: " + e);
            }
        }
    }
}
