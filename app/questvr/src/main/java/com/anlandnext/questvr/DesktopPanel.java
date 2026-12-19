package com.anlandnext.questvr;

import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.RectF;
import android.graphics.Typeface;
import android.os.Handler;
import android.os.Looper;
import android.util.Log;
import android.view.Surface;

/**
 * Control panel shown to the right of the desktop quad. The native side owns
 * the quad layer and the ray; this class paints the panel's Surface (plain
 * Canvas, repainted only when something changes) and turns clicks into
 * actions.
 *
 * <p>Top group: what is behind the desktop — passthrough (the real room), a
 * virtual scene, or black. Tools: type the Android clipboard into the desktop,
 * the system keyboard, the PC keyboard under the desktop, an Enter key, look
 * mode (sticks turn the view and walk; also switched on by itself while a game
 * locks the pointer), put the desktop back in front of the eyes. Bottom: the
 * desktop's resolution, smaller to lighten the load; a change has to be
 * confirmed within {@link #CONFIRM_SECONDS} seconds or it is undone.
 */
final class DesktopPanel {
    private static final String TAG = "questvr";

    static final int ENV_BLACK = 0, ENV_PASSTHROUGH = 1, ENV_SCENE = 2;
    static final int CONFIRM_SECONDS = 15;

    interface Actions {
        void environment(int mode);

        void paste();

        void keyboard();

        void pcKeyboard();

        void enter();

        void look();

        void recenter();

        /** -1 = smaller, +1 = larger. */
        void resolution(int step);

        /** The pending resolution is kept (true) or undone (false, also on timeout). */
        void confirm(boolean keep);

        /** Show the VR game's picture instead of the desktop. */
        void showGame();
    }

    /* Design space 400 x 1150, scaled to the real surface. */
    private static final float DW = 400f, DH = 1150f;
    private static final float BTN_X = 26f, BTN_W = 348f, BTN_H = 70f, BTN_STEP = 82f;
    private static final float TOP_ENV = 62f, TOP_TOOLS = 356f, TOP_RES = 986f;

    private static final int B_PASS = 0, B_SCENE = 1, B_BLACK = 2, B_PASTE = 3, B_SYSKBD = 4,
            B_PCKBD = 5, B_ENTER = 6, B_LOOK = 7, B_RECENTER = 8, B_RES_DOWN = 9, B_RES_UP = 10,
            B_KEEP = 11, B_REVERT = 12, B_GAME = 13, B_COUNT = 14;
    private static final int[] ENV_OF = {ENV_PASSTHROUGH, ENV_SCENE, ENV_BLACK};

    private static final RectF[] RECTS = new RectF[B_COUNT];

    static {
        for (int i = 0; i < 3; i++) RECTS[i] = btn(TOP_ENV + i * BTN_STEP);
        for (int i = 0; i < 6; i++) RECTS[B_PASTE + i] = btn(TOP_TOOLS + i * BTN_STEP);
        RECTS[B_RES_DOWN] = new RectF(BTN_X, TOP_RES, BTN_X + 90f, TOP_RES + BTN_H);
        RECTS[B_RES_UP] = new RectF(BTN_X + BTN_W - 90f, TOP_RES, BTN_X + BTN_W, TOP_RES + BTN_H);
        RECTS[B_KEEP] = btn(560f);
        RECTS[B_REVERT] = btn(652f);
        RECTS[B_GAME] = btn(TOP_TOOLS + 6 * BTN_STEP);
    }

    private static RectF btn(float top) {
        return new RectF(BTN_X, top, BTN_X + BTN_W, top + BTN_H);
    }

    private final Handler ui = new Handler(Looper.getMainLooper());
    private final Actions actions;
    private final Paint paint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private Surface surface;
    private int w = (int) DW, h = (int) DH;
    private int env = ENV_BLACK;
    private boolean passthroughOk = true;
    private int hover = -1, pressed = -1;
    private String note = "";
    private boolean pcShown;
    private int capture;
    /** VR game stream: 0 none connected, 1 connected (desktop shown), 2 game shown. */
    private int game;
    private String resolution = "";
    private boolean resMin, resMax;
    /** Confirmation of a resolution change: seconds left, 0 = none pending. */
    private int confirmLeft;
    private String confirmWhat = "";
    private final Runnable tick = this::tick;

    DesktopPanel(Actions actions) {
        this.actions = actions;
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

    /** Any thread: 0 = ray moved to (u, v), 1 = trigger pressed there, 2 = ray left. */
    void pointer(int action, float u, float v) {
        ui.post(() -> {
            int b = action == 2 ? -1 : buttonAt(u * DW, v * DH);
            if (action == 1 && b >= 0) {
                pressed = b;
                draw();
                ui.postDelayed(() -> {
                    pressed = -1;
                    draw();
                }, 160);
                click(b);
                return;
            }
            if (b != hover) {
                hover = b;
                draw();
            }
        });
    }

    /** Any thread: the background the native side really applied. */
    void state(int mode, boolean passthroughAvailable) {
        ui.post(() -> {
            if (!passthroughAvailable && passthroughOk) note = "这台设备现在用不了透视";
            env = mode;
            passthroughOk = passthroughAvailable;
            draw();
        });
    }

    /** Any thread: one line at the bottom of the panel. */
    void note(String text) {
        ui.post(() -> {
            note = text == null ? "" : text;
            draw();
        });
    }

    /** Any thread: switches as they are now, for the buttons' look. */
    void toggles(boolean pcKeyboardShown, int captureMode) {
        ui.post(() -> {
            pcShown = pcKeyboardShown;
            capture = captureMode;
            draw();
        });
    }

    /** Any thread: state of the VR game stream (see {@link #game}). */
    void gameState(int state) {
        ui.post(() -> {
            game = state;
            if (state == 1 && note.isEmpty()) note = "游戏中双摇杆按住1秒回桌面";
            draw();
        });
    }

    /** Any thread: current resolution text, and whether it is at either end. */
    void resolution(String text, boolean atMin, boolean atMax) {
        ui.post(() -> {
            resolution = text;
            resMin = atMin;
            resMax = atMax;
            draw();
        });
    }

    /** Any thread: ask whether to keep a resolution that was just applied. */
    void askConfirm(String what) {
        ui.post(() -> {
            confirmWhat = what;
            confirmLeft = CONFIRM_SECONDS;
            hover = -1;
            ui.removeCallbacks(tick);
            ui.postDelayed(tick, 1000);
            draw();
        });
    }

    private void tick() {
        if (confirmLeft <= 0) return;
        if (--confirmLeft == 0) {
            Log.i(TAG, "panel: resolution not confirmed in time, undoing it");
            note = "没有确认，分辨率已还原";
            hover = -1;
            actions.confirm(false);
        } else {
            ui.postDelayed(tick, 1000);
        }
        draw();
    }

    private int buttonAt(float x, float y) {
        if (confirmLeft > 0) {
            if (RECTS[B_KEEP].contains(x, y)) return B_KEEP;
            if (RECTS[B_REVERT].contains(x, y)) return B_REVERT;
            return -1;
        }
        for (int i = 0; i < B_KEEP; i++)
            if (RECTS[i].contains(x, y)) return i;
        if (RECTS[B_GAME].contains(x, y)) return B_GAME;
        return -1;
    }

    private void click(int b) {
        Log.i(TAG, "panel: button " + b);
        switch (b) {
        case B_PASS:
        case B_SCENE:
        case B_BLACK:
            if (ENV_OF[b] == ENV_PASSTHROUGH && !passthroughOk) {
                note = "这台设备现在用不了透视";
                draw();
                return;
            }
            note = "";
            env = ENV_OF[b];   // shown at once; state() corrects it if the runtime refuses
            draw();
            actions.environment(ENV_OF[b]);
            break;
        case B_PASTE:
            actions.paste();
            break;
        case B_SYSKBD:
            /* A moment after the click: brought up while the trigger is still
             * going up, the system keyboard takes that as a tap outside itself
             * and closes again at once. */
            ui.postDelayed(actions::keyboard, 200);
            break;
        case B_PCKBD:
            actions.pcKeyboard();
            break;
        case B_ENTER:
            actions.enter();
            break;
        case B_LOOK:
            actions.look();
            break;
        case B_RECENTER:
            actions.recenter();
            break;
        case B_RES_DOWN:
            if (!resMin) actions.resolution(-1);
            break;
        case B_RES_UP:
            if (!resMax) actions.resolution(+1);
            break;
        case B_GAME:
            if (game == 0) {
                note = "还没有 VR 游戏连上";
                draw();
                return;
            }
            note = "游戏中双摇杆按住1秒回桌面";
            draw();
            actions.showGame();
            break;
        case B_KEEP:
        case B_REVERT:
            confirmLeft = 0;
            ui.removeCallbacks(tick);
            hover = -1;
            note = b == B_KEEP ? "已保留新分辨率" : "分辨率已还原";
            draw();
            actions.confirm(b == B_KEEP);
            break;
        default:
            break;
        }
    }

    private String label(int b) {
        switch (b) {
        case B_PASS: return "透视";
        case B_SCENE: return "虚拟场景";
        case B_BLACK: return "纯黑";
        case B_PASTE: return "粘贴剪贴板";
        case B_SYSKBD: return "系统键盘";
        case B_PCKBD: return pcShown ? "收起电脑键盘" : "电脑键盘";
        case B_ENTER: return "回车";
        case B_LOOK:
            return capture == 2 ? "放开鼠标（右Ctrl）" : "抓取鼠标（右Ctrl）";
        case B_RECENTER: return "屏幕回正";
        case B_RES_DOWN: return "−";
        case B_RES_UP: return "+";
        case B_KEEP: return "保留";
        case B_REVERT: return "还原";
        case B_GAME: return game == 0 ? "VR 游戏画面（未连接）" : "切到 VR 游戏画面";
        default: return "";
        }
    }

    private boolean selected(int b) {
        if (b < 3) return ENV_OF[b] == env;
        if (b == B_PCKBD) return pcShown;
        if (b == B_LOOK) return capture == 2;
        if (b == B_GAME) return game > 0;
        return b == B_KEEP;
    }

    private boolean disabled(int b) {
        return (b == B_PASS && !passthroughOk) || (b == B_GAME && game == 0) || (b == B_RES_DOWN && resMin)
                || (b == B_RES_UP && resMax);
    }

    private void drawButton(Canvas c, int b) {
        RectF r = RECTS[b];
        boolean sel = selected(b), off = disabled(b);
        int fill = sel ? 0xFF2F6FED : 0xFF242833;
        if (b == pressed) fill = sel ? 0xFF5B90FF : 0xFF3A4152;
        paint.setStyle(Paint.Style.FILL);
        paint.setColor(fill);
        c.drawRoundRect(r, 16f, 16f, paint);
        if (b == hover && !off) {
            paint.setStyle(Paint.Style.STROKE);
            paint.setStrokeWidth(4f);
            paint.setColor(0xFFE6EAF2);
            c.drawRoundRect(r, 16f, 16f, paint);
        }
        paint.setStyle(Paint.Style.FILL);
        paint.setTypeface(Typeface.DEFAULT_BOLD);
        paint.setTextAlign(Paint.Align.CENTER);
        paint.setTextSize(b == B_RES_DOWN || b == B_RES_UP ? 40f : 30f);
        paint.setColor(off ? 0xFF596074 : 0xFFF2F4F8);
        centered(c, label(b), r.centerX(), r.centerY());
    }

    private void centered(Canvas c, String text, float cx, float cy) {
        Paint.FontMetrics fm = paint.getFontMetrics();
        c.drawText(text, cx, cy - (fm.ascent + fm.descent) / 2f, paint);
    }

    private void header(Canvas c, String text, float y) {
        paint.setTypeface(Typeface.DEFAULT_BOLD);
        paint.setTextAlign(Paint.Align.LEFT);
        paint.setStyle(Paint.Style.FILL);
        paint.setTextSize(26f);
        paint.setColor(0xFF8B93A7);
        c.drawText(text, BTN_X + 4f, y, paint);
    }

    private void draw() {
        Surface s = surface;
        if (s == null || !s.isValid()) return;
        Canvas c;
        try {
            c = s.lockCanvas(null);
        } catch (Exception e) {
            Log.w(TAG, "panel: lockCanvas failed: " + e);
            return;
        }
        try {
            c.save();
            c.scale(w / DW, h / DH);
            c.drawColor(0xFF14161C);
            if (confirmLeft > 0) {
                drawConfirm(c);
            } else {
                header(c, "环境", TOP_ENV - 18f);
                header(c, "工具", TOP_TOOLS - 18f);
                header(c, "分辨率（调低可减轻负担）", TOP_RES - 18f);
                for (int i = 0; i < B_KEEP; i++) drawButton(c, i);
                drawButton(c, B_GAME);
                paint.setTypeface(Typeface.DEFAULT_BOLD);
                paint.setTextAlign(Paint.Align.CENTER);
                paint.setTextSize(24f);
                paint.setColor(0xFFF2F4F8);
                centered(c, resolution, DW / 2f, TOP_RES + BTN_H / 2f);
            }
            if (!note.isEmpty()) {
                paint.setTypeface(Typeface.DEFAULT);
                paint.setTextAlign(Paint.Align.CENTER);
                paint.setTextSize(22f);
                paint.setColor(0xFFB8C0D0);
                c.drawText(note, DW / 2f, DH - 18f, paint);
            }
            c.restore();
        } finally {
            try {
                s.unlockCanvasAndPost(c);
            } catch (Exception e) {
                Log.w(TAG, "panel: post failed: " + e);
            }
        }
    }

    private void drawConfirm(Canvas c) {
        paint.setStyle(Paint.Style.FILL);
        paint.setTextAlign(Paint.Align.CENTER);
        paint.setTypeface(Typeface.DEFAULT_BOLD);
        paint.setTextSize(32f);
        paint.setColor(0xFFF2F4F8);
        c.drawText("保留这个分辨率吗？", DW / 2f, 380f, paint);
        paint.setTextSize(28f);
        paint.setColor(0xFF8FB3FF);
        c.drawText(confirmWhat, DW / 2f, 434f, paint);
        paint.setTypeface(Typeface.DEFAULT);
        paint.setTextSize(24f);
        paint.setColor(0xFFB8C0D0);
        c.drawText(confirmLeft + " 秒后自动还原", DW / 2f, 490f, paint);
        drawButton(c, B_KEEP);
        drawButton(c, B_REVERT);
    }
}
