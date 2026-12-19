package com.anlandnext.questvr;

import android.content.Context;
import android.os.Build;
import android.text.Editable;
import android.text.InputType;
import android.util.Log;
import android.view.KeyEvent;
import android.view.View;
import android.view.WindowInsets;
import android.view.inputmethod.BaseInputConnection;
import android.view.inputmethod.EditorInfo;
import android.view.inputmethod.InputConnection;
import android.view.inputmethod.InputMethodManager;

/**
 * Keyboard for the desktop quad: an invisible, focusable view that the system
 * keyboard (the Horizon OS overlay, or any Android IME) types into, turned into
 * evdev key events for the daemon window.
 *
 * <p>The window on the quad is a nested compositor: as a wayland client of the
 * daemon it listens to wl_keyboard only, not to a text-input protocol, so text
 * has to arrive as key presses. Characters are mapped through the US layout the
 * daemon's embedded keymap uses; anything outside it is dropped (an input
 * method running inside the desktop, e.g. fcitx5, turns typed letters into
 * other scripts).
 *
 * <p>Editing model as in terminal emulators: suggestions off, text sent when the
 * IME commits it, the scratch buffer emptied right after, deletions as
 * backspace presses.
 */
final class DesktopKeys extends View {
    private static final String TAG = "questvr";

    interface Sink {
        /** evdev code, pressed/released, Android meta state. */
        void key(int code, boolean down, int meta);
    }

    private static final int KEY_LEFTSHIFT = 42, KEY_ENTER = 28, KEY_BACKSPACE = 14;
    private static final int META_SHIFT = KeyEvent.META_SHIFT_ON | KeyEvent.META_SHIFT_LEFT_ON;

    /** evdev codes of the US layout, by unshifted and by shifted character. */
    private static final int[] PLAIN = new int[128], SHIFTED = new int[128];

    static {
        String[] rows = {   /* first evdev code of the row, unshifted, shifted */
            "2", "1234567890-=", "!@#$%^&*()_+",
            "16", "qwertyuiop[]", "QWERTYUIOP{}",
            "30", "asdfghjkl;'`", "ASDFGHJKL:\"~",
            "43", "\\zxcvbnm,./", "|ZXCVBNM<>?",
        };
        for (int r = 0; r < rows.length; r += 3) {
            int first = Integer.parseInt(rows[r]);
            for (int i = 0; i < rows[r + 1].length(); i++) {
                PLAIN[rows[r + 1].charAt(i)] = first + i;
                SHIFTED[rows[r + 2].charAt(i)] = first + i;
            }
        }
        PLAIN[' '] = 57;
        PLAIN['\n'] = KEY_ENTER;
        PLAIN['\r'] = KEY_ENTER;
        PLAIN['\t'] = 15;
    }

    private final Sink sink;
    private int dropped;

    DesktopKeys(Context c, Sink sink) {
        super(c);
        this.sink = sink;
        setFocusable(true);
        setFocusableInTouchMode(true);
    }

    /** Shows the keyboard, or hides it when it is already up. UI thread. */
    void toggle() {
        InputMethodManager imm =
                (InputMethodManager) getContext().getSystemService(Context.INPUT_METHOD_SERVICE);
        if (imm == null) return;
        boolean shown = false;
        if (Build.VERSION.SDK_INT >= 30) {
            WindowInsets in = getRootWindowInsets();
            shown = in != null && in.isVisible(WindowInsets.Type.ime());
        }
        if (shown) {
            imm.hideSoftInputFromWindow(getWindowToken(), 0);
            Log.i(TAG, "keyboard: hide");
            return;
        }
        boolean focus = requestFocus();
        boolean ok = imm.showSoftInput(this, 0);
        Log.i(TAG, "keyboard: show (focus=" + focus + " window focus=" + hasWindowFocus()
                + " accepted=" + ok + ")");
    }

    @Override
    public boolean onCheckIsTextEditor() {
        return true;
    }

    @Override
    public InputConnection onCreateInputConnection(EditorInfo out) {
        /* Multi-line with "Enter is not an action": seen on the Horizon OS
         * keyboard, a single-line field's Enter key only closed the keyboard
         * and nothing reached us, so commands could not be run. */
        out.inputType = InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_FLAG_MULTI_LINE
                | InputType.TYPE_TEXT_FLAG_NO_SUGGESTIONS;
        out.imeOptions = EditorInfo.IME_FLAG_NO_ENTER_ACTION | EditorInfo.IME_FLAG_NO_EXTRACT_UI
                | EditorInfo.IME_FLAG_NO_FULLSCREEN;
        return new BaseInputConnection(this, true) {
            private void flush() {
                Editable e = getEditable();
                if (e == null || e.length() == 0) return;
                String t = e.toString();
                e.clear();
                type(t);
            }

            @Override
            public boolean commitText(CharSequence text, int newCursorPosition) {
                trace("commitText", text);
                super.commitText(text, newCursorPosition);
                flush();
                return true;
            }

            @Override
            public boolean finishComposingText() {
                trace("finishComposingText", null);
                super.finishComposingText();
                flush();
                return true;
            }

            @Override
            public boolean deleteSurroundingText(int before, int after) {
                Log.i(TAG, "ime: deleteSurroundingText " + before + "/" + after);
                for (int i = 0; i < before; i++) tap(KEY_BACKSPACE, 0);
                for (int i = 0; i < after; i++) tap(0x6f, 0);   /* KEY_DELETE */
                return super.deleteSurroundingText(before, after);
            }

            @Override
            public boolean performEditorAction(int action) {
                Log.i(TAG, "ime: performEditorAction " + action);
                tap(KEY_ENTER, 0);
                return true;
            }

            @Override
            public boolean setComposingText(CharSequence text, int newCursorPosition) {
                trace("setComposingText", text);
                return super.setComposingText(text, newCursorPosition);
            }

            @Override
            public boolean sendKeyEvent(KeyEvent ev) {
                Log.i(TAG, "ime: sendKeyEvent code=" + ev.getKeyCode() + " action=" + ev.getAction());
                return super.sendKeyEvent(ev);
            }
        };
    }

    /** What the IME called, without the text itself: lengths and line breaks only. */
    private static void trace(String what, CharSequence text) {
        int breaks = 0;
        if (text != null)
            for (int i = 0; i < text.length(); i++)
                if (text.charAt(i) == '\n' || text.charAt(i) == '\r') breaks++;
        Log.i(TAG, "ime: " + what + (text == null ? "" : " len=" + text.length() + " breaks=" + breaks));
    }

    /** Enter, from the panel's button. */
    void enter() {
        tap(KEY_ENTER, 0);
    }

    /** Text as key presses; returns how many characters had no key. */
    int type(CharSequence text) {
        int miss = 0;
        for (int i = 0; i < text.length(); i++) {
            char ch = text.charAt(i);
            int plain = ch < 128 ? PLAIN[ch] : 0, shifted = ch < 128 ? SHIFTED[ch] : 0;
            if (plain != 0) {
                tap(plain, 0);
            } else if (shifted != 0) {
                sink.key(KEY_LEFTSHIFT, true, META_SHIFT);
                tap(shifted, META_SHIFT);
                sink.key(KEY_LEFTSHIFT, false, 0);
            } else {
                miss++;
            }
        }
        if (miss > 0) {
            dropped += miss;
            Log.w(TAG, "keyboard: " + miss + " character(s) outside the US layout dropped ("
                    + dropped + " so far)");
        }
        return miss;
    }

    private void tap(int code, int meta) {
        sink.key(code, true, meta);
        sink.key(code, false, meta);
    }

    /**
     * Key event that reached the Activity (a paired physical keyboard, or a key
     * the IME synthesized). Returns false for keys that are not ours.
     */
    boolean key(KeyEvent ev) {
        int kc = ev.getKeyCode();
        if (KeyEvent.isGamepadButton(kc)) return false;
        switch (kc) {
        case KeyEvent.KEYCODE_VOLUME_UP:
        case KeyEvent.KEYCODE_VOLUME_DOWN:
        case KeyEvent.KEYCODE_VOLUME_MUTE:
        case KeyEvent.KEYCODE_BACK:
        case KeyEvent.KEYCODE_HOME:
        case KeyEvent.KEYCODE_POWER:
        case KeyEvent.KEYCODE_MENU:
            return false;
        default:
            break;
        }
        boolean down = ev.getAction() == KeyEvent.ACTION_DOWN;
        int sc = ev.getScanCode();
        if (sc > 0) {
            /* Real key: forwarded as it is. Android's repeats are dropped, key
             * repeat is the receiving client's own job under wayland. */
            if (down && ev.getRepeatCount() > 0) return true;
            sink.key(sc, down, ev.getMetaState());
            return true;
        }
        /* Synthesized (no scan code): press+release on the way down. IMEs do
         * not always deliver the matching up, and a key left down repeats. */
        if (!down) return true;
        int code = fallback(kc);
        if (code != 0) {
            tap(code, ev.getMetaState());
            return true;
        }
        int ch = ev.getUnicodeChar();
        if (ch > 0 && ch < 128 && (PLAIN[ch] != 0 || SHIFTED[ch] != 0)) {
            type(String.valueOf((char) ch));
            return true;
        }
        return false;
    }

    private static int fallback(int keyCode) {
        switch (keyCode) {
        case KeyEvent.KEYCODE_ENTER:
        case KeyEvent.KEYCODE_NUMPAD_ENTER: return KEY_ENTER;
        case KeyEvent.KEYCODE_DEL:          return KEY_BACKSPACE;
        case KeyEvent.KEYCODE_FORWARD_DEL:  return 0x6f;
        case KeyEvent.KEYCODE_TAB:          return 0x0f;
        case KeyEvent.KEYCODE_ESCAPE:       return 0x01;
        case KeyEvent.KEYCODE_SPACE:        return 0x39;
        case KeyEvent.KEYCODE_DPAD_UP:      return 0x67;
        case KeyEvent.KEYCODE_DPAD_DOWN:    return 0x6c;
        case KeyEvent.KEYCODE_DPAD_LEFT:    return 0x69;
        case KeyEvent.KEYCODE_DPAD_RIGHT:   return 0x6a;
        case KeyEvent.KEYCODE_PAGE_UP:      return 0x68;
        case KeyEvent.KEYCODE_PAGE_DOWN:    return 0x6d;
        case KeyEvent.KEYCODE_MOVE_HOME:    return 0x66;
        case KeyEvent.KEYCODE_MOVE_END:     return 0x6b;
        default:                            return 0;
        }
    }
}
