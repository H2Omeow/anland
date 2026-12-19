package com.anlandnext.questvr;

import android.os.Binder;
import android.os.IBinder;
import android.os.Parcel;
import android.util.Log;
import android.view.Surface;

import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.Locale;
import java.util.concurrent.ThreadLocalRandom;

/**
 * Binder link from the headset bridge to the anland daemon ({@code anland.host}).
 *
 * <p>The native side owns an OpenXR Android-surface swapchain and shows it as a
 * quad layer. This class hands that swapchain's {@link Surface} to the daemon
 * for one wayland window, so the daemon renders the window straight into the
 * quad, and forwards pointer events the controller ray produces.
 *
 * <p>The window is normally a nested desktop compositor (KWin running as a
 * wayland client of the daemon): its output is a single toplevel that carries
 * the whole desktop.
 *
 * <p>Wire format follows {@code AwlClient} in libawl (same daemon, same
 * transaction codes); this app does not link libawl, the few calls it needs are
 * spelled out here. The daemon accepts this package because it is on its
 * allowlist ({@code AWL_PKG_VR}): the window belongs to a container uid, so the
 * per-window ownership rule could never match.
 */
final class DesktopLink {
    private static final String TAG = "questvr";
    private static final String DESCRIPTOR = "anland.IHost";
    private static final String SERVICE = "anland.host";

    private static final int T_SURFACE = IBinder.FIRST_CALL_TRANSACTION;      // 1
    private static final int T_LIST = IBinder.FIRST_CALL_TRANSACTION + 3;     // 4
    private static final int T_PAUSE = IBinder.FIRST_CALL_TRANSACTION + 5;    // 6
    private static final int T_FOCUS = IBinder.FIRST_CALL_TRANSACTION + 7;    // 8
    private static final int T_INPUT = IBinder.FIRST_CALL_TRANSACTION + 8;    // 9

    /** SURFACE flags bit0: the Surface is a bare buffer queue, use the GL backend. */
    private static final int SURFACE_F_OFFSCREEN = 1;

    /** Titles a nested desktop compositor gives its output window, lower case. */
    private static final String[] DESKTOP_HINTS = {"kde wayland", "kwin", "weston",
            "gamescope", "sway", "labwc"};

    interface Listener {
        /** Window id the quad now shows, or 0 when nothing is attached. */
        void onDesktopWindow(long id, String title);

        /**
         * Pointer capture the window asked for through the daemon (AWL_C_CAPTURE):
         * 0 none, 1 confine, 2 lock (a game turning the view with the mouse).
         */
        default void onCapture(int mode) {
        }
    }

    /** Control channel daemon -> window host (waylandbridge.cpp AWL_C_*). */
    private static final String CTRL_DESC = "anland.ICtrl";
    private static final int C_CAPTURE = 7;

    private static final class Win {
        long id;
        boolean attached;
        String title;
    }

    private final Listener listener;
    private final String wanted;   // lower-case title substring, or null
    private final long host = ThreadLocalRandom.current().nextLong(1, Long.MAX_VALUE);
    /**
     * Death token for the daemon, and where it sends control events: pointer
     * capture is used, the rest (title, IME, cursor, ...) ignored.
     */
    private final Binder token = new Binder() {
        {
            // The daemon's AIBinder_associateClass checks the remote descriptor:
            // without it every control transaction fails and no capture arrives.
            attachInterface(null, CTRL_DESC);
        }

        @Override
        protected boolean onTransact(int code, Parcel data, Parcel reply, int flags)
                throws android.os.RemoteException {
            // INTERFACE_TRANSACTION / PING / DUMP carry no interface token: the base class
            // answers them (associateClass reads the descriptor through INTERFACE_TRANSACTION).
            if (code < FIRST_CALL_TRANSACTION || code > LAST_CALL_TRANSACTION)
                return super.onTransact(code, data, reply, flags);
            if (code == C_CAPTURE) {
                try {
                    data.enforceInterface(CTRL_DESC);
                    int mode = data.readInt();
                    Log.i(TAG, "desktop: window asks for pointer capture mode " + mode);
                    listener.onCapture(mode);
                } catch (Exception e) {
                    Log.w(TAG, "desktop: bad CAPTURE parcel: " + e);
                }
            }
            return true;
        }
    };

    private final Object lock = new Object();
    private Surface surface;
    private int width, height;
    private boolean running;
    private Thread thread;

    private volatile IBinder service;
    private volatile long window;   // 0 = not attached

    DesktopLink(Listener listener, String wantedTitle) {
        this.listener = listener;
        this.wanted = (wantedTitle == null || wantedTitle.isEmpty())
                ? null : wantedTitle.toLowerCase(Locale.ROOT);
    }

    /** The swapchain surface exists: start looking for a window to put on it. */
    void start(Surface s, int w, int h) {
        synchronized (lock) {
            surface = s;
            width = w;
            height = h;
            if (running) return;
            running = true;
            thread = new Thread(this::run, "questvr-desktop");
            thread.start();
        }
    }

    /** The swapchain is about to go away: detach and stop. Blocks briefly. */
    void stop() {
        Thread t;
        synchronized (lock) {
            if (!running) return;
            running = false;
            t = thread;
            thread = null;
            lock.notifyAll();
        }
        if (t != null) {
            try {
                t.join(1500);
            } catch (InterruptedException ignored) {
                Thread.currentThread().interrupt();
            }
        }
        long id = window;
        window = 0;
        if (id != 0) pause(id);
        listener.onCapture(0);
        synchronized (lock) {
            surface = null;
        }
    }

    /** Pointer event for the attached window (ONEWAY, any thread). */
    void input(int type, int code, float x, float y, float v1, float v2) {
        input(type, code, x, y, v1, v2, 0);
    }

    /** Key press/release: evdev code, Android meta state (AWL_IN_KEY). */
    void key(int code, boolean down, int meta) {
        input(9, code, 0f, 0f, down ? 1f : 0f, 0f, meta);
    }

    private void input(int type, int code, float x, float y, float v1, float v2, int meta) {
        long id = window;
        IBinder b = service;
        if (id == 0 || b == null) return;
        Parcel d = Parcel.obtain();
        try {
            d.writeInterfaceToken(DESCRIPTOR);
            d.writeLong(id);
            d.writeInt(type);
            d.writeInt(code);
            d.writeFloat(x);
            d.writeFloat(y);
            d.writeFloat(v1);
            d.writeFloat(v2);
            d.writeInt(meta);
            d.writeInt(0);   // flags
            b.transact(T_INPUT, d, null, IBinder.FLAG_ONEWAY);
        } catch (Exception e) {
            service = null;   // the worker notices and re-attaches
        } finally {
            d.recycle();
        }
    }

    // ------------------------------------------------------------- worker --

    private void run() {
        boolean saidWaiting = false;
        while (true) {
            synchronized (lock) {
                if (!running) return;
            }
            long id = window;
            if (id == 0) {
                Win w = pick();
                if (w != null && attach(w)) {
                    saidWaiting = false;
                } else if (!saidWaiting) {
                    saidWaiting = true;
                    Log.i(TAG, "desktop: no window to show yet (daemon "
                            + (service == null ? "not reachable" : "has none") + "), retrying");
                }
            } else if (!stillThere(id)) {
                Log.w(TAG, "desktop: window " + id + " is gone, looking for another");
                window = 0;
                listener.onDesktopWindow(0, null);
                listener.onCapture(0);
            }
            synchronized (lock) {
                if (!running) return;
                try {
                    lock.wait(window == 0 ? 1000 : 2000);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }
    }

    private Win pick() {
        ArrayList<Win> wins = list();
        if (wins == null || wins.isEmpty()) return null;
        if (wanted != null) {
            for (Win w : wins) {
                if (w.title != null && w.title.toLowerCase(Locale.ROOT).contains(wanted)) return w;
            }
            return null;   // an explicit choice never falls back to something else
        }
        for (Win w : wins) {
            if (w.title == null) continue;
            String t = w.title.toLowerCase(Locale.ROOT);
            for (String hint : DESKTOP_HINTS) {
                if (t.contains(hint)) return w;
            }
        }
        for (Win w : wins) {
            if (!w.attached) return w;
        }
        return wins.get(0);
    }

    private boolean attach(Win w) {
        Surface s;
        int sw, sh;
        synchronized (lock) {
            s = surface;
            sw = width;
            sh = height;
        }
        IBinder b = service;
        if (b == null || s == null || !s.isValid()) return false;
        Parcel d = Parcel.obtain();
        Parcel r = Parcel.obtain();
        int rc;
        try {
            d.writeInterfaceToken(DESCRIPTOR);
            d.writeLong(w.id);
            d.writeInt(sw);
            d.writeInt(sh);
            s.writeToParcel(d, 0);
            d.writeStrongBinder(token);
            d.writeLong(host);
            d.writeInt(SURFACE_F_OFFSCREEN);
            b.transact(T_SURFACE, d, r, 0);
            rc = r.dataSize() >= 4 ? r.readInt() : Integer.MIN_VALUE;
        } catch (Exception e) {
            Log.e(TAG, "desktop: SURFACE transact failed", e);
            service = null;
            return false;
        } finally {
            d.recycle();
            r.recycle();
        }
        if (rc != 0) {
            Log.w(TAG, "desktop: daemon refused window " + w.id + " (rc=" + rc + ")");
            return false;
        }
        window = w.id;
        focus(w.id);
        Log.i(TAG, "desktop: window " + w.id + " \"" + w.title + "\" on the quad, "
                + sw + "x" + sh);
        listener.onDesktopWindow(w.id, w.title);
        return true;
    }

    private boolean stillThere(long id) {
        ArrayList<Win> wins = list();
        if (wins == null) return false;   // daemon gone: its windows went with it
        for (Win w : wins) {
            if (w.id == id) return true;
        }
        return false;
    }

    private ArrayList<Win> list() {
        IBinder b = get();
        if (b == null) return null;
        Parcel d = Parcel.obtain();
        Parcel r = Parcel.obtain();
        try {
            d.writeInterfaceToken(DESCRIPTOR);
            b.transact(T_LIST, d, r, 0);
            int n = r.readInt();
            ArrayList<Win> out = new ArrayList<>(Math.max(0, n));
            for (int i = 0; i < n; i++) {
                Win w = new Win();
                w.id = r.readLong();
                w.attached = r.readInt() != 0;
                w.title = r.readString();
                out.add(w);
            }
            return out;
        } catch (Exception e) {
            Log.w(TAG, "desktop: LIST transact failed: " + e);
            service = null;
            return null;
        } finally {
            d.recycle();
            r.recycle();
        }
    }

    private void focus(long id) {
        IBinder b = service;
        if (b == null) return;
        Parcel d = Parcel.obtain();
        Parcel r = Parcel.obtain();
        try {
            d.writeInterfaceToken(DESCRIPTOR);
            d.writeLong(id);
            d.writeInt(1);
            b.transact(T_FOCUS, d, r, 0);
        } catch (Exception e) {
            service = null;
        } finally {
            d.recycle();
            r.recycle();
        }
    }

    private void pause(long id) {
        IBinder b = service;
        if (b == null) return;
        Parcel d = Parcel.obtain();
        try {
            d.writeInterfaceToken(DESCRIPTOR);
            d.writeLong(id);
            d.writeLong(host);
            b.transact(T_PAUSE, d, null, IBinder.FLAG_ONEWAY);
        } catch (Exception e) {
            service = null;
        } finally {
            d.recycle();
        }
    }

    /**
     * checkService rather than getService: it answers at once when the daemon is
     * not registered, where getService may sit in a retry loop.
     */
    private IBinder get() {
        IBinder b = service;
        if (b != null && b.isBinderAlive()) return b;
        service = null;
        try {
            Class<?> sm = Class.forName("android.os.ServiceManager");
            Method m;
            try {
                m = sm.getMethod("checkService", String.class);
            } catch (NoSuchMethodException e) {
                m = sm.getMethod("getService", String.class);
            }
            b = (IBinder) m.invoke(null, SERVICE);
            if (b != null && b.pingBinder()) service = b;
        } catch (Exception e) {
            Log.w(TAG, "desktop: service lookup failed: " + e);
        }
        return service;
    }
}
