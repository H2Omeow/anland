package com.anlandnext.questvr;

import android.media.AudioAttributes;
import android.media.AudioFormat;
import android.media.AudioTrack;
import android.util.Log;

import java.io.InputStream;
import java.net.InetSocketAddress;
import java.net.Socket;

/**
 * Sound of the desktop on the quad: plays the raw PCM stream the desktop's
 * sound server offers on a TCP port (PipeWire/PulseAudio
 * {@code module-simple-protocol-tcp} recording the monitor of its output
 * sink, 48 kHz, 16 bit, stereo).
 *
 * <p>The container has no sound card of its own; this is its only way out.
 * Loudness is the headset's media volume times the volume set on the desktop's
 * sink.
 *
 * <p>The stream never stops, it carries silence while nothing plays: after two
 * seconds of silence the track is paused (the audio path can power down) and
 * it resumes on the first non-zero sample. When more than {@link #LATE} bytes
 * wait in the socket the excess is dropped, so latency stays bounded instead
 * of growing with every hiccup.
 */
final class DesktopAudio {
    private static final String TAG = "questvr";
    private static final int RATE = 48000, FRAME = 4;          // s16 stereo
    private static final int CHUNK = RATE / 100 * FRAME;       // 10 ms
    private static final int LATE = RATE / 1000 * 150 * FRAME; // 150 ms queued = too late
    private static final int KEEP = RATE / 1000 * 30 * FRAME;  // what is kept after a drop
    private static final int QUIET_CHUNKS = 200;               // 2 s of zeros

    private final String host;
    private final int port;
    private volatile boolean run;
    private volatile Socket socket;
    private Thread thread;

    /** @param address "host:port" or just "host" (port 4711) */
    DesktopAudio(String address) {
        int c = address.lastIndexOf(':');
        int p = 4711;
        String h = address;
        if (c > 0) {
            try {
                p = Integer.parseInt(address.substring(c + 1));
                h = address.substring(0, c);
            } catch (NumberFormatException ignored) {
            }
        }
        host = h;
        port = p;
    }

    synchronized void start() {
        if (thread != null) return;
        run = true;
        thread = new Thread(this::loop, "desk-audio");
        thread.start();
    }

    synchronized void stop() {
        run = false;
        Socket s = socket;
        if (s != null) {
            try {
                s.close();   // unblocks the read
            } catch (Exception ignored) {
            }
        }
        Thread t = thread;
        thread = null;
        if (t != null) {
            t.interrupt();
            try {
                t.join(1000);
            } catch (InterruptedException ignored) {
            }
        }
    }

    private void loop() {
        int failures = 0;
        while (run) {
            AudioTrack track = null;
            try (Socket s = new Socket()) {
                socket = s;
                s.setTcpNoDelay(true);
                s.connect(new InetSocketAddress(host, port), 2000);
                InputStream in = s.getInputStream();
                track = newTrack();
                Log.i(TAG, "audio: connected, track buffer " + track.getBufferSizeInFrames()
                        + " frames");
                failures = 0;
                play(in, track);
            } catch (Exception e) {
                if (run && (failures++ % 30) == 0)
                    Log.w(TAG, "audio: no stream (" + e.getClass().getSimpleName() + "), retrying");
            } finally {
                socket = null;
                if (track != null) {
                    try {
                        track.pause();
                        track.flush();
                    } catch (Exception ignored) {
                    }
                    track.release();
                }
            }
            if (run) {
                try {
                    Thread.sleep(2000);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }
    }

    private static AudioTrack newTrack() {
        int min = AudioTrack.getMinBufferSize(RATE, AudioFormat.CHANNEL_OUT_STEREO,
                AudioFormat.ENCODING_PCM_16BIT);
        return new AudioTrack.Builder()
                .setAudioAttributes(new AudioAttributes.Builder()
                        .setUsage(AudioAttributes.USAGE_MEDIA)
                        .setContentType(AudioAttributes.CONTENT_TYPE_MUSIC).build())
                .setAudioFormat(new AudioFormat.Builder().setSampleRate(RATE)
                        .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                        .setChannelMask(AudioFormat.CHANNEL_OUT_STEREO).build())
                .setBufferSizeInBytes(Math.max(min, CHUNK * 4))
                .setTransferMode(AudioTrack.MODE_STREAM)
                .setPerformanceMode(AudioTrack.PERFORMANCE_MODE_LOW_LATENCY)
                .build();
    }

    private void play(InputStream in, AudioTrack track) throws Exception {
        byte[] buf = new byte[CHUNK];
        int have = 0, quiet = QUIET_CHUNKS;   // starts paused, until there is sound
        boolean playing = false;
        long dropped = 0;
        while (run) {
            if (have == 0) {   // frame aligned: the only place where bytes may be thrown away
                int waiting = in.available();
                if (waiting > LATE) {
                    long skip = (waiting - KEEP) / FRAME * FRAME;
                    dropped += skip;
                    while (skip > 0) {
                        int n = in.read(buf, 0, (int) Math.min(skip, buf.length));
                        if (n < 0) return;
                        skip -= n;
                    }
                    if (playing) Log.i(TAG, "audio: fell behind, dropped " + dropped + " bytes so far");
                }
            }
            int n = in.read(buf, have, buf.length - have);
            if (n < 0) return;
            have += n;
            int whole = have / FRAME * FRAME;
            if (whole == 0) continue;

            boolean silent = true;
            for (int i = 0; i < whole; i++) {
                if (buf[i] != 0) {
                    silent = false;
                    break;
                }
            }
            if (!silent) {
                quiet = 0;
                if (!playing) {
                    track.play();
                    playing = true;
                    Log.i(TAG, "audio: playing");
                }
            } else if (playing && ++quiet >= QUIET_CHUNKS) {
                track.pause();
                track.flush();
                playing = false;
                Log.i(TAG, "audio: silent, paused");
            }
            if (playing && track.write(buf, 0, whole) < 0) return;
            have -= whole;
            if (have > 0) System.arraycopy(buf, whole, buf, 0, have);
        }
    }
}
