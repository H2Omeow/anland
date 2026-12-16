# questvr — an OpenXR bridge provider for anland on Horizon OS

`com.anlandnext.questvr` is the headset half of anland's XR path. It does not
link `libawl` and does not talk to the daemon: it opens its own OpenXR session,
owns the display through the system compositor, and publishes what it tracks
into the blocks `xr/driver` reads:

| file | writer | meaning |
| --- | --- | --- |
| `anland-xr-pose-ext` | this app | head pose (the midpoint of the two eye poses), `CLOCK_MONOTONIC` sample time, IPD, each eye's frustum (`eye_fov`) |
| `anland-xr-input-ext` | this app | both Touch controllers: grip pose, trigger/squeeze as floats, click bits, thumbstick, A/B/X/Y, menu |

Both live in the app private dir (`files/awl`). The daemon cannot be given a
sandbox to write into the other direction — `/data/local/tmp/awl` is
`shell_data_file` and `untrusted_app` gets `EACCES` even with `chmod 0777` — so
the daemon reads them through the `xr_ext_dir` config key and merges the
controller slots into the `anland-xr-input` it publishes for the guest. See
`docs/vr.md` → "Providers that live in an app sandbox".

## Why not SBS

The in-window route (`xr_mode = 2`, barrel `k1`/`k2`) assumes the window owns the
panel. Horizon OS composites a 2D window as a flat layer and applies its own
lens distortion afterwards, so the halves of an SBS image arrive without
parallax and the pre-distortion is applied twice. An OpenXR projection layer is
the only way to hand the compositor per-eye images with real timewarp.

## Build

The native half is a prebuilt `libquestvr.so` in `src/main/jniLibs` because the
SDK install has no CMake component and `libawl` pins NDK 29. Rebuild it with the
host CMake + NDK 27 after touching `src/main/cpp`:

```sh
cd app/questvr
./build_native.sh                    # → src/main/jniLibs/arm64-v8a/libquestvr.so
cd ..
JAVA_HOME=/usr/lib/jvm/java-17-openjdk-amd64 ./gradlew :questvr:assembleDebug \
  --no-daemon --console=plain --configure-on-demand
adb install -r questvr/build/outputs/apk/debug/questvr-debug.apk
```

`make vr-apk` at the repo root does the same and drops the APK in `build/`.

## Run

```sh
adb shell input keyevent KEYCODE_WAKEUP      # a sleeping headset defers the launch
adb shell wm dismiss-keyguard
adb shell setprop debug.oculus.guardian_pause 1
adb shell am start -a android.intent.action.MAIN \
  -c com.oculus.intent.category.VR -n com.anlandnext.questvr/.QuestVrActivity \
  --es anland.dir /data/local/tmp/awl        # optional; the fallback is app private
```

The manifest declares `oculus.software.handtracking` (`required="false"`) and
`com.oculus.handtracking.version = V2.0`; without them the shell holds the
launch behind `LaunchCheckControllerRequiredDialogActivity` while the Touch
controllers sleep, and the process never starts.

## What it logs (`adb logcat -s questvr:V`)

- `negotiate: <runtime> replied 0 (api=… iface=1 gipa=…)` — the runtime was found
  and the loader order worked. If `xrCreateInstance` then returns `-9`, check
  that `xrEnumerateInstanceExtensionProperties` ran first (the runtime filters
  `XR_KHR_android_create_instance` out otherwise) and that the negotiation did
  not happen before the runtime's `xrInitializeLoaderKHR`.
- `session state -> 3/5` — `READY` → `Began` → `VISIBLE`/`FOCUSED`. Staying at
  `1` means the headset went to sleep.
- `readback: centre px = …` / `glError=0x0` — the first frame was rendered into
  the swapchain layer and read back (the value is sRGB-encoded: a linear 0.75
  arrives as 224, not 191).
- `300 frames in 4.2s = 71.5 fps (eye 1680x1760)` — the loop is presenting.
- `runtime dir: … (anland-xr-pose-ext + anland-xr-input-ext)` — where the blocks
  are published; `unusable (… Permission denied)` means the requested dir is not
  writable and it fell back.

First frame also prints `now_ns` vs `predictedDisplayTime`: on the Quest 3S the
delta is −14.6…−16.8 ms, i.e. `XrTime` shares `CLOCK_MONOTONIC`, which is why
`sample_ns` can be written straight from `clock_gettime`.

## Checking the blocks without the daemon

```sh
cc -O2 -I ../../xr/include ../../xr/tools/xr_ext_check.c -o /tmp/xr_ext_check
adb exec-out run-as com.anlandnext.questvr cat files/awl/anland-xr-pose-ext > /tmp/awl/anland-xr-pose-ext
adb exec-out run-as com.anlandnext.questvr cat files/awl/anland-xr-input-ext > /tmp/awl/anland-xr-input-ext
/tmp/xr_ext_check /tmp/awl
```

`present=0` on a controller simply means `LocateSpace` had no valid pose (the
controller was asleep on the table); the driver then falls back to head pose +
shoulder offset for that hand.

## Leaving and coming back

Quitting from the system menu ends the session (`xrRequestExitSession` →
`STOPPING` → `xrEndSession`), destroys the session and the instance, drops the
EGL context and finishes the activity. The loader forgets the negotiated runtime
at that point, so starting the app again in the same process builds everything
from scratch instead of reusing a dead instance.

## Controllers

The action set is attached to the session right after the action spaces are
created. Without `xrAttachSessionActionSets`, `xrSyncActions` fails with
`XR_ERROR_ACTIONSET_NOT_ATTACHED` and the input block stays at `present=0` with
no buttons — which is what builds before this fix published. Controller input has
been checked by code review and the wire test only, not yet on a headset.

## Limits (v1)

- No hand tracking, no body tracking, no `XR_FB_scene` — only the Touch
  controllers the user is holding.
- Controllers are sampled once per frame: fine for SteamVR titles, not a
  replacement for the runtime's own prediction.
- The block files are created here and never deleted; stopping the app is
  enough — the daemon releases the slots after 250 ms.