/*
 * OpenXR runtime bootstrap for the anland Quest bridge.
 *
 * Horizon OS ships no libopenxr_loader.so to apps: the runtime lives inside the
 * VrDriver APEX and is reachable only through Meta's forwardloader, which must
 * be dlopen()ed and spoken to with xrNegotiateLoaderRuntimeInterface. This file
 * is the proven recipe (ported from the YVR shim) with the minimum needed for
 * an immersive app: pick a runtime library, negotiate the loader interface, then
 * hand the JavaVM/Activity to the runtime so it can create an instance.
 *
 * Two details are load-bearing and were verified on device (Quest 3S):
 *  - maxApiVersion must be at least XR_MAKE_VERSION(1,1,59); older values make
 *    libvrapiimpl answer -6 (XR_ERROR_INITIALIZATION_FAILED).
 *  - the forwardloader (not libvrapiimpl.so directly) must be the dlopen target:
 *    it loads the runtime inside Meta's exported namespace, where
 *    libripcclient.oculus.so is reachable. Loading vrapiimpl into the app
 *    namespace makes xrCreateInstance fail with -51 (XR_ERROR_RUNTIME_UNAVAILABLE).
 */
#pragma once

#include <jni.h>
#include <cstdint>
#include <string>

#ifndef XR_USE_PLATFORM_ANDROID
#define XR_USE_PLATFORM_ANDROID 1
#endif
#ifndef XR_USE_GRAPHICS_API_OPENGL_ES
#define XR_USE_GRAPHICS_API_OPENGL_ES 1
#endif

#if defined(XR_USE_GRAPHICS_API_OPENGL_ES)
#include <EGL/egl.h>  // XrGraphicsBindingOpenGLESAndroidKHR needs EGL types first
#endif

#include "openxr/openxr.h"
#include "openxr/openxr_platform.h"
#include "openxr/openxr_loader_negotiation.h"

namespace oxr {

/** Loads Meta's runtime, negotiates, and delivers vm/activity to it. */
bool loader_init(JavaVM* vm, jobject activity, std::string* err);

/** Forgets the negotiated runtime (after xrDestroyInstance), so the next
 *  loader_init() runs the whole bootstrap again on its own thread. */
void loader_reset();

/** Runtime-wide dispatch (valid before an instance exists when instance is null). */
PFN_xrVoidFunction proc(XrInstance instance, const char* name);

/** Origin of the loaded library, for logs ("" when nothing is loaded). */
const char* origin();

}  // namespace oxr
