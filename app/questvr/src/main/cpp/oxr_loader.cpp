#include "oxr_loader.h"

#include <android/dlext.h>
#include <android/log.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "questvr", __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, "questvr", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "questvr", __VA_ARGS__)

namespace oxr {
namespace {

PFN_xrGetInstanceProcAddr g_gipa = nullptr;
void* g_lib = nullptr;
char g_origin[512] = {0};

// Meta's runtime refuses loaders whose maxApiVersion is older than this:
// libvrapiimpl.so compares both bounds against 0x0001_0001_0000_003B and
// answers -6 outside it (verified: 1.1.58 -> -6, 1.1.59 -> 0).
constexpr XrVersion kRuntimeApiFloor = XR_MAKE_VERSION(1, 1, 59);

// "some.apk!/lib/arm64-v8a/libfoo.so": map the stored zip entry in place, the
// way the platform does. Compressed entries cannot be mapped this way, and the
// literal <apk>!/lib spelling is rejected by the app linker namespace, so this
// stays a last-resort fallback.
void* dlopen_apk_entry(const char* spec) {
    const char* bang = strstr(spec, "!/");
    if (!bang) return nullptr;
    std::string apk(spec, (size_t)(bang - spec));
    const char* entry = bang + 2;

    int fd = open(apk.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        LOGW("open(%s) failed: %s", apk.c_str(), strerror(errno));
        return nullptr;
    }
    struct stat st;
    if (fstat(fd, &st) != 0) {
        close(fd);
        return nullptr;
    }

    off_t off = 0;
    unsigned char hdr[30];
    while (off + (off_t)sizeof(hdr) <= st.st_size) {
        if (pread(fd, hdr, sizeof(hdr), off) != (ssize_t)sizeof(hdr)) break;
        if (memcmp(hdr, "PK\x03\x04", 4) != 0) break;
        uint16_t method = (uint16_t)(hdr[8] | (hdr[9] << 8));
        uint32_t csize = (uint32_t)(hdr[18] | (hdr[19] << 8) | (hdr[20] << 16) | ((uint32_t)hdr[21] << 24));
        uint16_t nlen = (uint16_t)(hdr[26] | (hdr[27] << 8));
        uint16_t elen = (uint16_t)(hdr[28] | (hdr[29] << 8));
        char name[512];
        if (nlen < sizeof(name) && pread(fd, name, nlen, off + 30) == (ssize_t)nlen) {
            name[nlen] = 0;
            off_t data = off + 30 + nlen + elen;
            if (strcmp(name, entry) == 0) {
                if (method != 0) {
                    LOGW("%s is compressed inside %s (method=%u); cannot map it", entry, apk.c_str(), method);
                    close(fd);
                    return nullptr;
                }
                android_dlextinfo ext = {};
                ext.flags = ANDROID_DLEXT_USE_LIBRARY_FD;
                ext.library_fd = fd;
                ext.library_fd_offset = data;
                void* h = android_dlopen_ext(spec, RTLD_NOW | RTLD_LOCAL, &ext);
                if (!h) LOGW("android_dlopen_ext(%s) failed: %s", spec, dlerror());
                close(fd);
                return h;
            }
            off = data + (off_t)csize;
            continue;
        }
        break;
    }
    LOGW("entry %s not found in %s", entry, apk.c_str());
    close(fd);
    return nullptr;
}

void* try_open(const char* spec) {
    if (!spec || !spec[0]) return nullptr;
    if (strstr(spec, "!/")) return dlopen_apk_entry(spec);
    void* h = dlopen(spec, RTLD_NOW | RTLD_LOCAL);
    if (!h) LOGW("dlopen(%s) failed: %s", spec, dlerror());
    return h;
}

bool negotiate_with(void* h, const char* origin_name) {
    auto negotiate = (PFN_xrNegotiateLoaderRuntimeInterface)dlsym(h, "xrNegotiateLoaderRuntimeInterface");
    if (!negotiate) {
        LOGW("%s has no xrNegotiateLoaderRuntimeInterface", origin_name);
        return false;
    }
    XrNegotiateLoaderInfo loaderInfo = {};
    loaderInfo.structType = XR_LOADER_INTERFACE_STRUCT_LOADER_INFO;
    loaderInfo.structVersion = XR_LOADER_INFO_STRUCT_VERSION;
    loaderInfo.structSize = sizeof(loaderInfo);
    loaderInfo.minInterfaceVersion = 1;
    loaderInfo.maxInterfaceVersion = 1;
    loaderInfo.minApiVersion = XR_MAKE_VERSION(1, 0, 0);
    loaderInfo.maxApiVersion = kRuntimeApiFloor;

    XrNegotiateRuntimeRequest request = {};
    request.structType = XR_LOADER_INTERFACE_STRUCT_RUNTIME_REQUEST;
    request.structVersion = XR_RUNTIME_INFO_STRUCT_VERSION;
    request.structSize = sizeof(request);

    Dl_info sym = {};
    if (dladdr((void*)negotiate, &sym) && sym.dli_fname) LOGI("negotiate: %s -> %s", origin_name, sym.dli_fname);
    XrResult r = negotiate(&loaderInfo, &request);
    LOGI("negotiate: %s replied %d (api=0x%llx iface=%u gipa=%p)", origin_name, r,
         (unsigned long long)request.runtimeApiVersion, request.runtimeInterfaceVersion,
         (void*)request.getInstanceProcAddr);
    if (XR_FAILED(r) || !request.getInstanceProcAddr) return false;

    g_lib = h;
    g_gipa = request.getInstanceProcAddr;
    snprintf(g_origin, sizeof(g_origin), "%s", origin_name);
    LOGI("runtime negotiated via %s (apiVersion=0x%llx)", origin_name,
         (unsigned long long)request.runtimeApiVersion);
    return true;
}

// The official Khronos loader does this in a fixed order (see the OpenXR-Loader
// verbose log of com.oculus.vrshell):
//   "RuntimeInterface::LoadRuntime forwarding xrInitializeLoaderKHR call to
//    runtime before calling xrNegotiateLoaderRuntimeInterface."
// The runtime keeps its client state in a process global and drops it back to
// "legacy application" when xrNegotiateLoaderRuntimeInterface arrives first,
// which makes xrCreateInstance fail with -9 (XR_ERROR_RUNTIME_FAILURE) and the
// log line "Legacy OpenXR application detected!".  So: open the runtime, forward
// xrInitializeLoaderKHR to it, and only then negotiate for the GIPA.
bool g_inited = false;

bool forward_init(void* h, const char* origin_name, JavaVM* vm, jobject activity,
                  std::string* err) {
    auto init_fn = (PFN_xrInitializeLoaderKHR)dlsym(h, "xrInitializeLoaderKHR");
    if (!init_fn) {
        LOGW("%s has no xrInitializeLoaderKHR export", origin_name);
        return true;  // keep going; negotiation may still work
    }
    XrLoaderInitInfoAndroidKHR info = {XR_TYPE_LOADER_INIT_INFO_ANDROID_KHR};
    info.applicationVM = vm;
    info.applicationContext = activity;
    XrResult r = init_fn((const XrLoaderInitInfoBaseHeaderKHR*)&info);
    LOGI("forward init: xrInitializeLoaderKHR via %s -> %d", origin_name, r);
    if (XR_FAILED(r)) {
        char buf[160];
        snprintf(buf, sizeof(buf), "xrInitializeLoaderKHR via %s failed: %d", origin_name, r);
        *err = buf;
        return false;
    }
    g_inited = true;
    return true;
}

bool ensure_runtime(JavaVM* vm, jobject activity, std::string* err) {
    if (g_gipa) return true;
    // Bare sonames first: on Horizon OS the app linker namespace already lists
    // the VrDriver APK's lib/arm64-v8a directory, so plain dlopen resolves to the
    // APEX copy. The forwardloader is the correct target (see header comment).
    const char* candidates[] = {
        getenv("QUESTVR_RUNTIME"),
        "libopenxr_forwardloader.so",
        "libvrapiimpl.so",
        "/apex/com.meta.xr/priv-app/VrDriver/VrDriver.apk!/lib/arm64-v8a/libopenxr_forwardloader.so",
        "/apex/com.meta.xr/priv-app/VrDriver/VrDriver.apk!/lib/arm64-v8a/libvrapiimpl.so",
        "/system/lib64/libopenxr_forwardloader.so",
    };
    for (const char* candidate : candidates) {
        if (!candidate || !candidate[0]) continue;
        void* h = try_open(candidate);
        if (!h) continue;
        if (!g_inited) {
            std::string init_err;
            if (!forward_init(h, candidate, vm, activity, &init_err)) {
                // The forwardloader pulls the real runtime in itself; if it says
                // no, this candidate is not usable at all.
                *err = init_err;
                dlclose(h);
                continue;
            }
        }
        if (negotiate_with(h, candidate)) return true;
        dlclose(h);
    }
    g_inited = false;
    LOGE("no usable OpenXR runtime found");
    if (err->empty()) *err = "no OpenXR runtime could be negotiated";
    return false;
}

}  // namespace

const char* origin() { return g_origin; }

PFN_xrVoidFunction proc(XrInstance instance, const char* name) {
    if (!g_gipa) return nullptr;
    PFN_xrVoidFunction fn = nullptr;
    XrResult r = g_gipa(instance, name, &fn);
    if ((XR_FAILED(r) || !fn) && instance != XR_NULL_HANDLE) {
        fn = nullptr;
        r = g_gipa(XR_NULL_HANDLE, name, &fn);
    }
    if (XR_FAILED(r)) return nullptr;
    return fn;
}

bool loader_init(JavaVM* vm, jobject activity, std::string* err) {
    return ensure_runtime(vm, activity, err);
}

void loader_reset() {
    // g_lib stays loaded: the runtime may still own threads, and dlopen() only
    // bumps its reference count next time.
    g_gipa = nullptr;
    g_inited = false;
    g_origin[0] = 0;
}

}  // namespace oxr
