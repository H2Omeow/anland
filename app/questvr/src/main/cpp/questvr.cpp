/*
 * anland VR bridge (Quest side).
 *
 * Owns the headset display through OpenXR (GLES projection layer) and publishes
 * what the guest compositor needs into anland's runtime directory:
 *
 *   anland-xr-pose-ext   head pose, metres + unit quat, CLOCK_MONOTONIC stamps
 *   anland-xr-input      Oculus Touch state for both hands
 *
 * The container-side SteamVR driver (xr/driver) already reads both files; the
 * daemon prefers pose-ext over its own IMU while it stays fresh (< 250 ms).
 *
 * Why a projection layer instead of a window texture: on a phone the daemon
 * renders the guest's frame into a window and the Android compositor puts it on
 * a flat panel. A Quest headset owns the display through OpenXR, so this APK
 * takes the display, submits two eye views directly, and leaves the guest's
 * pixels to a later step (the daemon would hand over its window texture through
 * an AHardwareBuffer instead of an Activity).
 */
#include <android/log.h>
#include <EGL/egl.h>
#include <GLES3/gl3.h>
#include <fcntl.h>
#include <jni.h>
#include <sys/mman.h>
#include <sys/system_properties.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "oxr_loader.h"

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "questvr", __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, "questvr", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "questvr", __VA_ARGS__)

// Shared with the daemon and the OpenVR driver; layout-only header.
#include "anland_xr_wire.h"

namespace {

constexpr XrVersion kAppApiVersion = XR_MAKE_VERSION(1, 0, 34);

// ---------------------------------------------------------------- state ----

JavaVM* g_vm = nullptr;
jobject g_activity = nullptr;  // global ref to the Activity that owns the bridge
std::atomic<bool> g_active{false};
std::atomic<bool> g_stop{false};
std::atomic<bool> g_started{false};
std::thread g_thread;

std::string g_dir_used;

uint64_t now_ns() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

// ------------------------------------------------------------ block writer --

struct BlockWriter {
    int fd = -1;
    void* map = nullptr;
    std::string path;

    static void mkdir_p(const std::string& dir) {
        std::string cur;
        size_t i = 0;
        if (!dir.empty() && dir[0] == '/') {
            cur = "/";
            i = 1;
        }
        while (i < dir.size()) {
            size_t slash = dir.find('/', i);
            if (slash == std::string::npos) slash = dir.size();
            cur += dir.substr(i, slash - i);
            if (!cur.empty()) ::mkdir(cur.c_str(), 0777);
            cur += "/";
            i = slash + 1;
        }
    }

    bool open_at(const std::string& dir, const char* name, std::string* err) {
        mkdir_p(dir);
        path = dir + "/" + name;
        fd = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0666);
        if (fd < 0) {
            *err = path + ": " + strerror(errno);
            return false;
        }
        if (ftruncate(fd, ANLAND_XR_BLOCK_BYTES) != 0) {
            *err = path + ": ftruncate: " + strerror(errno);
            ::close(fd);
            fd = -1;
            return false;
        }
        map = mmap(nullptr, ANLAND_XR_BLOCK_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (map == MAP_FAILED) {
            map = nullptr;
            *err = path + ": mmap: " + strerror(errno);
            ::close(fd);
            fd = -1;
            return false;
        }
        memset(map, 0, ANLAND_XR_BLOCK_BYTES);
        return true;
    }

    void close_block() {
        if (map) munmap(map, ANLAND_XR_BLOCK_BYTES);
        if (fd >= 0) ::close(fd);
        map = nullptr;
        fd = -1;
    }

    void write_pose(const anland_xr_pose& p) {
        if (!map) return;
        auto* b = (anland_xr_pose_block*)map;
        anland_xr_seq_begin(&b->seq);
        b->magic = ANLAND_XR_POSE_MAGIC;
        b->pose = p;
        anland_xr_seq_end(&b->seq);
    }

    void write_input(const anland_xr_input& in) {
        if (!map) return;
        auto* b = (anland_xr_input_block*)map;
        anland_xr_seq_begin(&b->seq);
        b->magic = ANLAND_XR_INPUT_MAGIC;
        b->input = in;
        anland_xr_seq_end(&b->seq);
    }
};

BlockWriter g_pose_writer;
BlockWriter g_input_writer;
int64_t g_sw_format = 0;
bool g_readback_done = false;

// ------------------------------------------------------------- math (GL) ----

struct Mat4 {
    float m[16];
};

Mat4 mat_identity() {
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

Mat4 mat_mul(const Mat4& a, const Mat4& b) {  // a * b, column-major
    Mat4 r{};
    for (int c = 0; c < 4; c++) {
        for (int row = 0; row < 4; row++) {
            float s = 0;
            for (int k = 0; k < 4; k++) s += a.m[k * 4 + row] * b.m[c * 4 + k];
            r.m[c * 4 + row] = s;
        }
    }
    return r;
}

Mat4 mat_proj(const XrFovf& f, float n, float fa) {
    float tl = tanf(f.angleLeft), tr = tanf(f.angleRight);
    float tu = tanf(f.angleUp), td = tanf(f.angleDown);
    Mat4 r{};
    r.m[0] = 2.0f / (tr - tl);
    r.m[5] = 2.0f / (tu - td);
    r.m[8] = (tr + tl) / (tr - tl);
    r.m[9] = (tu + td) / (tu - td);
    r.m[10] = -(fa + n) / (fa - n);
    r.m[11] = -1.0f;
    r.m[14] = -2.0f * fa * n / (fa - n);
    return r;
}

// Inverse of a rigid transform (eye pose in the reference space).
Mat4 mat_view(const XrPosef& p) {
    const float x = p.orientation.x, y = p.orientation.y, z = p.orientation.z, w = p.orientation.w;
    const float xx = x * x, yy = y * y, zz = z * z;
    const float xy = x * y, xz = x * z, yz = y * z;
    const float wx = w * x, wy = w * y, wz = w * z;
    const float r00 = 1 - 2 * (yy + zz), r01 = 2 * (xy - wz), r02 = 2 * (xz + wy);
    const float r10 = 2 * (xy + wz), r11 = 1 - 2 * (xx + zz), r12 = 2 * (yz - wx);
    const float r20 = 2 * (xz - wy), r21 = 2 * (yz + wx), r22 = 1 - 2 * (xx + yy);

    Mat4 v{};
    v.m[0] = r00; v.m[1] = r01; v.m[2] = r02;
    v.m[4] = r10; v.m[5] = r11; v.m[6] = r12;
    v.m[8] = r20; v.m[9] = r21; v.m[10] = r22;
    v.m[15] = 1.0f;
    const float tx = p.position.x, ty = p.position.y, tz = p.position.z;
    v.m[12] = -(r00 * tx + r10 * ty + r20 * tz);
    v.m[13] = -(r01 * tx + r11 * ty + r21 * tz);
    v.m[14] = -(r02 * tx + r12 * ty + r22 * tz);
    return v;
}

Mat4 mat_translate(float x, float y, float z) {
    Mat4 r = mat_identity();
    r.m[12] = x;
    r.m[13] = y;
    r.m[14] = z;
    return r;
}

// -------------------------------------------------------------- GL setup ----

const char* kVert = R"(#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUv;
uniform mat4 uMVP;
out vec2 vUv;
void main() {
    vUv = aUv;
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)";

const char* kFrag = R"(#version 300 es
precision mediump float;
in vec2 vUv;
uniform int uEye;
out vec4 o;
void main() {
    vec2 g = floor(vUv * 12.0);
    float checker = mod(g.x + g.y, 2.0);
    vec3 col = mix(vec3(0.02, 0.02, 0.03), vec3(0.75, 0.75, 0.80), checker);
    // Solid band along the bottom identifies the eye: green = left, blue = right.
    if (vUv.y < 0.06) col = (uEye == 0) ? vec3(0.0, 0.85, 0.0) : vec3(0.0, 0.25, 1.0);
    // Centre probe: 0.5 linear is the gamma canary (128 in RGBA8, ~188 in sRGB8).
    float d = distance(vUv, vec2(0.5));
    if (d < 0.015) col = vec3(0.5);
    else if (d < 0.03) col = vec3(1.0, 0.15, 0.15);
    o = vec4(col, 1.0);
}
)";

GLuint compile_shader(GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024] = {0};
        glGetShaderInfoLog(s, sizeof(log), nullptr, log);
        LOGE("shader compile failed: %s", log);
        glDeleteShader(s);
        return 0;
    }
    return s;
}

struct Renderer {
    GLuint prog = 0;
    GLuint vao = 0, vbo = 0;
    GLint uMVP = -1, uEye = -1;
    GLuint fbo[2] = {0, 0};
    GLuint depth[2] = {0, 0};
    uint32_t w = 0, h = 0;

    bool init() {
        GLuint vs = compile_shader(GL_VERTEX_SHADER, kVert);
        GLuint fs = compile_shader(GL_FRAGMENT_SHADER, kFrag);
        if (!vs || !fs) return false;
        prog = glCreateProgram();
        glAttachShader(prog, vs);
        glAttachShader(prog, fs);
        glLinkProgram(prog);
        glDeleteShader(vs);
        glDeleteShader(fs);
        GLint ok = 0;
        glGetProgramiv(prog, GL_LINK_STATUS, &ok);
        if (!ok) {
            char log[1024] = {0};
            glGetProgramInfoLog(prog, sizeof(log), nullptr, log);
            LOGE("program link failed: %s", log);
            return false;
        }
        uMVP = glGetUniformLocation(prog, "uMVP");
        uEye = glGetUniformLocation(prog, "uEye");

        static const float verts[] = {
            -1.5f, -1.5f, 0.0f, 0.0f, 0.0f,
             1.5f, -1.5f, 0.0f, 1.0f, 0.0f,
            -1.5f,  1.5f, 0.0f, 0.0f, 1.0f,
             1.5f,  1.5f, 0.0f, 1.0f, 1.0f,
        };
        glGenVertexArrays(1, &vao);
        glBindVertexArray(vao);
        glGenBuffers(1, &vbo);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        glBufferData(GL_ARRAY_BUFFER, sizeof(verts), verts, GL_STATIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void*)0);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void*)(3 * sizeof(float)));
        glBindVertexArray(0);

        for (int i = 0; i < 2; i++) {
            glGenFramebuffers(1, &fbo[i]);
            glGenRenderbuffers(1, &depth[i]);
        }
        return true;
    }

    void resize(uint32_t width, uint32_t height) {
        if (width == w && height == h) return;
        w = width;
        h = height;
        for (int i = 0; i < 2; i++) {
            glBindRenderbuffer(GL_RENDERBUFFER, depth[i]);
            glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, (GLsizei)w, (GLsizei)h);
        }
        glBindRenderbuffer(GL_RENDERBUFFER, 0);
    }

    void draw_eye(GLuint tex, int eye, const XrPosef& pose, const XrFovf& fov) {
        glBindFramebuffer(GL_FRAMEBUFFER, fbo[eye]);
        glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex, 0, eye);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth[eye]);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
            LOGE("FBO incomplete for eye %d", eye);
            return;
        }
        glViewport(0, 0, (GLsizei)w, (GLsizei)h);
        glDisable(GL_DEPTH_TEST);
        glClearColor(0.02f, 0.02f, 0.03f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        Mat4 proj = mat_proj(fov, 0.05f, 50.0f);
        Mat4 view = mat_view(pose);
        Mat4 model = mat_translate(0.0f, 0.0f, -2.0f);  // 2 m in front of the origin
        Mat4 mvp = mat_mul(proj, mat_mul(view, model));

        glUseProgram(prog);
        glUniformMatrix4fv(uMVP, 1, GL_FALSE, mvp.m);
        glUniform1i(uEye, eye);
        glBindVertexArray(vao);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        glBindVertexArray(0);
        glFinish();

        if (eye == 0 && !g_readback_done) {
            unsigned char px[4] = {0, 0, 0, 0};
            glReadPixels((GLint)(w / 2), (GLint)(h / 2), 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
            LOGI("readback: centre px = %u,%u,%u,%u (format 0x%llx) — RGBA8 gives 128, sRGB8 ~188",
                 px[0], px[1], px[2], px[3], (unsigned long long)g_sw_format);
            // Whole-frame diagnosis: how much of the layer is not the clear colour.
            static unsigned char buf[64 * 64 * 4];
            glReadPixels(0, 0, 64, 64, GL_RGBA, GL_UNSIGNED_BYTE, buf);
            int nonclear = 0;
            for (int i = 0; i < 64 * 64; i++) {
                if (!(buf[i * 4] == 5 && buf[i * 4 + 1] == 5 && buf[i * 4 + 2] == 8)) nonclear++;
            }
            LOGI("readback: 64x64 bottom-left corner, non-clear px = %d/4096, glError=0x%x",
                 nonclear, glGetError());
            glReadPixels((GLint)(w / 2) - 8, (GLint)(h / 2) - 8, 4, 4, GL_RGBA, GL_UNSIGNED_BYTE, buf);
            LOGI("readback: 4x4 at centre = %u,%u,%u / %u,%u,%u", buf[0], buf[1], buf[2], buf[4],
                 buf[5], buf[6]);
            LOGI("readback: mvp diag-ish %.3f %.3f %.3f %.3f | %.3f %.3f %.3f %.3f", mvp.m[0],
                 mvp.m[5], mvp.m[10], mvp.m[15], mvp.m[8], mvp.m[9], mvp.m[11], mvp.m[14]);
            g_readback_done = true;
        }
    }
};

Renderer g_renderer;

// --------------------------------------------------------- OpenXR plumbing --

struct XrFn {
    PFN_xrGetInstanceProperties GetInstanceProperties;
    PFN_xrGetSystem GetSystem;
    PFN_xrCreateSession CreateSession;
    PFN_xrBeginSession BeginSession;
    PFN_xrEndSession EndSession;
    PFN_xrRequestExitSession RequestExitSession;
    PFN_xrDestroySession DestroySession;
    PFN_xrDestroyInstance DestroyInstance;
    PFN_xrPollEvent PollEvent;
    PFN_xrWaitFrame WaitFrame;
    PFN_xrBeginFrame BeginFrame;
    PFN_xrEndFrame EndFrame;
    PFN_xrLocateViews LocateViews;
    PFN_xrEnumerateViewConfigurationViews EnumerateViewConfigurationViews;
    PFN_xrEnumerateSwapchainFormats EnumerateSwapchainFormats;
    PFN_xrCreateSwapchain CreateSwapchain;
    PFN_xrEnumerateSwapchainImages EnumerateSwapchainImages;
    PFN_xrAcquireSwapchainImage AcquireSwapchainImage;
    PFN_xrWaitSwapchainImage WaitSwapchainImage;
    PFN_xrReleaseSwapchainImage ReleaseSwapchainImage;
    PFN_xrStringToPath StringToPath;
    PFN_xrCreateActionSet CreateActionSet;
    PFN_xrCreateAction CreateAction;
    PFN_xrSuggestInteractionProfileBindings SuggestInteractionProfileBindings;
    PFN_xrAttachSessionActionSets AttachSessionActionSets;
    PFN_xrSyncActions SyncActions;
    PFN_xrGetActionStateBoolean GetActionStateBoolean;
    PFN_xrGetActionStateFloat GetActionStateFloat;
    PFN_xrGetActionStateVector2f GetActionStateVector2f;
    PFN_xrLocateSpace LocateSpace;
    PFN_xrCreateActionSpace CreateActionSpace;
    PFN_xrEnumerateReferenceSpaces EnumerateReferenceSpaces;
    PFN_xrCreateReferenceSpace CreateReferenceSpace;
};

XrFn f{};

XrInstance g_instance = XR_NULL_HANDLE;
XrSystemId g_system = XR_NULL_SYSTEM_ID;
XrSession g_session = XR_NULL_HANDLE;
XrSpace g_ref_space = XR_NULL_HANDLE;
XrReferenceSpaceType g_ref_type = XR_REFERENCE_SPACE_TYPE_LOCAL;
XrSwapchain g_swapchain = XR_NULL_HANDLE;
std::vector<XrSwapchainImageOpenGLESKHR> g_sw_images;
uint32_t g_eye_w = 0, g_eye_h = 0;

EGLDisplay g_egl_dpy = EGL_NO_DISPLAY;
EGLConfig g_egl_cfg = nullptr;
EGLContext g_egl_ctx = EGL_NO_CONTEXT;
EGLSurface g_egl_surf = EGL_NO_SURFACE;

XrActionSet g_action_set = XR_NULL_HANDLE;

struct Hand {
    XrAction grip = XR_NULL_HANDLE;
    XrAction trigger = XR_NULL_HANDLE;
    XrAction squeeze = XR_NULL_HANDLE;
    XrAction stick = XR_NULL_HANDLE;
    XrAction stick_click = XR_NULL_HANDLE;
    XrAction menu = XR_NULL_HANDLE;
    XrAction a = XR_NULL_HANDLE;
    XrAction b = XR_NULL_HANDLE;
    XrPath sub = XR_NULL_PATH;
    XrSpace space = XR_NULL_HANDLE;
    bool trigger_down = false;
    bool squeeze_down = false;
};
Hand g_hands[2];

bool g_running = false;
bool g_exit = false;

struct Sample {
    bool present = false;
    XrPosef pose{};
    float trigger = 0.0f;
    float squeeze = 0.0f;
    XrVector2f stick{0.0f, 0.0f};
    bool stick_click = false;
    bool menu = false;
    bool a = false;
    bool b = false;
};

#define LOAD(field)                                              \
    f.field = (PFN_xr##field)oxr::proc(g_instance, "xr" #field); \
    if (!f.field) {                                              \
        *err = "runtime has no xr" #field;                       \
        return false;                                            \
    }

bool load_fns(std::string* err) {
    LOAD(GetInstanceProperties)
    LOAD(GetSystem)
    LOAD(CreateSession)
    LOAD(BeginSession)
    LOAD(EndSession)
    LOAD(RequestExitSession)
    LOAD(DestroySession)
    LOAD(DestroyInstance)
    LOAD(PollEvent)
    LOAD(WaitFrame)
    LOAD(BeginFrame)
    LOAD(EndFrame)
    LOAD(LocateViews)
    LOAD(EnumerateViewConfigurationViews)
    LOAD(EnumerateSwapchainFormats)
    LOAD(CreateSwapchain)
    LOAD(EnumerateSwapchainImages)
    LOAD(AcquireSwapchainImage)
    LOAD(WaitSwapchainImage)
    LOAD(ReleaseSwapchainImage)
    LOAD(StringToPath)
    LOAD(CreateActionSet)
    LOAD(CreateAction)
    LOAD(SuggestInteractionProfileBindings)
    LOAD(AttachSessionActionSets)
    LOAD(SyncActions)
    LOAD(GetActionStateBoolean)
    LOAD(GetActionStateFloat)
    LOAD(GetActionStateVector2f)
    LOAD(LocateSpace)
    LOAD(CreateActionSpace)
    LOAD(EnumerateReferenceSpaces)
    LOAD(CreateReferenceSpace)
    return true;
}

// The runtime only marks an extension available for this process after it has
// answered xrEnumerateInstanceExtensionProperties: that call is what makes it
// read the calling package's AndroidManifest (log "OpenXR_ExtensionAccess:
// Checking for features of package ..."). Skipping it leaves the supported set
// empty, and xrCreateInstance then rejects XR_KHR_android_create_instance with
// "Extension ... not supported" followed by -9.
bool probe_extensions(std::string* err) {
    auto enumerate = (PFN_xrEnumerateInstanceExtensionProperties)oxr::proc(
        XR_NULL_HANDLE, "xrEnumerateInstanceExtensionProperties");
    if (!enumerate) {
        *err = "runtime has no xrEnumerateInstanceExtensionProperties";
        return false;
    }
    uint32_t count = 0;
    XrResult r = enumerate(nullptr, 0, &count, nullptr);
    if (XR_FAILED(r) || count == 0) {
        *err = "xrEnumerateInstanceExtensionProperties -> " + std::to_string(r);
        return false;
    }
    std::vector<XrExtensionProperties> props(count, XrExtensionProperties{XR_TYPE_EXTENSION_PROPERTIES});
    r = enumerate(nullptr, count, &count, props.data());
    if (XR_FAILED(r)) {
        *err = "xrEnumerateInstanceExtensionProperties(2) -> " + std::to_string(r);
        return false;
    }
    bool has_android = false, has_gles = false;
    for (uint32_t i = 0; i < count; ++i) {
        const char* name = props[i].extensionName;
        if (strcmp(name, "XR_KHR_android_create_instance") == 0) has_android = true;
        if (strcmp(name, "XR_KHR_opengl_es_enable") == 0) has_gles = true;
    }
    LOGI("extensions: %u total, android_create_instance=%d opengl_es_enable=%d", count,
         (int)has_android, (int)has_gles);
    if (!has_android) {
        *err = "runtime does not offer XR_KHR_android_create_instance for this package";
        return false;
    }
    return true;
}

bool create_instance(std::string* err) {
    if (!probe_extensions(err)) return false;
    auto create = (PFN_xrCreateInstance)oxr::proc(XR_NULL_HANDLE, "xrCreateInstance");
    if (!create) {
        *err = "runtime has no xrCreateInstance";
        return false;
    }

    XrInstanceCreateInfoAndroidKHR android_info{XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR};
    android_info.applicationVM = g_vm;
    android_info.applicationActivity = g_activity;

    const char* exts[] = {"XR_KHR_android_create_instance", "XR_KHR_opengl_es_enable"};
    // The runtime needs this struct to bind the instance to the Android Activity
    // that xrInitializeLoaderKHR already registered; without it the Context path
    // reports "Extension XR_KHR_android_create_instance not supported".
    XrInstanceCreateInfo ci{XR_TYPE_INSTANCE_CREATE_INFO};
    ci.next = &android_info;
    ci.applicationInfo.apiVersion = kAppApiVersion;
    strncpy(ci.applicationInfo.applicationName, "anland VR bridge", XR_MAX_APPLICATION_NAME_SIZE - 1);
    ci.applicationInfo.applicationVersion = 1;
    strncpy(ci.applicationInfo.engineName, "anland", XR_MAX_ENGINE_NAME_SIZE - 1);
    ci.applicationInfo.engineVersion = 1;
    ci.enabledExtensionCount = sizeof(exts) / sizeof(exts[0]);
    ci.enabledExtensionNames = exts;

    XrResult r = create(&ci, &g_instance);
    if (XR_FAILED(r)) {
        *err = "xrCreateInstance -> " + std::to_string(r);
        return false;
    }
    auto get_props = (PFN_xrGetInstanceProperties)oxr::proc(g_instance, "xrGetInstanceProperties");
    XrInstanceProperties props{XR_TYPE_INSTANCE_PROPERTIES};
    if (get_props && XR_SUCCEEDED(get_props(g_instance, &props))) {
        LOGI("runtime: %s %u.%u.%u", props.runtimeName,
             (unsigned)XR_VERSION_MAJOR(props.runtimeVersion),
             (unsigned)XR_VERSION_MINOR(props.runtimeVersion),
             (unsigned)XR_VERSION_PATCH(props.runtimeVersion));
    }
    return true;
}

bool egl_init(std::string* err) {
    g_egl_dpy = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (g_egl_dpy == EGL_NO_DISPLAY) {
        *err = "eglGetDisplay failed";
        return false;
    }
    EGLint major = 0, minor = 0;
    if (!eglInitialize(g_egl_dpy, &major, &minor)) {
        *err = "eglInitialize failed";
        return false;
    }
    LOGI("EGL %d.%d", (int)major, (int)minor);

    const EGLint cfg_attrs[] = {
        EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
        EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
        EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8,
        EGL_DEPTH_SIZE, 24,
        EGL_NONE};
    EGLint ncfg = 0;
    if (!eglChooseConfig(g_egl_dpy, cfg_attrs, &g_egl_cfg, 1, &ncfg) || ncfg < 1) {
        *err = "eglChooseConfig found no ES3 pbuffer config";
        return false;
    }

    const EGLint ctx_attrs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    g_egl_ctx = eglCreateContext(g_egl_dpy, g_egl_cfg, EGL_NO_CONTEXT, ctx_attrs);
    if (g_egl_ctx == EGL_NO_CONTEXT) {
        *err = "eglCreateContext failed";
        return false;
    }

    const EGLint pb_attrs[] = {EGL_WIDTH, 16, EGL_HEIGHT, 16, EGL_NONE};
    g_egl_surf = eglCreatePbufferSurface(g_egl_dpy, g_egl_cfg, pb_attrs);
    if (g_egl_surf == EGL_NO_SURFACE) {
        *err = "eglCreatePbufferSurface failed";
        return false;
    }
    if (!eglMakeCurrent(g_egl_dpy, g_egl_surf, g_egl_surf, g_egl_ctx)) {
        *err = "eglMakeCurrent failed";
        return false;
    }
    LOGI("GL: %s | %s", (const char*)glGetString(GL_VERSION), (const char*)glGetString(GL_RENDERER));
    return true;
}

bool create_session(std::string* err) {
    XrSystemGetInfo sgi{XR_TYPE_SYSTEM_GET_INFO};
    sgi.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    XrResult r = f.GetSystem(g_instance, &sgi, &g_system);
    if (XR_FAILED(r)) {
        *err = "xrGetSystem -> " + std::to_string(r);
        return false;
    }

    auto req_gl = (PFN_xrGetOpenGLESGraphicsRequirementsKHR)oxr::proc(
        g_instance, "xrGetOpenGLESGraphicsRequirementsKHR");
    if (req_gl) {
        XrGraphicsRequirementsOpenGLESKHR req{XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_ES_KHR};
        XrResult rr = req_gl(g_instance, g_system, &req);
        LOGI("GLES requirements -> %d (min %u.%u, max %u.%u)", rr,
             (unsigned)XR_VERSION_MAJOR(req.minApiVersionSupported),
             (unsigned)XR_VERSION_MINOR(req.minApiVersionSupported),
             (unsigned)XR_VERSION_MAJOR(req.maxApiVersionSupported),
             (unsigned)XR_VERSION_MINOR(req.maxApiVersionSupported));
    } else {
        LOGW("runtime does not expose xrGetOpenGLESGraphicsRequirementsKHR");
    }

    XrGraphicsBindingOpenGLESAndroidKHR binding{XR_TYPE_GRAPHICS_BINDING_OPENGL_ES_ANDROID_KHR};
    binding.display = g_egl_dpy;
    binding.config = g_egl_cfg;
    binding.context = g_egl_ctx;

    XrSessionCreateInfo sci{XR_TYPE_SESSION_CREATE_INFO};
    sci.next = &binding;
    sci.systemId = g_system;
    r = f.CreateSession(g_instance, &sci, &g_session);
    if (XR_FAILED(r)) {
        *err = "xrCreateSession -> " + std::to_string(r);
        return false;
    }

    uint32_t nspaces = 0;
    f.EnumerateReferenceSpaces(g_session, 0, &nspaces, nullptr);
    std::vector<XrReferenceSpaceType> spaces(nspaces);
    f.EnumerateReferenceSpaces(g_session, nspaces, &nspaces, spaces.data());
    bool has_stage = false, has_floor = false;
    for (XrReferenceSpaceType t : spaces) {
        if (t == XR_REFERENCE_SPACE_TYPE_STAGE) has_stage = true;
        if (t == XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR_EXT) has_floor = true;
    }
    g_ref_type = has_stage ? XR_REFERENCE_SPACE_TYPE_STAGE
                 : has_floor ? XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR_EXT
                             : XR_REFERENCE_SPACE_TYPE_LOCAL;
    XrReferenceSpaceCreateInfo rsci{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    rsci.referenceSpaceType = g_ref_type;
    rsci.poseInReferenceSpace.orientation.w = 1.0f;
    r = f.CreateReferenceSpace(g_session, &rsci, &g_ref_space);
    if (XR_FAILED(r)) {
        *err = "xrCreateReferenceSpace -> " + std::to_string(r);
        return false;
    }
    LOGI("reference space: type %d (%s)", (int)g_ref_type,
         g_ref_type == XR_REFERENCE_SPACE_TYPE_STAGE ? "stage" : "local");
    return true;
}

bool create_swapchain(std::string* err) {
    uint32_t nviews = 2;
    XrViewConfigurationView vcv[2]{};
    for (int i = 0; i < 2; i++) vcv[i].type = XR_TYPE_VIEW_CONFIGURATION_VIEW;
    XrResult r = f.EnumerateViewConfigurationViews(
        g_instance, g_system, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 2, &nviews, vcv);
    if (XR_FAILED(r) || nviews < 2) {
        *err = "xrEnumerateViewConfigurationViews -> " + std::to_string(r);
        return false;
    }
    g_eye_w = vcv[0].recommendedImageRectWidth;
    g_eye_h = vcv[0].recommendedImageRectHeight;
    LOGI("view config: %u views, recommended %ux%u per eye", nviews, g_eye_w, g_eye_h);

    uint32_t nfmt = 0;
    f.EnumerateSwapchainFormats(g_session, 0, &nfmt, nullptr);
    std::vector<int64_t> fmts(nfmt);
    f.EnumerateSwapchainFormats(g_session, nfmt, &nfmt, fmts.data());
    int64_t chosen = 0;
    for (int64_t fmt : fmts) {
        if (fmt == (int64_t)GL_SRGB8_ALPHA8) {
            chosen = fmt;
            break;
        }
        if (fmt == (int64_t)GL_RGBA8 && chosen == 0) chosen = fmt;
    }
    if (chosen == 0) {
        *err = "runtime offers no RGBA8/sRGB8 swapchain format";
        return false;
    }
    g_sw_format = chosen;
    LOGI("swapchain format: 0x%llx (%s)", (unsigned long long)chosen,
         chosen == (int64_t)GL_SRGB8_ALPHA8 ? "sRGB8_ALPHA8" : "RGBA8");

    XrSwapchainCreateInfo sci{XR_TYPE_SWAPCHAIN_CREATE_INFO};
    sci.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
    sci.format = chosen;
    sci.sampleCount = 1;
    sci.width = g_eye_w;
    sci.height = g_eye_h;
    sci.faceCount = 1;
    sci.arraySize = 2;
    sci.mipCount = 1;
    r = f.CreateSwapchain(g_session, &sci, &g_swapchain);
    if (XR_FAILED(r)) {
        *err = "xrCreateSwapchain -> " + std::to_string(r);
        return false;
    }

    uint32_t nimg = 0;
    f.EnumerateSwapchainImages(g_swapchain, 0, &nimg, nullptr);
    g_sw_images.resize(nimg);
    for (auto& img : g_sw_images) img.type = XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_ES_KHR;
    r = f.EnumerateSwapchainImages(g_swapchain, nimg, &nimg,
                                   (XrSwapchainImageBaseHeader*)g_sw_images.data());
    if (XR_FAILED(r)) {
        *err = "xrEnumerateSwapchainImages -> " + std::to_string(r);
        return false;
    }
    LOGI("swapchain: %u images", nimg);
    return true;
}

XrPath path_of(const char* s) {
    XrPath p = XR_NULL_PATH;
    if (XR_FAILED(f.StringToPath(g_instance, s, &p))) {
        LOGE("unsupported path: %s", s);
    }
    return p;
}

bool make_action(const char* name, const char* label, XrActionType type, XrPath sub, XrAction* out) {
    XrActionCreateInfo ci{XR_TYPE_ACTION_CREATE_INFO};
    strncpy(ci.actionName, name, XR_MAX_ACTION_NAME_SIZE - 1);
    strncpy(ci.localizedActionName, label, XR_MAX_LOCALIZED_ACTION_NAME_SIZE - 1);
    ci.actionType = type;
    ci.countSubactionPaths = 1;
    ci.subactionPaths = &sub;
    XrResult r = f.CreateAction(g_action_set, &ci, out);
    if (XR_FAILED(r)) {
        LOGE("xrCreateAction(%s) -> %d", name, r);
        return false;
    }
    return true;
}

bool create_actions(std::string* err) {
    XrActionSetCreateInfo asi{XR_TYPE_ACTION_SET_CREATE_INFO};
    strncpy(asi.actionSetName, "anland_bridge", XR_MAX_ACTION_SET_NAME_SIZE - 1);
    strncpy(asi.localizedActionSetName, "anland bridge", XR_MAX_LOCALIZED_ACTION_SET_NAME_SIZE - 1);
    XrResult r = f.CreateActionSet(g_instance, &asi, &g_action_set);
    if (XR_FAILED(r)) {
        *err = "xrCreateActionSet -> " + std::to_string(r);
        return false;
    }

    const char* sides[2] = {"left", "right"};
    std::vector<XrActionSuggestedBinding> binds;
    for (int h = 0; h < 2; h++) {
        Hand& hand = g_hands[h];
        std::string side = sides[h];
        std::string base = "/user/hand/" + side;
        hand.sub = path_of(base.c_str());

        auto add = [&](const char* action_name, const char* label, XrActionType type,
                       const char* binding_path, XrAction* out) -> bool {
            // Localized action names must be unique inside one action set: reusing
            // "Grip" for both hands makes xrCreateAction answer -48
            // (XR_ERROR_LOCALIZED_NAME_DUPLICATED).
            std::string unique_label = std::string(label) + " " + side;
            if (!make_action(action_name, unique_label.c_str(), type, hand.sub, out)) return false;
            XrActionSuggestedBinding sb;
            sb.action = *out;
            sb.binding = path_of(binding_path);
            if (sb.binding != XR_NULL_PATH) binds.push_back(sb);
            return true;
        };

        if (!add((std::string("grip_") + side).c_str(), "Grip", XR_ACTION_TYPE_POSE_INPUT,
                 (base + "/input/grip/pose").c_str(), &hand.grip)) {
            *err = "action grip_" + side;
            return false;
        }
        if (!add((std::string("trigger_") + side).c_str(), "Trigger", XR_ACTION_TYPE_FLOAT_INPUT,
                 (base + "/input/trigger/value").c_str(), &hand.trigger)) {
            *err = "action trigger_" + side;
            return false;
        }
        if (!add((std::string("squeeze_") + side).c_str(), "Squeeze", XR_ACTION_TYPE_FLOAT_INPUT,
                 (base + "/input/squeeze/value").c_str(), &hand.squeeze)) {
            *err = "action squeeze_" + side;
            return false;
        }
        if (!add((std::string("stick_") + side).c_str(), "Thumbstick",
                 XR_ACTION_TYPE_VECTOR2F_INPUT,
                 (base + "/input/thumbstick").c_str(), &hand.stick)) {
            *err = "action stick_" + side;
            return false;
        }
        if (!add((std::string("stick_click_") + side).c_str(), "Thumbstick click",
                 XR_ACTION_TYPE_BOOLEAN_INPUT,
                 (base + "/input/thumbstick/click").c_str(), &hand.stick_click)) {
            *err = "action stick_click_" + side;
            return false;
        }
        if (h == 0) {
            // The wire shares one bit pair per hand: X/Y travel as A/B of slot 0.
            if (!add("menu_left", "Menu", XR_ACTION_TYPE_BOOLEAN_INPUT,
                     "/user/hand/left/input/menu/click", &hand.menu) ||
                !add("x_left", "X", XR_ACTION_TYPE_BOOLEAN_INPUT,
                     "/user/hand/left/input/x/click", &hand.a) ||
                !add("y_left", "Y", XR_ACTION_TYPE_BOOLEAN_INPUT,
                     "/user/hand/left/input/y/click", &hand.b)) {
                *err = "actions menu/x/y";
                return false;
            }
        } else {
            if (!add("a_right", "A", XR_ACTION_TYPE_BOOLEAN_INPUT,
                     "/user/hand/right/input/a/click", &hand.a) ||
                !add("b_right", "B", XR_ACTION_TYPE_BOOLEAN_INPUT,
                     "/user/hand/right/input/b/click", &hand.b)) {
                *err = "actions a/b";
                return false;
            }
        }
    }

    XrPath profile = path_of("/interaction_profiles/oculus/touch_controller");
    if (profile == XR_NULL_PATH) {
        *err = "runtime does not know the oculus touch profile";
        return false;
    }
    XrInteractionProfileSuggestedBinding ipb{XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    ipb.interactionProfile = profile;
    ipb.countSuggestedBindings = (uint32_t)binds.size();
    ipb.suggestedBindings = binds.data();
    r = f.SuggestInteractionProfileBindings(g_instance, &ipb);
    if (XR_FAILED(r)) {
        *err = "xrSuggestInteractionProfileBindings -> " + std::to_string(r);
        return false;
    }
    LOGI("suggested %zu bindings for touch_controller", binds.size());
    return true;
}

bool create_action_spaces(std::string* err) {
    for (int h = 0; h < 2; h++) {
        XrActionSpaceCreateInfo sci{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        sci.action = g_hands[h].grip;
        sci.subactionPath = g_hands[h].sub;
        sci.poseInActionSpace.orientation.w = 1.0f;
        XrResult r = f.CreateActionSpace(g_session, &sci, &g_hands[h].space);
        if (XR_FAILED(r)) {
            *err = "xrCreateActionSpace -> " + std::to_string(r);
            return false;
        }
    }
    // Until the set is attached xrSyncActions fails with
    // XR_ERROR_ACTIONSET_NOT_ATTACHED and every action reads as inactive, so the
    // input block would carry present=0 and all-zero buttons forever.
    XrSessionActionSetsAttachInfo ai{XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    ai.countActionSets = 1;
    ai.actionSets = &g_action_set;
    XrResult r = f.AttachSessionActionSets(g_session, &ai);
    if (XR_FAILED(r)) {
        *err = "xrAttachSessionActionSets -> " + std::to_string(r);
        return false;
    }
    return true;
}

bool get_bool(XrAction act, XrPath sub) {
    if (act == XR_NULL_HANDLE) return false;
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = act;
    gi.subactionPath = sub;
    XrActionStateBoolean st{XR_TYPE_ACTION_STATE_BOOLEAN};
    return XR_SUCCEEDED(f.GetActionStateBoolean(g_session, &gi, &st)) && st.isActive &&
           st.currentState == XR_TRUE;
}

float get_float(XrAction act, XrPath sub) {
    if (act == XR_NULL_HANDLE) return 0.0f;
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = act;
    gi.subactionPath = sub;
    XrActionStateFloat st{XR_TYPE_ACTION_STATE_FLOAT};
    return (XR_SUCCEEDED(f.GetActionStateFloat(g_session, &gi, &st)) && st.isActive)
               ? st.currentState
               : 0.0f;
}

XrVector2f get_vec2(XrAction act, XrPath sub) {
    XrVector2f v{0.0f, 0.0f};
    if (act == XR_NULL_HANDLE) return v;
    XrActionStateGetInfo gi{XR_TYPE_ACTION_STATE_GET_INFO};
    gi.action = act;
    gi.subactionPath = sub;
    XrActionStateVector2f st{XR_TYPE_ACTION_STATE_VECTOR2F};
    if (XR_SUCCEEDED(f.GetActionStateVector2f(g_session, &gi, &st)) && st.isActive) return st.currentState;
    return v;
}

/** Applies the press/release hysteresis that Touch's analog-only trigger needs. */
void update_click(bool& state, float value) {
    if (state) {
        if (value < 0.45f) state = false;
    } else if (value > 0.65f) {
        state = true;
    }
}

Sample sample_hand(int h, XrTime t) {
    Sample s;
    Hand& hand = g_hands[h];

    XrSpaceLocation loc{XR_TYPE_SPACE_LOCATION};
    if (hand.space != XR_NULL_HANDLE &&
        XR_SUCCEEDED(f.LocateSpace(hand.space, g_ref_space, t, &loc))) {
        const uint64_t want = XR_SPACE_LOCATION_POSITION_VALID_BIT |
                              XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
        if ((loc.locationFlags & want) == want) {
            s.present = true;
            s.pose = loc.pose;
        }
    }

    s.trigger = get_float(hand.trigger, hand.sub);
    s.squeeze = get_float(hand.squeeze, hand.sub);
    s.stick = get_vec2(hand.stick, hand.sub);
    s.stick_click = get_bool(hand.stick_click, hand.sub);
    s.menu = get_bool(hand.menu, hand.sub);
    s.a = get_bool(hand.a, hand.sub);
    s.b = get_bool(hand.b, hand.sub);
    update_click(hand.trigger_down, s.trigger);
    update_click(hand.squeeze_down, s.squeeze);
    return s;
}

void publish_pose(const XrView views[2], const XrViewState& vs, const XrFrameState& fs) {
    if (!g_pose_writer.map) return;
    anland_xr_pose p{};
    p.sample_ns = now_ns();
    p.period_ns = fs.predictedDisplayPeriod > 0 ? (uint64_t)fs.predictedDisplayPeriod : 0;
    // The guest wants the head, i.e. the point between the eyes: it adds half
    // the IPD per eye itself.
    const XrQuaternionf& a = views[0].pose.orientation;
    const XrQuaternionf& b = views[1].pose.orientation;
    const double s = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0.0f ? -1.0 : 1.0;
    double q[4] = {a.x + s * b.x, a.y + s * b.y, a.z + s * b.z, a.w + s * b.w};
    const double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (int i = 0; i < 4; i++) p.quat[i] = n > 1e-6 ? q[i] / n : (i == 3 ? 1.0 : 0.0);
    p.pos[0] = 0.5 * (views[0].pose.position.x + views[1].pose.position.x);
    p.pos[1] = 0.5 * (views[0].pose.position.y + views[1].pose.position.y);
    p.pos[2] = 0.5 * (views[0].pose.position.z + views[1].pose.position.z);
    for (int e = 0; e < 2; e++) {
        p.eye_fov[e][0] = tanf(views[e].fov.angleLeft);
        p.eye_fov[e][1] = tanf(views[e].fov.angleRight);
        p.eye_fov[e][2] = tanf(views[e].fov.angleUp);
        p.eye_fov[e][3] = tanf(views[e].fov.angleDown);
    }
    const double dx = views[0].pose.position.x - views[1].pose.position.x;
    const double dy = views[0].pose.position.y - views[1].pose.position.y;
    const double dz = views[0].pose.position.z - views[1].pose.position.z;
    p.ipd = sqrt(dx * dx + dy * dy + dz * dz);
    const uint64_t flags = vs.viewStateFlags;
    p.tracking = ((flags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) &&
                  (flags & XR_VIEW_STATE_POSITION_VALID_BIT))
                     ? 1u
                     : 0u;
    g_pose_writer.write_pose(p);

    static bool logged = false;
    if (!logged) {
        logged = true;
        LOGI("pose space=%d pos=(%.3f, %.3f, %.3f) quat=(%.3f, %.3f, %.3f, %.3f) ipd=%.1fmm",
             (int)g_ref_type, p.pos[0], p.pos[1], p.pos[2], p.quat[0], p.quat[1], p.quat[2],
             p.quat[3], p.ipd * 1000.0);
    }
}

void publish_input(const Sample s[2]) {
    if (!g_input_writer.map) return;
    anland_xr_input in{};
    in.sample_ns = now_ns();
    in.n = 2;
    for (int h = 0; h < 2; h++) {
        anland_xr_controller& c = in.c[h];
        const Sample& smp = s[h];
        c.present = smp.present ? 1u : 0u;
        c.trigger = smp.trigger;
        c.grip = smp.squeeze;
        c.stick_x = smp.stick.x;
        c.stick_y = smp.stick.y;
        uint32_t bits = 0;
        if (smp.stick_click) bits |= ANLAND_XR_BTN_STICK_CLICK;
        if (smp.menu) bits |= ANLAND_XR_BTN_MENU;
        if (smp.a) bits |= ANLAND_XR_BTN_A;
        if (smp.b) bits |= ANLAND_XR_BTN_B;
        if (g_hands[h].trigger_down) bits |= ANLAND_XR_BTN_TRIGGER_CLICK;
        if (g_hands[h].squeeze_down) bits |= ANLAND_XR_BTN_GRIP_CLICK;
        c.buttons = bits;
        if (smp.present) {
            c.quat[0] = smp.pose.orientation.x;
            c.quat[1] = smp.pose.orientation.y;
            c.quat[2] = smp.pose.orientation.z;
            c.quat[3] = smp.pose.orientation.w;
            c.pos[0] = smp.pose.position.x;
            c.pos[1] = smp.pose.position.y;
            c.pos[2] = smp.pose.position.z;
        } else {
            c.quat[3] = 1.0;
        }
    }
    g_input_writer.write_input(in);
}

void poll_events() {
    while (true) {
        XrEventDataBuffer ev{XR_TYPE_EVENT_DATA_BUFFER};
        XrResult pr = f.PollEvent(g_instance, &ev);
        // "No more events" is XR_EVENT_UNAVAILABLE (=4), which XR_SUCCEEDED()
        // happily reports as success; treating that as an event spins the frame
        // loop at 100% CPU and never reaches xrWaitFrame.
        if (pr != XR_SUCCESS || ev.type == XR_TYPE_UNKNOWN) break;
        if (ev.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
            auto* sc = reinterpret_cast<XrEventDataSessionStateChanged*>(&ev);
            LOGI("session state -> %d", (int)sc->state);
            if (sc->state == XR_SESSION_STATE_READY) {
                XrSessionBeginInfo bi{XR_TYPE_SESSION_BEGIN_INFO};
                bi.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                XrResult r = f.BeginSession(g_session, &bi);
                LOGI("xrBeginSession -> %d", r);
                g_running = XR_SUCCEEDED(r);
            } else if (sc->state == XR_SESSION_STATE_STOPPING) {
                f.EndSession(g_session);
                g_running = false;
            } else if (sc->state == XR_SESSION_STATE_EXITING ||
                       sc->state == XR_SESSION_STATE_LOSS_PENDING) {
                g_exit = true;
            }
        }
        ev = XrEventDataBuffer{XR_TYPE_EVENT_DATA_BUFFER};
    }
}

void frame_loop() {
    uint64_t frames = 0;
    uint64_t t_start = now_ns();
    bool clock_logged = false;
    uint64_t exit_deadline = 0;

    while (!g_exit) {
        if (g_stop) {
            // Leave the way the spec wants it: ask, keep the frames coming until
            // the runtime says STOPPING. Bounded, the UI thread waits for us.
            if (!g_running) break;
            if (!exit_deadline) {
                XrResult r = f.RequestExitSession(g_session);
                LOGI("xrRequestExitSession -> %d", r);
                if (XR_FAILED(r)) break;
                exit_deadline = now_ns() + 500ull * 1000 * 1000;
            } else if (now_ns() > exit_deadline) {
                LOGW("runtime did not stop the session in time");
                break;
            }
        }
        poll_events();
        if (!g_running) {
            usleep(10 * 1000);
            continue;
        }

        XrFrameWaitInfo wi{XR_TYPE_FRAME_WAIT_INFO};
        XrFrameState fs{XR_TYPE_FRAME_STATE};
        if (frames < 3) LOGI("frame %llu: xrWaitFrame ...", (unsigned long long)frames);
        XrResult wr = f.WaitFrame(g_session, &wi, &fs);
        if (frames < 3) LOGI("frame %llu: xrWaitFrame -> %d", (unsigned long long)frames, wr);
        if (XR_FAILED(wr)) {
            LOGE("xrWaitFrame -> %d", wr);
            break;
        }

        XrFrameBeginInfo bi{XR_TYPE_FRAME_BEGIN_INFO};
        if (XR_FAILED(f.BeginFrame(g_session, &bi))) {
            LOGE("xrBeginFrame failed");
            break;
        }

        XrActiveActionSet active{g_action_set, XR_NULL_PATH};
        XrActionsSyncInfo sync{XR_TYPE_ACTIONS_SYNC_INFO};
        sync.countActiveActionSets = 1;
        sync.activeActionSets = &active;
        f.SyncActions(g_session, &sync);

        XrViewLocateInfo vli{XR_TYPE_VIEW_LOCATE_INFO};
        vli.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
        vli.displayTime = fs.predictedDisplayTime;
        vli.space = g_ref_space;
        XrViewState vs{XR_TYPE_VIEW_STATE};
        uint32_t vcount = 2;
        XrView views[2]{};
        views[0].type = XR_TYPE_VIEW;
        views[1].type = XR_TYPE_VIEW;
        XrResult lr = f.LocateViews(g_session, &vli, &vs, 2, &vcount, views);
        const bool located = XR_SUCCEEDED(lr) && vcount == 2;

        if (!clock_logged) {
            clock_logged = true;
            const int64_t now = (int64_t)now_ns();
            const double delta_ms = (double)(now - (int64_t)fs.predictedDisplayTime) / 1e6;
            LOGI("clock: now_ns=%lld predictedDisplayTime=%lld delta_ms=%.1f",
                 (long long)now, (long long)fs.predictedDisplayTime, delta_ms);
        }

        bool submitted = false;
        XrCompositionLayerProjectionView pv[2]{};
        if (fs.shouldRender == XR_TRUE && located) {
            uint32_t img = 0;
            XrSwapchainImageAcquireInfo ai{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
            if (XR_SUCCEEDED(f.AcquireSwapchainImage(g_swapchain, &ai, &img))) {
                XrSwapchainImageWaitInfo swi{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
                swi.timeout = XR_INFINITE_DURATION;
                if (XR_SUCCEEDED(f.WaitSwapchainImage(g_swapchain, &swi))) {
                    g_renderer.resize(g_eye_w, g_eye_h);
                    for (int e = 0; e < 2; e++) {
                        g_renderer.draw_eye(g_sw_images[img].image, e, views[e].pose, views[e].fov);
                    }
                    XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
                    f.ReleaseSwapchainImage(g_swapchain, &ri);

                    for (int e = 0; e < 2; e++) {
                        pv[e].type = XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW;
                        pv[e].pose = views[e].pose;
                        pv[e].fov = views[e].fov;
                        pv[e].subImage.swapchain = g_swapchain;
                        pv[e].subImage.imageRect.offset = {0, 0};
                        pv[e].subImage.imageRect.extent = {(int32_t)g_eye_w, (int32_t)g_eye_h};
                        pv[e].subImage.imageArrayIndex = (uint32_t)e;
                    }
                    submitted = true;
                }
            } else {
                LOGE("xrAcquireSwapchainImage failed");
            }
        }

        XrCompositionLayerProjection layer{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
        layer.space = g_ref_space;
        layer.viewCount = 2;
        layer.views = pv;
        const XrCompositionLayerBaseHeader* layers[1] = {
            reinterpret_cast<const XrCompositionLayerBaseHeader*>(&layer)};

        XrFrameEndInfo fei{XR_TYPE_FRAME_END_INFO};
        fei.displayTime = fs.predictedDisplayTime;
        fei.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        fei.layerCount = submitted ? 1 : 0;
        fei.layers = submitted ? layers : nullptr;
        XrResult er = f.EndFrame(g_session, &fei);
        if (XR_FAILED(er) && frames % 300 == 0) LOGE("xrEndFrame -> %d", er);

        if (g_active && located) {
            publish_pose(views, vs, fs);
            Sample samples[2] = {sample_hand(0, fs.predictedDisplayTime),
                                 sample_hand(1, fs.predictedDisplayTime)};
            publish_input(samples);
        }

        frames++;
        if (frames % 300 == 0) {
            const double secs = (double)(now_ns() - t_start) / 1e9;
            LOGI("%llu frames in %.1fs = %.1f fps (eye %ux%u)", (unsigned long long)frames, secs,
                 frames / secs, g_eye_w, g_eye_h);
        }
    }

    g_running = false;
    LOGI("frame loop left after %llu frames", (unsigned long long)frames);
}

bool choose_dir(const std::string& dir, const std::string& fallback, std::string* err) {
    std::string why;
    if (g_pose_writer.open_at(dir, ANLAND_XR_POSE_EXT_FILE, &why) &&
        g_input_writer.open_at(dir, ANLAND_XR_INPUT_EXT_FILE, &why)) {
        g_dir_used = dir;
        LOGI("runtime dir: %s (anland-xr-pose-ext + anland-xr-input-ext)", dir.c_str());
        return true;
    }
    LOGW("runtime dir %s unusable (%s), falling back to %s", dir.c_str(), why.c_str(),
         fallback.c_str());
    g_pose_writer.close_block();
    if (g_pose_writer.open_at(fallback, ANLAND_XR_POSE_EXT_FILE, &why) &&
        g_input_writer.open_at(fallback, ANLAND_XR_INPUT_EXT_FILE, &why)) {
        g_dir_used = fallback;
        LOGI("runtime dir: %s (anland-xr-pose-ext + anland-xr-input-ext)", fallback.c_str());
        return true;
    }
    *err = "no writable runtime dir: " + why;
    return false;
}

// Undo everything bridge_main() set up, whatever it got to, so that the next
// Activity in this process starts from zero. Runs on the bridge thread.
void teardown() {
    // Destroying the session/instance takes swapchain, spaces and actions along.
    if (g_session != XR_NULL_HANDLE && f.DestroySession) f.DestroySession(g_session);
    if (g_instance != XR_NULL_HANDLE) {
        auto destroy = f.DestroyInstance
            ? f.DestroyInstance
            : (PFN_xrDestroyInstance)oxr::proc(g_instance, "xrDestroyInstance");
        if (destroy) LOGI("xrDestroyInstance -> %d", destroy(g_instance));
    }
    f = XrFn{};
    g_session = XR_NULL_HANDLE;
    g_instance = XR_NULL_HANDLE;
    g_system = XR_NULL_SYSTEM_ID;
    g_ref_space = XR_NULL_HANDLE;
    g_swapchain = XR_NULL_HANDLE;
    g_sw_images.clear();
    g_action_set = XR_NULL_HANDLE;
    g_hands[0] = Hand{};
    g_hands[1] = Hand{};
    g_running = false;
    g_exit = false;
    g_readback_done = false;
    g_renderer = Renderer{};  // its GL names die with the context below

    // The display itself is shared with the app's own UI: no eglTerminate.
    if (g_egl_dpy != EGL_NO_DISPLAY) {
        eglMakeCurrent(g_egl_dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (g_egl_surf != EGL_NO_SURFACE) eglDestroySurface(g_egl_dpy, g_egl_surf);
        if (g_egl_ctx != EGL_NO_CONTEXT) eglDestroyContext(g_egl_dpy, g_egl_ctx);
    }
    g_egl_surf = EGL_NO_SURFACE;
    g_egl_ctx = EGL_NO_CONTEXT;
    g_egl_dpy = EGL_NO_DISPLAY;

    g_pose_writer.close_block();
    g_input_writer.close_block();
    oxr::loader_reset();
}

// The runtime ended the session on its own (user quit from the universal menu):
// close the Activity too, or the next launch only brings a dead one to front.
void finish_activity(JNIEnv* env) {
    if (!env || !g_activity) return;
    jclass cls = env->GetObjectClass(g_activity);
    jmethodID m = env->GetMethodID(cls, "onBridgeExit", "()V");
    if (m) env->CallVoidMethod(g_activity, m);
    if (env->ExceptionCheck()) env->ExceptionClear();
    env->DeleteLocalRef(cls);
}

bool bridge_main(std::string* err) {
    if (!create_instance(err)) return false;
    if (!load_fns(err)) return false;
    if (!egl_init(err)) return false;
    if (!create_session(err)) return false;
    if (!create_swapchain(err)) return false;
    if (!create_actions(err)) return false;
    if (!create_action_spaces(err)) return false;
    if (!g_renderer.init()) {
        *err = "GL renderer init failed";
        return false;
    }
    frame_loop();
    return true;
}

void run_bridge(std::string dir, std::string fallback) {
    JNIEnv* env = nullptr;
    bool attached = false;
    if (g_vm && g_vm->GetEnv((void**)&env, JNI_VERSION_1_6) == JNI_EDETACHED) {
        if (g_vm->AttachCurrentThread(&env, nullptr) == JNI_OK) attached = true;
    }

    std::string err;
    // The Meta runtime scopes the loader-init "context" to the calling thread:
    // if xrInitializeLoaderKHR runs on the Java thread and xrCreateInstance on
    // this one, it logs "detected non-Context OpenXR client without
    // xrInitializeLoaderKHR" and create fails with XR_ERROR_RUNTIME_FAILURE (-9).
    // So both calls have to happen here.
    if (!oxr::loader_init(g_vm, g_activity, &err)) {
        LOGE("loader: %s", err.c_str());
        oxr::loader_reset();
        g_started = false;
        if (attached) g_vm->DetachCurrentThread();
        return;
    }
    LOGI("runtime loaded from %s", oxr::origin());

    if (!choose_dir(dir, fallback, &err)) {
        LOGE("runtime dir: %s", err.c_str());
    } else if (bridge_main(&err)) {
        LOGI("bridge stopped cleanly");
    } else {
        LOGE("bridge failed: %s", err.c_str());
    }

    const bool runtime_quit = g_exit && !g_stop;
    teardown();
    if (runtime_quit) finish_activity(env);
    g_started = false;
    if (attached) g_vm->DetachCurrentThread();
}

// Stop the bridge thread and drop the Activity it was bound to (UI thread).
void stop_bridge(JNIEnv* env) {
    g_stop = true;
    if (g_thread.joinable()) g_thread.join();
    if (g_activity) {
        env->DeleteGlobalRef(g_activity);
        g_activity = nullptr;
    }
    g_started = false;
}

}  // namespace

// -------------------------------------------------------------------- JNI --

extern "C" JNIEXPORT jstring JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeCreate(JNIEnv* env, jclass, jobject activity,
                                                         jstring dir_j, jstring fallback_j) {
    // A quick relaunch creates the new Activity before the old one is destroyed:
    // the newest one owns the bridge. Also joins a thread that ended by itself.
    stop_bridge(env);

    const char* d = dir_j ? env->GetStringUTFChars(dir_j, nullptr) : nullptr;
    const char* fb = fallback_j ? env->GetStringUTFChars(fallback_j, nullptr) : nullptr;
    std::string dir = d ? d : "/data/local/tmp/awl";
    std::string fallback = fb ? fb : "/data/local/tmp/awl";
    if (d) env->ReleaseStringUTFChars(dir_j, d);
    if (fb) env->ReleaseStringUTFChars(fallback_j, fb);

    if (g_vm == nullptr) env->GetJavaVM(&g_vm);
    g_activity = env->NewGlobalRef(activity);

    g_stop = false;
    g_started = true;
    g_thread = std::thread(run_bridge, dir, fallback);

    std::string msg = "OpenXR thread started";
    return env->NewStringUTF(msg.c_str());
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeSetActive(JNIEnv*, jclass, jboolean active) {
    g_active = active == JNI_TRUE;
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeDestroy(JNIEnv* env, jclass, jobject activity) {
    // late onDestroy of an Activity that a newer one has already replaced
    if (!g_activity || !env->IsSameObject(g_activity, activity)) return;
    stop_bridge(env);
}
