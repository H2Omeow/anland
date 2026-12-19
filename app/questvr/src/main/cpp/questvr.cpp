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
 * takes the display and submits two eye views directly.
 *
 * Desktop quad: one daemon window (normally a nested desktop compositor, whose
 * single toplevel is the whole desktop) is shown on an XrCompositionLayerQuad.
 * The quad's swapchain is an Android-surface swapchain; its Surface goes to the
 * daemon over binder (Java side, DesktopLink) exactly like an Activity's
 * Surface would, so the daemon renders the window straight into the layer and
 * the runtime reprojects it at display rate. The controller's aim ray is
 * intersected with the quad and sent back as wl_pointer events.
 */
#include <android/log.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <android/hardware_buffer.h>
#include <GLES3/gl32.h>
#include <GLES2/gl2ext.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <memory>
#include <condition_variable>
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
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "oxr_loader.h"

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "questvr", __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, "questvr", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "questvr", __VA_ARGS__)

// Shared with the daemon and the OpenVR driver; layout-only header.
#include "anland_xr_wire.h"
#include "questxr_proto.h"
#include "awl_ahb.hpp"
#include "awl_geom.h"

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

// Bridge thread only: JNI env of the thread that runs the frame loop.
JNIEnv* g_env = nullptr;
jmethodID g_m_desk_ready = nullptr;    // Activity.desktopSurfaceReady(Surface,int,int)
jmethodID g_m_desk_input = nullptr;    // Activity.desktopInput(int,int,float x4)
jmethodID g_m_desk_release = nullptr;  // Activity.desktopRelease()
jmethodID g_m_desk_keyboard = nullptr; // Activity.desktopKeyboard()
jmethodID g_m_panel_ready = nullptr;   // Activity.panelSurfaceReady(Surface,int,int)
jmethodID g_m_panel_pointer = nullptr; // Activity.panelPointer(int action, float u, float v)
jmethodID g_m_env_state = nullptr;     // Activity.environmentState(int mode, boolean passthroughOk)
jmethodID g_m_game_state = nullptr;    // Activity.gameState(int state)
jmethodID g_m_kbd_ready = nullptr;     // Activity.keyboardSurfaceReady(Surface,int,int)
jmethodID g_m_kbd_pointer = nullptr;   // Activity.keyboardPointer(int action, float u, float v)
jmethodID g_m_desk_key = nullptr;      // Activity.desktopKey(int evdev, boolean down)

// What is behind the desktop quad. Chosen on the side panel (Java), applied here.
constexpr int kEnvBlack = 0, kEnvPassthrough = 1, kEnvScene = 2;
std::atomic<int> g_env_want{kEnvBlack};
std::atomic<bool> g_recenter_request{false};
// PC keyboard quad under the desktop: shown or hidden from the panel (Java).
std::atomic<bool> g_kbd_visible{false};
// Pointer capture the daemon asked for (AWL_C_CAPTURE: 0 none, 1 confine,
// 2 lock) and the panel's manual switch. A lock or the switch = look mode:
// sticks turn the view and walk instead of steering an absolute pointer.
std::atomic<int> g_capture{0};
// Panel switch: 0 = follow the game's lock, 1 = always on, 2 = always off.
std::atomic<int> g_look_mode{0};
// Desktop pixel size requested by the panel's resolution buttons; 0 = none.
std::atomic<int> g_resize_w{0}, g_resize_h{0};

// Desktop quad request: written by the UI thread before the bridge thread starts.
struct DeskCfg {
    int w = 1920, h = 1080;   // w == 0: no quad
    float width_m = 2.4f;
    float dist_m = 2.0f;
    bool flip = true;         // see Desk::flip
};
DeskCfg g_desk_cfg_pending;
DeskCfg g_desk_cfg;
// Window the daemon currently renders into the quad; 0 = none. Set from Java.
std::atomic<int64_t> g_desk_window{0};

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

struct V3 {
    float x, y, z;
};

V3 v_add(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 v_sub(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 v_scale(V3 a, float k) { return {a.x * k, a.y * k, a.z * k}; }
V3 v_cross(V3 a, V3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float v_len(V3 a) { return sqrtf(a.x * a.x + a.y * a.y + a.z * a.z); }
V3 v_of(const XrVector3f& v) { return {v.x, v.y, v.z}; }

V3 q_rot(const XrQuaternionf& q, V3 v) {
    const V3 u{q.x, q.y, q.z};
    const V3 t = v_scale(v_cross(u, v), 2.0f);
    return v_add(v_add(v, v_scale(t, q.w)), v_cross(u, t));
}

V3 q_rot_inv(const XrQuaternionf& q, V3 v) {
    return q_rot(XrQuaternionf{-q.x, -q.y, -q.z, q.w}, v);
}

// Rigid transform of a pose (the inverse of mat_view).
Mat4 mat_pose(const XrPosef& p) {
    const V3 cx = q_rot(p.orientation, {1, 0, 0});
    const V3 cy = q_rot(p.orientation, {0, 1, 0});
    const V3 cz = q_rot(p.orientation, {0, 0, 1});
    Mat4 r{};
    r.m[0] = cx.x; r.m[1] = cx.y; r.m[2] = cx.z;
    r.m[4] = cy.x; r.m[5] = cy.y; r.m[6] = cy.z;
    r.m[8] = cz.x; r.m[9] = cz.y; r.m[10] = cz.z;
    r.m[12] = p.position.x; r.m[13] = p.position.y; r.m[14] = p.position.z;
    r.m[15] = 1.0f;
    return r;
}

Mat4 mat_scale(float k) {
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = k;
    r.m[15] = 1.0f;
    return r;
}

Mat4 mat_scale_xy(float sx, float sy) {
    Mat4 r{};
    r.m[0] = sx;
    r.m[5] = sy;
    r.m[10] = r.m[15] = 1.0f;
    return r;
}

// What the projection layer draws on top of the desktop quad.
struct Overlay {
    bool desk = false;   // quad is shown: projection is a transparent overlay
    // Virtual scene: the projection layer is opaque except for holes over the
    // quad layers composited beneath it (base mesh is 3 m wide, see Renderer).
    bool scene = false;
    float floor_y = 0.0f;
    int holes = 0;
    Mat4 hole[3]{};
    bool ray = false;
    V3 ray_a{}, ray_b{};
    bool dot = false;
    Mat4 dot_model{};
};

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
uniform int uMode;    // 0 test pattern, 1 flat colour, 2 pointer dot
uniform vec4 uColor;
out vec4 o;
void main() {
    if (uMode == 1) {
        o = uColor;
        return;
    }
    if (uMode == 2) {
        float r = distance(vUv, vec2(0.5)) * 2.0;
        if (r > 1.0) discard;
        o = r > 0.62 ? vec4(0.03, 0.03, 0.03, 1.0) : vec4(uColor.rgb, 1.0);
        return;
    }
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

// Virtual scene, one full-screen pass: every pixel gets its world direction
// from the eye's fov tangents and orientation. Night sky with a horizon glow
// and sparse stars above, a grid floor fading into the horizon below.
const char* kSceneVert = R"(#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec2 aUv;
out vec2 vNdc;
void main() {
    vNdc = aUv * 2.0 - 1.0;
    gl_Position = vec4(vNdc, 0.0, 1.0);
}
)";

const char* kSceneFrag = R"(#version 300 es
precision highp float;
in vec2 vNdc;
uniform vec4 uTan;    // tangents of the fov: left, right, up, down
uniform mat3 uRot;    // eye orientation
uniform vec3 uEye;
uniform float uFloor;
out vec4 o;
float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453); }
void main() {
    vec2 t = vec2(mix(uTan.x, uTan.y, vNdc.x * 0.5 + 0.5), mix(uTan.w, uTan.z, vNdc.y * 0.5 + 0.5));
    vec3 d = normalize(uRot * vec3(t, -1.0));
    vec3 horizon = vec3(0.20, 0.19, 0.33);
    vec3 col;
    if (d.y >= 0.0) {
        col = mix(horizon, vec3(0.045, 0.065, 0.16), smoothstep(0.0, 0.22, d.y));
        col = mix(col, vec3(0.008, 0.012, 0.04), smoothstep(0.2, 0.9, d.y));
        vec2 sp = vec2(atan(d.z, d.x), asin(clamp(d.y, -1.0, 1.0))) * 70.0;
        float r = hash(floor(sp));
        if (r > 0.988) {
            float star = smoothstep(0.16, 0.0, length(fract(sp) - 0.5));
            col += vec3(0.9, 0.95, 1.0) * star * ((r - 0.988) / 0.012) * smoothstep(0.03, 0.25, d.y);
        }
    } else {
        float dist = (uFloor - uEye.y) / d.y;
        vec3 p = uEye + d * dist;
        vec2 fw = max(fwidth(p.xz), vec2(1e-4));
        vec2 near = abs(fract(p.xz - 0.5) - 0.5);          // distance to the nearest grid line
        vec2 l = 1.0 - smoothstep(fw * 0.8, fw * 2.2, near);
        float line = max(l.x, l.y) * clamp(0.06 / max(fw.x, fw.y), 0.0, 1.0);
        vec3 ground = vec3(0.012, 0.016, 0.035) + vec3(0.10, 0.45, 0.75) * line;
        col = mix(horizon, ground, exp(-dist * 0.09));
    }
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
    GLuint vao_dyn = 0, vbo_dyn = 0;   // 4 vertices rewritten per draw (the ray)
    GLint uMVP = -1, uEye = -1, uMode = -1, uColor = -1;
    GLuint scene = 0;   // 0 = failed to build: the scene falls back to black
    GLint sTan = -1, sRot = -1, sEye = -1, sFloor = -1;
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
        uMode = glGetUniformLocation(prog, "uMode");
        uColor = glGetUniformLocation(prog, "uColor");

        GLuint svs = compile_shader(GL_VERTEX_SHADER, kSceneVert);
        GLuint sfs = compile_shader(GL_FRAGMENT_SHADER, kSceneFrag);
        if (svs && sfs) {
            scene = glCreateProgram();
            glAttachShader(scene, svs);
            glAttachShader(scene, sfs);
            glLinkProgram(scene);
            GLint sok = 0;
            glGetProgramiv(scene, GL_LINK_STATUS, &sok);
            if (!sok) {
                LOGE("scene program link failed");
                glDeleteProgram(scene);
                scene = 0;
            } else {
                sTan = glGetUniformLocation(scene, "uTan");
                sRot = glGetUniformLocation(scene, "uRot");
                sEye = glGetUniformLocation(scene, "uEye");
                sFloor = glGetUniformLocation(scene, "uFloor");
            }
        }
        if (svs) glDeleteShader(svs);
        if (sfs) glDeleteShader(sfs);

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

        glGenVertexArrays(1, &vao_dyn);
        glBindVertexArray(vao_dyn);
        glGenBuffers(1, &vbo_dyn);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_dyn);
        glBufferData(GL_ARRAY_BUFFER, 20 * sizeof(float), nullptr, GL_DYNAMIC_DRAW);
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

    // Ray as a camera-facing strip, pointer dot in the quad's plane. Alpha is 1
    // where something is drawn and 0 elsewhere, so the quad shows through.
    void draw_overlay(const Mat4& proj, const Mat4& view, const XrPosef& eye_pose,
                      const Overlay& ov) {
        glUseProgram(prog);
        if (ov.ray) {
            const V3 dir = v_sub(ov.ray_b, ov.ray_a);
            V3 side = v_cross(dir, v_sub(v_of(eye_pose.position), ov.ray_a));
            const float n = v_len(side);
            if (n > 1e-6f) {
                side = v_scale(side, 0.0015f / n);
                const V3 p[4] = {v_sub(ov.ray_a, side), v_add(ov.ray_a, side),
                                 v_sub(ov.ray_b, side), v_add(ov.ray_b, side)};
                float v[20];
                for (int i = 0; i < 4; i++) {
                    v[i * 5 + 0] = p[i].x;
                    v[i * 5 + 1] = p[i].y;
                    v[i * 5 + 2] = p[i].z;
                    v[i * 5 + 3] = (float)(i & 1);
                    v[i * 5 + 4] = (float)(i >> 1);
                }
                Mat4 mvp = mat_mul(proj, view);
                glBindVertexArray(vao_dyn);
                glBindBuffer(GL_ARRAY_BUFFER, vbo_dyn);
                glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(v), v);
                glUniformMatrix4fv(uMVP, 1, GL_FALSE, mvp.m);
                glUniform1i(uMode, 1);
                glUniform4f(uColor, 0.15f, 0.65f, 1.0f, 1.0f);
                glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
            }
        }
        if (ov.dot) {
            Mat4 mvp = mat_mul(proj, mat_mul(view, ov.dot_model));
            glBindVertexArray(vao);
            glUniformMatrix4fv(uMVP, 1, GL_FALSE, mvp.m);
            glUniform1i(uMode, 2);
            glUniform4f(uColor, 1.0f, 1.0f, 1.0f, 1.0f);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        }
        glBindVertexArray(0);
    }

    // Scene everywhere, then alpha 0 over the quad layers below this one.
    void draw_scene(const Mat4& proj, const Mat4& view, const XrPosef& pose, const XrFovf& fov,
                    const Overlay& ov) {
        if (!scene) return;
        const Mat4 rot = mat_pose(pose);
        const float m3[9] = {rot.m[0], rot.m[1], rot.m[2], rot.m[4], rot.m[5],
                             rot.m[6], rot.m[8], rot.m[9], rot.m[10]};
        glUseProgram(scene);
        glUniform4f(sTan, tanf(fov.angleLeft), tanf(fov.angleRight), tanf(fov.angleUp),
                    tanf(fov.angleDown));
        glUniformMatrix3fv(sRot, 1, GL_FALSE, m3);
        glUniform3f(sEye, pose.position.x, pose.position.y, pose.position.z);
        glUniform1f(sFloor, ov.floor_y);
        glBindVertexArray(vao);
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);

        glUseProgram(prog);
        glUniform1i(uMode, 1);
        glUniform4f(uColor, 0.0f, 0.0f, 0.0f, 0.0f);
        for (int i = 0; i < ov.holes; i++) {
            Mat4 mvp = mat_mul(proj, mat_mul(view, ov.hole[i]));
            glUniformMatrix4fv(uMVP, 1, GL_FALSE, mvp.m);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        }
        glBindVertexArray(0);
    }

    void draw_eye(GLuint tex, int eye, const XrPosef& pose, const XrFovf& fov,
                  const Overlay& ov) {
        glBindFramebuffer(GL_FRAMEBUFFER, fbo[eye]);
        glFramebufferTextureLayer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, tex, 0, eye);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth[eye]);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
            LOGE("FBO incomplete for eye %d", eye);
            return;
        }
        glViewport(0, 0, (GLsizei)w, (GLsizei)h);
        glDisable(GL_DEPTH_TEST);
        if (ov.desk) glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
        else glClearColor(0.02f, 0.02f, 0.03f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        Mat4 proj = mat_proj(fov, 0.05f, 50.0f);
        Mat4 view = mat_view(pose);
        if (ov.desk) {
            if (ov.scene) draw_scene(proj, view, pose, fov, ov);
            draw_overlay(proj, view, pose, ov);
            glFinish();
            return;
        }
        Mat4 model = mat_translate(0.0f, 0.0f, -2.0f);  // 2 m in front of the origin
        Mat4 mvp = mat_mul(proj, mat_mul(view, model));

        glUseProgram(prog);
        glUniformMatrix4fv(uMVP, 1, GL_FALSE, mvp.m);
        glUniform1i(uEye, eye);
        glUniform1i(uMode, 0);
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
    PFN_xrDestroySwapchain DestroySwapchain;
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
    PFN_xrApplyHapticFeedback ApplyHapticFeedback;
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

// Performance extensions (probed at instance creation).
bool g_has_perf = false, g_has_thread = false, g_has_refresh = false;
bool g_image_layout_on = false; // XR_FB_composition_layer_image_layout enabled on the instance
// The game stream lets the layer flip rows (no CPU pass) unless
// `setprop debug.questvr.cpuflip 1` says the runtime ignores that on its layers.
std::atomic<bool> g_stream_layer_flip{false};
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
    XrAction aim = XR_NULL_HANDLE;
    // Only the game stream (questxr) uses these: haptics and the touch sensors.
    XrAction haptic = XR_NULL_HANDLE;
    XrAction trig_touch = XR_NULL_HANDLE;
    XrAction stick_touch = XR_NULL_HANDLE;
    XrAction rest_touch = XR_NULL_HANDLE;
    XrAction a_touch = XR_NULL_HANDLE;
    XrAction b_touch = XR_NULL_HANDLE;
    XrPath sub = XR_NULL_PATH;
    XrSpace space = XR_NULL_HANDLE;
    XrSpace aim_space = XR_NULL_HANDLE;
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
    bool aim_valid = false;
    XrPosef aim{};
    bool trig_touch = false, stick_touch = false, rest_touch = false;
    bool a_touch = false, b_touch = false;
};

// Desktop quad: swapchain, placement and the pointer state derived from the ray.
struct Desk {
    XrSwapchain swapchain = XR_NULL_HANDLE;
    jobject surface = nullptr;   // global ref, owned by the swapchain's lifetime
    int w = 0, h = 0;
    float width_m = 0.0f, height_m = 0.0f, dist_m = 0.0f;
    // Seen on a Quest 3S: the Meta compositor shows an Android surface
    // swapchain upside down, whoever fills it (the daemon's GLES output here,
    // a Canvas on the side panel). Flipped back in the layer itself
    // (XR_FB_composition_layer_image_layout), not in the daemon, whose output
    // is right for every other consumer of an Android Surface.
    bool flip = false;
    bool placed = false;
    XrPosef pose{};
    int hand = 1;                // which controller points; trigger on the other one takes over
    bool prev_trigger[2] = {false, false};
    bool swallow = false;        // the press that switched hands is not a click
    bool recenter_down = false;
    bool keyboard_down = false;
    int grab = -1;               // hand holding the quad with squeeze, -1 = none
    V3 grab_off{};               // quad centre in that hand's aim frame while held
    bool prev_squeeze[2] = {false, false};
    bool inside = false;         // ENTER sent, LEAVE not yet
    bool btn[3] = {false, false, false};  // left / right / middle button held on the far side
    bool look = false;           // look mode was on last frame
    float rel_x = 0.0f, rel_y = 0.0f;  // look motion not sent yet (sub-pixel)
    int move_keys = 0;           // W A S D held by the left stick, one bit each
    bool jump_down = false;      // Space held by the left stick's click
    bool have_p = false;
    float px = 0.0f, py = 0.0f;  // smoothed pointer, window pixels
    float sent_x = 0.0f, sent_y = 0.0f;
    float scroll_v = 0.0f, scroll_h = 0.0f;
};
Desk g_desk;

// Control panel to the right of the desktop quad: its own surface swapchain,
// painted from Java (Canvas), pointed at with the same ray.
struct Panel {
    XrSwapchain swapchain = XR_NULL_HANDLE;
    jobject surface = nullptr;
    int w = 400, h = 720;
    float width_m = 0.0f, height_m = 0.0f;
    XrPosef pose{};
    bool hover = false;
    float sent_u = -1.0f, sent_v = -1.0f;
    bool prev_trigger = false;
    bool armed = false;          // trigger went down on the panel, click on its way up
};
Panel g_panel;
// PC keyboard under the desktop quad: same kind of Canvas-painted surface,
// keys pressed while the trigger is held (see kbd_pointer).
Panel g_kbd;

// XR_FB_passthrough: created on first use, paused while another background is on.
struct Passthrough {
    XrPassthroughFB handle = XR_NULL_HANDLE;
    XrPassthroughLayerFB layer = XR_NULL_HANDLE;
    bool running = false;
    bool failed = false;
};
Passthrough g_pass;
bool g_has_passthrough = false;
int g_env_now = -1;          // what the frame loop last applied, -1 = nothing yet
float g_floor_y = 0.0f;      // scene floor in g_ref_space
bool g_floor_known = false;
bool g_has_surface_swapchain = false;
bool g_has_image_layout = false;

// awl.h AWL_IN_* and the evdev button codes the daemon forwards as wl_pointer.
constexpr int kPtrEnter = 1, kPtrLeave = 2, kPtrMotion = 3, kPtrButton = 4, kPtrAxis = 5,
              kPtrRel = 6;
constexpr int kBtnLeft = 0x110, kBtnRight = 0x111, kBtnMiddle = 0x112;
constexpr int kBtnCodes[3] = {kBtnLeft, kBtnRight, kBtnMiddle};
// Look mode: full stick deflection turns the view by this many desktop pixels
// of mouse motion a second.
constexpr float kLookSpeed = 1100.0f;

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
    LOAD(DestroySwapchain)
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
    LOAD(ApplyHapticFeedback)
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
    g_has_surface_swapchain = false;
    g_has_image_layout = false;
    g_has_passthrough = false;
    g_has_perf = g_has_thread = g_has_refresh = false;
    for (uint32_t i = 0; i < count; ++i) {
        const char* name = props[i].extensionName;
        if (strcmp(name, "XR_KHR_android_create_instance") == 0) has_android = true;
        if (strcmp(name, "XR_KHR_opengl_es_enable") == 0) has_gles = true;
        if (strcmp(name, "XR_KHR_android_surface_swapchain") == 0) g_has_surface_swapchain = true;
        if (strcmp(name, "XR_FB_composition_layer_image_layout") == 0) g_has_image_layout = true;
        if (strcmp(name, "XR_FB_passthrough") == 0) g_has_passthrough = true;
        if (strcmp(name, "XR_EXT_performance_settings") == 0) g_has_perf = true;
        if (strcmp(name, "XR_KHR_android_thread_settings") == 0) g_has_thread = true;
        if (strcmp(name, "XR_FB_display_refresh_rate") == 0) g_has_refresh = true;
    }
    LOGI("extensions: performance_settings=%d android_thread_settings=%d display_refresh_rate=%d",
         (int)g_has_perf, (int)g_has_thread, (int)g_has_refresh);
    LOGI("extensions: %u total, android_create_instance=%d opengl_es_enable=%d "
         "android_surface_swapchain=%d", count, (int)has_android, (int)has_gles,
         (int)g_has_surface_swapchain);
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

    std::vector<const char*> exts = {"XR_KHR_android_create_instance", "XR_KHR_opengl_es_enable"};
    // Only needed for the desktop quad; without it the bridge still runs.
    if (g_has_surface_swapchain && g_desk_cfg.w > 0) {
        exts.push_back("XR_KHR_android_surface_swapchain");
        if (g_has_image_layout) {
            exts.push_back("XR_FB_composition_layer_image_layout");
            g_image_layout_on = true;
        }
        if (g_has_passthrough) exts.push_back("XR_FB_passthrough");
    }
    {
        char v[PROP_VALUE_MAX] = {0};
        __system_property_get("debug.questvr.cpuflip", v);
        g_stream_layer_flip = g_image_layout_on && strcmp(v, "1") != 0;
        LOGI("stream: rows flipped by %s", g_stream_layer_flip ? "the layer" : "the CPU");
    }
    if (g_has_perf) exts.push_back("XR_EXT_performance_settings");
    if (g_has_thread) exts.push_back("XR_KHR_android_thread_settings");
    if (g_has_refresh) exts.push_back("XR_FB_display_refresh_rate");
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
    ci.enabledExtensionCount = (uint32_t)exts.size();
    ci.enabledExtensionNames = exts.data();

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

// Quad swapchain whose images come from an Android Surface. Never fatal: a
// runtime without the extension just leaves the bridge without a desktop.
void create_desktop() {
    const DeskCfg& cfg = g_desk_cfg;
    if (cfg.w <= 0 || cfg.h <= 0) {
        LOGI("desktop quad: disabled by the launcher");
        return;
    }
    if (!g_has_surface_swapchain) {
        LOGW("desktop quad: runtime has no XR_KHR_android_surface_swapchain");
        return;
    }
    auto create = (PFN_xrCreateSwapchainAndroidSurfaceKHR)oxr::proc(
        g_instance, "xrCreateSwapchainAndroidSurfaceKHR");
    if (!create || !g_env || !g_m_desk_ready) {
        LOGW("desktop quad: xrCreateSwapchainAndroidSurfaceKHR unavailable");
        return;
    }
    // The extension wants everything but size and usage left at zero: format
    // and image count belong to whoever produces into the Surface.
    XrSwapchainCreateInfo sci{XR_TYPE_SWAPCHAIN_CREATE_INFO};
    sci.usageFlags = XR_SWAPCHAIN_USAGE_SAMPLED_BIT | XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT;
    sci.width = (uint32_t)cfg.w;
    sci.height = (uint32_t)cfg.h;
    XrSwapchain sc = XR_NULL_HANDLE;
    jobject surface = nullptr;
    XrResult r = create(g_session, &sci, &sc, &surface);
    if (XR_FAILED(r) || !surface) {
        LOGW("desktop quad: xrCreateSwapchainAndroidSurfaceKHR -> %d", r);
        return;
    }
    Desk d;
    d.swapchain = sc;
    d.surface = g_env->NewGlobalRef(surface);
    d.w = cfg.w;
    d.h = cfg.h;
    d.width_m = cfg.width_m > 0.1f ? cfg.width_m : 2.4f;
    d.height_m = d.width_m * (float)cfg.h / (float)cfg.w;
    d.dist_m = cfg.dist_m > 0.2f ? cfg.dist_m : 2.0f;
    d.flip = cfg.flip && g_has_image_layout;
    if (cfg.flip && !g_has_image_layout)
        LOGW("desktop quad: no XR_FB_composition_layer_image_layout, the image will be upside down");
    g_desk = d;
    LOGI("desktop quad: %dx%d px, %.2f x %.2f m at %.2f m, flip=%d; waiting for a daemon window",
         d.w, d.h, d.width_m, d.height_m, d.dist_m, (int)d.flip);
    g_env->CallVoidMethod(g_activity, g_m_desk_ready, g_desk.surface, (jint)d.w, (jint)d.h);
    if (g_env->ExceptionCheck()) {
        g_env->ExceptionDescribe();
        g_env->ExceptionClear();
    }
}

// The panel only exists next to a desktop quad. Never fatal.
void create_panel() {
    if (g_desk.swapchain == XR_NULL_HANDLE || !g_env || !g_m_panel_ready) return;
    auto create = (PFN_xrCreateSwapchainAndroidSurfaceKHR)oxr::proc(
        g_instance, "xrCreateSwapchainAndroidSurfaceKHR");
    if (!create) return;
    Panel p;
    p.h = 1150;   // DesktopPanel's design space is 400 x 1150
    XrSwapchainCreateInfo sci{XR_TYPE_SWAPCHAIN_CREATE_INFO};
    sci.usageFlags = XR_SWAPCHAIN_USAGE_SAMPLED_BIT | XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT;
    sci.width = (uint32_t)p.w;
    sci.height = (uint32_t)p.h;
    jobject surface = nullptr;
    XrResult r = create(g_session, &sci, &p.swapchain, &surface);
    if (XR_FAILED(r) || !surface) {
        LOGW("panel: xrCreateSwapchainAndroidSurfaceKHR -> %d", r);
        return;
    }
    p.surface = g_env->NewGlobalRef(surface);
    g_panel = p;
    LOGI("panel: %dx%d px surface", p.w, p.h);
    g_env->CallVoidMethod(g_activity, g_m_panel_ready, g_panel.surface, (jint)p.w, (jint)p.h);
    if (g_env->ExceptionCheck()) g_env->ExceptionClear();
}

// PC keyboard surface (PcKeyboard.java paints it). Created hidden; the panel
// shows it. Never fatal.
void create_keyboard() {
    if (g_desk.swapchain == XR_NULL_HANDLE || !g_env || !g_m_kbd_ready) return;
    auto create = (PFN_xrCreateSwapchainAndroidSurfaceKHR)oxr::proc(
        g_instance, "xrCreateSwapchainAndroidSurfaceKHR");
    if (!create) return;
    Panel k;
    k.w = 1480;
    k.h = 520;
    XrSwapchainCreateInfo sci{XR_TYPE_SWAPCHAIN_CREATE_INFO};
    sci.usageFlags = XR_SWAPCHAIN_USAGE_SAMPLED_BIT | XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT;
    sci.width = (uint32_t)k.w;
    sci.height = (uint32_t)k.h;
    jobject surface = nullptr;
    XrResult r = create(g_session, &sci, &k.swapchain, &surface);
    if (XR_FAILED(r) || !surface) {
        LOGW("keyboard: xrCreateSwapchainAndroidSurfaceKHR -> %d", r);
        return;
    }
    k.surface = g_env->NewGlobalRef(surface);
    g_kbd = k;
    LOGI("keyboard: %dx%d px surface", k.w, k.h);
    g_env->CallVoidMethod(g_activity, g_m_kbd_ready, g_kbd.surface, (jint)k.w, (jint)k.h);
    if (g_env->ExceptionCheck()) g_env->ExceptionClear();
}

// Passthrough on/off; creates the objects the first time. False = not available.
bool passthrough_set(bool on) {
    Passthrough& p = g_pass;
    if (!on) {
        if (p.running) {
            auto lp = (PFN_xrPassthroughLayerPauseFB)oxr::proc(g_instance, "xrPassthroughLayerPauseFB");
            auto pp = (PFN_xrPassthroughPauseFB)oxr::proc(g_instance, "xrPassthroughPauseFB");
            if (lp) lp(p.layer);
            if (pp) pp(p.handle);
            p.running = false;
            LOGI("passthrough: paused");
        }
        return true;
    }
    if (p.running) return true;
    if (!g_has_passthrough || p.failed) return false;
    if (p.handle == XR_NULL_HANDLE) {
        auto create = (PFN_xrCreatePassthroughFB)oxr::proc(g_instance, "xrCreatePassthroughFB");
        auto create_layer =
            (PFN_xrCreatePassthroughLayerFB)oxr::proc(g_instance, "xrCreatePassthroughLayerFB");
        XrPassthroughCreateInfoFB ci{XR_TYPE_PASSTHROUGH_CREATE_INFO_FB};
        XrResult r = create ? create(g_session, &ci, &p.handle) : XR_ERROR_FUNCTION_UNSUPPORTED;
        if (XR_SUCCEEDED(r)) {
            XrPassthroughLayerCreateInfoFB li{XR_TYPE_PASSTHROUGH_LAYER_CREATE_INFO_FB};
            li.passthrough = p.handle;
            li.purpose = XR_PASSTHROUGH_LAYER_PURPOSE_RECONSTRUCTION_FB;
            r = create_layer ? create_layer(g_session, &li, &p.layer) : XR_ERROR_FUNCTION_UNSUPPORTED;
        }
        if (XR_FAILED(r)) {
            LOGW("passthrough: create -> %d, not available", r);
            p.failed = true;
            return false;
        }
    }
    auto start = (PFN_xrPassthroughStartFB)oxr::proc(g_instance, "xrPassthroughStartFB");
    auto resume = (PFN_xrPassthroughLayerResumeFB)oxr::proc(g_instance, "xrPassthroughLayerResumeFB");
    XrResult r = start ? start(p.handle) : XR_ERROR_FUNCTION_UNSUPPORTED;
    if (XR_SUCCEEDED(r)) r = resume ? resume(p.layer) : XR_ERROR_FUNCTION_UNSUPPORTED;
    if (XR_FAILED(r)) {
        LOGW("passthrough: start -> %d, not available", r);
        p.failed = true;
        return false;
    }
    p.running = true;
    LOGI("passthrough: running");
    return true;
}

// Applies the background picked on the panel; passthrough that cannot start
// becomes the virtual scene, and the panel is told what it really got.
void environment_apply() {
    int want = g_env_want.load(std::memory_order_relaxed);
    if (want == g_env_now) return;
    int got = want;
    if (want == kEnvPassthrough) {
        if (!passthrough_set(true)) got = kEnvScene;
    } else {
        passthrough_set(false);
    }
    g_env_now = got;
    if (got != want) g_env_want.store(got, std::memory_order_relaxed);
    LOGI("environment: %s", got == kEnvPassthrough ? "passthrough" : got == kEnvScene ? "scene" : "black");
    if (g_env && g_activity && g_m_env_state) {
        g_env->CallVoidMethod(g_activity, g_m_env_state, (jint)got,
                              (jboolean)(g_has_passthrough && !g_pass.failed));
        if (g_env->ExceptionCheck()) g_env->ExceptionClear();
    }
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
        if (!add((std::string("aim_") + side).c_str(), "Aim", XR_ACTION_TYPE_POSE_INPUT,
                 (base + "/input/aim/pose").c_str(), &hand.aim)) {
            *err = "action aim_" + side;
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
        // For the game stream only; a runtime refusing one of them is not fatal.
        const std::string s_ = std::string("_") + side;
        add(("haptic" + s_).c_str(), "Haptic", XR_ACTION_TYPE_VIBRATION_OUTPUT,
            (base + "/output/haptic").c_str(), &hand.haptic);
        add(("trig_touch" + s_).c_str(), "Trigger touch", XR_ACTION_TYPE_BOOLEAN_INPUT,
            (base + "/input/trigger/touch").c_str(), &hand.trig_touch);
        add(("stick_touch" + s_).c_str(), "Thumbstick touch", XR_ACTION_TYPE_BOOLEAN_INPUT,
            (base + "/input/thumbstick/touch").c_str(), &hand.stick_touch);
        add(("rest_touch" + s_).c_str(), "Thumbrest touch", XR_ACTION_TYPE_BOOLEAN_INPUT,
            (base + "/input/thumbrest/touch").c_str(), &hand.rest_touch);
        add(("a_touch" + s_).c_str(), h == 0 ? "X touch" : "A touch", XR_ACTION_TYPE_BOOLEAN_INPUT,
            (base + (h == 0 ? "/input/x/touch" : "/input/a/touch")).c_str(), &hand.a_touch);
        add(("b_touch" + s_).c_str(), h == 0 ? "Y touch" : "B touch", XR_ACTION_TYPE_BOOLEAN_INPUT,
            (base + (h == 0 ? "/input/y/touch" : "/input/b/touch")).c_str(), &hand.b_touch);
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
        sci.action = g_hands[h].aim;
        r = f.CreateActionSpace(g_session, &sci, &g_hands[h].aim_space);
        if (XR_FAILED(r)) {
            *err = "xrCreateActionSpace(aim) -> " + std::to_string(r);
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

    XrSpaceLocation aim{XR_TYPE_SPACE_LOCATION};
    if (hand.aim_space != XR_NULL_HANDLE &&
        XR_SUCCEEDED(f.LocateSpace(hand.aim_space, g_ref_space, t, &aim))) {
        const uint64_t want = XR_SPACE_LOCATION_POSITION_VALID_BIT |
                              XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
        if ((aim.locationFlags & want) == want) {
            s.aim_valid = true;
            s.aim = aim.pose;
        }
    }

    s.trigger = get_float(hand.trigger, hand.sub);
    s.squeeze = get_float(hand.squeeze, hand.sub);
    s.stick = get_vec2(hand.stick, hand.sub);
    s.stick_click = get_bool(hand.stick_click, hand.sub);
    s.menu = get_bool(hand.menu, hand.sub);
    s.a = get_bool(hand.a, hand.sub);
    s.b = get_bool(hand.b, hand.sub);
    if (hand.trig_touch) s.trig_touch = get_bool(hand.trig_touch, hand.sub);
    if (hand.stick_touch) s.stick_touch = get_bool(hand.stick_touch, hand.sub);
    if (hand.rest_touch) s.rest_touch = get_bool(hand.rest_touch, hand.sub);
    if (hand.a_touch) s.a_touch = get_bool(hand.a_touch, hand.sub);
    if (hand.b_touch) s.b_touch = get_bool(hand.b_touch, hand.sub);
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

// ------------------------------------------------------------ desktop quad --

void desk_send(int type, int code, float x, float y, float v1, float v2) {
    if (!g_env || !g_activity || !g_m_desk_input) return;
    g_env->CallVoidMethod(g_activity, g_m_desk_input, (jint)type, (jint)code, (jfloat)x, (jfloat)y,
                          (jfloat)v1, (jfloat)v2);
    if (g_env->ExceptionCheck()) g_env->ExceptionClear();
}

// Turns the quad's visible side (+Z) towards the head: yaw about Y, then pitch
// about X, never roll, so its top edge stays level.
void desk_face(V3 head) {
    Desk& d = g_desk;
    const V3 to = v_sub(head, v_of(d.pose.position));
    const float flat = sqrtf(to.x * to.x + to.z * to.z);
    if (flat < 1e-3f && fabsf(to.y) < 1e-3f) return;
    const float yaw = atan2f(to.x, to.z), pitch = -atan2f(to.y, flat);
    const float sy = sinf(yaw * 0.5f), cy = cosf(yaw * 0.5f);
    const float sx = sinf(pitch * 0.5f), cx = cosf(pitch * 0.5f);
    d.pose.orientation = XrQuaternionf{cy * sx, sy * cx, -sy * sx, cy * cx};
}

// Quad centred on where the head looks right now — up and down included, so it
// also lands in view when the user leans back or lies down — and facing it.
void desk_place(const XrView views[2]) {
    Desk& d = g_desk;
    const V3 head = v_scale(v_add(v_of(views[0].pose.position), v_of(views[1].pose.position)), 0.5f);
    // Mean of the two eyes: on headsets with canted displays one eye alone
    // looks a few degrees to the side.
    V3 fwd = v_add(q_rot(views[0].pose.orientation, {0.0f, 0.0f, -1.0f}),
                   q_rot(views[1].pose.orientation, {0.0f, 0.0f, -1.0f}));
    const float n = v_len(fwd);
    fwd = n > 1e-3f ? v_scale(fwd, 1.0f / n) : V3{0.0f, 0.0f, -1.0f};
    const V3 pos = v_add(head, v_scale(fwd, d.dist_m));
    d.pose.position = XrVector3f{pos.x, pos.y, pos.z};
    d.pose.orientation = XrQuaternionf{0.0f, 0.0f, 0.0f, 1.0f};
    desk_face(head);
    d.placed = true;
    LOGI("desktop quad placed at (%.2f, %.2f, %.2f), gaze (%.2f, %.2f, %.2f)", pos.x, pos.y, pos.z,
         fwd.x, fwd.y, fwd.z);
}

// Ray of one hand against the quad's plane, in the quad's own frame (x right,
// y up, z out of the visible side).
bool quad_ray(const Sample& a, const XrPosef& pose, float* hx, float* hy, V3* origin, V3* dir) {
    if (!a.aim_valid) return false;
    *origin = v_of(a.aim.position);
    *dir = q_rot(a.aim.orientation, {0.0f, 0.0f, -1.0f});
    const V3 lo = q_rot_inv(pose.orientation, v_sub(*origin, v_of(pose.position)));
    const V3 ld = q_rot_inv(pose.orientation, *dir);
    if (lo.z <= 0.0f || ld.z >= -1e-4f) return false;
    const float t = -lo.z / ld.z;
    *hx = lo.x + t * ld.x;
    *hy = lo.y + t * ld.y;
    return true;
}

bool desk_ray(const Sample& a, float* hx, float* hy, V3* origin, V3* dir) {
    return quad_ray(a, g_desk.pose, hx, hy, origin, dir);
}

// Releases whatever the far side still thinks is held and takes the pointer off
// the window (the quad is being moved, or the ray left it).
void desk_buttons_off() {
    Desk& d = g_desk;
    for (int i = 0; i < 3; i++) {
        if (!d.btn[i]) continue;
        desk_send(kPtrButton, kBtnCodes[i], d.sent_x, d.sent_y, 0.0f, 0.0f);
        d.btn[i] = false;
    }
}

void desk_pointer_off() {
    Desk& d = g_desk;
    desk_buttons_off();
    if (d.inside) {
        desk_send(kPtrLeave, 0, 0.0f, 0.0f, 0.0f, 0.0f);
        d.inside = false;
    }
    d.have_p = false;
    d.scroll_v = d.scroll_h = 0.0f;
}

// Squeeze on the quad picks it up: it stays at the same spot of that hand's ray
// and keeps facing the head (yaw and pitch, never roll). While held, the stick
// pushes/pulls it along the ray (y) and makes it smaller/larger (x). Returns
// true while the quad is held: no pointer events that frame.
bool desk_grab(const XrView views[2], const Sample s[2], float dt, Overlay* ov) {
    Desk& d = g_desk;
    for (int h = 0; h < 2; h++) {
        const bool sq = g_hands[h].squeeze_down;
        if (d.grab < 0 && sq && !d.prev_squeeze[h] && !d.btn[0] && !d.btn[1] && !d.btn[2]) {
            float hx = 0.0f, hy = 0.0f;
            V3 o{}, dir{};
            // a hand's width of margin, so the edge can be caught too
            if (desk_ray(s[h], &hx, &hy, &o, &dir) && fabsf(hx) <= d.width_m * 0.5f + 0.1f &&
                fabsf(hy) <= d.height_m * 0.5f + 0.1f) {
                d.grab = h;
                d.grab_off = q_rot_inv(s[h].aim.orientation, v_sub(v_of(d.pose.position), o));
                desk_pointer_off();
                LOGI("desktop quad: picked up by hand %d", h);
            }
        }
        d.prev_squeeze[h] = sq;
    }
    if (d.grab < 0) return false;
    const Sample& a = s[d.grab];
    if (!g_hands[d.grab].squeeze_down || !a.aim_valid) {
        LOGI("desktop quad: put down at (%.2f, %.2f, %.2f), %.2f x %.2f m", d.pose.position.x,
             d.pose.position.y, d.pose.position.z, d.width_m, d.height_m);
        d.grab = -1;
        d.have_p = false;
        return false;
    }

    const float len = v_len(d.grab_off);
    if (fabsf(a.stick.y) > 0.3f && len > 1e-3f) {
        const float want = fminf(fmaxf(len * (1.0f + a.stick.y * 1.5f * dt), 0.4f), 12.0f);
        d.grab_off = v_scale(d.grab_off, want / len);
    }
    if (fabsf(a.stick.x) > 0.5f) {
        const float aspect = d.height_m / d.width_m;
        d.width_m = fminf(fmaxf(d.width_m * (1.0f + a.stick.x * 1.0f * dt), 0.4f), 10.0f);
        d.height_m = d.width_m * aspect;
    }

    const V3 origin = v_of(a.aim.position);
    const V3 target = v_add(origin, q_rot(a.aim.orientation, d.grab_off));
    // Low-pass: hand tremor is magnified by the distance.
    const V3 pos = v_add(v_of(d.pose.position), v_scale(v_sub(target, v_of(d.pose.position)), 0.35f));
    d.pose.position = XrVector3f{pos.x, pos.y, pos.z};
    const V3 head = v_scale(v_add(v_of(views[0].pose.position), v_of(views[1].pose.position)), 0.5f);
    desk_face(head);
    ov->ray = true;
    ov->ray_a = origin;
    ov->ray_b = pos;
    return true;
}

void panel_send(int action, float u, float v) {
    if (!g_env || !g_activity || !g_m_panel_pointer) return;
    g_env->CallVoidMethod(g_activity, g_m_panel_pointer, (jint)action, (jfloat)u, (jfloat)v);
    if (g_env->ExceptionCheck()) g_env->ExceptionClear();
}

// Right of the desktop, its inner edge next to the desktop's edge, turned
// towards the user by 20 degrees. Follows the desktop (drag, resize, recentre).
void panel_place() {
    const Desk& d = g_desk;
    Panel& p = g_panel;
    // 0.62 of the desktop's height for the original 720-high design space.
    p.height_m = d.height_m * 0.62f * (float)p.h / 720.0f;
    p.width_m = p.height_m * (float)p.w / (float)p.h;
    const float turn = -0.35f, gap = d.width_m * 0.02f;
    const V3 local{d.width_m * 0.5f + gap + cosf(turn) * p.width_m * 0.5f, 0.0f,
                   -sinf(turn) * p.width_m * 0.5f};
    const V3 pos = v_add(v_of(d.pose.position), q_rot(d.pose.orientation, local));
    p.pose.position = XrVector3f{pos.x, pos.y, pos.z};
    // desk orientation * rotation about Y
    const XrQuaternionf& a = d.pose.orientation;
    const float by = sinf(turn * 0.5f), bw = cosf(turn * 0.5f);
    p.pose.orientation = XrQuaternionf{a.x * bw - a.z * by, a.y * bw + a.w * by,
                                       a.z * bw + a.x * by, a.w * bw - a.y * by};
}

// Ray on the panel: hover and click go to Java, which owns what the buttons
// do. Returns true when the panel has the pointer this frame.
bool panel_pointer(const Sample& a, bool trig, Overlay* ov) {
    Panel& p = g_panel;
    if (p.swapchain == XR_NULL_HANDLE) return false;
    float hx = 0.0f, hy = 0.0f;
    V3 origin{}, dir{};
    const bool hit = quad_ray(a, p.pose, &hx, &hy, &origin, &dir) &&
                     fabsf(hx) <= p.width_m * 0.5f && fabsf(hy) <= p.height_m * 0.5f;
    if (!hit) {
        if (p.hover) {
            panel_send(2, 0.0f, 0.0f);
            p.hover = false;
            p.sent_u = p.sent_v = -1.0f;
        }
        p.armed = false;
        p.prev_trigger = trig;
        return false;
    }
    const float u = hx / p.width_m + 0.5f, v = 0.5f - hy / p.height_m;
    if (!p.hover || fabsf(u - p.sent_u) > 0.01f || fabsf(v - p.sent_v) > 0.01f) {
        panel_send(0, u, v);
        p.sent_u = u;
        p.sent_v = v;
    }
    // Click on release, as buttons do, and only for a press that began here (a
    // drag off the desktop is not a click). Release matters for the keyboard
    // button: the system keyboard closes again if it comes up mid-press.
    if (trig && !p.prev_trigger && p.hover) p.armed = true;
    if (!trig && p.prev_trigger && p.armed) panel_send(1, u, v);
    if (!trig) p.armed = false;
    p.hover = true;
    p.prev_trigger = trig;

    const V3 world = v_add(v_of(p.pose.position), q_rot(p.pose.orientation, {hx, hy, 0.0f}));
    ov->ray = true;
    ov->ray_a = origin;
    ov->ray_b = world;
    ov->dot = true;
    XrPosef dot_pose = p.pose;
    dot_pose.position = XrVector3f{world.x, world.y, world.z};
    ov->dot_model = mat_mul(mat_pose(dot_pose), mat_scale(0.003f));
    return true;
}

// Far side lost (window closed, daemon gone): nothing to release over there.
void desk_forget_pointer() {
    Desk& d = g_desk;
    d.inside = false;
    d.btn[0] = d.btn[1] = d.btn[2] = false;
    d.have_p = false;
    d.swallow = false;
    d.move_keys = 0;
    d.jump_down = false;
    d.rel_x = d.rel_y = 0.0f;
    d.scroll_v = d.scroll_h = 0.0f;
}

// ------------------------------------------------------------ PC keyboard --

void kbd_send(int action, float u, float v) {
    if (!g_env || !g_activity || !g_m_kbd_pointer) return;
    g_env->CallVoidMethod(g_activity, g_m_kbd_pointer, (jint)action, (jfloat)u, (jfloat)v);
    if (g_env->ExceptionCheck()) g_env->ExceptionClear();
}

// Under the desktop, its top edge hinged a little below the desktop's bottom
// edge and its face turned up towards the eyes, like a laptop's keyboard.
// Follows the desktop (drag, resize, recentre).
void kbd_place() {
    const Desk& d = g_desk;
    Panel& k = g_kbd;
    k.width_m = d.width_m * 0.78f;
    k.height_m = k.width_m * (float)k.h / (float)k.w;
    const float tilt = -0.55f;   // about the desktop's X axis; negative turns the face up
    const float gap = d.height_m * 0.03f;
    const V3 local{0.0f, -(d.height_m * 0.5f + gap) - k.height_m * 0.5f * cosf(tilt),
                   -k.height_m * 0.5f * sinf(tilt)};
    const V3 pos = v_add(v_of(d.pose.position), q_rot(d.pose.orientation, local));
    k.pose.position = XrVector3f{pos.x, pos.y, pos.z};
    // desk orientation * rotation about X
    const XrQuaternionf& a = d.pose.orientation;
    const float bx = sinf(tilt * 0.5f), bw = cosf(tilt * 0.5f);
    k.pose.orientation = XrQuaternionf{a.w * bx + a.x * bw, a.y * bw + a.z * bx,
                                       a.z * bw - a.y * bx, a.w * bw - a.x * bx};
}

// Ray on the keyboard. Unlike the panel's buttons a key goes down when the
// trigger does and comes up with the trigger, wherever the ray is by then, so
// a held trigger holds the key (W to walk). Java owns the layout: 0 = ray
// moved to (u, v), 2 = ray left, 3 = trigger down at (u, v), 4 = trigger up.
// Returns true while the keyboard has the pointer (or holds a key).
bool kbd_pointer(const Sample& a, bool trig, Overlay* ov) {
    Panel& p = g_kbd;
    const bool shown = p.swapchain != XR_NULL_HANDLE && g_kbd_visible.load(std::memory_order_relaxed);
    if (p.armed && (!trig || !shown)) {
        kbd_send(4, p.sent_u, p.sent_v);
        p.armed = false;
    }
    float hx = 0.0f, hy = 0.0f;
    V3 origin{}, dir{};
    const bool hit = shown && quad_ray(a, p.pose, &hx, &hy, &origin, &dir) &&
                     fabsf(hx) <= p.width_m * 0.5f && fabsf(hy) <= p.height_m * 0.5f;
    if (!hit) {
        if (p.hover) {
            kbd_send(2, 0.0f, 0.0f);
            p.hover = false;
            p.sent_u = p.sent_v = -1.0f;
        }
        p.prev_trigger = trig;
        return p.armed;
    }
    const float u = hx / p.width_m + 0.5f, v = 0.5f - hy / p.height_m;
    if (!p.hover || fabsf(u - p.sent_u) > 0.003f || fabsf(v - p.sent_v) > 0.003f) {
        kbd_send(0, u, v);
        p.sent_u = u;
        p.sent_v = v;
    }
    if (trig && !p.prev_trigger && !p.armed) {
        kbd_send(3, u, v);
        p.armed = true;
    }
    p.hover = true;
    p.prev_trigger = trig;

    const V3 world = v_add(v_of(p.pose.position), q_rot(p.pose.orientation, {hx, hy, 0.0f}));
    ov->ray = true;
    ov->ray_a = origin;
    ov->ray_b = world;
    ov->dot = true;
    XrPosef dot_pose = p.pose;
    dot_pose.position = XrVector3f{world.x, world.y, world.z};
    ov->dot_model = mat_mul(mat_pose(dot_pose), mat_scale(0.003f));
    return true;
}

// --------------------------------------------------------------- look mode --

void desk_key(int code, bool down) {
    if (!g_env || !g_activity || !g_m_desk_key) return;
    g_env->CallVoidMethod(g_activity, g_m_desk_key, (jint)code, (jboolean)(down ? JNI_TRUE : JNI_FALSE));
    if (g_env->ExceptionCheck()) g_env->ExceptionClear();
}

constexpr int kMoveCodes[4] = {17, 30, 31, 32};   // KEY_W, KEY_A, KEY_S, KEY_D
constexpr int kKeySpace = 57;

void look_release() {
    Desk& d = g_desk;
    for (int i = 0; i < 4; i++)
        if (d.move_keys & (1 << i)) desk_key(kMoveCodes[i], false);
    d.move_keys = 0;
    if (d.jump_down) desk_key(kKeySpace, false);
    d.jump_down = false;
    d.rel_x = d.rel_y = 0.0f;
}

// Look mode, sticks only (the buttons are look_buttons): right stick turns the
// view as relative mouse motion with a squared response, left stick is
// W/A/S/D (pressed past half way, released under a third), its click Space.
void look_sticks(const Sample s[2], float dt) {
    Desk& d = g_desk;
    if (!d.inside) {
        const float cx = (float)d.w * 0.5f, cy = (float)d.h * 0.5f;
        desk_send(kPtrEnter, 0, cx, cy, 0.0f, 0.0f);
        d.inside = true;
        d.sent_x = cx;
        d.sent_y = cy;
    }
    auto curve = [](float v) {
        const float m = fabsf(v);
        if (m < 0.12f) return 0.0f;
        const float k = (m - 0.12f) / 0.88f;
        return copysignf(k * k, v);
    };
    d.rel_x += curve(s[1].stick.x) * kLookSpeed * dt;
    d.rel_y -= curve(s[1].stick.y) * kLookSpeed * dt;   // stick up = look up = mouse up
    if (fabsf(d.rel_x) >= 0.5f || fabsf(d.rel_y) >= 0.5f) {
        desk_send(kPtrRel, 0, d.rel_x, d.rel_y, 0.0f, 0.0f);
        d.rel_x = d.rel_y = 0.0f;
    }

    const XrVector2f m = s[0].stick;
    const float axis[4] = {m.y, -m.x, -m.y, m.x};   // W A S D
    int want = 0;
    for (int i = 0; i < 4; i++) {
        const bool held = d.move_keys & (1 << i);
        if (axis[i] > (held ? 0.33f : 0.5f)) want |= 1 << i;
    }
    for (int i = 0; i < 4; i++) {
        const bool w = want & (1 << i), h = d.move_keys & (1 << i);
        if (w != h) desk_key(kMoveCodes[i], w);
    }
    d.move_keys = want;
    if (s[0].stick_click != d.jump_down) desk_key(kKeySpace, s[0].stick_click);
    d.jump_down = s[0].stick_click;
}

// Look mode buttons: no absolute pointer, clicks land where the game has the
// (hidden) pointer. Trigger = left, A/X = right, right stick click = middle.
void look_buttons(bool trig, bool right_btn, bool middle) {
    Desk& d = g_desk;
    const bool want[3] = {trig, right_btn, middle};
    for (int i = 0; i < 3; i++) {
        if (want[i] == d.btn[i]) continue;
        desk_send(kPtrButton, kBtnCodes[i], d.sent_x, d.sent_y, want[i] ? 1.0f : 0.0f, 0.0f);
        d.btn[i] = want[i];
    }
}

// Resolution scaling from the panel. An Android surface swapchain has a fixed
// size, so the quad gets a new one; the daemon is detached first and then
// re-attaches the same window at the new size (it resizes the window to the
// surface). Placement and physical size stay.
void desk_resize(int w, int h) {
    if (g_desk.swapchain == XR_NULL_HANDLE || w <= 0 || h <= 0) return;
    if (w == g_desk.w && h == g_desk.h) return;
    look_release();
    desk_pointer_off();
    const Desk old = g_desk;
    if (g_activity && g_m_desk_release) {
        g_env->CallVoidMethod(g_activity, g_m_desk_release);
        if (g_env->ExceptionCheck()) g_env->ExceptionClear();
    }
    g_desk_window = 0;
    if (old.surface) g_env->DeleteGlobalRef(old.surface);
    if (f.DestroySwapchain) f.DestroySwapchain(old.swapchain);
    g_desk = Desk{};
    g_desk_cfg.w = w;
    g_desk_cfg.h = h;
    g_desk_cfg.width_m = old.width_m;
    g_desk_cfg.dist_m = old.dist_m;
    create_desktop();
    if (g_desk.swapchain == XR_NULL_HANDLE) {
        LOGW("desktop quad: resize to %dx%d failed, no desktop now", w, h);
        return;
    }
    g_desk.pose = old.pose;
    g_desk.placed = old.placed;
    g_desk.hand = old.hand;
    LOGI("desktop quad: resized %dx%d -> %dx%d", old.w, old.h, w, h);
}

// One frame of ray -> pointer. Controls:
//   trigger         left button (the other hand's trigger takes the pointer over)
//   A / X           right button
//   stick click     middle button
//   thumbstick      wheel, vertical and horizontal
//   squeeze (hold)  pick the quad up and move it; stick y = nearer/farther,
//                   stick x = smaller/larger while it is held
//   B (right hand)  system keyboard
//   Y (left hand)   put the quad in front of the head again
// Look mode (a game locked the pointer, or the panel's switch): right stick
// turns the view, left stick walks (W/A/S/D, click = Space), trigger / A /
// right stick click are the buttons wherever the ray points.
void desktop_update(const XrView views[2], const Sample s[2], const XrFrameState& fs, Overlay* ov) {
    {
        const int rw = g_resize_w.exchange(0), rh = g_resize_h.exchange(0);
        if (rw > 0 && rh > 0) desk_resize(rw, rh);
    }
    Desk& d = g_desk;
    if (d.swapchain == XR_NULL_HANDLE) return;
    if (g_desk_window.load(std::memory_order_relaxed) == 0) {
        desk_forget_pointer();
        d.look = false;
        d.prev_trigger[0] = g_hands[0].trigger_down;
        d.prev_trigger[1] = g_hands[1].trigger_down;
        d.prev_squeeze[0] = g_hands[0].squeeze_down;
        d.prev_squeeze[1] = g_hands[1].squeeze_down;
        d.grab = -1;
        return;   // no window: the test pattern stays up as the "waiting" screen
    }
    const float dt = fs.predictedDisplayPeriod > 0 ? (float)fs.predictedDisplayPeriod * 1e-9f
                                                   : 1.0f / 72.0f;

    if (s[0].b && !d.recenter_down) d.placed = false;
    d.recenter_down = s[0].b;
    if (g_recenter_request.exchange(false)) d.placed = false;
    if (!d.placed) {
        desk_place(views);
        d.grab = -1;
    }
    ov->desk = true;

    if (s[1].b && !d.keyboard_down && g_env && g_activity && g_m_desk_keyboard) {
        g_env->CallVoidMethod(g_activity, g_m_desk_keyboard);
        if (g_env->ExceptionCheck()) g_env->ExceptionClear();
    }
    d.keyboard_down = s[1].b;

    const int look_mode = g_look_mode.load(std::memory_order_relaxed);
    const bool look = look_mode == 1 ||
                      (look_mode == 0 && g_capture.load(std::memory_order_relaxed) == 2);
    if (look != d.look) {
        LOGI("desktop: look mode %s", look ? "on" : "off");
        look_release();
        desk_buttons_off();
        d.have_p = false;
        d.look = look;
    }

    const bool grabbed = desk_grab(views, s, dt, ov);
    panel_place();
    kbd_place();
    if (grabbed) {
        look_release();   // the sticks move the quad now
        d.prev_trigger[0] = g_hands[0].trigger_down;
        d.prev_trigger[1] = g_hands[1].trigger_down;
        g_panel.prev_trigger = true;   // no click from a trigger held while moving
        g_kbd.prev_trigger = true;
        return;
    }
    if (look) look_sticks(s, dt);

    const bool held_any = d.btn[0] || d.btn[1] || d.btn[2];
    for (int h = 0; h < 2; h++) {
        const bool trig = g_hands[h].trigger_down;
        if (trig && !d.prev_trigger[h] && h != d.hand && !held_any && s[h].aim_valid) {
            d.hand = h;
            d.swallow = true;
            d.have_p = false;   // jump, do not glide across the desktop
        }
        d.prev_trigger[h] = trig;
    }

    const Sample& a = s[d.hand];
    bool trig = g_hands[d.hand].trigger_down;
    const bool right_btn = a.a;
    // Look mode: the right stick turns the view, so its click is the middle
    // button; otherwise the pointing hand's stick click is.
    const bool middle = look ? s[1].stick_click : a.stick_click;
    if (d.swallow) {
        if (!trig) d.swallow = false;
        trig = false;
    }

    // Keyboard, then panel, take the pointer unless a button is held on the
    // desktop (a drag that wanders off the desktop must not type or click).
    if (!held_any) {
        if (kbd_pointer(a, trig, ov)) {
            g_panel.prev_trigger = trig;
            if (look) desk_buttons_off(); else desk_pointer_off();
            return;
        }
        if (panel_pointer(a, trig, ov)) {
            if (look) desk_buttons_off(); else desk_pointer_off();
            return;
        }
    } else {
        g_panel.prev_trigger = true;
        g_kbd.prev_trigger = true;
    }

    float hx = 0.0f, hy = 0.0f;
    V3 origin{}, dir{};
    const bool hit = desk_ray(a, &hx, &hy, &origin, &dir);

    if (look) {
        look_buttons(trig, right_btn, middle);
        if (a.aim_valid) {   // short stub: the game's crosshair is the pointer now
            ov->ray = true;
            ov->ray_a = origin;
            ov->ray_b = v_add(origin, v_scale(dir, 0.3f));
        }
        return;
    }

    const float half_w = d.width_m * 0.5f, half_h = d.height_m * 0.5f;
    const bool within = hit && fabsf(hx) <= half_w && fabsf(hy) <= half_h;

    // A drag keeps the pointer (clamped to the edge) while the ray is off the quad.
    if (within || (held_any && hit)) {
        hx = fminf(fmaxf(hx, -half_w), half_w);
        hy = fminf(fmaxf(hy, -half_h), half_h);
        const float tx = (hx / d.width_m + 0.5f) * (float)d.w;
        const float ty = (0.5f - hy / d.height_m) * (float)d.h;
        if (!d.have_p) {
            d.px = tx;
            d.py = ty;
            d.have_p = true;
        } else {
            // Light low-pass: at 2 m a resting hand still moves the ray by a few pixels.
            d.px += (tx - d.px) * 0.5f;
            d.py += (ty - d.py) * 0.5f;
        }
        const float px = fminf(fmaxf(d.px, 0.0f), (float)d.w - 1.0f);
        const float py = fminf(fmaxf(d.py, 0.0f), (float)d.h - 1.0f);

        if (!d.inside) {
            desk_send(kPtrEnter, 0, px, py, 0.0f, 0.0f);
            d.inside = true;
            d.sent_x = px;
            d.sent_y = py;
        } else if (fabsf(px - d.sent_x) > 0.25f || fabsf(py - d.sent_y) > 0.25f) {
            desk_send(kPtrMotion, 0, px, py, 0.0f, 0.0f);
            d.sent_x = px;
            d.sent_y = py;
        }

        const bool want[3] = {trig, right_btn, middle};
        for (int i = 0; i < 3; i++) {
            if (want[i] == d.btn[i]) continue;
            if (want[i] && !within) continue;   // presses start on the quad only
            desk_send(kPtrButton, kBtnCodes[i], px, py, want[i] ? 1.0f : 0.0f, 0.0f);
            d.btn[i] = want[i];
        }

        // Wheel: stick deflection is a rate, up to 10 notches a second. The
        // daemon takes x = vertical with "down" positive, y = horizontal.
        // Not while the stick is pressed in (that is the middle button).
        const bool wheel = !d.btn[2];
        const float sv = wheel && fabsf(a.stick.y) > 0.3f ? a.stick.y : 0.0f;
        const float sh = wheel && fabsf(a.stick.x) > 0.5f ? a.stick.x : 0.0f;
        d.scroll_v = sv != 0.0f ? d.scroll_v + sv * 10.0f * dt : 0.0f;
        d.scroll_h = sh != 0.0f ? d.scroll_h + sh * 10.0f * dt : 0.0f;
        if (fabsf(d.scroll_v) >= 1.0f) {
            const float step = d.scroll_v > 0.0f ? 1.0f : -1.0f;
            desk_send(kPtrAxis, 0, -step, 0.0f, px, py);
            d.scroll_v -= step;
        }
        if (fabsf(d.scroll_h) >= 1.0f) {
            const float step = d.scroll_h > 0.0f ? 1.0f : -1.0f;
            desk_send(kPtrAxis, 0, 0.0f, step, px, py);
            d.scroll_h -= step;
        }

        // Ray ends on the pointer as sent, not on the raw hit: what you see is
        // where a click lands.
        const V3 local{(px / (float)d.w - 0.5f) * d.width_m, (0.5f - py / (float)d.h) * d.height_m,
                       0.0f};
        const V3 world = v_add(v_of(d.pose.position), q_rot(d.pose.orientation, local));
        ov->ray = true;
        ov->ray_a = origin;
        ov->ray_b = world;
        ov->dot = true;
        XrPosef dot_pose = d.pose;
        dot_pose.position = XrVector3f{world.x, world.y, world.z};
        // base mesh is 3 m wide: 1.2 cm dot
        ov->dot_model = mat_mul(mat_pose(dot_pose), mat_scale(0.004f));
        return;
    }

    desk_pointer_off();
    if (a.aim_valid) {   // short stub so the user can find the controller
        ov->ray = true;
        ov->ray_a = origin;
        ov->ray_b = v_add(origin, v_scale(dir, 1.0f));
    }
}

// ------------------------------------------------------------ performance --
//
// The whole headset shares one set of CPU/GPU clocks, so the levels asked for
// here also speed up the container (the game under FEX, its Turnip GPU work).
std::atomic<int> g_tid_render{0}, g_tid_reader{0}, g_tid_upload{0};
int g_tid_told[3] = {0, 0, 0};
float g_rate_default = 0.0f, g_rate_stream = 0.0f, g_rate_now = 0.0f;

void perf_threads() {
    static PFN_xrSetAndroidApplicationThreadKHR set_thread = nullptr;
    if (!g_has_thread || g_session == XR_NULL_HANDLE) return;
    if (!set_thread)
        set_thread = (PFN_xrSetAndroidApplicationThreadKHR)oxr::proc(g_instance, "xrSetAndroidApplicationThreadKHR");
    if (!set_thread) return;
    const int tids[3] = {g_tid_render.load(), g_tid_reader.load(), g_tid_upload.load()};
    const XrAndroidThreadTypeKHR types[3] = {XR_ANDROID_THREAD_TYPE_RENDERER_MAIN_KHR,
                                             XR_ANDROID_THREAD_TYPE_APPLICATION_WORKER_KHR,
                                             XR_ANDROID_THREAD_TYPE_RENDERER_WORKER_KHR};
    for (int i = 0; i < 3; i++) {
        if (!tids[i] || tids[i] == g_tid_told[i]) continue;
        XrResult r = set_thread(g_session, types[i], (uint32_t)tids[i]);
        LOGI("perf: thread %d as type %d -> %d", tids[i], (int)types[i], r);
        g_tid_told[i] = tids[i];
    }
}

void perf_session_begun() {
    g_tid_render = (int)gettid();
    g_tid_told[0] = g_tid_told[1] = g_tid_told[2] = 0;
    if (g_has_perf) {
        auto set_level = (PFN_xrPerfSettingsSetPerformanceLevelEXT)oxr::proc(
            g_instance, "xrPerfSettingsSetPerformanceLevelEXT");
        if (set_level) {
            XrResult rc = set_level(g_session, XR_PERF_SETTINGS_DOMAIN_CPU_EXT,
                                    XR_PERF_SETTINGS_LEVEL_SUSTAINED_HIGH_EXT);
            XrResult rg = set_level(g_session, XR_PERF_SETTINGS_DOMAIN_GPU_EXT,
                                    XR_PERF_SETTINGS_LEVEL_SUSTAINED_HIGH_EXT);
            LOGI("perf: CPU and GPU at sustained high -> %d / %d", rc, rg);
        }
    }
    g_rate_default = g_rate_stream = g_rate_now = 0.0f;
    if (g_has_refresh) {
        auto en = (PFN_xrEnumerateDisplayRefreshRatesFB)oxr::proc(g_instance, "xrEnumerateDisplayRefreshRatesFB");
        auto get = (PFN_xrGetDisplayRefreshRateFB)oxr::proc(g_instance, "xrGetDisplayRefreshRateFB");
        uint32_t n = 0;
        if (en && get && XR_SUCCEEDED(en(g_session, 0, &n, nullptr)) && n) {
            std::vector<float> rates(n);
            en(g_session, n, &n, rates.data());
            get(g_session, &g_rate_default);
            g_rate_now = g_rate_default;
            // The game cannot keep up anyway: the lowest rate of 72 Hz or more
            // leaves the most GPU to it, the compositor still reprojects.
            for (float r : rates)
                if (r >= 71.5f && (g_rate_stream == 0.0f || r < g_rate_stream)) g_rate_stream = r;
            std::string list;
            for (float r : rates) list += std::to_string((int)(r + 0.5f)) + " ";
            LOGI("perf: refresh rates %s, now %.0f, for the game %.0f", list.c_str(), g_rate_default,
                 g_rate_stream);
        }
    }
    perf_threads();
}

// Render thread: the refresh rate to use while the game is (not) shown.
void perf_streaming(bool on) {
    if (!g_has_refresh || g_rate_stream == 0.0f || g_rate_default == 0.0f) return;
    const float want = on ? g_rate_stream : g_rate_default;
    if (want == g_rate_now) return;
    static PFN_xrRequestDisplayRefreshRateFB req = nullptr;
    if (!req) req = (PFN_xrRequestDisplayRefreshRateFB)oxr::proc(g_instance, "xrRequestDisplayRefreshRateFB");
    if (!req) return;
    XrResult r = req(g_session, want);
    LOGI("perf: refresh rate %.0f Hz (%s) -> %d", want, on ? "game" : "desktop", r);
    g_rate_now = want;
}

namespace qstream { void resend_config(); }

void poll_events() {
    while (true) {
        XrEventDataBuffer ev{XR_TYPE_EVENT_DATA_BUFFER};
        XrResult pr = f.PollEvent(g_instance, &ev);
        // "No more events" is XR_EVENT_UNAVAILABLE (=4), which XR_SUCCEEDED()
        // happily reports as success; treating that as an event spins the frame
        // loop at 100% CPU and never reaches xrWaitFrame.
        if (pr != XR_SUCCESS || ev.type == XR_TYPE_UNKNOWN) break;
        if (ev.type == XR_TYPE_EVENT_DATA_DISPLAY_REFRESH_RATE_CHANGED_FB) {
            auto* rc = reinterpret_cast<XrEventDataDisplayRefreshRateChangedFB*>(&ev);
            LOGI("perf: display refresh rate %.0f -> %.0f Hz", rc->fromDisplayRefreshRate, rc->toDisplayRefreshRate);
            qstream::resend_config(); // the game paces itself by it
        }
        if (ev.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
            auto* sc = reinterpret_cast<XrEventDataSessionStateChanged*>(&ev);
            LOGI("session state -> %d", (int)sc->state);
            if (sc->state == XR_SESSION_STATE_READY) {
                XrSessionBeginInfo bi{XR_TYPE_SESSION_BEGIN_INFO};
                bi.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                XrResult r = f.BeginSession(g_session, &bi);
                LOGI("xrBeginSession -> %d", r);
                g_running = XR_SUCCEEDED(r);
                if (g_running) perf_session_begun();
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

// ------------------------------------------------------ game stream (questxr) --
//
// questxr is an OpenXR runtime loaded by a game in the container (VRChat via
// Proton + xrizer). It connects here over TCP on the container bridge address,
// gets our views and controllers every frame and sends back what the game
// rendered with the views it used. We show that as our projection layer, so
// the Quest compositor reprojects head motion even at a few game frames per
// second. Protocol: xr/include/questxr_proto.h. Both thumbsticks held down for
// a moment switch between the game and the desktop.
namespace qstream {

std::once_flag g_once;
std::mutex g_wmu;                // socket writes
int g_fd = -1;                   // guarded by g_wmu
bool g_config_sent = false;      // guarded by g_wmu
std::atomic<bool> g_bye{false};  // game ended its session: back to the desktop

// A received QXR_FRAME, rows already flipped for GL.
struct QuadIn {
    qxr_quad q{};
    std::vector<uint8_t> px; // empty: reuse what this id showed last
};
// questxr's shared-memory ring, mapped read-only for one connection.
struct Ring {
    uint8_t* base = nullptr;
    size_t bytes = 0;
    uint64_t slot_bytes = 0;
    uint32_t slots = 0;
    ~Ring() {
        if (base) munmap(base, bytes);
    }
};
std::atomic<uint32_t> g_conn_gen{0}; // bumped when a connection starts or ends
bool write_locked(const void* p, size_t n);

// A ring slot holding one frame's projection pixels. Whoever drops it (shown,
// replaced by a newer frame, connection gone) hands the slot back to questxr.
struct RingRef {
    std::shared_ptr<Ring> ring;
    uint32_t slot = 0, gen = 0;
    RingRef() = default;
    RingRef(std::shared_ptr<Ring> r, uint32_t k, uint32_t g) : ring(std::move(r)), slot(k), gen(g) {}
    RingRef(const RingRef&) = delete;
    RingRef& operator=(const RingRef&) = delete;
    RingRef(RingRef&& o) noexcept : ring(std::move(o.ring)), slot(o.slot), gen(o.gen) {}
    RingRef& operator=(RingRef&& o) noexcept {
        if (this != &o) {
            release();
            ring = std::move(o.ring);
            slot = o.slot;
            gen = o.gen;
        }
        return *this;
    }
    ~RingRef() { release(); }
    const uint8_t* data() const { return ring->base + (uint64_t)slot * ring->slot_bytes; }
    void release() {
        if (!ring) return;
        if (gen == g_conn_gen.load()) {
            qxr_slot_free f{slot, 0};
            qxr_hdr h{QXR_MAGIC, QXR_SLOT_FREE, sizeof f, 0};
            std::lock_guard<std::mutex> lk(g_wmu);
            if (g_fd >= 0 && !(write_locked(&h, sizeof h) && write_locked(&f, sizeof f)))
                shutdown(g_fd, SHUT_RDWR); // questxr reconnects; a lost slot would shrink its ring
        }
        ring.reset();
    }
};

// questxr's GPU ring imported as textures of ours. Textures belong to the
// render thread (dma_seen keeps every ring that has some and deletes them).
PFNEGLDESTROYIMAGEKHRPROC p_eglDestroyImageKHR = nullptr;
struct DmaRing {
    uint32_t id = 0, w = 0, h = 0, pitch = 0, n = 0;
    EGLDisplay dpy = EGL_NO_DISPLAY;
    AHardwareBuffer* ahb[8] = {};
    EGLImageKHR img[8] = {};
    GLuint tex[8] = {}; // render thread
    ~DmaRing() {
        for (uint32_t k = 0; k < n; k++) {
            if (img[k] != EGL_NO_IMAGE_KHR && p_eglDestroyImageKHR && dpy != EGL_NO_DISPLAY)
                p_eglDestroyImageKHR(dpy, img[k]);
            if (ahb[k]) AHardwareBuffer_release(ahb[k]);
        }
    }
};

// A slot of questxr's GPU ring holding one frame's projection. Dropped
// unused, it goes straight back; drawn, it goes back once our GPU read it.
struct DmaRef {
    uint32_t v = 0, gen = 0; // v: the frame's shm_slot value; 0 = none
    std::shared_ptr<DmaRing> ring;
    DmaRef() = default;
    DmaRef(uint32_t value, uint32_t g, std::shared_ptr<DmaRing> r) : v(value), gen(g), ring(std::move(r)) {}
    DmaRef(const DmaRef&) = delete;
    DmaRef& operator=(const DmaRef&) = delete;
    DmaRef(DmaRef&& o) noexcept : v(o.v), gen(o.gen), ring(std::move(o.ring)) { o.v = 0; }
    DmaRef& operator=(DmaRef&& o) noexcept {
        if (this != &o) {
            release();
            v = o.v;
            gen = o.gen;
            ring = std::move(o.ring);
            o.v = 0;
        }
        return *this;
    }
    ~DmaRef() { release(); }
    bool live() const { return v != 0; }
    uint32_t id() const { return v >> 16; }
    uint32_t slot() const { return v & 0xff; }
    void release() {
        if (!v) return;
        if (gen == g_conn_gen.load()) {
            qxr_slot_free f{v, 0};
            qxr_hdr h{QXR_MAGIC, QXR_SLOT_FREE, sizeof f, 0};
            std::lock_guard<std::mutex> lk(g_wmu);
            if (g_fd >= 0 && !(write_locked(&h, sizeof h) && write_locked(&f, sizeof f)))
                shutdown(g_fd, SHUT_RDWR);
        }
        v = 0;
        ring.reset();
    }
};

struct FrameIn {
    qxr_frame hdr{};
    std::vector<uint8_t> proj; // projection pixels received inline
    RingRef ring;              // ... or still in questxr's ring
    DmaRef dma;                // ... or in questxr's GPU ring (no CPU copy anywhere)
    std::vector<QuadIn> quads;
    bool has_proj() const { return ring.ring || !proj.empty() || dma.live(); }
    const uint8_t* proj_px() const { return ring.ring ? ring.data() : proj.data(); }
};
std::mutex g_fmu;                // received frame
std::condition_variable g_fcv;   // a frame arrived (wakes the uploader)
FrameIn g_front;
bool g_fresh = false;
std::vector<std::vector<uint8_t>> g_spare; // projection buffers to reuse (guarded by g_fmu)

// Upload thread: its own EGL context in the render context's share group puts
// projection pixels into a ring of textures; the render thread then only
// GPU-copies the newest one into the swapchain. Without it (no shared context)
// the render thread uploads itself.
struct Up {
    std::thread th;
    std::mutex mu;                 // guards the fields below and stop
    bool stop = false;
    bool ok = false;               // thread running with a current context
    EGLContext ctx = EGL_NO_CONTEXT;
    EGLSurface surf = EGL_NO_SURFACE;
    GLuint tex[3] = {0, 0, 0};
    uint32_t tw[3] = {0, 0, 0}, th_[3] = {0, 0, 0};
    GLenum tf[3] = {0, 0, 0};
    GLsync copied[3] = {nullptr, nullptr, nullptr}; // render thread's copy out of it
    bool in_use[3] = {false, false, false};          // render thread is copying it now
    // newest uploaded frame (tex index -1: no projection in it)
    bool fresh = false;
    int k = -1;
    GLsync ready = nullptr;
    FrameIn frame;                 // header + quads (proj moved out)
    // stats
    uint64_t n = 0, ns = 0;
} g_up;

std::mutex g_hmu;
std::vector<qxr_haptic> g_haptics;

// Render thread only.
XrSwapchain g_sc = XR_NULL_HANDLE;
uint32_t g_w = 0, g_h = 0;
int64_t g_fmt = 0;
std::vector<XrSwapchainImageOpenGLESKHR> g_imgs;
bool g_have = false;      // the projection swapchain holds a game frame
bool g_show_proj = false; // the newest frame had a projection layer
bool g_any = false;       // a frame arrived on this connection and session
qxr_view g_views[2]{};
struct QuadOut {
    qxr_quad q{};
    XrSwapchain sc = XR_NULL_HANDLE;
    uint32_t w = 0, h = 0;
    int64_t fmt = 0;
    std::vector<XrSwapchainImageOpenGLESKHR> imgs;
    bool have = false;
};
std::vector<QuadOut> g_quads; // the newest frame's quads, back to front
XrSpace g_head_space = XR_NULL_HANDLE;
std::atomic<bool> g_hidden{false}; // desktop shown although a game streams (panel button / sticks)
bool g_was_showing = false;
int g_told_state = -1;
uint64_t g_both_since = 0;
bool g_both_used = false;
uint32_t g_uploaded = 0;

bool read_all(int fd, void* p, size_t n) {
    uint8_t* b = (uint8_t*)p;
    while (n) {
        ssize_t r = recv(fd, b, n, 0);
        if (r <= 0) {
            if (r < 0 && errno == EINTR) continue;
            return false;
        }
        b += r;
        n -= (size_t)r;
    }
    return true;
}

bool write_locked(const void* p, size_t n) {
    const uint8_t* b = (const uint8_t*)p;
    while (n) {
        ssize_t w = send(g_fd, b, n, MSG_NOSIGNAL);
        if (w <= 0) {
            if (w < 0 && errno == EINTR) continue;
            return false;
        }
        b += w;
        n -= (size_t)w;
    }
    return true;
}

void flip_rows(uint8_t* p, uint32_t w, uint32_t h) {
    const size_t row = (size_t)w * 4;
    std::vector<uint8_t> tmp(row);
    for (uint32_t y = 0; y < h / 2; y++) {
        uint8_t* a = p + row * y;
        uint8_t* b = p + row * (h - 1 - y);
        memcpy(tmp.data(), a, row);
        memcpy(a, b, row);
        memcpy(b, tmp.data(), row);
    }
}

// ---- GPU ring: questxr's dma-bufs as textures of ours

PFNEGLCREATEIMAGEKHRPROC p_eglCreateImageKHR = nullptr;
PFNEGLGETNATIVECLIENTBUFFERANDROIDPROC p_eglGetNativeClientBufferANDROID = nullptr;
PFNGLEGLIMAGETARGETTEXTURE2DOESPROC p_glEGLImageTargetTexture2DOES = nullptr;
std::atomic<bool> g_dma_broken{false}; // our GL side failed once: refuse further offers

// Reader thread: fetch and import the GPU ring questxr offers.
std::shared_ptr<DmaRing> take_dma(const qxr_dma_offer& o) {
    char v[PROP_VALUE_MAX] = {0};
    __system_property_get("debug.questvr.nodma", v);
    if (strcmp(v, "1") == 0 || g_dma_broken) {
        LOGI("stream: GPU buffers refused (%s)", g_dma_broken ? "our GL side failed before" : "debug.questvr.nodma");
        return nullptr;
    }
    const std::string name(o.name);
    if (name.empty() || name.find('/') != std::string::npos || name[0] == '.' || !o.slots || o.slots > 8 ||
        !o.w || !o.h || o.w > 4096 || o.h > 4096 || o.pitch_px < o.w || o.pitch_px > 8192 || g_dir_used.empty() ||
        g_egl_dpy == EGL_NO_DISPLAY) {
        LOGW("stream: odd GPU buffer offer (%s, %u x %ux%u pitch %u)", name.c_str(), o.slots, o.w, o.h, o.pitch_px);
        return nullptr;
    }
    if (!p_eglCreateImageKHR) {
        p_eglCreateImageKHR = (PFNEGLCREATEIMAGEKHRPROC)eglGetProcAddress("eglCreateImageKHR");
        p_eglDestroyImageKHR = (PFNEGLDESTROYIMAGEKHRPROC)eglGetProcAddress("eglDestroyImageKHR");
        p_eglGetNativeClientBufferANDROID =
            (PFNEGLGETNATIVECLIENTBUFFERANDROIDPROC)eglGetProcAddress("eglGetNativeClientBufferANDROID");
        p_glEGLImageTargetTexture2DOES =
            (PFNGLEGLIMAGETARGETTEXTURE2DOESPROC)eglGetProcAddress("glEGLImageTargetTexture2DOES");
    }
    if (!p_eglCreateImageKHR || !p_eglDestroyImageKHR || !p_eglGetNativeClientBufferANDROID ||
        !p_glEGLImageTargetTexture2DOES)
        return nullptr;
    const std::string path = g_dir_used + "/" + name;
    int u = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    if (u < 0 || path.size() >= sizeof a.sun_path) {
        if (u >= 0) close(u);
        return nullptr;
    }
    memcpy(a.sun_path, path.c_str(), path.size() + 1);
    timeval tv{2, 0};
    setsockopt(u, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    if (connect(u, (sockaddr*)&a, sizeof a) != 0) {
        LOGW("stream: GPU buffers: connect %s: %s", path.c_str(), strerror(errno));
        close(u);
        return nullptr;
    }
    char byte = 0;
    iovec iov{&byte, 1};
    alignas(cmsghdr) char ctl[CMSG_SPACE(sizeof(int) * 8)];
    memset(ctl, 0, sizeof ctl);
    msghdr m{};
    m.msg_iov = &iov;
    m.msg_iovlen = 1;
    m.msg_control = ctl;
    m.msg_controllen = sizeof ctl;
    const ssize_t r = recvmsg(u, &m, MSG_CMSG_CLOEXEC);
    close(u);
    std::vector<int> fds;
    for (cmsghdr* cm = r == 1 ? CMSG_FIRSTHDR(&m) : nullptr; cm; cm = CMSG_NXTHDR(&m, cm))
        if (cm->cmsg_level == SOL_SOCKET && cm->cmsg_type == SCM_RIGHTS) {
            const size_t k = (cm->cmsg_len - CMSG_LEN(0)) / sizeof(int);
            for (size_t i = 0; i < k; i++) {
                int fd;
                memcpy(&fd, CMSG_DATA(cm) + i * sizeof(int), sizeof fd);
                fds.push_back(fd);
            }
        }
    auto ring = std::make_shared<DmaRing>();
    ring->dpy = g_egl_dpy;
    ring->id = o.id;
    ring->w = o.w;
    ring->h = o.h;
    ring->pitch = o.pitch_px;
    bool ok = fds.size() == o.slots;
    if (!ok) LOGW("stream: GPU buffers: got %zu fds of %u (recvmsg %zd, flags 0x%x)", fds.size(), o.slots, r, m.msg_flags);
    for (size_t k = 0; ok && k < fds.size(); k++) {
        struct stat st{};
        awl_bq_buffer b{};
        b.dmabuf_fd = fds[k];
        b.acquire_fd = b.release_fd = -1;
        b.ino = fstat(fds[k], &st) == 0 ? (uint64_t)st.st_ino : 0;
        b.modifier = 0; // linear
        b.width = o.w;
        b.height = o.h * 2;
        b.stride = o.pitch_px * 4;
        b.format = AWL_FOURCC_ARGB8888;
        ring->ahb[k] = awl_ahb_wrap(&b, AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE, k ? ring->ahb[0] : nullptr);
        ring->n = (uint32_t)k + 1;
        if (!ring->ahb[k]) {
            LOGW("stream: GPU buffers: buffer %zu could not be wrapped", k);
            ok = false;
            break;
        }
        const EGLint attrs[] = {EGL_IMAGE_PRESERVED_KHR, EGL_TRUE, EGL_NONE};
        ring->img[k] = p_eglCreateImageKHR(ring->dpy, EGL_NO_CONTEXT, EGL_NATIVE_BUFFER_ANDROID,
                                           p_eglGetNativeClientBufferANDROID(ring->ahb[k]), attrs);
        if (ring->img[k] == EGL_NO_IMAGE_KHR) {
            LOGW("stream: GPU buffers: eglCreateImageKHR 0x%x", eglGetError());
            ok = false;
        }
    }
    for (int fd : fds) close(fd); // the wrapped buffers hold their own
    if (!ok) return nullptr;
    LOGI("stream: GPU buffers: ring %u imported, %u x %ux%u (pitch %u)", o.id, o.slots, o.w, o.h, o.pitch_px);
    return ring;
}

// Reader thread: fetch the memfd questxr offers on a unix socket in the shared
// runtime dir and map it. Null when anything is off (pixels then stay inline).
std::shared_ptr<Ring> take_ring(const qxr_shm_offer& o) {
    char v[PROP_VALUE_MAX] = {0};
    __system_property_get("debug.questvr.noshm", v);
    if (strcmp(v, "1") == 0) {
        LOGI("stream: shared memory off (debug.questvr.noshm)");
        return nullptr;
    }
    const std::string name(o.name);
    if (name.empty() || name.find('/') != std::string::npos || name[0] == '.' || o.slots == 0 ||
        o.slots > 32 || o.slot_bytes == 0 || o.slot_bytes > (64ull << 20) || g_dir_used.empty()) {
        LOGW("stream: odd shared-memory offer (%s, %u x %llu)", name.c_str(), o.slots,
             (unsigned long long)o.slot_bytes);
        return nullptr;
    }
    const std::string path = g_dir_used + "/" + name;
    int u = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    if (u < 0 || path.size() >= sizeof a.sun_path) {
        if (u >= 0) close(u);
        return nullptr;
    }
    memcpy(a.sun_path, path.c_str(), path.size() + 1);
    timeval tv{2, 0};
    setsockopt(u, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    if (connect(u, (sockaddr*)&a, sizeof a) != 0) {
        LOGW("stream: shared memory: connect %s: %s", path.c_str(), strerror(errno));
        close(u);
        return nullptr;
    }
    char byte = 0;
    iovec iov{&byte, 1};
    alignas(cmsghdr) char ctl[CMSG_SPACE(sizeof(int))];
    memset(ctl, 0, sizeof ctl);
    msghdr m{};
    m.msg_iov = &iov;
    m.msg_iovlen = 1;
    m.msg_control = ctl;
    m.msg_controllen = sizeof ctl;
    const ssize_t r = recvmsg(u, &m, MSG_CMSG_CLOEXEC);
    const int err = errno;
    close(u);
    int fd = -1;
    cmsghdr* cm = r == 1 ? CMSG_FIRSTHDR(&m) : nullptr;
    if (cm && cm->cmsg_level == SOL_SOCKET && cm->cmsg_type == SCM_RIGHTS &&
        cm->cmsg_len == CMSG_LEN(sizeof(int)))
        memcpy(&fd, CMSG_DATA(cm), sizeof fd);
    if (fd < 0) {
        // SELinux drops an fd it does not let us use: the byte comes, the fd not.
        LOGW("stream: shared memory: no fd received (recvmsg %zd, %s, flags 0x%x)", r,
             r < 0 ? strerror(err) : "ok", m.msg_flags);
        return nullptr;
    }
    auto ring = std::make_shared<Ring>();
    ring->bytes = (size_t)(o.slot_bytes * o.slots);
    struct stat st{};
    void* p = MAP_FAILED;
    if (fstat(fd, &st) == 0 && (uint64_t)st.st_size >= ring->bytes)
        p = mmap(nullptr, ring->bytes, PROT_READ, MAP_SHARED, fd, 0);
    const int merr = errno;
    close(fd);
    if (p == MAP_FAILED) {
        LOGW("stream: shared memory: cannot map %zu bytes (size %lld): %s", ring->bytes,
             (long long)st.st_size, strerror(merr));
        return nullptr;
    }
    ring->base = (uint8_t*)p;
    ring->slot_bytes = o.slot_bytes;
    ring->slots = o.slots;
    LOGI("stream: shared memory mapped: %u slots of %llu bytes", o.slots, (unsigned long long)o.slot_bytes);
    return ring;
}

void serve(int c) {
    {
        std::lock_guard<std::mutex> lk(g_wmu);
        g_fd = c;
        g_config_sent = false;
    }
    uint64_t frames = 0, via_ring = 0, via_dma = 0;
    std::shared_ptr<DmaRing> dma_rings[2]; // newest two rings imported on this connection
    const uint32_t gen = ++g_conn_gen;
    std::shared_ptr<Ring> ring;
    g_tid_reader = (int)gettid();
    for (;;) {
        qxr_hdr h;
        if (!read_all(c, &h, sizeof h) || h.magic != QXR_MAGIC) break;
        if (h.type == QXR_FRAME && h.size >= sizeof(qxr_frame)) {
            FrameIn in;
            if (!read_all(c, &in.hdr, sizeof in.hdr)) break;
            const qxr_frame& fr = in.hdr;
            size_t left = h.size - sizeof fr;
            const size_t proj = (size_t)fr.w * fr.h * 8;
            const uint32_t slot = fr.shm_slot;
            const bool dma = slot & QXR_SLOT_DMA;
            if (fr.w > 4096 || fr.h > 4096 || fr.quad_count > QXR_MAX_QUADS || (!slot && proj > left) ||
                (slot && !dma && (!ring || slot > ring->slots || !proj || proj > ring->slot_bytes)) ||
                (dma && !proj)) {
                LOGW("stream: bad frame %ux%u, %u quads", fr.w, fr.h, fr.quad_count);
                break;
            }
            bool ok = true;
            if (dma) {
                std::shared_ptr<DmaRing> r;
                for (auto& x : dma_rings)
                    if (x && x->id == (slot >> 16)) r = x;
                in.dma = DmaRef(slot, gen, r);
                if (!r || (slot & 0xff) >= r->n || r->w != fr.w || r->h != fr.h) {
                    // A ring we do not have (raced with a new offer): give the
                    // slot back and show this frame without its projection.
                    in.dma.release();
                    in.hdr.w = in.hdr.h = 0;
                }
                via_dma++;
            } else if (slot) {
                in.ring = RingRef(ring, slot - 1, gen);
                via_ring++;
                if (!g_stream_layer_flip) { // needs a writable copy to flip
                    {
                        std::lock_guard<std::mutex> lk(g_fmu);
                        if (!g_spare.empty()) {
                            in.proj.swap(g_spare.back());
                            g_spare.pop_back();
                        }
                    }
                    in.proj.assign(in.ring.data(), in.ring.data() + proj);
                    in.ring.release();
                    flip_rows(in.proj.data(), fr.w, fr.h);
                    flip_rows(in.proj.data() + proj / 2, fr.w, fr.h);
                }
            } else if (proj) {
                {
                    std::lock_guard<std::mutex> lk(g_fmu);
                    if (!g_spare.empty()) {
                        in.proj.swap(g_spare.back());
                        g_spare.pop_back();
                    }
                }
                in.proj.resize(proj);
                ok = read_all(c, in.proj.data(), proj);
                // Vulkan rows come top first; a GL texture's row 0 is the bottom.
                // With the image-layout extension the layer flips it instead.
                if (!g_stream_layer_flip) {
                    flip_rows(in.proj.data(), fr.w, fr.h);
                    flip_rows(in.proj.data() + proj / 2, fr.w, fr.h);
                }
                left -= proj;
            }
            for (uint32_t i = 0; ok && i < fr.quad_count; i++) {
                QuadIn qi;
                if (left < sizeof qi.q || !read_all(c, &qi.q, sizeof qi.q)) {
                    ok = false;
                    break;
                }
                left -= sizeof qi.q;
                const size_t n = (size_t)qi.q.w * qi.q.h * 4;
                if (qi.q.w == 0 || qi.q.h == 0 || qi.q.w > 4096 || qi.q.h > 4096) {
                    ok = false;
                    break;
                }
                if (qi.q.has_pixels) {
                    if (n > left) {
                        ok = false;
                        break;
                    }
                    qi.px.resize(n);
                    if (!read_all(c, qi.px.data(), n)) {
                        ok = false;
                        break;
                    }
                    if (!g_stream_layer_flip) flip_rows(qi.px.data(), qi.q.w, qi.q.h);
                    left -= n;
                }
                in.quads.push_back(std::move(qi));
            }
            if (!ok || left != 0) {
                LOGW("stream: malformed frame (%zu bytes left)", left);
                break;
            }
            {
                std::lock_guard<std::mutex> lk(g_fmu);
                // The render thread did not take the previous frame: keep the
                // quad pixels it carried, this one only refers to them.
                if (g_fresh)
                    for (QuadIn& nq : in.quads) {
                        if (!nq.px.empty()) continue;
                        for (QuadIn& oq : g_front.quads)
                            if (oq.q.id == nq.q.id && !oq.px.empty()) nq.px.swap(oq.px);
                    }
                if (g_fresh && !g_front.proj.empty() && g_spare.size() < 2)
                    g_spare.push_back(std::move(g_front.proj));
                g_front = std::move(in);
                g_fresh = true;
            }
            g_fcv.notify_one();
            g_bye = false;
            if (frames++ % 120 == 0)
                LOGI("stream: frame %u from the game, %ux%u per eye, %u quads, %llu so far via shared memory, %llu via GPU buffers",
                     fr.frame, fr.w, fr.h, fr.quad_count, (unsigned long long)via_ring, (unsigned long long)via_dma);
            continue;
        }
        std::vector<uint8_t> body(h.size);
        if (h.size && !read_all(c, body.data(), h.size)) break;
        if (h.type == QXR_HELLO && h.size >= sizeof(qxr_hello)) {
            qxr_hello hello;
            memcpy(&hello, body.data(), sizeof hello);
            hello.app[sizeof hello.app - 1] = 0;
            LOGI("stream: game connected: %s (pid %u, protocol %u)", hello.app, hello.pid,
                 hello.version);
            g_hidden = false; // a game starting its VR session is what the user wants to see
        } else if (h.type == QXR_HAPTIC && h.size >= sizeof(qxr_haptic)) {
            qxr_haptic q;
            memcpy(&q, body.data(), sizeof q);
            std::lock_guard<std::mutex> lk(g_hmu);
            if (g_haptics.size() < 32) g_haptics.push_back(q);
        } else if (h.type == QXR_BYE) {
            LOGI("stream: the game ended its VR session");
            g_bye = true;
        } else if (h.type == QXR_DMA_OFFER && h.size >= sizeof(qxr_dma_offer)) {
            qxr_dma_offer o;
            memcpy(&o, body.data(), sizeof o);
            o.name[sizeof o.name - 1] = 0;
            std::shared_ptr<DmaRing> r = take_dma(o);
            const bool took = r != nullptr;
            if (took) {
                dma_rings[0] = std::move(dma_rings[1]);
                dma_rings[1] = std::move(r);
            }
            qxr_shm_accept acc{took ? 1u : 0u, o.id};
            qxr_hdr ah{QXR_MAGIC, QXR_DMA_ACCEPT, sizeof acc, 0};
            std::lock_guard<std::mutex> lk(g_wmu);
            if (g_fd >= 0 && !(write_locked(&ah, sizeof ah) && write_locked(&acc, sizeof acc)))
                shutdown(g_fd, SHUT_RDWR);
        } else if (h.type == QXR_SHM_OFFER && h.size >= sizeof(qxr_shm_offer)) {
            qxr_shm_offer o;
            memcpy(&o, body.data(), sizeof o);
            o.name[sizeof o.name - 1] = 0;
            ring = take_ring(o);
            qxr_shm_accept acc{ring ? 1u : 0u, 0};
            qxr_hdr ah{QXR_MAGIC, QXR_SHM_ACCEPT, sizeof acc, 0};
            std::lock_guard<std::mutex> lk(g_wmu);
            if (g_fd >= 0 && !(write_locked(&ah, sizeof ah) && write_locked(&acc, sizeof acc)))
                shutdown(g_fd, SHUT_RDWR);
        }
    }
    ++g_conn_gen; // slots still held now belong to a dead connection: no SLOT_FREE
    LOGI("stream: game disconnected");
    std::lock_guard<std::mutex> lk(g_wmu);
    g_fd = -1;
    close(c);
}

void listen_loop() {
    // Only the container bridge: the stream is not for the Wi-Fi side.
    const char* host = "172.28.0.1";
    bool told = false;
    for (;;) {
        int ls = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
        int one = 1;
        setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(QXR_PORT);
        inet_pton(AF_INET, host, &a.sin_addr);
        if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 1) != 0) {
            if (!told) LOGW("stream: cannot listen on %s:%d (%s), retrying", host, QXR_PORT,
                            strerror(errno));
            told = true;
            close(ls);
            sleep(5);
            continue;
        }
        LOGI("stream: listening on %s:%d for questxr", host, QXR_PORT);
        told = false;
        for (;;) {
            int c = accept4(ls, nullptr, nullptr, SOCK_CLOEXEC);
            if (c < 0) {
                if (errno == EINTR || errno == ECONNABORTED) continue;
                break;
            }
            setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
            int big = 16 << 20;
            setsockopt(c, SOL_SOCKET, SO_RCVBUF, &big, sizeof big);
            timeval tv{0, 100 * 1000};
            setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
            serve(c);
        }
        close(ls);
    }
}

void start() {
    std::call_once(g_once, [] { std::thread(listen_loop).detach(); });
}

bool connected() {
    std::lock_guard<std::mutex> lk(g_wmu);
    return g_fd >= 0;
}

void resend_config() {
    std::lock_guard<std::mutex> lk(g_wmu);
    g_config_sent = false;
}

qxr_pose wire(const XrPosef& p, bool valid) {
    return {p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w,
            p.position.x,    p.position.y,    p.position.z,    valid ? 1u : 0u};
}

// Render thread: our views and controllers for this frame.
void send_state(const XrView views[2], const XrViewState& vs, const XrFrameState& fs,
                const Sample s[2]) {
    std::lock_guard<std::mutex> lk(g_wmu);
    if (g_fd < 0) return;
    bool ok = true;
    if (!g_config_sent && g_eye_w) {
        qxr_config c{};
        c.version = QXR_VERSION;
        c.eye_w = g_eye_w;
        c.eye_h = g_eye_h;
        c.refresh_hz = fs.predictedDisplayPeriod > 0 ? 1e9f / (float)fs.predictedDisplayPeriod : 72.0f;
        qxr_hdr h{QXR_MAGIC, QXR_CONFIG, sizeof c, 0};
        ok = write_locked(&h, sizeof h) && write_locked(&c, sizeof c);
        g_config_sent = ok;
        LOGI("stream: config sent (eye %ux%u @ %.1f Hz)", c.eye_w, c.eye_h, c.refresh_hz);
    }
    const bool valid = (vs.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) &&
                       (vs.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT);
    qxr_state st{};
    st.time_ns = fs.predictedDisplayTime;
    st.period_ns = fs.predictedDisplayPeriod;
    for (int e = 0; e < 2; e++) {
        st.views[e].pose = wire(views[e].pose, valid);
        st.views[e].angle_left = views[e].fov.angleLeft;
        st.views[e].angle_right = views[e].fov.angleRight;
        st.views[e].angle_up = views[e].fov.angleUp;
        st.views[e].angle_down = views[e].fov.angleDown;
    }
    // Head = between the eyes, orientation the normalised mean of the two.
    const XrQuaternionf& a = views[0].pose.orientation;
    const XrQuaternionf& b = views[1].pose.orientation;
    const float sg = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0.0f ? -1.0f : 1.0f;
    float q[4] = {a.x + sg * b.x, a.y + sg * b.y, a.z + sg * b.z, a.w + sg * b.w};
    const float n = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (float& v : q) v = n > 1e-6f ? v / n : 0.0f;
    if (n <= 1e-6f) q[3] = 1.0f;
    st.head = {q[0], q[1], q[2], q[3],
               0.5f * (views[0].pose.position.x + views[1].pose.position.x),
               0.5f * (views[0].pose.position.y + views[1].pose.position.y),
               0.5f * (views[0].pose.position.z + views[1].pose.position.z), valid ? 1u : 0u};
    for (int hnd = 0; hnd < 2; hnd++) {
        const Sample& sm = s[hnd];
        qxr_hand& o = st.hands[hnd];
        o.active = sm.present ? 1u : 0u;
        uint32_t bits = 0;
        if (sm.a) bits |= QXR_BTN_A;
        if (sm.b) bits |= QXR_BTN_B;
        if (sm.menu) bits |= QXR_BTN_MENU;
        if (sm.stick_click) bits |= QXR_BTN_STICK;
        if (sm.a_touch) bits |= QXR_TOUCH_A;
        if (sm.b_touch) bits |= QXR_TOUCH_B;
        if (sm.trig_touch) bits |= QXR_TOUCH_TRIGGER;
        if (sm.stick_touch) bits |= QXR_TOUCH_STICK;
        if (sm.rest_touch) bits |= QXR_TOUCH_THUMBREST;
        o.buttons = bits;
        o.trigger = sm.trigger;
        o.squeeze = sm.squeeze;
        o.stick_x = sm.stick.x;
        o.stick_y = sm.stick.y;
        o.grip = wire(sm.pose, sm.present);
        o.aim = wire(sm.aim, sm.aim_valid);
    }
    qxr_hdr h{QXR_MAGIC, QXR_STATE, sizeof st, 0};
    ok = ok && write_locked(&h, sizeof h) && write_locked(&st, sizeof st);
    if (!ok) {
        // A half-written message breaks the framing: drop the connection, the
        // game side reconnects on its next session.
        LOGW("stream: state write failed, closing");
        shutdown(g_fd, SHUT_RDWR);
    }
}

XrSwapchain new_swapchain(uint32_t w, uint32_t h, uint32_t layers, int64_t fmt,
                          std::vector<XrSwapchainImageOpenGLESKHR>* imgs) {
    XrSwapchainCreateInfo sci{XR_TYPE_SWAPCHAIN_CREATE_INFO};
    sci.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT |
                     XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT;
    sci.format = fmt;
    sci.sampleCount = 1;
    sci.width = w;
    sci.height = h;
    sci.faceCount = 1;
    sci.arraySize = layers;
    sci.mipCount = 1;
    XrSwapchain sc = XR_NULL_HANDLE;
    XrResult r = f.CreateSwapchain(g_session, &sci, &sc);
    if (XR_FAILED(r)) {
        LOGE("stream: xrCreateSwapchain(%ux%u x%u) -> %d", w, h, layers, r);
        return XR_NULL_HANDLE;
    }
    uint32_t n = 0;
    f.EnumerateSwapchainImages(sc, 0, &n, nullptr);
    imgs->assign(n, XrSwapchainImageOpenGLESKHR{XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_ES_KHR});
    f.EnumerateSwapchainImages(sc, n, &n, (XrSwapchainImageBaseHeader*)imgs->data());
    LOGI("stream: swapchain %ux%u x%u, %u images", w, h, layers, n);
    return sc;
}

int64_t gl_format(uint32_t wire) {
    return wire == QXR_FMT_RGBA8_UNORM ? (int64_t)GL_RGBA8 : (int64_t)GL_SRGB8_ALPHA8;
}

// Copies pixels into the next image of a swapchain (layers: 1 = GL_TEXTURE_2D).
bool fill_swapchain(XrSwapchain sc, const std::vector<XrSwapchainImageOpenGLESKHR>& imgs,
                    uint32_t w, uint32_t h, uint32_t layers, const uint8_t* px) {
    uint32_t idx = 0;
    XrSwapchainImageAcquireInfo ai{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
    if (XR_FAILED(f.AcquireSwapchainImage(sc, &ai, &idx))) return false;
    XrSwapchainImageWaitInfo wi{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    wi.timeout = XR_INFINITE_DURATION;
    f.WaitSwapchainImage(sc, &wi);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    const size_t layer = (size_t)w * h * 4;
    if (layers == 1) {
        glBindTexture(GL_TEXTURE_2D, imgs[idx].image);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, (GLsizei)w, (GLsizei)h, GL_RGBA, GL_UNSIGNED_BYTE, px);
        glBindTexture(GL_TEXTURE_2D, 0);
    } else {
        glBindTexture(GL_TEXTURE_2D_ARRAY, imgs[idx].image);
        for (uint32_t e = 0; e < layers; e++)
            glTexSubImage3D(GL_TEXTURE_2D_ARRAY, 0, 0, 0, (GLint)e, (GLsizei)w, (GLsizei)h, 1, GL_RGBA,
                            GL_UNSIGNED_BYTE, px + layer * e);
        glBindTexture(GL_TEXTURE_2D_ARRAY, 0);
    }
    XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
    f.ReleaseSwapchainImage(sc, &ri);
    return true;
}

void destroy_quads() {
    for (QuadOut& q : g_quads)
        if (q.sc != XR_NULL_HANDLE && f.DestroySwapchain) f.DestroySwapchain(q.sc);
    g_quads.clear();
}

void destroy_swapchain() {
    if (g_sc != XR_NULL_HANDLE && f.DestroySwapchain) f.DestroySwapchain(g_sc);
    g_sc = XR_NULL_HANDLE;
    g_w = g_h = 0;
    g_imgs.clear();
    g_have = false;
}

// Carries quad pixels of a frame nobody took over into the frame replacing it.
void carry_quads(FrameIn& older, FrameIn& newer) {
    for (QuadIn& nq : newer.quads) {
        if (!nq.px.empty()) continue;
        for (QuadIn& oq : older.quads)
            if (oq.q.id == nq.q.id && !oq.px.empty()) nq.px.swap(oq.px);
    }
}

void up_loop() {
    g_tid_upload = (int)gettid();
    if (!eglMakeCurrent(g_egl_dpy, g_up.surf, g_up.surf, g_up.ctx)) {
        LOGE("stream: upload context not current (0x%x), render thread uploads", eglGetError());
        return;
    }
    {
        std::lock_guard<std::mutex> lk(g_up.mu);
        g_up.ok = true;
    }
    LOGI("stream: upload thread running");
    for (;;) {
        FrameIn fr;
        {
            std::unique_lock<std::mutex> lk(g_fmu);
            g_fcv.wait(lk, [] {
                if (g_fresh) return true;
                std::lock_guard<std::mutex> l2(g_up.mu);
                return g_up.stop;
            });
            if (!g_fresh) break; // stop
            fr = std::move(g_front);
            g_front = FrameIn{};
            g_fresh = false;
        }
        {
            std::lock_guard<std::mutex> lk(g_up.mu);
            if (g_up.stop) break;
        }
        int k = -1;
        GLsync ready = nullptr;
        if (fr.has_proj() && !fr.dma.live()) {
            const uint64_t t0 = now_ns();
            GLsync wait = nullptr;
            {
                std::lock_guard<std::mutex> lk(g_up.mu);
                for (int i = 0; i < 3 && k < 0; i++)
                    if (!g_up.in_use[i] && !(g_up.fresh && g_up.k == i)) k = i;
                if (k >= 0) {
                    wait = g_up.copied[k];
                    g_up.copied[k] = nullptr;
                }
            }
            if (k < 0) continue; // cannot happen with three textures
            if (wait) {
                const GLenum w = glClientWaitSync(wait, GL_SYNC_FLUSH_COMMANDS_BIT, 1000000000ull);
                if (w == GL_TIMEOUT_EXPIRED || w == GL_WAIT_FAILED) {
                    // The render thread's copy out of it is not done: skip this frame.
                    std::lock_guard<std::mutex> lk(g_up.mu);
                    g_up.copied[k] = wait;
                    LOGW("stream: copy out of texture %d not done after 1 s, frame dropped", k);
                    continue;
                }
                glDeleteSync(wait);
            }
            const qxr_frame& h = fr.hdr;
            const GLenum fmt = h.format == QXR_FMT_RGBA8_UNORM ? GL_RGBA8 : GL_SRGB8_ALPHA8;
            if (!g_up.tex[k] || g_up.tw[k] != h.w || g_up.th_[k] != h.h || g_up.tf[k] != fmt) {
                if (g_up.tex[k]) glDeleteTextures(1, &g_up.tex[k]);
                glGenTextures(1, &g_up.tex[k]);
                glBindTexture(GL_TEXTURE_2D_ARRAY, g_up.tex[k]);
                glTexStorage3D(GL_TEXTURE_2D_ARRAY, 1, fmt, (GLsizei)h.w, (GLsizei)h.h, 2);
                g_up.tw[k] = h.w;
                g_up.th_[k] = h.h;
                g_up.tf[k] = fmt;
                LOGI("stream: upload texture %d: %ux%u x2", k, h.w, h.h);
            }
            glBindTexture(GL_TEXTURE_2D_ARRAY, g_up.tex[k]);
            glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
            glTexSubImage3D(GL_TEXTURE_2D_ARRAY, 0, 0, 0, 0, (GLsizei)h.w, (GLsizei)h.h, 2, GL_RGBA,
                            GL_UNSIGNED_BYTE, fr.proj_px());
            glBindTexture(GL_TEXTURE_2D_ARRAY, 0);
            ready = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
            glFlush();
            fr.ring.release(); // GL copied client memory before glTexSubImage3D returned
            if (!fr.proj.empty()) {
                std::lock_guard<std::mutex> lk(g_fmu);
                if (g_spare.size() < 2) g_spare.push_back(std::move(fr.proj));
            }
            fr.proj.clear();
            g_up.ns += now_ns() - t0;
            g_up.n++;
        }
        std::lock_guard<std::mutex> lk(g_up.mu);
        if (g_up.fresh) {
            // The render thread did not take the previous one: drop it, keep
            // its quad pixels.
            carry_quads(g_up.frame, fr);
            if (g_up.ready) glDeleteSync(g_up.ready);
            if (k < 0 && g_up.k >= 0) { // quads-only frame: keep showing nothing new
            }
        }
        g_up.frame = std::move(fr);
        g_up.k = k;
        g_up.ready = ready;
        g_up.fresh = true;
    }
    // Leaving: the render thread has stopped using the ring (stop_uploader).
    for (int i = 0; i < 3; i++) {
        if (g_up.copied[i]) glDeleteSync(g_up.copied[i]);
        g_up.copied[i] = nullptr;
        if (g_up.tex[i]) glDeleteTextures(1, &g_up.tex[i]);
        g_up.tex[i] = 0;
        g_up.tw[i] = g_up.th_[i] = 0;
        g_up.tf[i] = 0;
        g_up.in_use[i] = false;
    }
    if (g_up.ready) glDeleteSync(g_up.ready);
    g_up.ready = nullptr;
    g_up.fresh = false;
    g_up.frame = FrameIn{};
    glFinish();
    eglMakeCurrent(g_egl_dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    g_tid_upload = 0;
    LOGI("stream: upload thread done");
}

// Render thread, after the session's EGL context exists.
void start_uploader() {
    if (g_up.th.joinable()) return;
    if (getenv("QUESTVR_NO_UPLOADER")) return;
    const EGLint ctx_attrs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    g_up.ctx = eglCreateContext(g_egl_dpy, g_egl_cfg, g_egl_ctx, ctx_attrs);
    const EGLint pb[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
    g_up.surf = g_up.ctx != EGL_NO_CONTEXT ? eglCreatePbufferSurface(g_egl_dpy, g_egl_cfg, pb) : EGL_NO_SURFACE;
    if (g_up.ctx == EGL_NO_CONTEXT || g_up.surf == EGL_NO_SURFACE) {
        LOGW("stream: no shared upload context (0x%x), render thread uploads", eglGetError());
        if (g_up.ctx != EGL_NO_CONTEXT) eglDestroyContext(g_egl_dpy, g_up.ctx);
        g_up.ctx = EGL_NO_CONTEXT;
        return;
    }
    {
        std::lock_guard<std::mutex> lk(g_up.mu);
        g_up.stop = false;
        g_up.ok = false;
    }
    g_up.th = std::thread(up_loop);
}

// Render thread, before the session's EGL context goes away.
void stop_uploader() {
    if (!g_up.th.joinable()) return;
    {
        std::lock_guard<std::mutex> lk(g_up.mu);
        g_up.stop = true;
        for (bool& u : g_up.in_use) u = false;
    }
    {
        std::lock_guard<std::mutex> lk(g_fmu); // the uploader waits on g_fcv under g_fmu
    }
    g_fcv.notify_all();
    g_up.th.join();
    eglDestroySurface(g_egl_dpy, g_up.surf);
    eglDestroyContext(g_egl_dpy, g_up.ctx);
    g_up.surf = EGL_NO_SURFACE;
    g_up.ctx = EGL_NO_CONTEXT;
    std::lock_guard<std::mutex> lk(g_up.mu);
    g_up.ok = false;
}

void upload_quads(FrameIn& fr);

// Render thread state of the GPU ring path.
std::vector<std::shared_ptr<DmaRing>> g_dma_seen; // rings with textures of ours
std::vector<std::pair<GLsync, DmaRef>> g_dma_pending; // drawn, slot back once the GPU read it
GLuint g_dma_prog = 0, g_dma_fbo = 0;
GLint g_dma_u[5] = {-1, -1, -1, -1, -1}; // y0, h, flip, swap, srgb
uint64_t g_dma_drawn = 0;

void dma_ring_drop_gl(DmaRing* r) {
    if (!r) return;
    for (uint32_t k = 0; k < r->n; k++)
        if (r->tex[k]) {
            glDeleteTextures(1, &r->tex[k]);
            r->tex[k] = 0;
        }
}

// Render thread: hand back the slots our GPU is done with (all: wait first).
void dma_poll(bool all) {
    for (size_t i = 0; i < g_dma_pending.size();) {
        const GLenum w = glClientWaitSync(g_dma_pending[i].first, 0, all ? 1000000000ull : 0);
        if (w == GL_ALREADY_SIGNALED || w == GL_CONDITION_SATISFIED || w == GL_WAIT_FAILED || all) {
            glDeleteSync(g_dma_pending[i].first);
            g_dma_pending.erase(g_dma_pending.begin() + (long)i); // DmaRef gives the slot back
        } else {
            i++;
        }
    }
}

// Render thread: forget rings only we still hold (textures first).
void dma_prune() {
    for (size_t i = 0; i < g_dma_seen.size();) {
        if (g_dma_seen[i].use_count() == 1) {
            dma_ring_drop_gl(g_dma_seen[i].get());
            g_dma_seen.erase(g_dma_seen.begin() + (long)i);
        } else {
            i++;
        }
    }
}

// Render thread, before its GL context goes away: textures go, the rings
// (display-level EGLImages) stay for the next context.
void dma_gl_drop() {
    dma_poll(true);
    for (auto& r : g_dma_seen) dma_ring_drop_gl(r.get());
    g_dma_seen.clear();
    if (g_dma_prog) glDeleteProgram(g_dma_prog);
    if (g_dma_fbo) glDeleteFramebuffers(1, &g_dma_fbo);
    g_dma_prog = 0;
    g_dma_fbo = 0;
}

GLuint dma_shader(GLenum type, const char* src) {
    GLuint sh = glCreateShader(type);
    glShaderSource(sh, 1, &src, nullptr);
    glCompileShader(sh);
    GLint ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512] = {0};
        glGetShaderInfoLog(sh, sizeof log, nullptr, log);
        LOGE("stream: GPU buffer shader: %s", log);
        glDeleteShader(sh);
        return 0;
    }
    return sh;
}

bool dma_program() {
    if (g_dma_prog) return true;
    static const char* vs = "#version 300 es\n"
                            "void main() {\n"
                            "  vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));\n"
                            "  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);\n"
                            "}\n";
    // texelFetch: exact pixels. Rows as in memory (texel row 0 = first row),
    // the same as the CPU paths; flipped here when the layer cannot flip.
    // The ring is wrapped as BGRA: swap when questxr's bytes are RGBA. An sRGB
    // swapchain encodes on write, so sRGB-encoded input is decoded first.
    static const char* fs = "#version 300 es\n"
                            "precision highp float; precision highp int;\n"
                            "uniform highp sampler2D u_t;\n"
                            "uniform int u_y0, u_h, u_flip, u_swap, u_srgb;\n"
                            "out vec4 o;\n"
                            "void main() {\n"
                            "  ivec2 p = ivec2(gl_FragCoord.xy);\n"
                            "  int y = u_flip == 1 ? u_h - 1 - p.y : p.y;\n"
                            "  vec4 c = texelFetch(u_t, ivec2(p.x, u_y0 + y), 0);\n"
                            "  if (u_swap == 1) c = c.bgra;\n"
                            "  if (u_srgb == 1) {\n"
                            "    vec3 lo = c.rgb / 12.92;\n"
                            "    vec3 hi = pow((c.rgb + 0.055) / 1.055, vec3(2.4));\n"
                            "    c.rgb = mix(hi, lo, vec3(lessThanEqual(c.rgb, vec3(0.04045))));\n"
                            "  }\n"
                            "  o = c;\n"
                            "}\n";
    GLuint v = dma_shader(GL_VERTEX_SHADER, vs), f2 = dma_shader(GL_FRAGMENT_SHADER, fs);
    if (!v || !f2) {
        if (v) glDeleteShader(v);
        if (f2) glDeleteShader(f2);
        return false;
    }
    GLuint p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f2);
    glLinkProgram(p);
    glDeleteShader(v);
    glDeleteShader(f2);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        LOGE("stream: GPU buffer program does not link");
        glDeleteProgram(p);
        return false;
    }
    g_dma_prog = p;
    const char* names[5] = {"u_y0", "u_h", "u_flip", "u_swap", "u_srgb"};
    for (int i = 0; i < 5; i++) g_dma_u[i] = glGetUniformLocation(p, names[i]);
    glGenFramebuffers(1, &g_dma_fbo);
    return true;
}

bool ensure_proj_swapchain(const qxr_frame& h) {
    const int64_t fmt = gl_format(h.format);
    if (h.w != g_w || h.h != g_h || fmt != g_fmt || g_sc == XR_NULL_HANDLE) {
        destroy_swapchain();
        g_sc = new_swapchain(h.w, h.h, 2, fmt, &g_imgs);
        if (g_sc != XR_NULL_HANDLE) {
            g_w = h.w;
            g_h = h.h;
            g_fmt = fmt;
        }
    }
    return g_sc != XR_NULL_HANDLE;
}

// Render thread, GL current: draw the frame's GPU-ring slot into our swapchain.
bool draw_dma(FrameIn& fr) {
    const qxr_frame& h = fr.hdr;
    if (!fr.dma.ring) return false;
    DmaRing& R = *fr.dma.ring;
    const uint32_t k = fr.dma.slot();
    if (k >= R.n || h.w != R.w || h.h != R.h) return false;
    auto give_up = [] {
        // Never again on this run: the next offer is refused, questxr falls
        // back to shared memory once the connection restarts.
        g_dma_broken = true;
        std::lock_guard<std::mutex> lk(g_wmu);
        if (g_fd >= 0) shutdown(g_fd, SHUT_RDWR);
        return false;
    };
    if (!dma_program()) return give_up();
    if (!ensure_proj_swapchain(h)) return false;
    uint32_t idx = 0;
    XrSwapchainImageAcquireInfo ai{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
    if (XR_FAILED(f.AcquireSwapchainImage(g_sc, &ai, &idx))) return false;
    XrSwapchainImageWaitInfo wi{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    wi.timeout = XR_INFINITE_DURATION;
    f.WaitSwapchainImage(g_sc, &wi);

    // Save what the desktop renderer may rely on.
    GLint fbo = 0, prog = 0, vao = 0, unit = 0, tex = 0, vp[4];
    GLboolean mask[4];
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &fbo);
    glGetIntegerv(GL_CURRENT_PROGRAM, &prog);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &vao);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &unit);
    glGetIntegerv(GL_VIEWPORT, vp);
    glGetBooleanv(GL_COLOR_WRITEMASK, mask);
    const GLenum caps[5] = {GL_BLEND, GL_DEPTH_TEST, GL_SCISSOR_TEST, GL_CULL_FACE, GL_STENCIL_TEST};
    GLboolean on[5];
    for (int i = 0; i < 5; i++) {
        on[i] = glIsEnabled(caps[i]);
        glDisable(caps[i]);
    }
    glActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &tex);
    bool tex_ok = true;
    if (!R.tex[k]) {
        while (glGetError() != GL_NO_ERROR) {
        }
        glGenTextures(1, &R.tex[k]);
        glBindTexture(GL_TEXTURE_2D, R.tex[k]);
        p_glEGLImageTargetTexture2DOES(GL_TEXTURE_2D, (GLeglImageOES)R.img[k]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        const GLenum e = glGetError();
        if (e != GL_NO_ERROR) {
            LOGE("stream: GPU buffer %u as texture: glError 0x%x, back to the CPU path", k, e);
            glDeleteTextures(1, &R.tex[k]);
            R.tex[k] = 0;
            tex_ok = false;
        } else {
            bool known = false;
            for (auto& r : g_dma_seen) known = known || r.get() == &R;
            if (!known) g_dma_seen.push_back(fr.dma.ring);
        }
    }

    if (tex_ok) {
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, g_dma_fbo);
    glUseProgram(g_dma_prog);
    glBindVertexArray(0);
    glBindTexture(GL_TEXTURE_2D, R.tex[k]);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glViewport(0, 0, (GLsizei)h.w, (GLsizei)h.h);
    glUniform1i(glGetUniformLocation(g_dma_prog, "u_t"), 0);
    glUniform1i(g_dma_u[1], (GLint)h.h);
    glUniform1i(g_dma_u[2], g_stream_layer_flip ? 0 : 1);
    glUniform1i(g_dma_u[3], (fr.dma.v & QXR_SLOT_BGRA) ? 0 : 1);
    glUniform1i(g_dma_u[4], h.format == QXR_FMT_RGBA8_UNORM ? 0 : 1);
    for (int e = 0; e < 2; e++) {
        glFramebufferTextureLayer(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, g_imgs[idx].image, 0, e);
        glUniform1i(g_dma_u[0], (GLint)(e * h.h));
        glDrawArrays(GL_TRIANGLES, 0, 3);
    }
    glFramebufferTextureLayer(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, 0, 0, 0);
    }

    glBindTexture(GL_TEXTURE_2D, (GLuint)tex);
    glActiveTexture((GLenum)unit);
    glBindVertexArray((GLuint)vao);
    glUseProgram((GLuint)prog);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, (GLuint)fbo);
    glViewport(vp[0], vp[1], vp[2], vp[3]);
    glColorMask(mask[0], mask[1], mask[2], mask[3]);
    for (int i = 0; i < 5; i++)
        if (on[i]) glEnable(caps[i]);

    XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
    f.ReleaseSwapchainImage(g_sc, &ri);
    if (!tex_ok) return give_up();
    GLsync done = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
    glFlush();
    g_dma_pending.emplace_back(done, std::move(fr.dma));
    if (g_dma_drawn++ == 0) LOGI("stream: first game frame drawn from GPU buffers (glError 0x%x)", glGetError());
    return true;
}

// Render thread: put a GPU-ring frame on screen (views, counters).
void show_dma(FrameIn& fr) {
    g_show_proj = true;
    if (draw_dma(fr)) {
        g_views[0] = fr.hdr.views[0];
        g_views[1] = fr.hdr.views[1];
        g_have = true;
        g_uploaded++;
    }
}

// Render thread, GL current: show the newest game frame.
void upload() {
    dma_poll(false);
    dma_prune();
    bool via_up;
    {
        std::lock_guard<std::mutex> lk(g_up.mu);
        via_up = g_up.ok;
    }
    if (!via_up) {
        // Fallback: upload here, straight from the received frame.
        FrameIn fr;
        {
            std::lock_guard<std::mutex> lk(g_fmu);
            if (!g_fresh) return;
            fr = std::move(g_front);
            g_front = FrameIn{};
            g_fresh = false;
        }
        const qxr_frame& h = fr.hdr;
        g_any = true;
        g_show_proj = fr.has_proj();
        if (fr.dma.live()) {
            show_dma(fr);
        } else if (g_show_proj) {
            const int64_t fmt = gl_format(h.format);
            if (h.w != g_w || h.h != g_h || fmt != g_fmt || g_sc == XR_NULL_HANDLE) {
                destroy_swapchain();
                g_sc = new_swapchain(h.w, h.h, 2, fmt, &g_imgs);
                if (g_sc != XR_NULL_HANDLE) {
                    g_w = h.w;
                    g_h = h.h;
                    g_fmt = fmt;
                }
            }
            if (g_sc != XR_NULL_HANDLE && fill_swapchain(g_sc, g_imgs, h.w, h.h, 2, fr.proj_px())) {
                g_views[0] = h.views[0];
                g_views[1] = h.views[1];
                if (!g_have) LOGI("stream: first game frame on screen (glError 0x%x)", glGetError());
                g_have = true;
                g_uploaded++;
            }
        }
        upload_quads(fr);
        return;
    }

    FrameIn fr;
    int k;
    GLsync ready;
    GLuint tex = 0;
    {
        std::lock_guard<std::mutex> lk(g_up.mu);
        if (!g_up.fresh) return;
        fr = std::move(g_up.frame);
        g_up.frame = FrameIn{};
        k = g_up.k;
        ready = g_up.ready;
        g_up.ready = nullptr;
        g_up.fresh = false;
        if (k >= 0) {
            g_up.in_use[k] = true;
            tex = g_up.tex[k];
        }
    }
    const qxr_frame& h = fr.hdr;
    g_any = true;
    g_show_proj = k >= 0;
    if (fr.dma.live()) {
        if (ready) glDeleteSync(ready);
        show_dma(fr);
    } else if (k >= 0) {
        if (ready) {
            glWaitSync(ready, 0, GL_TIMEOUT_IGNORED); // GPU-side: the upload lands first
            glDeleteSync(ready);
        }
        // Binding makes the other context's (re)allocation of it visible here.
        glBindTexture(GL_TEXTURE_2D_ARRAY, tex);
        glBindTexture(GL_TEXTURE_2D_ARRAY, 0);
        const int64_t fmt = gl_format(h.format);
        if (h.w != g_w || h.h != g_h || fmt != g_fmt || g_sc == XR_NULL_HANDLE) {
            destroy_swapchain();
            g_sc = new_swapchain(h.w, h.h, 2, fmt, &g_imgs);
            if (g_sc != XR_NULL_HANDLE) {
                g_w = h.w;
                g_h = h.h;
                g_fmt = fmt;
            }
        }
        bool done = false;
        if (g_sc != XR_NULL_HANDLE) {
            uint32_t idx = 0;
            XrSwapchainImageAcquireInfo ai{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
            if (XR_SUCCEEDED(f.AcquireSwapchainImage(g_sc, &ai, &idx))) {
                XrSwapchainImageWaitInfo wi{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
                wi.timeout = XR_INFINITE_DURATION;
                f.WaitSwapchainImage(g_sc, &wi);
                glCopyImageSubData(tex, GL_TEXTURE_2D_ARRAY, 0, 0, 0, 0, g_imgs[idx].image,
                                   GL_TEXTURE_2D_ARRAY, 0, 0, 0, 0, (GLsizei)h.w, (GLsizei)h.h, 2);
                XrSwapchainImageReleaseInfo ri{XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
                f.ReleaseSwapchainImage(g_sc, &ri);
                done = true;
            }
        }
        GLsync copied = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
        glFlush();
        {
            std::lock_guard<std::mutex> lk(g_up.mu);
            if (g_up.copied[k]) glDeleteSync(g_up.copied[k]);
            g_up.copied[k] = copied;
            g_up.in_use[k] = false;
        }
        if (done) {
            g_views[0] = h.views[0];
            g_views[1] = h.views[1];
            if (!g_have) LOGI("stream: first game frame on screen via upload thread (glError 0x%x)", glGetError());
            g_have = true;
            g_uploaded++;
        }
    } else if (ready) {
        glDeleteSync(ready);
    }
    upload_quads(fr);
}

// Quads: keep the swapchains of ids still listed, in the frame's order.
void upload_quads(FrameIn& fr) {
    std::vector<QuadOut> next;
    for (QuadIn& qi : fr.quads) {
        QuadOut o;
        for (QuadOut& old : g_quads)
            if (old.sc != XR_NULL_HANDLE && old.q.id == qi.q.id) {
                o = std::move(old);
                old.sc = XR_NULL_HANDLE;
                break;
            }
        const int64_t fmt = gl_format(qi.q.format);
        if (o.sc != XR_NULL_HANDLE && (o.w != qi.q.w || o.h != qi.q.h || o.fmt != fmt)) {
            f.DestroySwapchain(o.sc);
            o = QuadOut{};
        }
        if (o.sc == XR_NULL_HANDLE && !qi.px.empty()) {
            o.sc = new_swapchain(qi.q.w, qi.q.h, 1, fmt, &o.imgs);
            o.w = qi.q.w;
            o.h = qi.q.h;
            o.fmt = fmt;
            if (o.sc != XR_NULL_HANDLE) LOGI("stream: quad %u (%ux%u, %.2fx%.2f m, %s)", qi.q.id, o.w, o.h,
                                             qi.q.size_x, qi.q.size_y,
                                             qi.q.space == QXR_QUAD_SPACE_HEAD ? "head" : "world");
        }
        if (o.sc == XR_NULL_HANDLE) continue;
        if (!qi.px.empty() && fill_swapchain(o.sc, o.imgs, o.w, o.h, 1, qi.px.data())) o.have = true;
        o.q = qi.q;
        next.push_back(std::move(o));
    }
    destroy_quads(); // the ones no longer listed
    g_quads = std::move(next);
}

// Render thread: is the game what the user sees this frame? Also handles the
// both-thumbsticks switch and haptics.
bool showing(const Sample s[2]) {
    const bool both = s[0].stick_click && s[1].stick_click;
    const uint64_t now = now_ns();
    if (!both) {
        g_both_since = 0;
        g_both_used = false;
    } else if (!g_both_since) {
        g_both_since = now;
    } else if (!g_both_used && now - g_both_since > 800ull * 1000 * 1000) {
        g_both_used = true;
        g_hidden = !g_hidden.load();
        LOGI("stream: %s", g_hidden.load() ? "desktop shown over the game" : "back to the game");
    }
    const bool live = connected() && g_any && !g_bye.load();
    const bool on = live && !g_hidden.load();
    const int state = !live ? 0 : on ? 2 : 1;
    if (state != g_told_state && g_env && g_activity && g_m_game_state) {
        g_told_state = state;
        g_env->CallVoidMethod(g_activity, g_m_game_state, (jint)state);
    }
    if (on && !g_was_showing) {
        desk_buttons_off();
        look_release();
    }
    if (on != g_was_showing) perf_streaming(on);
    g_was_showing = on;
    perf_threads();
    static uint64_t stat_at = 0, stat_up = 0, stat_copies = 0;
    if (!stat_at) stat_at = now;
    if (now - stat_at > 5000000000ull) {
        uint64_t n, ns;
        {
            std::lock_guard<std::mutex> lk(g_up.mu);
            n = g_up.n;
            ns = g_up.ns;
            g_up.n = g_up.ns = 0;
        }
        const double sec = (now - stat_at) / 1e9;
        if (live)
            LOGI("stream stats: shown %.1f game fps, upload thread %.1f fps at %.2f ms each%s",
                 (g_uploaded - stat_copies) / sec, n / sec, n ? ns / 1e6 / n : 0.0,
                 g_up.th.joinable() ? "" : " (render thread uploads)");
        stat_copies = g_uploaded;
        stat_at = now;
    }
    (void)stat_up;

    std::vector<qxr_haptic> q;
    {
        std::lock_guard<std::mutex> lk(g_hmu);
        q.swap(g_haptics);
    }
    for (const qxr_haptic& hq : q) {
        const Hand& hand = g_hands[hq.hand ? 1 : 0];
        if (!hand.haptic) continue;
        XrHapticVibration vib{XR_TYPE_HAPTIC_VIBRATION};
        vib.amplitude = std::min(1.0f, std::max(0.0f, hq.amplitude));
        vib.duration = hq.duration_ns > 0 ? hq.duration_ns : XR_MIN_HAPTIC_DURATION;
        vib.frequency = hq.frequency > 0 ? hq.frequency : XR_FREQUENCY_UNSPECIFIED;
        XrHapticActionInfo hi{XR_TYPE_HAPTIC_ACTION_INFO};
        hi.action = hand.haptic;
        hi.subactionPath = hand.sub;
        f.ApplyHapticFeedback(g_session, &hi, (const XrHapticBaseHeader*)&vib);
    }
    return on;
}

XrCompositionLayerProjection g_proj_layer{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
XrCompositionLayerProjectionView g_pv[2];
XrCompositionLayerQuad g_quad_layers[QXR_MAX_QUADS];
const XrCompositionLayerImageLayoutFB g_flip{XR_TYPE_COMPOSITION_LAYER_IMAGE_LAYOUT_FB, nullptr,
                                             XR_COMPOSITION_LAYER_IMAGE_LAYOUT_VERTICAL_FLIP_BIT_FB};

XrPosef xr_pose(const qxr_pose& p) {
    XrPosef o;
    o.orientation = {p.qx, p.qy, p.qz, p.qw};
    o.position = {p.px, p.py, p.pz};
    return o;
}

// The game's layers for this frame: its projection (if it sent one) and its
// floating panels on top. Returns how many were written to out.
uint32_t fill_layers(const XrCompositionLayerBaseHeader** out, uint32_t cap) {
    uint32_t n = 0;
    if (g_show_proj && g_have && n < cap) {
        for (int e = 0; e < 2; e++) {
            const qxr_view& v = g_views[e];
            g_pv[e] = {XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW};
            g_pv[e].pose = xr_pose(v.pose);
            g_pv[e].fov = {v.angle_left, v.angle_right, v.angle_up, v.angle_down};
            g_pv[e].subImage.swapchain = g_sc;
            g_pv[e].subImage.imageRect.offset = {0, 0};
            g_pv[e].subImage.imageRect.extent = {(int32_t)g_w, (int32_t)g_h};
            g_pv[e].subImage.imageArrayIndex = (uint32_t)e;
        }
        g_proj_layer = {XR_TYPE_COMPOSITION_LAYER_PROJECTION};
        g_proj_layer.space = g_ref_space;
        g_proj_layer.viewCount = 2;
        g_proj_layer.views = g_pv;
        if (g_stream_layer_flip) g_proj_layer.next = &g_flip;
        out[n++] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&g_proj_layer);
    }
    bool need_head = false;
    for (const QuadOut& q : g_quads) need_head |= q.q.space == QXR_QUAD_SPACE_HEAD;
    if (need_head && g_head_space == XR_NULL_HANDLE) {
        XrReferenceSpaceCreateInfo ci{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
        ci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
        ci.poseInReferenceSpace.orientation.w = 1.0f;
        if (XR_FAILED(f.CreateReferenceSpace(g_session, &ci, &g_head_space))) g_head_space = XR_NULL_HANDLE;
    }
    uint32_t k = 0;
    for (const QuadOut& q : g_quads) {
        if (!q.have || n >= cap || k >= QXR_MAX_QUADS) continue;
        XrSpace sp = q.q.space == QXR_QUAD_SPACE_HEAD ? g_head_space : g_ref_space;
        if (sp == XR_NULL_HANDLE) continue;
        XrCompositionLayerQuad& L = g_quad_layers[k++];
        L = {XR_TYPE_COMPOSITION_LAYER_QUAD};
        L.layerFlags = (XrCompositionLayerFlags)q.q.layer_flags;
        L.space = sp;
        L.eyeVisibility = (XrEyeVisibility)(q.q.eye <= 2 ? q.q.eye : 0);
        L.subImage.swapchain = q.sc;
        L.subImage.imageRect.offset = {0, 0};
        L.subImage.imageRect.extent = {(int32_t)q.w, (int32_t)q.h};
        L.pose = xr_pose(q.q.pose);
        L.size = {q.q.size_x, q.q.size_y};
        if (g_stream_layer_flip) L.next = &g_flip;
        out[n++] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&L);
    }
    return n;
}

// Teardown: the swapchain dies with the session; the connection stays.
void session_gone() {
    g_sc = XR_NULL_HANDLE;
    g_w = g_h = 0;
    g_imgs.clear();
    g_have = false;
    g_any = false;
    g_show_proj = false;
    g_quads.clear();
    g_head_space = XR_NULL_HANDLE;
    g_told_state = -1;
    g_was_showing = false;
    std::lock_guard<std::mutex> lk(g_wmu);
    g_config_sent = false;
}

}  // namespace qstream

void frame_loop() {
    uint64_t frames = 0;
    uint64_t t_start = now_ns();
    bool clock_logged = false;
    uint64_t exit_deadline = 0;
    qstream::start();
    qstream::start_uploader();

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

        Sample samples[2];
        Overlay ov;
        bool streaming = false;
        if (located) {
            samples[0] = sample_hand(0, fs.predictedDisplayTime);
            samples[1] = sample_hand(1, fs.predictedDisplayTime);
            qstream::send_state(views, vs, fs, samples);
            qstream::upload();
            streaming = qstream::showing(samples);
            if (!streaming) desktop_update(views, samples, fs, &ov);
            if (!g_floor_known) {
                // Stage space has the floor at 0; local space starts at head height.
                g_floor_y = g_ref_type == XR_REFERENCE_SPACE_TYPE_STAGE
                                ? 0.0f
                                : views[0].pose.position.y - 1.6f;
                g_floor_known = true;
            }
        }
        environment_apply();
        const bool panel_on = ov.desk && g_panel.swapchain != XR_NULL_HANDLE;
        const bool kbd_on = ov.desk && g_kbd.swapchain != XR_NULL_HANDLE &&
                            g_kbd_visible.load(std::memory_order_relaxed);
        if (ov.desk && g_env_now == kEnvScene) {
            ov.scene = true;
            ov.floor_y = g_floor_y;
            // 2 mm inside the quads' edges, so no seam of bare background shows.
            ov.hole[ov.holes++] = mat_mul(
                mat_pose(g_desk.pose),
                mat_scale_xy((g_desk.width_m - 0.004f) / 3.0f, (g_desk.height_m - 0.004f) / 3.0f));
            if (panel_on)
                ov.hole[ov.holes++] =
                    mat_mul(mat_pose(g_panel.pose),
                            mat_scale_xy((g_panel.width_m - 0.004f) / 3.0f,
                                         (g_panel.height_m - 0.004f) / 3.0f));
            if (kbd_on)
                ov.hole[ov.holes++] =
                    mat_mul(mat_pose(g_kbd.pose),
                            mat_scale_xy((g_kbd.width_m - 0.004f) / 3.0f,
                                         (g_kbd.height_m - 0.004f) / 3.0f));
        }

        bool submitted = false;
        XrCompositionLayerProjectionView pv[2]{};
        if (fs.shouldRender == XR_TRUE && located && !streaming) {
            uint32_t img = 0;
            XrSwapchainImageAcquireInfo ai{XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO};
            if (XR_SUCCEEDED(f.AcquireSwapchainImage(g_swapchain, &ai, &img))) {
                XrSwapchainImageWaitInfo swi{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
                swi.timeout = XR_INFINITE_DURATION;
                if (XR_SUCCEEDED(f.WaitSwapchainImage(g_swapchain, &swi))) {
                    g_renderer.resize(g_eye_w, g_eye_h);
                    for (int e = 0; e < 2; e++) {
                        g_renderer.draw_eye(g_sw_images[img].image, e, views[e].pose, views[e].fov,
                                            ov);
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
        // With the desktop up the projection is only the ray and the pointer
        // dot, blended over the quad by its alpha.
        if (ov.desk) layer.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;

        XrCompositionLayerQuad quad{XR_TYPE_COMPOSITION_LAYER_QUAD};
        quad.space = g_ref_space;
        quad.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
        quad.subImage.swapchain = g_desk.swapchain;
        quad.subImage.imageRect.offset = {0, 0};
        quad.subImage.imageRect.extent = {(int32_t)g_desk.w, (int32_t)g_desk.h};
        quad.subImage.imageArrayIndex = 0;
        quad.pose = g_desk.pose;
        quad.size = {g_desk.width_m, g_desk.height_m};
        XrCompositionLayerImageLayoutFB layout{XR_TYPE_COMPOSITION_LAYER_IMAGE_LAYOUT_FB};
        layout.flags = XR_COMPOSITION_LAYER_IMAGE_LAYOUT_VERTICAL_FLIP_BIT_FB;
        if (g_desk.flip) quad.next = &layout;

        XrCompositionLayerQuad panel{XR_TYPE_COMPOSITION_LAYER_QUAD};
        panel.space = g_ref_space;
        panel.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
        panel.subImage.swapchain = g_panel.swapchain;
        panel.subImage.imageRect.offset = {0, 0};
        panel.subImage.imageRect.extent = {(int32_t)g_panel.w, (int32_t)g_panel.h};
        panel.pose = g_panel.pose;
        panel.size = {g_panel.width_m, g_panel.height_m};
        // Seen on a Quest 3S: a Canvas-painted surface swapchain comes out upside
        // down too, so this is the compositor's convention for Android surface
        // swapchains, not something the daemon does. Same fix as the desktop.
        XrCompositionLayerImageLayoutFB panel_layout{XR_TYPE_COMPOSITION_LAYER_IMAGE_LAYOUT_FB};
        panel_layout.flags = XR_COMPOSITION_LAYER_IMAGE_LAYOUT_VERTICAL_FLIP_BIT_FB;
        if (g_has_image_layout) panel.next = &panel_layout;

        XrCompositionLayerQuad kbd{XR_TYPE_COMPOSITION_LAYER_QUAD};
        kbd.space = g_ref_space;
        kbd.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
        kbd.subImage.swapchain = g_kbd.swapchain;
        kbd.subImage.imageRect.offset = {0, 0};
        kbd.subImage.imageRect.extent = {(int32_t)g_kbd.w, (int32_t)g_kbd.h};
        kbd.pose = g_kbd.pose;
        kbd.size = {g_kbd.width_m, g_kbd.height_m};
        XrCompositionLayerImageLayoutFB kbd_layout{XR_TYPE_COMPOSITION_LAYER_IMAGE_LAYOUT_FB};
        kbd_layout.flags = XR_COMPOSITION_LAYER_IMAGE_LAYOUT_VERTICAL_FLIP_BIT_FB;
        if (g_has_image_layout) kbd.next = &kbd_layout;

        XrCompositionLayerPassthroughFB pass{XR_TYPE_COMPOSITION_LAYER_PASSTHROUGH_FB};
        pass.flags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
        pass.layerHandle = g_pass.layer;

        // Bottom to top: the real world, the desktop, the panel, then the
        // projection (scene with holes, or just ray and pointer).
        const XrCompositionLayerBaseHeader* layers[16];
        uint32_t nlayers = 0;
        if (streaming) {
            nlayers = qstream::fill_layers(layers, 16);
        } else if (submitted) {
            if (ov.desk && g_env_now == kEnvPassthrough && g_pass.running)
                layers[nlayers++] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&pass);
            if (ov.desk) layers[nlayers++] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&quad);
            if (panel_on) layers[nlayers++] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&panel);
            if (kbd_on) layers[nlayers++] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&kbd);
            layers[nlayers++] = reinterpret_cast<const XrCompositionLayerBaseHeader*>(&layer);
        }

        XrFrameEndInfo fei{XR_TYPE_FRAME_END_INFO};
        fei.displayTime = fs.predictedDisplayTime;
        fei.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        fei.layerCount = nlayers;
        fei.layers = nlayers ? layers : nullptr;
        XrResult er = f.EndFrame(g_session, &fei);
        if (XR_FAILED(er) && frames % 300 == 0) LOGE("xrEndFrame -> %d", er);
        if (XR_FAILED(er) && g_env_now == kEnvPassthrough && g_pass.running) {
            // A frame refused with the passthrough layer in it: do without, or
            // the user is left with nothing on screen.
            LOGW("xrEndFrame -> %d with passthrough, switching to the scene", er);
            passthrough_set(false);
            g_pass.failed = true;
            g_env_want = kEnvScene;
        }

        if (g_active && located) {
            publish_pose(views, vs, fs);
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
    qstream::stop_uploader();
    qstream::dma_gl_drop();
    // Detach the daemon from the quad's Surface before its swapchain dies.
    if (g_desk.surface && g_env) {
        if (g_activity && g_m_desk_release) {
            g_env->CallVoidMethod(g_activity, g_m_desk_release);
            if (g_env->ExceptionCheck()) g_env->ExceptionClear();
        }
        g_env->DeleteGlobalRef(g_desk.surface);
    }
    g_desk = Desk{};
    g_desk_window = 0;
    if (g_panel.surface && g_env) g_env->DeleteGlobalRef(g_panel.surface);
    g_panel = Panel{};
    if (g_kbd.surface && g_env) g_env->DeleteGlobalRef(g_kbd.surface);
    g_kbd = Panel{};
    g_pass = Passthrough{};   // handles die with the session
    qstream::session_gone();
    g_env_now = -1;
    g_floor_known = false;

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
    create_desktop();
    create_panel();
    create_keyboard();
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

    g_env = env;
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
        g_env = nullptr;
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
    g_env = nullptr;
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

    // Looked up here: FindClass on the bridge thread would use the system
    // class loader and not see the app's classes.
    jclass cls = env->GetObjectClass(activity);
    g_m_desk_ready = env->GetMethodID(cls, "desktopSurfaceReady", "(Landroid/view/Surface;II)V");
    g_m_desk_input = env->GetMethodID(cls, "desktopInput", "(IIFFFF)V");
    g_m_desk_release = env->GetMethodID(cls, "desktopRelease", "()V");
    g_m_desk_keyboard = env->GetMethodID(cls, "desktopKeyboard", "()V");
    g_m_panel_ready = env->GetMethodID(cls, "panelSurfaceReady", "(Landroid/view/Surface;II)V");
    g_m_panel_pointer = env->GetMethodID(cls, "panelPointer", "(IFF)V");
    g_m_env_state = env->GetMethodID(cls, "environmentState", "(IZ)V");
    g_m_game_state = env->GetMethodID(cls, "gameState", "(I)V");
    g_m_kbd_ready = env->GetMethodID(cls, "keyboardSurfaceReady", "(Landroid/view/Surface;II)V");
    g_m_kbd_pointer = env->GetMethodID(cls, "keyboardPointer", "(IFF)V");
    g_m_desk_key = env->GetMethodID(cls, "desktopKey", "(IZ)V");
    if (env->ExceptionCheck()) env->ExceptionClear();
    env->DeleteLocalRef(cls);
    g_desk_cfg = g_desk_cfg_pending;   // the old bridge thread is gone by now

    g_stop = false;
    g_started = true;
    g_thread = std::thread(run_bridge, dir, fallback);

    std::string msg = "OpenXR thread started";
    return env->NewStringUTF(msg.c_str());
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeConfigureDesktop(JNIEnv*, jclass, jint w, jint h,
                                                                   jfloat width_m, jfloat dist_m,
                                                                   jboolean flip) {
    DeskCfg cfg;
    cfg.w = w > 0 && h > 0 ? w : 0;
    cfg.h = cfg.w ? h : 0;
    if (width_m > 0.0f) cfg.width_m = width_m;
    if (dist_m > 0.0f) cfg.dist_m = dist_m;
    cfg.flip = flip == JNI_TRUE;
    g_desk_cfg_pending = cfg;
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeDesktopWindow(JNIEnv*, jclass, jlong id) {
    g_desk_window = (int64_t)id;
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeSetEnvironment(JNIEnv*, jclass, jint mode) {
    g_env_want = (mode == kEnvPassthrough || mode == kEnvScene) ? (int)mode : kEnvBlack;
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeRecenter(JNIEnv*, jclass) {
    g_recenter_request = true;
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeShowKeyboard(JNIEnv*, jclass, jboolean on) {
    g_kbd_visible = on == JNI_TRUE;
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeShowGame(JNIEnv*, jclass, jboolean on) {
    qstream::g_hidden = on != JNI_TRUE;
    LOGI("stream: panel asks for the %s", on == JNI_TRUE ? "game" : "desktop");
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeSetCapture(JNIEnv*, jclass, jint mode) {
    g_capture = (int)mode;
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeSetLook(JNIEnv*, jclass, jint mode) {
    g_look_mode = (mode == 1 || mode == 2) ? (int)mode : 0;
}

extern "C" JNIEXPORT void JNICALL
Java_com_anlandnext_questvr_QuestVrActivity_nativeResizeDesktop(JNIEnv*, jclass, jint w, jint h) {
    g_resize_h = (int)h;
    g_resize_w = (int)w;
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
