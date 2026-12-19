// questxr: a small OpenXR runtime that turns questvr (the Quest app) into the
// headset of a game running in the container.
//
// The game (here: VRChat via Proton's vrclient + xrizer) renders with Vulkan.
// questxr hands it ordinary Vulkan swapchain images; at xrEndFrame it copies
// the projection layer back to host memory and streams it, together with the
// poses it was rendered at, to questvr over TCP (questxr_proto.h). questvr
// submits it as its own projection layer, so the Quest compositor reprojects
// head motion even when the game runs at a few frames per second. Head pose,
// controller poses and buttons come back the same way every questvr frame.
//
// Built for the game's architecture (x86_64, runs under FEX). Only
// XR_KHR_vulkan_enable is offered: that is what xrizer uses with Proton.
//
// Environment:
//   QUESTXR_HOST   questvr address (default 172.28.0.1, the container bridge)
//   QUESTXR_PORT   default 47960
//   QUESTXR_SCALE  per-eye render size factor on top of questvr's (default 0.6)
//   QUESTXR_LOG    log file (default /tmp/questxr.log), "-" = stderr only
//   QUESTXR_SHM    0 = always send pixels over TCP (default: offer a shared-memory ring)
//   QUESTXR_DMABUF 0 = never hand questvr GPU buffers (default: when the game's
//                  device can export memory, the projection never touches the CPU)
//   QUESTXR_DMABUF_EXT 1 = ask the game to enable VK_KHR_external_memory_fd
//                  (off by default: an extension the game cannot enable may
//                  stop its VR start; Proton usually enables it anyway)
//   QUESTXR_SHM_DIR  dir shared with questvr (default $ANLAND_RUNTIME_DIR, else /run/anland)

#define XR_USE_GRAPHICS_API_VULKAN
#define XR_USE_TIMESPEC
#include <vulkan/vulkan.h>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>
#include <openxr/openxr_loader_negotiation.h>
#include <openxr/openxr_reflection.h>

#include "questxr_proto.h"

#include <arpa/inet.h>
#include <dlfcn.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/un.h>
#include <poll.h>
#include <fcntl.h>
#include <cstddef>
#include <functional>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#define EXPORT extern "C" __attribute__((visibility("default")))

namespace {

// ---------------------------------------------------------------- logging

std::mutex g_log_mu;
FILE* g_log = nullptr;

void logf(const char* fmt, ...) {
    std::lock_guard<std::mutex> lk(g_log_mu);
    if (!g_log) {
        const char* p = getenv("QUESTXR_LOG");
        if (!p) p = "/tmp/questxr.log";
        if (strcmp(p, "-") != 0) g_log = fopen(p, "a");
        if (!g_log) g_log = stderr;
    }
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm tm;
    localtime_r(&ts.tv_sec, &tm);
    fprintf(g_log, "%02d:%02d:%02d.%03ld [%d] ", tm.tm_hour, tm.tm_min, tm.tm_sec,
            ts.tv_nsec / 1000000, (int)getpid());
    va_list ap;
    va_start(ap, fmt);
    vfprintf(g_log, fmt, ap);
    va_end(ap);
    fputc('\n', g_log);
    fflush(g_log);
}
#define LOG(...) logf(__VA_ARGS__)

int64_t now_ns() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

// ---------------------------------------------------------------- math

struct Pose {
    float qx = 0, qy = 0, qz = 0, qw = 1;
    float px = 0, py = 0, pz = 0;
};

Pose from_xr(const XrPosef& p) {
    return {p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w,
            p.position.x,    p.position.y,    p.position.z};
}
XrPosef to_xr(const Pose& p) {
    XrPosef o;
    o.orientation = {p.qx, p.qy, p.qz, p.qw};
    o.position = {p.px, p.py, p.pz};
    return o;
}
Pose from_wire(const qxr_pose& p) { return {p.qx, p.qy, p.qz, p.qw, p.px, p.py, p.pz}; }
qxr_pose to_wire(const Pose& p) { return {p.qx, p.qy, p.qz, p.qw, p.px, p.py, p.pz, 1u}; }

void qmul(const Pose& a, const Pose& b, float& x, float& y, float& z, float& w) {
    w = a.qw * b.qw - a.qx * b.qx - a.qy * b.qy - a.qz * b.qz;
    x = a.qw * b.qx + a.qx * b.qw + a.qy * b.qz - a.qz * b.qy;
    y = a.qw * b.qy - a.qx * b.qz + a.qy * b.qw + a.qz * b.qx;
    z = a.qw * b.qz + a.qx * b.qy - a.qy * b.qx + a.qz * b.qw;
}
void rotate(const Pose& q, float vx, float vy, float vz, float& ox, float& oy, float& oz) {
    // v' = v + 2w(u x v) + 2 u x (u x v)
    const float ux = q.qx, uy = q.qy, uz = q.qz, w = q.qw;
    const float cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
    const float dx = uy * cz - uz * cy, dy = uz * cx - ux * cz, dz = ux * cy - uy * cx;
    ox = vx + 2 * (w * cx + dx);
    oy = vy + 2 * (w * cy + dy);
    oz = vz + 2 * (w * cz + dz);
}
// a then b: the pose b expressed in a's frame, mapped out to a's parent.
Pose compose(const Pose& a, const Pose& b) {
    Pose r;
    qmul(a, b, r.qx, r.qy, r.qz, r.qw);
    float x, y, z;
    rotate(a, b.px, b.py, b.pz, x, y, z);
    r.px = a.px + x;
    r.py = a.py + y;
    r.pz = a.pz + z;
    return r;
}
Pose inverse(const Pose& a) {
    Pose r;
    r.qx = -a.qx;
    r.qy = -a.qy;
    r.qz = -a.qz;
    r.qw = a.qw;
    float x, y, z;
    rotate(r, -a.px, -a.py, -a.pz, x, y, z);
    r.px = x;
    r.py = y;
    r.pz = z;
    return r;
}
// Gravity-aligned yaw-only version of a pose (LOCAL space origin).
Pose yaw_only(const Pose& p) {
    // forward = rotate(-Z); yaw = atan2(-fx, -fz)
    float fx, fy, fz;
    rotate(p, 0, 0, -1, fx, fy, fz);
    const float yaw = atan2f(-fx, -fz);
    Pose r;
    r.qy = sinf(yaw / 2);
    r.qw = cosf(yaw / 2);
    r.px = p.px;
    r.py = p.py;
    r.pz = p.pz;
    return r;
}

// ---------------------------------------------------------------- link to questvr

struct Link {
    std::mutex mu;
    std::condition_variable cv;
    int fd = -1;
    bool have_config = false;
    qxr_config config{};
    bool have_state = false;
    qxr_state state{};
    std::thread reader, sender;
    std::atomic<bool> stop{false};
    uint32_t seq = 0;
    std::atomic<uint32_t> gen{0}; // bumped per connection: quads resend their pixels

    // Shared-memory ring for projection pixels (lives as long as the instance,
    // offered again on every connection).
    enum { SHM_NONE = 0, SHM_OFFERED = 1, SHM_ACTIVE = 2, SHM_OFF = 3 };
    std::atomic<int> shm_state{SHM_NONE};
    std::mutex shm_mu;            // guards shm_free
    uint32_t shm_free = 0;        // bit k: slot k free (questvr is done with it)
    int shm_fd = -1;
    uint8_t* shm = nullptr;
    uint64_t shm_slot_bytes = 0;
    uint32_t shm_slots = 0;
    std::atomic<uint32_t> shm_sent{0}, shm_full{0};

    // GPU ring (dma-bufs), owned by the session; here only what the reader
    // thread updates. Guarded by shm_mu.
    uint32_t dma_id = 0;      // ring offered on this connection
    bool dma_ok = false;      // questvr imported it
    uint32_t dma_free = 0;    // bit k: questvr is done with slot k
    uint32_t dma_inflight = 0; // bit k: a recorded frame not yet sent uses slot k
    uint32_t dma_n = 0;       // slots in the offered ring
    std::atomic<uint32_t> dma_sent{0}, dma_full{0};

    // Frames to send: each job waits for its GPU readback, then writes.
    std::mutex fmu;
    std::condition_variable fcv;
    std::deque<std::function<void()>> jobs;
    std::mutex wmu; // serialises writes on fd

    bool write_all(const void* p, size_t n) {
        const uint8_t* b = (const uint8_t*)p;
        while (n) {
            ssize_t w = ::send(fd, b, n, MSG_NOSIGNAL);
            if (w <= 0) {
                if (w < 0 && errno == EINTR) continue;
                return false;
            }
            b += w;
            n -= (size_t)w;
        }
        return true;
    }
    bool read_all(int s, void* p, size_t n) {
        uint8_t* b = (uint8_t*)p;
        while (n) {
            ssize_t r = ::recv(s, b, n, 0);
            if (r <= 0) {
                if (r < 0 && errno == EINTR) continue;
                return false;
            }
            b += r;
            n -= (size_t)r;
        }
        return true;
    }

    // Writes all of iov (modified in place). Caller holds wmu.
    bool write_iov(iovec* iov, int n) {
        while (n > 0) {
            ssize_t w = ::writev(fd, iov, n > 64 ? 64 : n);
            if (w <= 0) {
                if (w < 0 && errno == EINTR) continue;
                return false;
            }
            size_t left = (size_t)w;
            while (n > 0 && left >= iov->iov_len) {
                left -= iov->iov_len;
                iov++;
                n--;
            }
            if (n > 0) {
                iov->iov_base = (uint8_t*)iov->iov_base + left;
                iov->iov_len -= left;
            }
        }
        return true;
    }

    bool send_msg(uint32_t type, const void* payload, uint32_t size) {
        std::lock_guard<std::mutex> lk(wmu);
        if (fd < 0) return false;
        qxr_hdr h{QXR_MAGIC, type, size, seq++};
        return write_all(&h, sizeof h) && (size == 0 || write_all(payload, size));
    }

    bool connect_once() {
        const char* host = getenv("QUESTXR_HOST");
        if (!host) host = "172.28.0.1";
        const char* port = getenv("QUESTXR_PORT");
        int s = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (s < 0) return false;
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(port ? (uint16_t)atoi(port) : (uint16_t)QXR_PORT);
        if (inet_pton(AF_INET, host, &a.sin_addr) != 1 || ::connect(s, (sockaddr*)&a, sizeof a) != 0) {
            ::close(s);
            return false;
        }
        int one = 1;
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        int big = 8 << 20;
        setsockopt(s, SOL_SOCKET, SO_SNDBUF, &big, sizeof big);
        {
            std::lock_guard<std::mutex> lk(wmu);
            fd = s;
        }
        gen++;
        if (shm_state != SHM_OFF) shm_state = SHM_NONE; // offer the ring on this connection
        {
            std::lock_guard<std::mutex> l2(shm_mu);
            dma_id = 0; // the session offers its GPU ring again
            dma_ok = false;
        }
        qxr_hello hello{};
        hello.version = QXR_VERSION;
        hello.pid = (uint32_t)getpid();
        snprintf(hello.app, sizeof hello.app, "%s", program_invocation_short_name);
        send_msg(QXR_HELLO, &hello, sizeof hello);
        LOG("connected to questvr at %s", host);
        return true;
    }

    void read_loop() {
        for (;;) {
            int s;
            {
                std::lock_guard<std::mutex> lk(wmu);
                s = fd;
            }
            qxr_hdr h;
            if (!read_all(s, &h, sizeof h) || h.magic != QXR_MAGIC || h.size > (1u << 20)) break;
            std::vector<uint8_t> buf(h.size);
            if (h.size && !read_all(s, buf.data(), h.size)) break;
            std::lock_guard<std::mutex> lk(mu);
            if (h.type == QXR_CONFIG && h.size >= sizeof(qxr_config)) {
                memcpy(&config, buf.data(), sizeof config);
                have_config = true;
                LOG("questvr config: eye %ux%u @ %.1f Hz", config.eye_w, config.eye_h,
                    config.refresh_hz);
                cv.notify_all();
            } else if (h.type == QXR_STATE && h.size >= sizeof(qxr_state)) {
                memcpy(&state, buf.data(), sizeof state);
                have_state = true;
                cv.notify_all();
            } else if (h.type == QXR_SHM_ACCEPT && h.size >= sizeof(qxr_shm_accept)) {
                qxr_shm_accept a;
                memcpy(&a, buf.data(), sizeof a);
                if (a.ok == 1) {
                    std::lock_guard<std::mutex> l2(shm_mu);
                    shm_free = shm_slots >= 32 ? 0xffffffffu : ((1u << shm_slots) - 1);
                    shm_state = SHM_ACTIVE;
                    LOG("shared memory: questvr mapped the ring, pixels go through it");
                } else {
                    shm_state = SHM_OFF;
                    LOG("shared memory: questvr could not take the ring, pixels stay on TCP");
                }
            } else if (h.type == QXR_SLOT_FREE && h.size >= sizeof(qxr_slot_free)) {
                qxr_slot_free f;
                memcpy(&f, buf.data(), sizeof f);
                std::lock_guard<std::mutex> l2(shm_mu);
                if (f.slot & QXR_SLOT_DMA) {
                    if ((f.slot >> 16) == dma_id && (f.slot & 0xff) < dma_n) dma_free |= 1u << (f.slot & 0xff);
                } else if (f.slot < shm_slots) {
                    shm_free |= 1u << f.slot;
                }
            } else if (h.type == QXR_DMA_ACCEPT && h.size >= sizeof(qxr_shm_accept)) {
                qxr_shm_accept a;
                memcpy(&a, buf.data(), sizeof a);
                std::lock_guard<std::mutex> l2(shm_mu);
                if (a.reserved == dma_id) {
                    dma_ok = a.ok == 1;
                    // Slots of frames still queued from before stay taken.
                    dma_free = ((1u << dma_n) - 1) & ~dma_inflight;
                    LOG("GPU buffers: questvr %s ring %u", dma_ok ? "imported" : "could not import", a.reserved);
                }
            }
        }
        LOG("questvr connection closed");
        std::lock_guard<std::mutex> lk(wmu);
        if (fd >= 0) ::close(fd);
        fd = -1;
    }

    void send_loop() {
        for (;;) {
            std::function<void()> job;
            {
                std::unique_lock<std::mutex> lk(fmu);
                fcv.wait(lk, [&] { return !jobs.empty() || stop.load(); });
                if (jobs.empty()) return; // stop with nothing left
                job = std::move(jobs.front());
                jobs.pop_front();
            }
            job();
        }
    }

    void post(std::function<void()> job) {
        {
            std::lock_guard<std::mutex> lk(fmu);
            jobs.push_back(std::move(job));
        }
        fcv.notify_one();
    }

    // Connects (once per instance) and waits for questvr's config.
    bool ensure(int wait_ms) {
        {
            std::lock_guard<std::mutex> lk(wmu);
            if (fd >= 0) goto wait;
        }
        if (reader.joinable()) reader.join();
        if (!connect_once()) return false;
        reader = std::thread([this] { read_loop(); });
        if (!sender.joinable()) sender = std::thread([this] { send_loop(); });
    wait:
        std::unique_lock<std::mutex> lk(mu);
        return cv.wait_for(lk, std::chrono::milliseconds(wait_ms), [&] { return have_config; });
    }

    bool connected() {
        std::lock_guard<std::mutex> lk(wmu);
        return fd >= 0;
    }

    void shutdown() {
        stop = true;
        fcv.notify_all();
        {
            std::lock_guard<std::mutex> lk(wmu);
            if (fd >= 0) ::shutdown(fd, SHUT_RDWR);
        }
        if (reader.joinable()) reader.join();
        if (sender.joinable()) sender.join();
        std::lock_guard<std::mutex> lk(wmu);
        if (fd >= 0) ::close(fd);
        fd = -1;
    }

    qxr_state latest() {
        std::lock_guard<std::mutex> lk(mu);
        return state;
    }
};

// ---------------------------------------------------------------- Vulkan

struct Vk {
    PFN_vkGetInstanceProcAddr gipa = nullptr;
#define VKF(n) PFN_##n n = nullptr;
    VKF(vkEnumeratePhysicalDevices)
    VKF(vkGetPhysicalDeviceProperties)
    VKF(vkGetPhysicalDeviceMemoryProperties)
    VKF(vkGetDeviceQueue)
    VKF(vkCreateImage)
    VKF(vkDestroyImage)
    VKF(vkGetImageMemoryRequirements)
    VKF(vkAllocateMemory)
    VKF(vkFreeMemory)
    VKF(vkBindImageMemory)
    VKF(vkCreateBuffer)
    VKF(vkDestroyBuffer)
    VKF(vkGetBufferMemoryRequirements)
    VKF(vkBindBufferMemory)
    VKF(vkMapMemory)
    VKF(vkUnmapMemory)
    VKF(vkInvalidateMappedMemoryRanges)
    VKF(vkCreateCommandPool)
    VKF(vkDestroyCommandPool)
    VKF(vkAllocateCommandBuffers)
    VKF(vkBeginCommandBuffer)
    VKF(vkEndCommandBuffer)
    VKF(vkResetCommandBuffer)
    VKF(vkCmdPipelineBarrier)
    VKF(vkCmdCopyImageToBuffer)
    VKF(vkQueueSubmit)
    VKF(vkCreateFence)
    VKF(vkDestroyFence)
    VKF(vkWaitForFences)
    VKF(vkResetFences)
    VKF(vkDeviceWaitIdle)
    VKF(vkGetDeviceProcAddr)
#undef VKF
};

PFN_vkGetInstanceProcAddr vk_loader() {
    static PFN_vkGetInstanceProcAddr p = [] {
        void* h = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
        if (!h) h = dlopen("libvulkan.so", RTLD_NOW | RTLD_LOCAL);
        if (!h) {
            LOG("no libvulkan: %s", dlerror());
            return (PFN_vkGetInstanceProcAddr) nullptr;
        }
        return (PFN_vkGetInstanceProcAddr)dlsym(h, "vkGetInstanceProcAddr");
    }();
    return p;
}

bool vk_load(Vk& v, VkInstance inst, VkDevice dev) {
    v.gipa = vk_loader();
    if (!v.gipa) return false;
#define I(n) v.n = (PFN_##n)v.gipa(inst, #n);
    I(vkEnumeratePhysicalDevices)
    I(vkGetPhysicalDeviceProperties)
    I(vkGetPhysicalDeviceMemoryProperties)
#undef I
    if (!dev) return v.vkEnumeratePhysicalDevices != nullptr;
    // Loader trampolines (instance-level lookup), not vkGetDeviceProcAddr:
    // command buffers and queues we create must get the loader's dispatch
    // pointer, or any implicit layer in the game's chain breaks on them.
#define D(n)                                    \
    v.n = (PFN_##n)v.gipa(inst, #n);            \
    if (!v.n) {                                 \
        LOG("vulkan: missing %s", #n);          \
        return false;                           \
    }
    v.vkGetDeviceProcAddr = (PFN_vkGetDeviceProcAddr)v.gipa(inst, "vkGetDeviceProcAddr");
    D(vkGetDeviceQueue)
    D(vkCreateImage)
    D(vkDestroyImage)
    D(vkGetImageMemoryRequirements)
    D(vkAllocateMemory)
    D(vkFreeMemory)
    D(vkBindImageMemory)
    D(vkCreateBuffer)
    D(vkDestroyBuffer)
    D(vkGetBufferMemoryRequirements)
    D(vkBindBufferMemory)
    D(vkMapMemory)
    D(vkUnmapMemory)
    D(vkInvalidateMappedMemoryRanges)
    D(vkCreateCommandPool)
    D(vkDestroyCommandPool)
    D(vkAllocateCommandBuffers)
    D(vkBeginCommandBuffer)
    D(vkEndCommandBuffer)
    D(vkResetCommandBuffer)
    D(vkCmdPipelineBarrier)
    D(vkCmdCopyImageToBuffer)
    D(vkQueueSubmit)
    D(vkCreateFence)
    D(vkDestroyFence)
    D(vkWaitForFences)
    D(vkResetFences)
    D(vkDeviceWaitIdle)
#undef D
    return true;
}

VkPhysicalDevice pick_physical_device(VkInstance inst) {
    Vk v;
    if (!vk_load(v, inst, VK_NULL_HANDLE)) return VK_NULL_HANDLE;
    uint32_t n = 0;
    v.vkEnumeratePhysicalDevices(inst, &n, nullptr);
    std::vector<VkPhysicalDevice> pds(n);
    v.vkEnumeratePhysicalDevices(inst, &n, pds.data());
    VkPhysicalDevice best = VK_NULL_HANDLE;
    int best_score = -1;
    for (auto pd : pds) {
        VkPhysicalDeviceProperties p;
        v.vkGetPhysicalDeviceProperties(pd, &p);
        int score = p.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU     ? 4
                    : p.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 3
                    : p.deviceType == VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU    ? 2
                    : p.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU            ? 0
                                                                              : 1;
        LOG("vulkan device: %s (type %d)", p.deviceName, (int)p.deviceType);
        if (score > best_score) {
            best_score = score;
            best = pd;
        }
    }
    return best;
}

bool is_depth(VkFormat f) {
    switch (f) {
    case VK_FORMAT_D16_UNORM:
    case VK_FORMAT_X8_D24_UNORM_PACK32:
    case VK_FORMAT_D32_SFLOAT:
    case VK_FORMAT_D16_UNORM_S8_UINT:
    case VK_FORMAT_D24_UNORM_S8_UINT:
    case VK_FORMAT_D32_SFLOAT_S8_UINT:
        return true;
    default:
        return false;
    }
}
bool has_stencil(VkFormat f) {
    return f == VK_FORMAT_D16_UNORM_S8_UINT || f == VK_FORMAT_D24_UNORM_S8_UINT ||
           f == VK_FORMAT_D32_SFLOAT_S8_UINT;
}

// ---------------------------------------------------------------- objects

constexpr XrSystemId kSystem = 1;
const char* kTouchProfile = "/interaction_profiles/oculus/touch_controller";
const char* kSimpleProfile = "/interaction_profiles/khr/simple_controller";

struct Instance;
struct Session;

struct ActionSet;
struct Action {
    ActionSet* set = nullptr;
    XrActionType type{};
    std::string name;
    std::vector<XrPath> subactions;
    std::vector<XrPath> bindings; // for the profile in use
};
struct ActionSet {
    Instance* inst = nullptr;
    std::string name;
    uint32_t priority = 0;
    std::vector<Action*> actions;
    bool attached = false;
};

struct Space {
    Session* session = nullptr;
    enum Kind { REF, ACTION } kind = REF;
    XrReferenceSpaceType ref{};
    Action* action = nullptr;
    XrPath subaction = XR_NULL_PATH;
    Pose offset; // poseInReferenceSpace / poseInActionSpace
};

struct Swapchain {
    Session* session = nullptr;
    XrSwapchainCreateInfo info{};
    VkFormat format{};
    std::vector<VkImage> images;
    std::vector<VkDeviceMemory> memory;
    std::deque<uint32_t> acquired;
    uint32_t next = 0;
    int last_released = -1;
    // quad layers: what questvr already has
    uint32_t id = 0;
    uint64_t releases = 0, sent_releases = 0;
    uint32_t sent_gen = 0;
    int64_t sent_at = 0;
};

struct Session {
    Instance* inst = nullptr;
    // Vulkan objects of the app
    VkInstance vk_instance = VK_NULL_HANDLE;
    VkPhysicalDevice vk_pd = VK_NULL_HANDLE;
    VkDevice vk_device = VK_NULL_HANDLE;
    uint32_t queue_family = 0, queue_index = 0;
    VkQueue queue = VK_NULL_HANDLE;
    Vk vk;
    VkPhysicalDeviceMemoryProperties memprops{};
    // readback
    VkCommandPool pool = VK_NULL_HANDLE;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    VkFence fence = VK_NULL_HANDLE;
    VkBuffer buf = VK_NULL_HANDLE;
    VkDeviceMemory buf_mem = VK_NULL_HANDLE;
    VkDeviceSize buf_size = 0;
    void* buf_map = nullptr;
    bool buf_coherent = false;

    XrSessionState state = XR_SESSION_STATE_UNKNOWN;
    bool running = false;
    bool exit_requested = false;
    bool frame_begun = false;
    int64_t last_wait = 0;
    uint32_t frames = 0, sent = 0;
    uint32_t next_quad_id = 1;
    bool last_sent_empty = false;
    int64_t last_sent_at = 0;
    // Pipelined readback: EndFrame records a copy into a free slot and
    // returns; the link's sender thread waits for the GPU and writes it out
    // straight from the mapped buffer.
    struct Seg {
        bool in_buf; // false: from meta
        size_t off, len;
        bool swap_rb;
        bool proj = false; // projection pixels: may go through the shared ring instead
    };
    struct Slot {
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        VkFence fence = VK_NULL_HANDLE;
        VkBuffer buf = VK_NULL_HANDLE;
        VkDeviceMemory mem = VK_NULL_HANDLE;
        VkDeviceSize size = 0;
        void* map = nullptr;
        bool coherent = false;
        std::vector<uint8_t> meta;
        std::vector<Seg> segs;
        bool busy = false;
        bool retired = false; // GPU never finished: never reuse (guarded by slot_mu)
        uint32_t dma_v = 0;   // GPU-ring slot this frame's projection went to (shm_slot value)
        uint32_t rec_gen = 0; // link connection the frame was recorded for
    };
    static constexpr int kSlots = 2;
    // GPU ring: the projection copied straight into buffers questvr imports.
    struct DmaBuf {
        VkBuffer buf = VK_NULL_HANDLE;
        VkDeviceMemory mem = VK_NULL_HANDLE;
        int fd = -1;
    };
    struct DmaRing {
        uint32_t id = 0, w = 0, h = 0, pitch = 0;
        std::vector<DmaBuf> b;
    };
    std::vector<DmaRing> dma_rings; // back() = current; older ones kept until the session ends
    int dma_state = 0;              // 0 untried, 1 usable, 2 unavailable
    uint32_t dma_offered_gen = 0;   // link connection the current ring was offered on
    PFN_vkGetMemoryFdKHR get_memory_fd = nullptr;
    VkCommandPool slot_pool = VK_NULL_HANDLE;
    Slot slots[kSlots];
    std::mutex slot_mu;
    std::condition_variable slot_cv;
    // stats (ns), reset every report
    std::atomic<int64_t> st_wait{0}, st_send{0};
    std::atomic<uint32_t> st_sent{0}, st_drop_busy{0};
    int64_t st_record = 0, st_since = 0;
    uint32_t st_frames = 0;
    bool actions_attached = false;
    Pose local_origin;
    bool local_set = false;
    std::set<Space*> spaces;
    std::set<Swapchain*> swapchains;
};

struct Instance {
    Link link;
    std::mutex mu;
    std::deque<XrEventDataBuffer> events;
    std::map<std::string, XrPath> path_ids;
    std::vector<std::string> paths{""};
    std::set<Session*> sessions;
    std::set<ActionSet*> action_sets;
    std::set<Action*> actions;
    // suggested bindings: profile -> action -> paths
    std::map<XrPath, std::map<Action*, std::vector<XrPath>>> suggested;
    XrPath profile_in_use = XR_NULL_PATH;
    std::string app;
    bool system_ok = false;

    // synced input snapshot (xrSyncActions)
    qxr_state synced{};
    int64_t synced_time = 0;
    struct Prev {
        float v[2] = {0, 0};
        int64_t t = 0;
    };
    std::map<std::pair<Action*, XrPath>, Prev> prev;
    std::map<std::pair<Action*, XrPath>, Prev> cur;

    XrPath path(const std::string& s) {
        auto it = path_ids.find(s);
        if (it != path_ids.end()) return it->second;
        XrPath id = (XrPath)paths.size();
        paths.push_back(s);
        path_ids[s] = id;
        return id;
    }
    const std::string& str(XrPath p) {
        static const std::string empty;
        return p < paths.size() ? paths[p] : empty;
    }

    void push_event(const void* ev, size_t size) {
        XrEventDataBuffer b{};
        memcpy(&b, ev, std::min(size, sizeof b));
        events.push_back(b);
    }
    void set_state(Session* s, XrSessionState st) {
        s->state = st;
        XrEventDataSessionStateChanged e{XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED};
        e.session = (XrSession)(uintptr_t)s;
        e.state = st;
        e.time = now_ns();
        push_event(&e, sizeof e);
        LOG("session %p -> state %d", (void*)s, (int)st);
    }
};

std::mutex g_mu; // guards g_instances
std::set<Instance*> g_instances;

template <class T>
T* H(uint64_t h) {
    return reinterpret_cast<T*>((uintptr_t)h);
}
template <class T>
uint64_t toH(T* p) {
    return (uint64_t)(uintptr_t)p;
}

Instance* inst_of(XrInstance i) {
    std::lock_guard<std::mutex> lk(g_mu);
    Instance* p = H<Instance>((uint64_t)i);
    return g_instances.count(p) ? p : nullptr;
}

// Two-call idiom helper.
template <class T>
XrResult fill(uint32_t cap, uint32_t* count, T* out, const std::vector<T>& v) {
    if (!count) return XR_ERROR_VALIDATION_FAILURE;
    *count = (uint32_t)v.size();
    if (cap == 0) return XR_SUCCESS;
    if (cap < v.size()) return XR_ERROR_SIZE_INSUFFICIENT;
    for (size_t i = 0; i < v.size(); i++) out[i] = v[i];
    return XR_SUCCESS;
}
XrResult fill_str(uint32_t cap, uint32_t* count, char* out, const std::string& s) {
    if (!count) return XR_ERROR_VALIDATION_FAILURE;
    *count = (uint32_t)s.size() + 1;
    if (cap == 0) return XR_SUCCESS;
    if (cap < s.size() + 1) return XR_ERROR_SIZE_INSUFFICIENT;
    memcpy(out, s.c_str(), s.size() + 1);
    return XR_SUCCESS;
}

// ---------------------------------------------------------------- tracking helpers

// World (questvr reference space) pose of a space; false = not tracked.
bool space_world(Instance* in, Space* sp, const qxr_state& st, Pose* out) {
    Session* s = sp->session;
    Pose base;
    if (sp->kind == Space::REF) {
        switch (sp->ref) {
        case XR_REFERENCE_SPACE_TYPE_VIEW:
            if (!st.head.valid) return false;
            base = from_wire(st.head);
            break;
        case XR_REFERENCE_SPACE_TYPE_LOCAL:
        case XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR_EXT:
            if (!s->local_set) {
                if (!st.head.valid) return false;
                s->local_origin = yaw_only(from_wire(st.head));
                s->local_set = true;
            }
            base = s->local_origin;
            if (sp->ref == XR_REFERENCE_SPACE_TYPE_LOCAL_FLOOR_EXT) base.py = 0;
            break;
        default: // STAGE: questvr's space itself
            break;
        }
    } else {
        // action space: grip or aim of the hand(s) the action is bound to
        const std::string& sub = in->str(sp->subaction);
        bool found = false;
        for (XrPath b : sp->action->bindings) {
            const std::string& bp = in->str(b);
            if (!sub.empty() && bp.compare(0, sub.size(), sub) != 0) continue;
            const int hand = bp.compare(0, 16, "/user/hand/right") == 0 ? 1 : 0;
            const qxr_hand& h = st.hands[hand];
            if (!h.active) continue;
            const bool aim = bp.find("/input/aim") != std::string::npos;
            const qxr_pose& p = aim ? h.aim : h.grip;
            if (!p.valid) continue;
            base = from_wire(p);
            found = true;
            break;
        }
        if (!found) return false;
    }
    *out = compose(base, sp->offset);
    return true;
}

// Value of one input source for the current synced state. kind: 0 bool/float, 1 vec2
bool source_value(Instance* in, XrPath binding, const qxr_state& st, float* v, float* v2,
                  bool* is_vec) {
    const std::string& p = in->str(binding);
    int hand;
    std::string rest;
    if (p.compare(0, 16, "/user/hand/left/") == 0) {
        hand = 0;
        rest = p.substr(15);
    } else if (p.compare(0, 17, "/user/hand/right/") == 0) {
        hand = 1;
        rest = p.substr(16);
    } else {
        return false;
    }
    const qxr_hand& h = st.hands[hand];
    if (!h.active) return false;
    auto btn = [&](uint32_t bit) { return (h.buttons & bit) ? 1.0f : 0.0f; };
    *is_vec = false;
    *v2 = 0;
    // strip a trailing component we treat the same as the parent
    if (rest == "/input/trigger/value" || rest == "/input/trigger" || rest == "/input/select/value") {
        *v = h.trigger;
    } else if (rest == "/input/trigger/click" || rest == "/input/select/click") {
        *v = h.trigger > 0.5f ? 1.0f : 0.0f;
    } else if (rest == "/input/trigger/touch") {
        *v = btn(QXR_TOUCH_TRIGGER);
    } else if (rest == "/input/squeeze/value" || rest == "/input/squeeze") {
        *v = h.squeeze;
    } else if (rest == "/input/squeeze/click") {
        *v = h.squeeze > 0.5f ? 1.0f : 0.0f;
    } else if (rest == "/input/thumbstick") {
        *v = h.stick_x;
        *v2 = h.stick_y;
        *is_vec = true;
    } else if (rest == "/input/thumbstick/x") {
        *v = h.stick_x;
    } else if (rest == "/input/thumbstick/y") {
        *v = h.stick_y;
    } else if (rest == "/input/thumbstick/click") {
        *v = btn(QXR_BTN_STICK);
    } else if (rest == "/input/thumbstick/touch") {
        *v = btn(QXR_TOUCH_STICK);
    } else if (rest == "/input/thumbrest/touch") {
        *v = btn(QXR_TOUCH_THUMBREST);
    } else if (rest == "/input/a/click" || rest == "/input/x/click") {
        *v = btn(QXR_BTN_A);
    } else if (rest == "/input/b/click" || rest == "/input/y/click") {
        *v = btn(QXR_BTN_B);
    } else if (rest == "/input/a/touch" || rest == "/input/x/touch") {
        *v = btn(QXR_TOUCH_A);
    } else if (rest == "/input/b/touch" || rest == "/input/y/touch") {
        *v = btn(QXR_TOUCH_B);
    } else if (rest == "/input/menu/click") {
        *v = btn(QXR_BTN_MENU);
    } else if (rest == "/input/system/click") {
        *v = btn(QXR_BTN_SYSTEM);
    } else if (rest.compare(0, 11, "/input/grip") == 0 || rest.compare(0, 10, "/input/aim") == 0) {
        *v = 1.0f; // pose sources: "active"
    } else {
        return false;
    }
    return true;
}

bool sub_matches(Instance* in, XrPath binding, XrPath sub) {
    if (sub == XR_NULL_PATH) return true;
    const std::string& s = in->str(sub);
    const std::string& b = in->str(binding);
    return b.compare(0, s.size(), s) == 0 && (b.size() == s.size() || b[s.size()] == '/');
}

void choose_profile(Instance* in) {
    XrPath touch = in->path(kTouchProfile), simple = in->path(kSimpleProfile);
    XrPath use = in->suggested.count(touch) ? touch : in->suggested.count(simple) ? simple : XR_NULL_PATH;
    in->profile_in_use = use;
    for (Action* a : in->actions) a->bindings.clear();
    if (use == XR_NULL_PATH) {
        LOG("no oculus/touch or khr/simple bindings suggested: inputs stay inactive");
        return;
    }
    for (auto& kv : in->suggested[use]) kv.first->bindings = kv.second;
    LOG("interaction profile in use: %s", in->str(use).c_str());
}

// ---------------------------------------------------------------- readback

uint32_t find_mem(const VkPhysicalDeviceMemoryProperties& mp, uint32_t bits, VkMemoryPropertyFlags want) {
    for (uint32_t i = 0; i < mp.memoryTypeCount; i++)
        if ((bits & (1u << i)) && (mp.memoryTypes[i].propertyFlags & want) == want) return i;
    return UINT32_MAX;
}

bool ensure_readback(Session* s, VkDeviceSize size) {
    Vk& v = s->vk;
    if (!s->pool) {
        VkCommandPoolCreateInfo pci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        pci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        pci.queueFamilyIndex = s->queue_family;
        if (v.vkCreateCommandPool(s->vk_device, &pci, nullptr, &s->pool) != VK_SUCCESS) return false;
        VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        ai.commandPool = s->pool;
        ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        ai.commandBufferCount = 1;
        if (v.vkAllocateCommandBuffers(s->vk_device, &ai, &s->cmd) != VK_SUCCESS) return false;
        // Dispatchable handle from a loader trampoline: the loader expects the
        // dispatch pointer copied in from the device (vkAllocateCommandBuffers
        // through the loader already does this).
        VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        if (v.vkCreateFence(s->vk_device, &fci, nullptr, &s->fence) != VK_SUCCESS) return false;
    }
    if (s->buf_size >= size) return true;
    if (s->buf) {
        v.vkUnmapMemory(s->vk_device, s->buf_mem);
        v.vkDestroyBuffer(s->vk_device, s->buf, nullptr);
        v.vkFreeMemory(s->vk_device, s->buf_mem, nullptr);
        s->buf = VK_NULL_HANDLE;
        s->buf_size = 0;
    }
    VkBufferCreateInfo bci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    bci.size = size;
    bci.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    if (v.vkCreateBuffer(s->vk_device, &bci, nullptr, &s->buf) != VK_SUCCESS) return false;
    VkMemoryRequirements mr;
    v.vkGetBufferMemoryRequirements(s->vk_device, s->buf, &mr);
    uint32_t t = find_mem(s->memprops, mr.memoryTypeBits,
                          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
    if (t == UINT32_MAX)
        t = find_mem(s->memprops, mr.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT);
    if (t == UINT32_MAX) return false;
    s->buf_coherent = s->memprops.memoryTypes[t].propertyFlags & VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    mai.allocationSize = mr.size;
    mai.memoryTypeIndex = t;
    if (v.vkAllocateMemory(s->vk_device, &mai, nullptr, &s->buf_mem) != VK_SUCCESS) return false;
    v.vkBindBufferMemory(s->vk_device, s->buf, s->buf_mem, 0);
    if (v.vkMapMemory(s->vk_device, s->buf_mem, 0, VK_WHOLE_SIZE, 0, &s->buf_map) != VK_SUCCESS)
        return false;
    s->buf_size = size;
    LOG("readback buffer %llu bytes (memory type %u, coherent %d)", (unsigned long long)size, t,
        (int)s->buf_coherent);
    return true;
}

void destroy_readback(Session* s) {
    Vk& v = s->vk;
    if (!s->vk_device) return;
    if (s->buf) {
        v.vkUnmapMemory(s->vk_device, s->buf_mem);
        v.vkDestroyBuffer(s->vk_device, s->buf, nullptr);
        v.vkFreeMemory(s->vk_device, s->buf_mem, nullptr);
    }
    if (s->fence) v.vkDestroyFence(s->vk_device, s->fence, nullptr);
    if (s->pool) v.vkDestroyCommandPool(s->vk_device, s->pool, nullptr);
    s->buf = VK_NULL_HANDLE;
    s->fence = VK_NULL_HANDLE;
    s->pool = VK_NULL_HANDLE;
    s->cmd = VK_NULL_HANDLE;
    s->buf_size = 0;
}

void barrier(Vk& v, VkCommandBuffer cb, VkImage img, uint32_t layer, VkImageLayout from,
             VkImageLayout to, VkAccessFlags src, VkAccessFlags dst) {
    VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    b.srcAccessMask = src;
    b.dstAccessMask = dst;
    b.oldLayout = from;
    b.newLayout = to;
    b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = img;
    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, layer, 1};
    v.vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0,
                           0, nullptr, 0, nullptr, 1, &b);
}

bool run_once(Session* s) {
    Vk& v = s->vk;
    v.vkEndCommandBuffer(s->cmd);
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.commandBufferCount = 1;
    si.pCommandBuffers = &s->cmd;
    v.vkResetFences(s->vk_device, 1, &s->fence);
    if (v.vkQueueSubmit(s->queue, 1, &si, s->fence) != VK_SUCCESS) return false;
    return v.vkWaitForFences(s->vk_device, 1, &s->fence, VK_TRUE, 2000000000ull) == VK_SUCCESS;
}

bool begin_cmd(Session* s) {
    Vk& v = s->vk;
    v.vkResetCommandBuffer(s->cmd, 0);
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    return v.vkBeginCommandBuffer(s->cmd, &bi) == VK_SUCCESS;
}

bool bgra(VkFormat f) { return f == VK_FORMAT_B8G8R8A8_SRGB || f == VK_FORMAT_B8G8R8A8_UNORM; }

void release_slot(Session* s, Session::Slot& sl) {
    {
        std::lock_guard<std::mutex> lk(s->slot_mu);
        if (!sl.retired) sl.busy = false;
    }
    s->slot_cv.notify_all();
}

// ---- shared memory ring

const char* shm_dir() {
    if (const char* d = getenv("QUESTXR_SHM_DIR")) return d;
    if (const char* d = getenv("ANLAND_RUNTIME_DIR")) return d;
    return "/run/anland";
}

// Hands the memfd to whoever connects to `path` first (questvr), then removes it.
void shm_serve_fd(int ls, int memfd, std::string path) {
    pollfd p{ls, POLLIN, 0};
    if (poll(&p, 1, 8000) == 1) {
        int c = accept4(ls, nullptr, nullptr, SOCK_CLOEXEC);
        if (c >= 0) {
            char byte = 'Q';
            iovec iov{&byte, 1};
            alignas(cmsghdr) char ctl[CMSG_SPACE(sizeof(int))];
            memset(ctl, 0, sizeof ctl);
            msghdr m{};
            m.msg_iov = &iov;
            m.msg_iovlen = 1;
            m.msg_control = ctl;
            m.msg_controllen = sizeof ctl;
            cmsghdr* cm = CMSG_FIRSTHDR(&m);
            cm->cmsg_level = SOL_SOCKET;
            cm->cmsg_type = SCM_RIGHTS;
            cm->cmsg_len = CMSG_LEN(sizeof(int));
            memcpy(CMSG_DATA(cm), &memfd, sizeof(int));
            if (sendmsg(c, &m, MSG_NOSIGNAL) != 1) LOG("shared memory: sendmsg: %s", strerror(errno));
            ::close(c);
        }
    } else {
        LOG("shared memory: questvr did not pick the ring up");
    }
    if (memfd >= 0) ::close(memfd);
    ::close(ls);
    unlink(path.c_str());
}

// Sender thread: creates the ring (once) and offers it on this connection.
void shm_offer(Instance* in, uint64_t need) {
    Link& L = in->link;
    const char* env = getenv("QUESTXR_SHM");
    if (env && strcmp(env, "0") == 0) {
        L.shm_state = Link::SHM_OFF;
        return;
    }
    if (L.shm_fd < 0) {
        const uint32_t slots = 3;
        const uint64_t slot = (std::max<uint64_t>(need, 2560ull * 2560 * 8) + 65535) & ~65535ull;
        int fd = (int)syscall(SYS_memfd_create, "questxr-ring", 1u /* MFD_CLOEXEC */);
        if (fd < 0 || ftruncate(fd, (off_t)(slot * slots)) != 0) {
            LOG("shared memory: memfd: %s", strerror(errno));
            if (fd >= 0) ::close(fd);
            L.shm_state = Link::SHM_OFF;
            return;
        }
        void* m = mmap(nullptr, slot * slots, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (m == MAP_FAILED) {
            LOG("shared memory: mmap: %s", strerror(errno));
            ::close(fd);
            L.shm_state = Link::SHM_OFF;
            return;
        }
        L.shm_fd = fd;
        L.shm = (uint8_t*)m;
        L.shm_slot_bytes = slot;
        L.shm_slots = slots;
        LOG("shared memory: ring of %u x %llu bytes", slots, (unsigned long long)slot);
    }
    qxr_shm_offer o{};
    static std::atomic<uint32_t> offers{0};
    snprintf(o.name, sizeof o.name, "questxr-%d-%u.sock", (int)getpid(), offers.fetch_add(1));
    o.slots = L.shm_slots;
    o.slot_bytes = L.shm_slot_bytes;
    const std::string path = std::string(shm_dir()) + "/" + o.name;
    int ls = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    if (ls < 0 || path.size() >= sizeof a.sun_path) {
        if (ls >= 0) ::close(ls);
        L.shm_state = Link::SHM_OFF;
        return;
    }
    memcpy(a.sun_path, path.c_str(), path.size() + 1);
    unlink(path.c_str());
    if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 1) != 0) {
        LOG("shared memory: cannot listen on %s: %s", path.c_str(), strerror(errno));
        ::close(ls);
        L.shm_state = Link::SHM_OFF;
        return;
    }
    chmod(path.c_str(), 0666); // questvr runs as another user
    L.shm_state = Link::SHM_OFFERED;
    std::thread(shm_serve_fd, ls, dup(L.shm_fd), path).detach(); // its own fd: the instance may close ours
    if (!L.send_msg(QXR_SHM_OFFER, &o, sizeof o)) {
        L.shm_state = Link::SHM_NONE; // not connected: offer on the next connection
        return;
    }
    LOG("shared memory: offered %s", path.c_str());
}

bool ensure_slot(Session* s, Session::Slot& sl, VkDeviceSize size) {
    Vk& v = s->vk;
    if (!s->slot_pool) {
        VkCommandPoolCreateInfo pci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        pci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        pci.queueFamilyIndex = s->queue_family;
        if (v.vkCreateCommandPool(s->vk_device, &pci, nullptr, &s->slot_pool) != VK_SUCCESS) return false;
    }
    if (!sl.cmd) {
        VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        ai.commandPool = s->slot_pool;
        ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        ai.commandBufferCount = 1;
        if (v.vkAllocateCommandBuffers(s->vk_device, &ai, &sl.cmd) != VK_SUCCESS) return false;
        VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        if (v.vkCreateFence(s->vk_device, &fci, nullptr, &sl.fence) != VK_SUCCESS) return false;
    }
    if (sl.size >= size) return true;
    if (sl.buf) {
        v.vkUnmapMemory(s->vk_device, sl.mem);
        v.vkDestroyBuffer(s->vk_device, sl.buf, nullptr);
        v.vkFreeMemory(s->vk_device, sl.mem, nullptr);
        sl.buf = VK_NULL_HANDLE;
        sl.size = 0;
    }
    VkBufferCreateInfo bci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    bci.size = size;
    bci.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    if (v.vkCreateBuffer(s->vk_device, &bci, nullptr, &sl.buf) != VK_SUCCESS) return false;
    VkMemoryRequirements mr;
    v.vkGetBufferMemoryRequirements(s->vk_device, sl.buf, &mr);
    // Cached memory: the CPU reads every byte of it.
    uint32_t t = find_mem(s->memprops, mr.memoryTypeBits,
                          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
    if (t == UINT32_MAX) t = find_mem(s->memprops, mr.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT);
    if (t == UINT32_MAX) return false;
    sl.coherent = s->memprops.memoryTypes[t].propertyFlags & VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    mai.allocationSize = mr.size;
    mai.memoryTypeIndex = t;
    if (v.vkAllocateMemory(s->vk_device, &mai, nullptr, &sl.mem) != VK_SUCCESS) return false;
    v.vkBindBufferMemory(s->vk_device, sl.buf, sl.mem, 0);
    if (v.vkMapMemory(s->vk_device, sl.mem, 0, VK_WHOLE_SIZE, 0, &sl.map) != VK_SUCCESS) return false;
    sl.size = size;
    LOG("readback slot %p: %llu bytes (memory type %u, coherent %d)", (void*)&sl,
        (unsigned long long)size, t, (int)sl.coherent);
    return true;
}

void dma_give_back(Link& L, uint32_t v);
void dma_sent(Link& L, uint32_t v);
void dma_free_ring(Session* s, Session::DmaRing& r);

// Sender thread: wait for the slot's copy, write the message, free the slot.
void send_slot(Instance* in, Session* s, int i, bool gpu) {
    Session::Slot& sl = s->slots[i];
    Vk& v = s->vk;
    const int64_t t0 = now_ns();
    bool ok = true;
    if (gpu) {
        VkResult fr;
        int waited = 0;
        while ((fr = v.vkWaitForFences(s->vk_device, 1, &sl.fence, VK_TRUE, 1000000000ull)) == VK_TIMEOUT)
            if (++waited % 5 == 0) LOG("readback still running after %d s", waited);
        ok = fr == VK_SUCCESS;
        if (!ok) {
            // Device lost or similar: keep the slot busy for good rather than
            // reuse memory the GPU may still write. destroy_slots copes.
            LOG("readback fence wait failed (%d), slot retired", (int)fr);
            std::lock_guard<std::mutex> lk(s->slot_mu);
            sl.retired = true;
        }
    }
    const int64_t t1 = now_ns();
    if (ok && gpu && !sl.coherent) {
        VkMappedMemoryRange r{VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE};
        r.memory = sl.mem;
        r.size = VK_WHOLE_SIZE;
        v.vkInvalidateMappedMemoryRanges(s->vk_device, 1, &r);
    }
    Link& L = in->link;
    if (ok && sl.dma_v && sl.rec_gen != L.gen.load()) ok = false; // its ring offer was for another connection
    size_t proj_bytes = 0;
    for (const Session::Seg& g : sl.segs)
        if (g.proj) proj_bytes += g.len;
    if (ok && proj_bytes && L.shm_state == Link::SHM_NONE) shm_offer(in, proj_bytes);
    int ring = -1; // shared-memory slot used for this frame
    if (ok && proj_bytes && L.shm_state == Link::SHM_ACTIVE) {
        if (proj_bytes > L.shm_slot_bytes) {
            static bool told = false;
            if (!told) LOG("shared memory: frame of %zu bytes does not fit a %llu-byte slot, sent over TCP",
                           proj_bytes, (unsigned long long)L.shm_slot_bytes);
            told = true;
        } else {
            std::lock_guard<std::mutex> lk(L.shm_mu);
            for (uint32_t k = 0; k < L.shm_slots; k++)
                if (L.shm_free & (1u << k)) {
                    ring = (int)k;
                    L.shm_free &= ~(1u << k);
                    break;
                }
        }
        if (ring < 0 && L.shm_state == Link::SHM_ACTIVE)
            L.shm_full++; // questvr still holds every slot: this one goes inline (keeps quad pixels in step)
    }
    if (ok) {
        std::vector<iovec> iov;
        iov.reserve(sl.segs.size());
        uint8_t* dst = ring >= 0 ? L.shm + (uint64_t)ring * L.shm_slot_bytes : nullptr;
        for (const Session::Seg& g : sl.segs) {
            uint8_t* p = g.in_buf ? (uint8_t*)sl.map + g.off : sl.meta.data() + g.off;
            if (dst && g.proj) {
                memcpy(dst, p, g.len);
                if (g.swap_rb)
                    for (size_t k = 0; k < g.len; k += 4) std::swap(dst[k], dst[k + 2]);
                dst += g.len;
                continue;
            }
            if (g.swap_rb)
                for (size_t k = 0; k < g.len; k += 4) std::swap(p[k], p[k + 2]);
            iov.push_back({p, g.len});
        }
        if (ring >= 0) {
            qxr_hdr* hd = (qxr_hdr*)sl.meta.data();
            hd->size -= (uint32_t)proj_bytes;
            qxr_frame* fr = (qxr_frame*)(sl.meta.data() + sizeof(qxr_hdr));
            fr->shm_slot = (uint32_t)ring + 1;
            L.shm_sent++;
        }
        std::lock_guard<std::mutex> lk(L.wmu);
        ok = L.fd >= 0 && L.write_iov(iov.data(), (int)iov.size());
        if (!ok && ring >= 0) {
            std::lock_guard<std::mutex> l2(L.shm_mu);
            L.shm_free |= 1u << ring;
        }
    } else {
        LOG("readback fence wait failed");
    }
    const int64_t t2 = now_ns();
    s->st_wait += t1 - t0;
    s->st_send += t2 - t1;
    if (ok) s->st_sent++;
    if (sl.dma_v) {
        if (ok) {
            L.dma_sent++;
            dma_sent(L, sl.dma_v);
        } else {
            dma_give_back(L, sl.dma_v); // questvr never heard of it
        }
        sl.dma_v = 0;
    }
    release_slot(s, sl);
}

// Waits until the sender is done with every slot, then frees them.
void destroy_slots(Session* s) {
    {
        std::unique_lock<std::mutex> lk(s->slot_mu);
        auto idle = [&] {
            for (auto& sl : s->slots)
                if (sl.busy && !sl.retired) return false;
            return true;
        };
        if (!s->slot_cv.wait_for(lk, std::chrono::seconds(2), idle)) {
            // A socket write stuck on a slow reader: cut the connection (the
            // link reconnects by itself), then wait for the jobs to finish.
            const int fd = s->inst ? s->inst->link.fd : -1;
            if (fd >= 0) ::shutdown(fd, SHUT_RDWR);
            LOG("waiting for the sender to let go of the readback slots");
            s->slot_cv.wait(lk, idle);
        }
    }
    Vk& v = s->vk;
    if (!s->vk_device) return;
    for (auto& sl : s->slots) {
        if (sl.fence) v.vkWaitForFences(s->vk_device, 1, &sl.fence, VK_TRUE, 1000000000ull);
        if (sl.buf) {
            v.vkUnmapMemory(s->vk_device, sl.mem);
            v.vkDestroyBuffer(s->vk_device, sl.buf, nullptr);
            v.vkFreeMemory(s->vk_device, sl.mem, nullptr);
        }
        if (sl.fence) v.vkDestroyFence(s->vk_device, sl.fence, nullptr);
        sl = Session::Slot{};
    }
    if (s->slot_pool) v.vkDestroyCommandPool(s->vk_device, s->slot_pool, nullptr);
    for (auto& r : s->dma_rings) dma_free_ring(s, r); // questvr keeps its own references
    s->dma_rings.clear();
    s->slot_pool = VK_NULL_HANDLE;
}

uint32_t wire_format(VkFormat f) {
    return (f == VK_FORMAT_R8G8B8A8_UNORM || f == VK_FORMAT_B8G8R8A8_UNORM) ? QXR_FMT_RGBA8_UNORM
                                                                            : QXR_FMT_RGBA8_SRGB;
}

// One image region to read back.
struct Grab {
    Swapchain* sc;
    uint32_t layer;
    XrRect2Di rect;
    VkDeviceSize offset;
    VkBuffer dst = VK_NULL_HANDLE; // GPU-ring buffer instead of the readback buffer
    uint32_t row_len = 0;          // pixels per row in dst (0 = tight)
};

// ---- GPU ring (dma-buf)

// The frame using this slot was not sent: the slot is free again.
void dma_give_back(Link& L, uint32_t v) {
    if (!(v & QXR_SLOT_DMA)) return;
    std::lock_guard<std::mutex> lk(L.shm_mu);
    L.dma_inflight &= ~(1u << (v & 0xff));
    // Also for a frame of an older offer: its slot was kept out of the newer
    // offer's free set while the frame was queued.
    if ((v & 0xff) < L.dma_n) L.dma_free |= 1u << (v & 0xff);
}

// The frame was sent: questvr owns the slot until its QXR_SLOT_FREE.
void dma_sent(Link& L, uint32_t v) {
    std::lock_guard<std::mutex> lk(L.shm_mu);
    L.dma_inflight &= ~(1u << (v & 0xff));
    // Sent under an older offer: questvr frees it under that id, which we
    // ignore now, so the slot is the newer offer's again right away.
    if ((v >> 16) != L.dma_id && (v & 0xff) < L.dma_n) L.dma_free |= 1u << (v & 0xff);
}

// Hands every fd to whoever connects to `path` first (questvr), then removes it.
void serve_fds(int ls, std::vector<int> fds, std::string path) {
    pollfd p{ls, POLLIN, 0};
    if (poll(&p, 1, 8000) == 1) {
        int c = accept4(ls, nullptr, nullptr, SOCK_CLOEXEC);
        if (c >= 0) {
            char byte = 'D';
            iovec iov{&byte, 1};
            std::vector<char> ctl(CMSG_SPACE(sizeof(int) * fds.size()));
            msghdr m{};
            m.msg_iov = &iov;
            m.msg_iovlen = 1;
            m.msg_control = ctl.data();
            m.msg_controllen = ctl.size();
            cmsghdr* cm = CMSG_FIRSTHDR(&m);
            cm->cmsg_level = SOL_SOCKET;
            cm->cmsg_type = SCM_RIGHTS;
            cm->cmsg_len = CMSG_LEN(sizeof(int) * fds.size());
            memcpy(CMSG_DATA(cm), fds.data(), sizeof(int) * fds.size());
            if (sendmsg(c, &m, MSG_NOSIGNAL) != 1) LOG("GPU buffers: sendmsg: %s", strerror(errno));
            ::close(c);
        }
    } else {
        LOG("GPU buffers: questvr did not pick them up");
    }
    for (int fd : fds) ::close(fd);
    ::close(ls);
    unlink(path.c_str());
}

void dma_free_ring(Session* s, Session::DmaRing& r) {
    Vk& v = s->vk;
    for (auto& b : r.b) {
        if (b.fd >= 0) ::close(b.fd);
        if (b.buf) v.vkDestroyBuffer(s->vk_device, b.buf, nullptr);
        if (b.mem) v.vkFreeMemory(s->vk_device, b.mem, nullptr);
    }
    r.b.clear();
}

// Game thread: a ring of exportable buffers for w x h eyes, or false.
bool dma_make_ring(Session* s, uint32_t w, uint32_t h, Session::DmaRing* out) {
    Vk& v = s->vk;
    Session::DmaRing r;
    r.w = w;
    r.h = h;
    r.pitch = (w + 63) & ~63u;
    const VkDeviceSize size = (VkDeviceSize)r.pitch * h * 2 * 4;
    VkPhysicalDeviceProperties pp{};
    v.vkGetPhysicalDeviceProperties(s->vk_pd, &pp);
    const bool v11 = pp.apiVersion >= VK_API_VERSION_1_1;
    for (int k = 0; k < 5; k++) {
        Session::DmaBuf b;
        VkExternalMemoryBufferCreateInfo eb{VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO};
        eb.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
        VkBufferCreateInfo bci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, &eb};
        bci.size = size;
        bci.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        if (v.vkCreateBuffer(s->vk_device, &bci, nullptr, &b.buf) != VK_SUCCESS) {
            LOG("GPU buffers: vkCreateBuffer failed");
            r.b.push_back(b);
            dma_free_ring(s, r);
            return false;
        }
        VkMemoryRequirements mr;
        v.vkGetBufferMemoryRequirements(s->vk_device, b.buf, &mr);
        uint32_t t = find_mem(s->memprops, mr.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (t == UINT32_MAX) t = find_mem(s->memprops, mr.memoryTypeBits, 0);
        VkMemoryDedicatedAllocateInfo ded{VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO};
        ded.buffer = b.buf;
        VkExportMemoryAllocateInfo ex{VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO, v11 ? &ded : nullptr};
        ex.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
        VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, &ex};
        mai.allocationSize = mr.size;
        mai.memoryTypeIndex = t;
        bool ok = t != UINT32_MAX && v.vkAllocateMemory(s->vk_device, &mai, nullptr, &b.mem) == VK_SUCCESS &&
                  v.vkBindBufferMemory(s->vk_device, b.buf, b.mem, 0) == VK_SUCCESS;
        if (ok) {
            VkMemoryGetFdInfoKHR gi{VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR};
            gi.memory = b.mem;
            gi.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
            ok = s->get_memory_fd(s->vk_device, &gi, &b.fd) == VK_SUCCESS && b.fd >= 0;
            if (!ok) LOG("GPU buffers: vkGetMemoryFdKHR failed");
        } else {
            LOG("GPU buffers: exportable allocation of %llu bytes failed", (unsigned long long)mr.size);
        }
        if (ok) {
            // questvr can only use a real dma-buf, big enough for the frame.
            char link[128] = {0}, lp[64];
            snprintf(lp, sizeof lp, "/proc/self/fd/%d", b.fd);
            const ssize_t n = readlink(lp, link, sizeof link - 1);
            const off_t end = lseek(b.fd, 0, SEEK_END);
            // QUESTXR_DMABUF_TEST=1: accept any fd (lavapipe exports memfds) for the local test.
            static const bool any = getenv("QUESTXR_DMABUF_TEST") != nullptr;
            if (n <= 0 || (!strstr(link, "dmabuf") && !any) || end < (off_t)size) {
                LOG("GPU buffers: exported memory is not a usable dma-buf (%s, %lld bytes)", n > 0 ? link : "?",
                    (long long)end);
                ok = false;
            }
        }
        r.b.push_back(b);
        if (!ok) {
            dma_free_ring(s, r);
            return false;
        }
    }
    LOG("GPU buffers: %zu buffers of %ux%u (pitch %u) exported", r.b.size(), w, 2 * h, r.pitch);
    *out = std::move(r);
    return true;
}

// Game thread: the ring to copy this frame's w x h projection into, once
// questvr imported it; null otherwise (pixels then go the usual way).
Session::DmaRing* dma_ring(Instance* in, Session* s, uint32_t w, uint32_t h, int cur_slot) {
    if (s->dma_state == 2) return nullptr;
    Link& L = in->link;
    if (s->dma_state == 0) {
        s->dma_state = 2;
        const char* env = getenv("QUESTXR_DMABUF");
        if (env && strcmp(env, "0") == 0) return nullptr;
        if (s->vk.vkGetDeviceProcAddr)
            s->get_memory_fd = (PFN_vkGetMemoryFdKHR)s->vk.vkGetDeviceProcAddr(s->vk_device, "vkGetMemoryFdKHR");
        if (!s->get_memory_fd) {
            LOG("GPU buffers: the game's Vulkan device has no VK_KHR_external_memory_fd, staying on the CPU path");
            return nullptr;
        }
        s->dma_state = 1;
    }
    if (s->dma_rings.empty() || s->dma_rings.back().w != w || s->dma_rings.back().h != h) {
        if (s->dma_rings.size() >= 4) { // a game resizing over and over: stop
            LOG("GPU buffers: too many resizes, staying on the CPU path");
            s->dma_state = 2;
            return nullptr;
        }
        // Old buffers: once no recorded copy can still write them, they go
        // (questvr holds its own references to what it imported).
        if (!s->dma_rings.empty()) {
            for (int i = 0; i < Session::kSlots; i++) {
                bool busy;
                {
                    std::lock_guard<std::mutex> lk(s->slot_mu);
                    busy = i != cur_slot && s->slots[i].busy && !s->slots[i].retired;
                }
                if (busy && s->slots[i].fence)
                    s->vk.vkWaitForFences(s->vk_device, 1, &s->slots[i].fence, VK_TRUE, 2000000000ull);
            }
            for (auto& old : s->dma_rings) dma_free_ring(s, old);
            s->dma_rings.clear();
            std::lock_guard<std::mutex> lk(L.shm_mu);
            L.dma_id = 0; // nothing of the old ring is handed out any more
            L.dma_ok = false;
        }
        Session::DmaRing r;
        if (!dma_make_ring(s, w, h, &r)) {
            s->dma_state = 2;
            return nullptr;
        }
        s->dma_rings.push_back(std::move(r));
        s->dma_offered_gen = 0;
    }
    Session::DmaRing& r = s->dma_rings.back();
    const uint32_t gen = L.gen.load();
    if (s->dma_offered_gen != gen) {
        qxr_dma_offer o{};
        static std::atomic<uint32_t> offers{0};
        snprintf(o.name, sizeof o.name, "questxr-%d-g%u.sock", (int)getpid(), offers.fetch_add(1));
        // A fresh id per offer: frames recorded for an older offer (or by an
        // earlier game process) can never be taken for this one.
        static std::atomic<uint32_t> ids{(uint32_t)getpid() * 2654435761u};
        r.id = (ids.fetch_add(1) % 65535) + 1;
        o.id = r.id;
        o.slots = (uint32_t)r.b.size();
        o.w = r.w;
        o.h = r.h;
        o.pitch_px = r.pitch;
        const std::string path = std::string(shm_dir()) + "/" + o.name;
        int ls = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
        sockaddr_un a{};
        a.sun_family = AF_UNIX;
        if (ls < 0 || path.size() >= sizeof a.sun_path) {
            if (ls >= 0) ::close(ls);
            s->dma_state = 2;
            return nullptr;
        }
        memcpy(a.sun_path, path.c_str(), path.size() + 1);
        unlink(path.c_str());
        if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 1) != 0) {
            LOG("GPU buffers: cannot listen on %s: %s", path.c_str(), strerror(errno));
            ::close(ls);
            s->dma_state = 2;
            return nullptr;
        }
        chmod(path.c_str(), 0666);
        std::vector<int> fds;
        for (auto& b : r.b) fds.push_back(dup(b.fd));
        {
            std::lock_guard<std::mutex> lk(L.shm_mu);
            L.dma_id = r.id;
            L.dma_n = (uint32_t)r.b.size();
            L.dma_ok = false;
            L.dma_free = 0;
        }
        std::thread(serve_fds, ls, fds, path).detach();
        s->dma_offered_gen = gen; // once per connection, also when the send fails
        // Through the sender: behind the frames already queued, so questvr
        // sees those before it learns the new ring.
        Link* lp = &L;
        L.post([lp, o, path] {
            if (lp->send_msg(QXR_DMA_OFFER, &o, sizeof o)) LOG("GPU buffers: offered ring %u on %s", o.id, path.c_str());
        });
        return nullptr;
    }
    std::lock_guard<std::mutex> lk(L.shm_mu);
    return L.dma_ok && L.dma_id == r.id ? &r : nullptr;
}

// Reads back the projection views and changed quad layers of a frame and
// queues one QXR_FRAME for questvr. Quad pixels are resent at most ~10 times a
// second per quad, and only after the game released a new image into it.
void send_frame(Instance* in, Session* s, const XrFrameEndInfo* fe) {
    if (!in->link.connected()) return;
    int slot = -1;
    {
        std::lock_guard<std::mutex> lk(s->slot_mu);
        for (int i = 0; i < Session::kSlots; i++)
            if (!s->slots[i].busy) {
                slot = i;
                s->slots[i].busy = true;
                break;
            }
    }
    if (slot < 0) {
        s->st_drop_busy++; // both readbacks still in flight: skip this game frame
        return;
    }
    struct Unbusy { // every early return below hands the slot back
        Session* s; int i; bool armed = true;
        ~Unbusy() { if (armed) release_slot(s, s->slots[i]); }
    } unbusy{s, slot};
    s->slots[slot].dma_v = 0;
    const qxr_state st = in->link.latest();
    const uint32_t gen = in->link.gen.load();
    const int64_t now = now_ns();

    const XrCompositionLayerProjection* proj = nullptr;
    std::vector<const XrCompositionLayerQuad*> quads;
    for (uint32_t k = 0; k < fe->layerCount; k++) {
        const XrCompositionLayerBaseHeader* L = fe->layers[k];
        if (!L) continue;
        if (L->type == XR_TYPE_COMPOSITION_LAYER_PROJECTION && !proj)
            proj = (const XrCompositionLayerProjection*)L;
        else if (L->type == XR_TYPE_COMPOSITION_LAYER_QUAD && quads.size() < QXR_MAX_QUADS)
            quads.push_back((const XrCompositionLayerQuad*)L);
    }

    std::vector<Grab> grabs;
    VkDeviceSize total = 0;
    qxr_frame fr{};
    fr.frame = s->frames;
    fr.state_time_ns = st.time_ns;
    Swapchain* psc[2] = {nullptr, nullptr};

    // projection
    if (proj && proj->viewCount == 2) {
        const XrCompositionLayerProjectionView* pv = proj->views;
        bool ok = true;
        for (int e = 0; e < 2; e++) {
            psc[e] = H<Swapchain>((uint64_t)pv[e].subImage.swapchain);
            if (!s->swapchains.count(psc[e]) || psc[e]->last_released < 0 || is_depth(psc[e]->format))
                ok = false;
        }
        const uint32_t w = (uint32_t)pv[0].subImage.imageRect.extent.width;
        const uint32_t h = (uint32_t)pv[0].subImage.imageRect.extent.height;
        if (!w || !h || (uint32_t)pv[1].subImage.imageRect.extent.width != w ||
            (uint32_t)pv[1].subImage.imageRect.extent.height != h)
            ok = false;
        Space* ls = H<Space>((uint64_t)proj->space);
        Pose world_of_layer;
        if (ok && (!s->spaces.count(ls) || !space_world(in, ls, st, &world_of_layer))) ok = false;
        Session::DmaRing* R =
            ok && psc[0]->format == psc[1]->format ? dma_ring(in, s, w, h, slot) : nullptr;
        int dk = -1;
        if (R) {
            std::lock_guard<std::mutex> lk(in->link.shm_mu);
            for (uint32_t k = 0; k < R->b.size(); k++)
                if (in->link.dma_free & (1u << k)) {
                    dk = (int)k;
                    in->link.dma_free &= ~(1u << k);
                    in->link.dma_inflight |= 1u << k;
                    break;
                }
            if (dk < 0) in->link.dma_full++; // questvr still holds all three: this frame goes the CPU way
        }
        if (ok) {
            fr.w = w;
            fr.h = h;
            fr.format = wire_format(psc[0]->format);
            if (dk >= 0) {
                fr.shm_slot = QXR_SLOT_DMA | (uint32_t)dk | (R->id << 16) | (bgra(psc[0]->format) ? QXR_SLOT_BGRA : 0);
                s->slots[slot].dma_v = fr.shm_slot;
                s->slots[slot].rec_gen = in->link.gen.load();
            }
            for (int e = 0; e < 2; e++) {
                fr.views[e].pose = to_wire(compose(world_of_layer, from_xr(pv[e].pose)));
                fr.views[e].angle_left = pv[e].fov.angleLeft;
                fr.views[e].angle_right = pv[e].fov.angleRight;
                fr.views[e].angle_up = pv[e].fov.angleUp;
                fr.views[e].angle_down = pv[e].fov.angleDown;
                if (dk >= 0) {
                    grabs.push_back({psc[e], pv[e].subImage.imageArrayIndex, pv[e].subImage.imageRect,
                                     (VkDeviceSize)R->pitch * h * 4 * e, R->b[dk].buf, R->pitch});
                    continue;
                }
                grabs.push_back({psc[e], pv[e].subImage.imageArrayIndex, pv[e].subImage.imageRect, total});
                total += (VkDeviceSize)w * h * 4;
            }
        } else {
            psc[0] = psc[1] = nullptr;
        }
    }

    // quads
    std::vector<qxr_quad> qd;
    std::vector<int> qgrab; // index into grabs, -1 = no pixels
    std::vector<Swapchain*> qsc;
    for (const XrCompositionLayerQuad* q : quads) {
        Swapchain* sc = H<Swapchain>((uint64_t)q->subImage.swapchain);
        if (!s->swapchains.count(sc) || sc->last_released < 0 || is_depth(sc->format)) continue;
        const uint32_t w = (uint32_t)q->subImage.imageRect.extent.width;
        const uint32_t h = (uint32_t)q->subImage.imageRect.extent.height;
        if (!w || !h || w > 4096 || h > 4096) continue;
        Space* sp = H<Space>((uint64_t)q->space);
        if (!s->spaces.count(sp)) continue;
        qxr_quad o{};
        if (sp->kind == Space::REF && sp->ref == XR_REFERENCE_SPACE_TYPE_VIEW) {
            o.pose = to_wire(compose(sp->offset, from_xr(q->pose)));
            o.space = QXR_QUAD_SPACE_HEAD;
        } else {
            Pose world;
            if (!space_world(in, sp, st, &world)) continue;
            o.pose = to_wire(compose(world, from_xr(q->pose)));
            o.space = QXR_QUAD_SPACE_WORLD;
        }
        if (!sc->id) sc->id = s->next_quad_id++;
        o.size_x = q->size.width;
        o.size_y = q->size.height;
        o.id = sc->id;
        o.w = w;
        o.h = h;
        o.format = wire_format(sc->format);
        o.eye = (uint32_t)q->eyeVisibility;
        o.layer_flags = (uint32_t)q->layerFlags;
        const bool stale = sc->sent_gen != gen || sc->sent_releases != sc->releases;
        const bool due = sc->sent_gen != gen || now - sc->sent_at > 100 * 1000 * 1000;
        int gi = -1;
        if (stale && due) {
            gi = (int)grabs.size();
            grabs.push_back({sc, q->subImage.imageArrayIndex, q->subImage.imageRect, total});
            total += (VkDeviceSize)w * h * 4;
            o.has_pixels = 1;
        }
        qd.push_back(o);
        qgrab.push_back(gi);
        qsc.push_back(sc);
    }
    fr.quad_count = (uint32_t)qd.size();

    // Nothing at all to show (the game faded out): say so once a second at most.
    const bool empty = fr.w == 0 && qd.empty();
    if (empty && s->last_sent_empty && now - s->last_sent_at < 1000ll * 1000 * 1000) return;

    unbusy.armed = false;
    const int64_t t0 = now_ns();
    Session::Slot& sl = s->slots[slot];
    Vk& v = s->vk;
    if (!grabs.empty()) {
        if (!ensure_slot(s, sl, total)) {
            dma_give_back(in->link, sl.dma_v);
            release_slot(s, sl);
            return;
        }
        v.vkResetCommandBuffer(sl.cmd, 0);
        VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        v.vkBeginCommandBuffer(sl.cmd, &bi);
        for (const Grab& g : grabs) {
            const VkImage img = g.sc->images[(uint32_t)g.sc->last_released];
            barrier(v, sl.cmd, img, g.layer, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                    VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                    VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT,
                    VK_ACCESS_TRANSFER_READ_BIT);
            VkBufferImageCopy c{};
            c.bufferOffset = g.offset;
            c.bufferRowLength = g.row_len;
            c.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, g.layer, 1};
            c.imageOffset = {g.rect.offset.x, g.rect.offset.y, 0};
            c.imageExtent = {(uint32_t)g.rect.extent.width, (uint32_t)g.rect.extent.height, 1};
            v.vkCmdCopyImageToBuffer(sl.cmd, img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, g.dst ? g.dst : sl.buf, 1, &c);
            barrier(v, sl.cmd, img, g.layer, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                    VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_ACCESS_TRANSFER_READ_BIT,
                    VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_COLOR_ATTACHMENT_READ_BIT);
        }
        // GPU-ring buffers: hand them to the external reader (questvr's GPU).
        for (const Grab& g : grabs) {
            if (!g.dst) continue;
            VkBufferMemoryBarrier bb{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
            bb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            bb.dstAccessMask = 0;
            bb.srcQueueFamilyIndex = s->queue_family;
            bb.dstQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
            bb.buffer = g.dst;
            bb.offset = g.offset;
            bb.size = (VkDeviceSize)g.row_len * g.rect.extent.height * 4;
            v.vkCmdPipelineBarrier(sl.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0,
                                   0, nullptr, 1, &bb, 0, nullptr);
        }
        // Host read of the buffer after the copies.
        VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        mb.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        mb.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
        v.vkCmdPipelineBarrier(sl.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &mb,
                               0, nullptr, 0, nullptr);
        v.vkEndCommandBuffer(sl.cmd);
        v.vkResetFences(s->vk_device, 1, &sl.fence);
        VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        si.commandBufferCount = 1;
        si.pCommandBuffers = &sl.cmd;
        if (v.vkQueueSubmit(s->queue, 1, &si, sl.fence) != VK_SUCCESS) {
            LOG("readback submit failed");
            dma_give_back(in->link, sl.dma_v);
            release_slot(s, sl);
            return;
        }
    }

    // Message layout: header + frame [+ projection pixels] + {quad [+ pixels]}*
    const size_t bytes = sizeof(qxr_hdr) + sizeof(qxr_frame) + (size_t)total + qd.size() * sizeof(qxr_quad);
    sl.meta.resize(sizeof(qxr_hdr) + sizeof(qxr_frame) + qd.size() * sizeof(qxr_quad));
    sl.segs.clear();
    qxr_hdr hd{QXR_MAGIC, QXR_FRAME, (uint32_t)(bytes - sizeof(qxr_hdr)), 0};
    memcpy(sl.meta.data(), &hd, sizeof hd);
    memcpy(sl.meta.data() + sizeof hd, &fr, sizeof fr);
    size_t mo = sizeof hd + sizeof fr;
    sl.segs.push_back({false, 0, mo, false});
    auto px_seg = [&](const Grab& g) {
        sl.segs.push_back({true, (size_t)g.offset, (size_t)g.rect.extent.width * g.rect.extent.height * 4,
                           bgra(g.sc->format)});
    };
    if (fr.w && !sl.dma_v) {
        px_seg(grabs[0]);
        px_seg(grabs[1]);
        sl.segs[1].proj = sl.segs[2].proj = true;
    }
    for (size_t i = 0; i < qd.size(); i++) {
        memcpy(sl.meta.data() + mo, &qd[i], sizeof(qxr_quad));
        sl.segs.push_back({false, mo, sizeof(qxr_quad), false});
        mo += sizeof(qxr_quad);
        if (qgrab[i] >= 0) {
            px_seg(grabs[(size_t)qgrab[i]]);
            Swapchain* sc = qsc[i];
            sc->sent_releases = sc->releases;
            sc->sent_gen = gen;
            sc->sent_at = now;
        }
    }
    const bool gpu = !grabs.empty();
    in->link.post([in, s, slot, gpu] { send_slot(in, s, slot, gpu); });
    s->last_sent_empty = empty;
    s->last_sent_at = now;
    s->st_record += now_ns() - t0;
    if (s->sent++ % 300 == 0)
        LOG("frame %u queued (%ux%u per eye, %zu quads, %zu bytes)", s->frames, fr.w, fr.h, qd.size(),
            bytes);
}

// ---------------------------------------------------------------- the API

XrResult XRAPI_CALL xrGetInstanceProcAddr_(XrInstance, const char*, PFN_xrVoidFunction*);

XrResult XRAPI_CALL EnumerateApiLayerProperties(uint32_t, uint32_t* count, XrApiLayerProperties*) {
    if (count) *count = 0;
    return XR_SUCCESS;
}

const std::vector<std::pair<const char*, uint32_t>> kExtensions = {
    {XR_KHR_VULKAN_ENABLE_EXTENSION_NAME, XR_KHR_vulkan_enable_SPEC_VERSION},
    {XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME, XR_KHR_convert_timespec_time_SPEC_VERSION},
};

XrResult XRAPI_CALL EnumerateInstanceExtensionProperties(const char* layer, uint32_t cap, uint32_t* count,
                                                         XrExtensionProperties* props) {
    if (layer) return XR_ERROR_API_LAYER_NOT_PRESENT;
    if (!count) return XR_ERROR_VALIDATION_FAILURE;
    *count = (uint32_t)kExtensions.size();
    if (cap == 0) return XR_SUCCESS;
    if (cap < kExtensions.size()) return XR_ERROR_SIZE_INSUFFICIENT;
    for (size_t i = 0; i < kExtensions.size(); i++) {
        props[i].type = XR_TYPE_EXTENSION_PROPERTIES;
        snprintf(props[i].extensionName, sizeof props[i].extensionName, "%s", kExtensions[i].first);
        props[i].extensionVersion = kExtensions[i].second;
    }
    return XR_SUCCESS;
}

XrResult XRAPI_CALL CreateInstance(const XrInstanceCreateInfo* ci, XrInstance* out) {
    if (!ci || !out) return XR_ERROR_VALIDATION_FAILURE;
    for (uint32_t i = 0; i < ci->enabledExtensionCount; i++) {
        bool ok = false;
        for (auto& e : kExtensions) ok |= strcmp(e.first, ci->enabledExtensionNames[i]) == 0;
        if (!ok) {
            LOG("app asked for unsupported extension %s", ci->enabledExtensionNames[i]);
            return XR_ERROR_EXTENSION_NOT_PRESENT;
        }
    }
    if (XR_VERSION_MAJOR(ci->applicationInfo.apiVersion) != 1) return XR_ERROR_API_VERSION_UNSUPPORTED;
    auto* in = new Instance();
    in->app = ci->applicationInfo.applicationName;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        g_instances.insert(in);
    }
    *out = (XrInstance)toH(in);
    LOG("instance created for \"%s\" (engine %s)", ci->applicationInfo.applicationName,
        ci->applicationInfo.engineName);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL DestroyInstance(XrInstance i) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        g_instances.erase(in);
    }
    in->link.send_msg(QXR_BYE, nullptr, 0);
    in->link.shutdown();
    if (in->link.shm) munmap(in->link.shm, in->link.shm_slot_bytes * in->link.shm_slots);
    if (in->link.shm_fd >= 0) ::close(in->link.shm_fd);
    for (Session* s : in->sessions) {
        destroy_slots(s);
        destroy_readback(s);
    }
    LOG("instance destroyed");
    delete in; // sessions/actions leak on purpose: the app is going away
    return XR_SUCCESS;
}

XrResult XRAPI_CALL GetInstanceProperties(XrInstance i, XrInstanceProperties* p) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    p->runtimeVersion = XR_MAKE_VERSION(0, 1, 0);
    snprintf(p->runtimeName, sizeof p->runtimeName, "questxr");
    return XR_SUCCESS;
}

XrResult XRAPI_CALL PollEvent(XrInstance i, XrEventDataBuffer* ev) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    if (in->events.empty()) return XR_EVENT_UNAVAILABLE;
    *ev = in->events.front();
    in->events.pop_front();
    return XR_SUCCESS;
}

XrResult XRAPI_CALL ResultToString(XrInstance, XrResult r, char buf[XR_MAX_RESULT_STRING_SIZE]) {
#define CASE(name, val) \
    case name:          \
        snprintf(buf, XR_MAX_RESULT_STRING_SIZE, "%s", #name); \
        return XR_SUCCESS;
    switch (r) {
        XR_LIST_ENUM_XrResult(CASE) default : snprintf(buf, XR_MAX_RESULT_STRING_SIZE, "XR_UNKNOWN_%d", (int)r);
    }
#undef CASE
    return XR_SUCCESS;
}

XrResult XRAPI_CALL StructureTypeToString(XrInstance, XrStructureType t, char buf[XR_MAX_STRUCTURE_NAME_SIZE]) {
#define CASE(name, val) \
    case name:          \
        snprintf(buf, XR_MAX_STRUCTURE_NAME_SIZE, "%s", #name); \
        return XR_SUCCESS;
    switch (t) {
        XR_LIST_ENUM_XrStructureType(CASE) default : snprintf(buf, XR_MAX_STRUCTURE_NAME_SIZE, "XR_UNKNOWN_%d", (int)t);
    }
#undef CASE
    return XR_SUCCESS;
}

XrResult XRAPI_CALL GetSystem(XrInstance i, const XrSystemGetInfo* gi, XrSystemId* id) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    if (gi->formFactor != XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY) return XR_ERROR_FORM_FACTOR_UNSUPPORTED;
    if (!in->link.ensure(4000)) {
        LOG("questvr not reachable: no headset");
        return XR_ERROR_FORM_FACTOR_UNAVAILABLE;
    }
    in->system_ok = true;
    *id = kSystem;
    return XR_SUCCESS;
}

void eye_size(Instance* in, uint32_t* w, uint32_t* h) {
    qxr_config c;
    {
        std::lock_guard<std::mutex> lk(in->link.mu);
        c = in->link.config;
    }
    float scale = 0.6f;
    if (const char* s = getenv("QUESTXR_SCALE")) scale = (float)atof(s);
    if (scale <= 0.05f || scale > 2.0f) scale = 0.6f;
    uint32_t ew = c.eye_w ? c.eye_w : 1680, eh = c.eye_h ? c.eye_h : 1760;
    *w = std::max(64u, ((uint32_t)(ew * scale) + 7) & ~7u);
    *h = std::max(64u, ((uint32_t)(eh * scale) + 7) & ~7u);
}

XrResult XRAPI_CALL GetSystemProperties(XrInstance i, XrSystemId sys, XrSystemProperties* p) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    if (sys != kSystem) return XR_ERROR_SYSTEM_INVALID;
    p->systemId = kSystem;
    p->vendorId = 0x2833;
    snprintf(p->systemName, sizeof p->systemName, "Meta Quest (questxr)");
    p->graphicsProperties.maxSwapchainImageWidth = 4096;
    p->graphicsProperties.maxSwapchainImageHeight = 4096;
    p->graphicsProperties.maxLayerCount = 16;
    p->trackingProperties.orientationTracking = XR_TRUE;
    p->trackingProperties.positionTracking = XR_TRUE;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL EnumerateEnvironmentBlendModes(XrInstance i, XrSystemId, XrViewConfigurationType, uint32_t cap,
                                                    uint32_t* count, XrEnvironmentBlendMode* out) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    return fill(cap, count, out, std::vector<XrEnvironmentBlendMode>{XR_ENVIRONMENT_BLEND_MODE_OPAQUE});
}

XrResult XRAPI_CALL EnumerateViewConfigurations(XrInstance i, XrSystemId, uint32_t cap, uint32_t* count,
                                                 XrViewConfigurationType* out) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    return fill(cap, count, out,
                std::vector<XrViewConfigurationType>{XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO});
}

XrResult XRAPI_CALL GetViewConfigurationProperties(XrInstance i, XrSystemId, XrViewConfigurationType t,
                                                    XrViewConfigurationProperties* p) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    if (t != XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO) return XR_ERROR_VIEW_CONFIGURATION_TYPE_UNSUPPORTED;
    p->viewConfigurationType = t;
    p->fovMutable = XR_FALSE;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL EnumerateViewConfigurationViews(XrInstance i, XrSystemId, XrViewConfigurationType t,
                                                     uint32_t cap, uint32_t* count,
                                                     XrViewConfigurationView* out) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    if (t != XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO) return XR_ERROR_VIEW_CONFIGURATION_TYPE_UNSUPPORTED;
    *count = 2;
    if (cap == 0) return XR_SUCCESS;
    if (cap < 2) return XR_ERROR_SIZE_INSUFFICIENT;
    uint32_t w, h;
    eye_size(in, &w, &h);
    for (int e = 0; e < 2; e++) {
        out[e].recommendedImageRectWidth = w;
        out[e].recommendedImageRectHeight = h;
        out[e].maxImageRectWidth = 4096;
        out[e].maxImageRectHeight = 4096;
        out[e].recommendedSwapchainSampleCount = 1;
        out[e].maxSwapchainSampleCount = 4;
    }
    return XR_SUCCESS;
}

// XR_KHR_vulkan_enable
XrResult XRAPI_CALL GetVulkanInstanceExtensionsKHR(XrInstance i, XrSystemId, uint32_t cap, uint32_t* count,
                                                    char* buf) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    return fill_str(cap, count, buf, "");
}
XrResult XRAPI_CALL GetVulkanDeviceExtensionsKHR(XrInstance i, XrSystemId, uint32_t cap, uint32_t* count,
                                                  char* buf) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    const char* ext = getenv("QUESTXR_DMABUF_EXT");
    return fill_str(cap, count, buf, ext && strcmp(ext, "1") == 0 ? "VK_KHR_external_memory_fd" : "");
}
XrResult XRAPI_CALL GetVulkanGraphicsDeviceKHR(XrInstance i, XrSystemId, VkInstance vki, VkPhysicalDevice* pd) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    *pd = pick_physical_device(vki);
    return *pd ? XR_SUCCESS : XR_ERROR_RUNTIME_FAILURE;
}
XrResult XRAPI_CALL GetVulkanGraphicsRequirementsKHR(XrInstance i, XrSystemId, XrGraphicsRequirementsVulkanKHR* r) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    r->minApiVersionSupported = XR_MAKE_VERSION(1, 0, 0);
    r->maxApiVersionSupported = XR_MAKE_VERSION(1, 3, 0);
    return XR_SUCCESS;
}

// XR_KHR_convert_timespec_time
XrResult XRAPI_CALL ConvertTimespecTimeToTimeKHR(XrInstance i, const struct timespec* ts, XrTime* t) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    *t = (XrTime)ts->tv_sec * 1000000000LL + ts->tv_nsec;
    return XR_SUCCESS;
}
XrResult XRAPI_CALL ConvertTimeToTimespecTimeKHR(XrInstance i, XrTime t, struct timespec* ts) {
    if (!inst_of(i)) return XR_ERROR_HANDLE_INVALID;
    ts->tv_sec = t / 1000000000LL;
    ts->tv_nsec = t % 1000000000LL;
    return XR_SUCCESS;
}

Session* sess_of(XrSession h, Instance** in_out = nullptr) {
    std::lock_guard<std::mutex> lk(g_mu);
    Session* s = H<Session>((uint64_t)h);
    for (Instance* in : g_instances)
        if (in->sessions.count(s)) {
            if (in_out) *in_out = in;
            return s;
        }
    return nullptr;
}

XrResult XRAPI_CALL CreateSession(XrInstance i, const XrSessionCreateInfo* ci, XrSession* out) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    if (ci->systemId != kSystem || !in->system_ok) return XR_ERROR_SYSTEM_INVALID;
    const XrGraphicsBindingVulkanKHR* gb = nullptr;
    for (auto* n = (const XrBaseInStructure*)ci->next; n; n = n->next)
        if (n->type == XR_TYPE_GRAPHICS_BINDING_VULKAN_KHR) gb = (const XrGraphicsBindingVulkanKHR*)n;
    if (!gb) return XR_ERROR_GRAPHICS_DEVICE_INVALID;
    auto* s = new Session();
    s->inst = in;
    s->vk_instance = gb->instance;
    s->vk_pd = gb->physicalDevice;
    s->vk_device = gb->device;
    s->queue_family = gb->queueFamilyIndex;
    s->queue_index = gb->queueIndex;
    if (!vk_load(s->vk, s->vk_instance, s->vk_device)) {
        delete s;
        return XR_ERROR_GRAPHICS_DEVICE_INVALID;
    }
    s->vk.vkGetDeviceQueue(s->vk_device, s->queue_family, s->queue_index, &s->queue);
    s->vk.vkGetPhysicalDeviceMemoryProperties(s->vk_pd, &s->memprops);
    {
        std::lock_guard<std::mutex> lk(g_mu);
        std::lock_guard<std::mutex> lk2(in->mu);
        in->sessions.insert(s);
        in->set_state(s, XR_SESSION_STATE_IDLE);
        in->set_state(s, XR_SESSION_STATE_READY);
    }
    *out = (XrSession)toH(s);
    LOG("session created (queue family %u index %u)", s->queue_family, s->queue_index);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL DestroySession(XrSession h) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    destroy_slots(s); // in-flight readbacks still copy from the swapchain images
    for (Swapchain* sc : s->swapchains) {
        for (size_t k = 0; k < sc->images.size(); k++) {
            s->vk.vkDestroyImage(s->vk_device, sc->images[k], nullptr);
            s->vk.vkFreeMemory(s->vk_device, sc->memory[k], nullptr);
        }
        delete sc;
    }
    destroy_readback(s);
    for (Space* sp : s->spaces) delete sp;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        std::lock_guard<std::mutex> lk2(in->mu);
        in->sessions.erase(s);
        // drop queued events of this session
        std::deque<XrEventDataBuffer> keep;
        for (auto& e : in->events) {
            if (e.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED &&
                ((XrEventDataSessionStateChanged*)&e)->session == h)
                continue;
            keep.push_back(e);
        }
        in->events.swap(keep);
    }
    LOG("session destroyed after %u frames (%u sent)", s->frames, s->sent);
    if (s->sent) in->link.send_msg(QXR_BYE, nullptr, 0);
    delete s;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL BeginSession(XrSession h, const XrSessionBeginInfo* bi) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    if (bi->primaryViewConfigurationType != XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO)
        return XR_ERROR_VIEW_CONFIGURATION_TYPE_UNSUPPORTED;
    std::lock_guard<std::mutex> lk(in->mu);
    if (s->running) return XR_ERROR_SESSION_RUNNING;
    s->running = true;
    in->set_state(s, XR_SESSION_STATE_SYNCHRONIZED);
    in->set_state(s, XR_SESSION_STATE_VISIBLE);
    in->set_state(s, XR_SESSION_STATE_FOCUSED);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL EndSession(XrSession h) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    if (!s->running) return XR_ERROR_SESSION_NOT_RUNNING;
    s->running = false;
    in->set_state(s, XR_SESSION_STATE_IDLE);
    if (s->exit_requested) in->set_state(s, XR_SESSION_STATE_EXITING);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL RequestExitSession(XrSession h) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    if (!s->running) return XR_ERROR_SESSION_NOT_RUNNING;
    s->exit_requested = true;
    in->set_state(s, XR_SESSION_STATE_STOPPING);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL EnumerateReferenceSpaces(XrSession h, uint32_t cap, uint32_t* count, XrReferenceSpaceType* out) {
    if (!sess_of(h)) return XR_ERROR_HANDLE_INVALID;
    return fill(cap, count, out,
                std::vector<XrReferenceSpaceType>{XR_REFERENCE_SPACE_TYPE_VIEW, XR_REFERENCE_SPACE_TYPE_LOCAL,
                                                  XR_REFERENCE_SPACE_TYPE_STAGE});
}

XrResult XRAPI_CALL CreateReferenceSpace(XrSession h, const XrReferenceSpaceCreateInfo* ci, XrSpace* out) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    if (ci->referenceSpaceType != XR_REFERENCE_SPACE_TYPE_VIEW &&
        ci->referenceSpaceType != XR_REFERENCE_SPACE_TYPE_LOCAL &&
        ci->referenceSpaceType != XR_REFERENCE_SPACE_TYPE_STAGE)
        return XR_ERROR_REFERENCE_SPACE_UNSUPPORTED;
    auto* sp = new Space();
    sp->session = s;
    sp->kind = Space::REF;
    sp->ref = ci->referenceSpaceType;
    sp->offset = from_xr(ci->poseInReferenceSpace);
    std::lock_guard<std::mutex> lk(in->mu);
    s->spaces.insert(sp);
    *out = (XrSpace)toH(sp);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL GetReferenceSpaceBoundsRect(XrSession h, XrReferenceSpaceType t, XrExtent2Df* b) {
    if (!sess_of(h)) return XR_ERROR_HANDLE_INVALID;
    if (t != XR_REFERENCE_SPACE_TYPE_STAGE) {
        b->width = b->height = 0;
        return XR_SPACE_BOUNDS_UNAVAILABLE;
    }
    b->width = 2.0f;
    b->height = 2.0f;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL CreateActionSpace(XrSession h, const XrActionSpaceCreateInfo* ci, XrSpace* out) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    Action* a = H<Action>((uint64_t)ci->action);
    std::lock_guard<std::mutex> lk(in->mu);
    if (!in->actions.count(a)) return XR_ERROR_HANDLE_INVALID;
    if (a->type != XR_ACTION_TYPE_POSE_INPUT) return XR_ERROR_ACTION_TYPE_MISMATCH;
    auto* sp = new Space();
    sp->session = s;
    sp->kind = Space::ACTION;
    sp->action = a;
    sp->subaction = ci->subactionPath;
    sp->offset = from_xr(ci->poseInActionSpace);
    s->spaces.insert(sp);
    *out = (XrSpace)toH(sp);
    return XR_SUCCESS;
}

Space* space_of(XrSpace h, Instance** in_out) {
    std::lock_guard<std::mutex> lk(g_mu);
    Space* sp = H<Space>((uint64_t)h);
    for (Instance* in : g_instances)
        for (Session* s : in->sessions)
            if (s->spaces.count(sp)) {
                *in_out = in;
                return sp;
            }
    return nullptr;
}

XrResult XRAPI_CALL DestroySpace(XrSpace h) {
    Instance* in = nullptr;
    Space* sp = space_of(h, &in);
    if (!sp) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    sp->session->spaces.erase(sp);
    delete sp;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL LocateSpace(XrSpace sh, XrSpace bh, XrTime, XrSpaceLocation* loc) {
    Instance* in = nullptr;
    Space* sp = space_of(sh, &in);
    Instance* in2 = nullptr;
    Space* base = space_of(bh, &in2);
    if (!sp || !base) return XR_ERROR_HANDLE_INVALID;
    const qxr_state st = in->link.latest();
    std::lock_guard<std::mutex> lk(in->mu);
    Pose a, b;
    loc->locationFlags = 0;
    if (space_world(in, sp, st, &a) && space_world(in, base, st, &b)) {
        loc->pose = to_xr(compose(inverse(b), a));
        loc->locationFlags = XR_SPACE_LOCATION_ORIENTATION_VALID_BIT | XR_SPACE_LOCATION_POSITION_VALID_BIT |
                             XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT | XR_SPACE_LOCATION_POSITION_TRACKED_BIT;
    } else {
        loc->pose = to_xr(Pose{});
    }
    for (auto* n = (XrBaseOutStructure*)loc->next; n; n = n->next)
        if (n->type == XR_TYPE_SPACE_VELOCITY) ((XrSpaceVelocity*)n)->velocityFlags = 0;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL LocateViews(XrSession h, const XrViewLocateInfo* li, XrViewState* vs, uint32_t cap,
                                 uint32_t* count, XrView* views) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    if (li->viewConfigurationType != XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO)
        return XR_ERROR_VIEW_CONFIGURATION_TYPE_UNSUPPORTED;
    *count = 2;
    if (cap == 0) return XR_SUCCESS;
    if (cap < 2) return XR_ERROR_SIZE_INSUFFICIENT;
    const qxr_state st = in->link.latest();
    std::lock_guard<std::mutex> lk(in->mu);
    Space* base = H<Space>((uint64_t)li->space);
    Pose b;
    const bool ok = s->spaces.count(base) && st.views[0].pose.valid && space_world(in, base, st, &b);
    vs->viewStateFlags = ok ? (XR_VIEW_STATE_ORIENTATION_VALID_BIT | XR_VIEW_STATE_POSITION_VALID_BIT |
                               XR_VIEW_STATE_ORIENTATION_TRACKED_BIT | XR_VIEW_STATE_POSITION_TRACKED_BIT)
                            : 0;
    const Pose ib = inverse(b);
    for (int e = 0; e < 2; e++) {
        const qxr_view& v = st.views[e];
        views[e].pose = to_xr(ok ? compose(ib, from_wire(v.pose)) : Pose{});
        if (v.angle_left == 0 && v.angle_right == 0) {
            views[e].fov = {-0.9f, 0.9f, 0.9f, -0.9f};
        } else {
            views[e].fov = {v.angle_left, v.angle_right, v.angle_up, v.angle_down};
        }
    }
    return XR_SUCCESS;
}

// ---- swapchains

const std::vector<int64_t> kFormats = {VK_FORMAT_R8G8B8A8_SRGB, VK_FORMAT_B8G8R8A8_SRGB, VK_FORMAT_R8G8B8A8_UNORM,
                                       VK_FORMAT_B8G8R8A8_UNORM, VK_FORMAT_D24_UNORM_S8_UINT, VK_FORMAT_D32_SFLOAT};

XrResult XRAPI_CALL EnumerateSwapchainFormats(XrSession h, uint32_t cap, uint32_t* count, int64_t* out) {
    if (!sess_of(h)) return XR_ERROR_HANDLE_INVALID;
    return fill(cap, count, out, kFormats);
}

XrResult XRAPI_CALL CreateSwapchain(XrSession h, const XrSwapchainCreateInfo* ci, XrSwapchain* out) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    if (std::find(kFormats.begin(), kFormats.end(), ci->format) == kFormats.end())
        return XR_ERROR_SWAPCHAIN_FORMAT_UNSUPPORTED;
    auto sc = std::make_unique<Swapchain>();
    sc->session = s;
    sc->info = *ci;
    sc->format = (VkFormat)ci->format;
    const bool depth = is_depth(sc->format);
    VkImageCreateInfo ici{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    ici.imageType = VK_IMAGE_TYPE_2D;
    ici.format = sc->format;
    ici.extent = {ci->width, ci->height, 1};
    ici.mipLevels = std::max(1u, ci->mipCount);
    ici.arrayLayers = std::max(1u, ci->arraySize) * std::max(1u, ci->faceCount);
    ici.samples = (VkSampleCountFlagBits)std::max(1u, ci->sampleCount);
    ici.tiling = VK_IMAGE_TILING_OPTIMAL;
    ici.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ici.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    VkImageUsageFlags u = depth ? 0 : VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    if (ci->usageFlags & XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT) u |= VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    if (ci->usageFlags & XR_SWAPCHAIN_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT)
        u |= VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
    if (ci->usageFlags & XR_SWAPCHAIN_USAGE_UNORDERED_ACCESS_BIT) u |= VK_IMAGE_USAGE_STORAGE_BIT;
    if (ci->usageFlags & XR_SWAPCHAIN_USAGE_TRANSFER_SRC_BIT) u |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    if (ci->usageFlags & XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT) u |= VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    if (ci->usageFlags & XR_SWAPCHAIN_USAGE_SAMPLED_BIT) u |= VK_IMAGE_USAGE_SAMPLED_BIT;
    if (ci->usageFlags & XR_SWAPCHAIN_USAGE_INPUT_ATTACHMENT_BIT_KHR) u |= VK_IMAGE_USAGE_INPUT_ATTACHMENT_BIT;
    if (!(u & (VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT)))
        u |= depth ? VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT : VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    ici.usage = u;
    if (ci->usageFlags & XR_SWAPCHAIN_USAGE_MUTABLE_FORMAT_BIT) ici.flags |= VK_IMAGE_CREATE_MUTABLE_FORMAT_BIT;
    if (ci->faceCount == 6) ici.flags |= VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT;
    Vk& v = s->vk;
    for (int k = 0; k < 3; k++) {
        VkImage img;
        if (v.vkCreateImage(s->vk_device, &ici, nullptr, &img) != VK_SUCCESS) {
            LOG("vkCreateImage failed (%ux%u fmt %d)", ci->width, ci->height, (int)ci->format);
            for (size_t j = 0; j < sc->images.size(); j++) {
                v.vkDestroyImage(s->vk_device, sc->images[j], nullptr);
                v.vkFreeMemory(s->vk_device, sc->memory[j], nullptr);
            }
            return XR_ERROR_RUNTIME_FAILURE;
        }
        VkMemoryRequirements mr;
        v.vkGetImageMemoryRequirements(s->vk_device, img, &mr);
        VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        mai.allocationSize = mr.size;
        mai.memoryTypeIndex = find_mem(s->memprops, mr.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (mai.memoryTypeIndex == UINT32_MAX) mai.memoryTypeIndex = find_mem(s->memprops, mr.memoryTypeBits, 0);
        VkDeviceMemory mem;
        if (v.vkAllocateMemory(s->vk_device, &mai, nullptr, &mem) != VK_SUCCESS) {
            v.vkDestroyImage(s->vk_device, img, nullptr);
            return XR_ERROR_RUNTIME_FAILURE;
        }
        v.vkBindImageMemory(s->vk_device, img, mem, 0);
        sc->images.push_back(img);
        sc->memory.push_back(mem);
    }
    // Images start in the attachment layout the app expects after acquire.
    if (ensure_readback(s, 4) && begin_cmd(s)) {
        for (VkImage img : sc->images) {
            VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
            b.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            b.newLayout = depth ? VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL
                                : VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            b.dstAccessMask = depth ? VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT
                                    : VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
            b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.image = img;
            VkImageAspectFlags asp = depth ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
            if (has_stencil(sc->format)) asp |= VK_IMAGE_ASPECT_STENCIL_BIT;
            b.subresourceRange = {asp, 0, VK_REMAINING_MIP_LEVELS, 0, VK_REMAINING_ARRAY_LAYERS};
            v.vkCmdPipelineBarrier(s->cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                                   VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);
        }
        run_once(s);
    }
    LOG("swapchain %ux%u x%u fmt %d usage 0x%llx samples %u", ci->width, ci->height, ci->arraySize,
        (int)ci->format, (unsigned long long)ci->usageFlags, ci->sampleCount);
    std::lock_guard<std::mutex> lk(in->mu);
    Swapchain* p = sc.release();
    s->swapchains.insert(p);
    *out = (XrSwapchain)toH(p);
    return XR_SUCCESS;
}

Swapchain* sc_of(XrSwapchain h, Instance** in_out) {
    std::lock_guard<std::mutex> lk(g_mu);
    Swapchain* sc = H<Swapchain>((uint64_t)h);
    for (Instance* in : g_instances)
        for (Session* s : in->sessions)
            if (s->swapchains.count(sc)) {
                *in_out = in;
                return sc;
            }
    return nullptr;
}

XrResult XRAPI_CALL DestroySwapchain(XrSwapchain h) {
    Instance* in = nullptr;
    Swapchain* sc = sc_of(h, &in);
    if (!sc) return XR_ERROR_HANDLE_INVALID;
    Session* s = sc->session;
    s->vk.vkDeviceWaitIdle(s->vk_device);
    for (size_t k = 0; k < sc->images.size(); k++) {
        s->vk.vkDestroyImage(s->vk_device, sc->images[k], nullptr);
        s->vk.vkFreeMemory(s->vk_device, sc->memory[k], nullptr);
    }
    std::lock_guard<std::mutex> lk(in->mu);
    s->swapchains.erase(sc);
    delete sc;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL EnumerateSwapchainImages(XrSwapchain h, uint32_t cap, uint32_t* count,
                                              XrSwapchainImageBaseHeader* out) {
    Instance* in = nullptr;
    Swapchain* sc = sc_of(h, &in);
    if (!sc) return XR_ERROR_HANDLE_INVALID;
    *count = (uint32_t)sc->images.size();
    if (cap == 0) return XR_SUCCESS;
    if (cap < sc->images.size()) return XR_ERROR_SIZE_INSUFFICIENT;
    auto* imgs = (XrSwapchainImageVulkanKHR*)out;
    for (size_t k = 0; k < sc->images.size(); k++) imgs[k].image = sc->images[k];
    return XR_SUCCESS;
}

XrResult XRAPI_CALL AcquireSwapchainImage(XrSwapchain h, const XrSwapchainImageAcquireInfo*, uint32_t* idx) {
    Instance* in = nullptr;
    Swapchain* sc = sc_of(h, &in);
    if (!sc) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    if (sc->acquired.size() >= sc->images.size()) return XR_ERROR_CALL_ORDER_INVALID;
    *idx = sc->next;
    sc->acquired.push_back(sc->next);
    sc->next = (sc->next + 1) % (uint32_t)sc->images.size();
    return XR_SUCCESS;
}

XrResult XRAPI_CALL WaitSwapchainImage(XrSwapchain h, const XrSwapchainImageWaitInfo*) {
    Instance* in = nullptr;
    return sc_of(h, &in) ? XR_SUCCESS : XR_ERROR_HANDLE_INVALID;
}

XrResult XRAPI_CALL ReleaseSwapchainImage(XrSwapchain h, const XrSwapchainImageReleaseInfo*) {
    Instance* in = nullptr;
    Swapchain* sc = sc_of(h, &in);
    if (!sc) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    if (sc->acquired.empty()) return XR_ERROR_CALL_ORDER_INVALID;
    sc->last_released = (int)sc->acquired.front();
    sc->acquired.pop_front();
    sc->releases++;
    return XR_SUCCESS;
}

// ---- frame loop

XrResult XRAPI_CALL WaitFrame(XrSession h, const XrFrameWaitInfo*, XrFrameState* fs) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    if (!s->running) return XR_ERROR_SESSION_NOT_RUNNING;
    float hz;
    {
        std::lock_guard<std::mutex> lk(in->link.mu);
        hz = in->link.config.refresh_hz > 1 ? in->link.config.refresh_hz : 72.0f;
    }
    const int64_t period = (int64_t)(1e9 / hz);
    int64_t now = now_ns();
    // Never faster than the headset; slower is the normal case here.
    if (s->last_wait && now < s->last_wait + period) {
        const int64_t d = s->last_wait + period - now;
        struct timespec ts{(time_t)(d / 1000000000LL), (long)(d % 1000000000LL)};
        nanosleep(&ts, nullptr);
        now = now_ns();
    }
    s->last_wait = now;
    fs->predictedDisplayTime = now + period;
    fs->predictedDisplayPeriod = period;
    fs->shouldRender = s->state == XR_SESSION_STATE_VISIBLE || s->state == XR_SESSION_STATE_FOCUSED ||
                               s->state == XR_SESSION_STATE_SYNCHRONIZED
                           ? XR_TRUE
                           : XR_FALSE;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL BeginFrame(XrSession h, const XrFrameBeginInfo*) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    if (!s->running) return XR_ERROR_SESSION_NOT_RUNNING;
    const bool discarded = s->frame_begun;
    s->frame_begun = true;
    return discarded ? XR_FRAME_DISCARDED : XR_SUCCESS;
}

XrResult XRAPI_CALL EndFrame(XrSession h, const XrFrameEndInfo* fe) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    if (!s->running) return XR_ERROR_SESSION_NOT_RUNNING;
    if (!s->frame_begun) return XR_ERROR_CALL_ORDER_INVALID;
    s->frame_begun = false;
    s->frames++;
    s->st_frames++;
    {
        const int64_t now = now_ns();
        if (!s->st_since) s->st_since = now;
        const int64_t span = now - s->st_since;
        if (span >= 5000000000ll) {
            const uint32_t sent = s->st_sent.exchange(0);
            const int64_t wait = s->st_wait.exchange(0), send = s->st_send.exchange(0);
            const double sec = span / 1e9;
            LOG("stats: GPU buffers %u sent, %u fell back (ring held)", in->link.dma_sent.exchange(0),
                in->link.dma_full.exchange(0));
            LOG("stats: game %.1f fps, sent %.1f fps (%u via shared memory), skipped %u (readback busy) "
                "%u inline for a full ring; per sent frame: record %.2f ms, gpu wait %.2f ms, copy+socket %.2f ms",
                s->st_frames / sec, sent / sec, in->link.shm_sent.exchange(0), s->st_drop_busy.exchange(0),
                in->link.shm_full.exchange(0),
                sent ? s->st_record / 1e6 / sent : 0.0, sent ? wait / 1e6 / sent : 0.0,
                sent ? send / 1e6 / sent : 0.0);
            s->st_frames = 0;
            s->st_record = 0;
            s->st_since = now;
        }
    }
    send_frame(in, s, fe);
    return XR_SUCCESS;
}

// ---- paths

XrResult XRAPI_CALL StringToPath(XrInstance i, const char* str, XrPath* out) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    if (!str || str[0] != '/') return XR_ERROR_PATH_FORMAT_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    *out = in->path(str);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL PathToString(XrInstance i, XrPath p, uint32_t cap, uint32_t* count, char* buf) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    if (p == XR_NULL_PATH || p >= in->paths.size()) return XR_ERROR_PATH_INVALID;
    return fill_str(cap, count, buf, in->paths[p]);
}

// ---- actions

XrResult XRAPI_CALL CreateActionSet(XrInstance i, const XrActionSetCreateInfo* ci, XrActionSet* out) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    auto* as = new ActionSet();
    as->inst = in;
    as->name = ci->actionSetName;
    as->priority = ci->priority;
    std::lock_guard<std::mutex> lk(in->mu);
    in->action_sets.insert(as);
    *out = (XrActionSet)toH(as);
    return XR_SUCCESS;
}

ActionSet* set_of(XrActionSet h, Instance** in_out) {
    std::lock_guard<std::mutex> lk(g_mu);
    ActionSet* as = H<ActionSet>((uint64_t)h);
    for (Instance* in : g_instances)
        if (in->action_sets.count(as)) {
            *in_out = in;
            return as;
        }
    return nullptr;
}
Action* action_of(XrAction h, Instance** in_out) {
    std::lock_guard<std::mutex> lk(g_mu);
    Action* a = H<Action>((uint64_t)h);
    for (Instance* in : g_instances)
        if (in->actions.count(a)) {
            *in_out = in;
            return a;
        }
    return nullptr;
}

XrResult XRAPI_CALL DestroyActionSet(XrActionSet h) {
    Instance* in = nullptr;
    ActionSet* as = set_of(h, &in);
    if (!as) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    for (Action* a : as->actions) {
        in->actions.erase(a);
        for (auto& kv : in->suggested) kv.second.erase(a);
        delete a;
    }
    in->action_sets.erase(as);
    delete as;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL CreateAction(XrActionSet h, const XrActionCreateInfo* ci, XrAction* out) {
    Instance* in = nullptr;
    ActionSet* as = set_of(h, &in);
    if (!as) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    if (as->attached) return XR_ERROR_ACTIONSETS_ALREADY_ATTACHED;
    auto* a = new Action();
    a->set = as;
    a->type = ci->actionType;
    a->name = ci->actionName;
    for (uint32_t k = 0; k < ci->countSubactionPaths; k++) a->subactions.push_back(ci->subactionPaths[k]);
    as->actions.push_back(a);
    in->actions.insert(a);
    *out = (XrAction)toH(a);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL DestroyAction(XrAction h) {
    Instance* in = nullptr;
    Action* a = action_of(h, &in);
    if (!a) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    auto& v = a->set->actions;
    v.erase(std::remove(v.begin(), v.end(), a), v.end());
    in->actions.erase(a);
    for (auto& kv : in->suggested) kv.second.erase(a);
    delete a;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL SuggestInteractionProfileBindings(XrInstance i,
                                                       const XrInteractionProfileSuggestedBinding* sb) {
    Instance* in = inst_of(i);
    if (!in) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    auto& m = in->suggested[sb->interactionProfile];
    m.clear();
    for (uint32_t k = 0; k < sb->countSuggestedBindings; k++) {
        Action* a = H<Action>((uint64_t)sb->suggestedBindings[k].action);
        if (!in->actions.count(a)) return XR_ERROR_HANDLE_INVALID;
        if (a->set->attached) return XR_ERROR_ACTIONSETS_ALREADY_ATTACHED;
        m[a].push_back(sb->suggestedBindings[k].binding);
    }
    LOG("bindings for %s: %u", in->str(sb->interactionProfile).c_str(), sb->countSuggestedBindings);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL AttachSessionActionSets(XrSession h, const XrSessionActionSetsAttachInfo* ai) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    if (s->actions_attached) return XR_ERROR_ACTIONSETS_ALREADY_ATTACHED;
    for (uint32_t k = 0; k < ai->countActionSets; k++) {
        ActionSet* as = H<ActionSet>((uint64_t)ai->actionSets[k]);
        if (!in->action_sets.count(as)) return XR_ERROR_HANDLE_INVALID;
        as->attached = true;
    }
    s->actions_attached = true;
    choose_profile(in);
    XrEventDataInteractionProfileChanged e{XR_TYPE_EVENT_DATA_INTERACTION_PROFILE_CHANGED};
    e.session = h;
    in->push_event(&e, sizeof e);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL GetCurrentInteractionProfile(XrSession h, XrPath top, XrInteractionProfileState* st) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    if (!s->actions_attached) return XR_ERROR_ACTIONSET_NOT_ATTACHED;
    const std::string& t = in->str(top);
    st->interactionProfile =
        (t == "/user/hand/left" || t == "/user/hand/right") ? in->profile_in_use : XR_NULL_PATH;
    return XR_SUCCESS;
}

XrResult XRAPI_CALL SyncActions(XrSession h, const XrActionsSyncInfo*) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    const qxr_state st = in->link.latest();
    std::lock_guard<std::mutex> lk(in->mu);
    if (!s->actions_attached) return XR_ERROR_ACTIONSET_NOT_ATTACHED;
    in->prev = in->cur;
    in->synced = st;
    in->synced_time = now_ns();
    in->cur.clear();
    return s->state == XR_SESSION_STATE_FOCUSED ? XR_SUCCESS : XR_SESSION_NOT_FOCUSED;
}

// Evaluates an action for a subaction path on the synced snapshot.
bool eval(Instance* in, Action* a, XrPath sub, float* v, float* v2) {
    bool active = false;
    float best = 0, best2 = 0;
    for (XrPath b : a->bindings) {
        if (!sub_matches(in, b, sub)) continue;
        float x, y;
        bool vec;
        if (!source_value(in, b, in->synced, &x, &y, &vec)) continue;
        active = true;
        if (a->type == XR_ACTION_TYPE_VECTOR2F_INPUT) {
            if (vec && x * x + y * y > best * best + best2 * best2) {
                best = x;
                best2 = y;
            }
        } else if (a->type == XR_ACTION_TYPE_BOOLEAN_INPUT) {
            if (x > 0.5f) best = 1;
        } else if (std::fabs(x) > std::fabs(best)) {
            best = x;
        }
    }
    *v = best;
    *v2 = best2;
    return active;
}

template <class F>
XrResult with_action(XrSession h, const XrActionStateGetInfo* gi, XrActionType want, F f) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    Action* a = H<Action>((uint64_t)gi->action);
    if (!in->actions.count(a)) return XR_ERROR_HANDLE_INVALID;
    if (!a->set->attached) return XR_ERROR_ACTIONSET_NOT_ATTACHED;
    if (a->type != want) return XR_ERROR_ACTION_TYPE_MISMATCH;
    float v, v2;
    const bool active = eval(in, a, gi->subactionPath, &v, &v2);
    auto key = std::make_pair(a, gi->subactionPath);
    auto& cur = in->cur[key];
    cur.v[0] = v;
    cur.v[1] = v2;
    auto it = in->prev.find(key);
    const bool changed = it != in->prev.end() && (it->second.v[0] != v || it->second.v[1] != v2);
    cur.t = changed || it == in->prev.end() ? in->synced_time : it->second.t;
    f(active, v, v2, changed, cur.t);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL GetActionStateBoolean(XrSession h, const XrActionStateGetInfo* gi, XrActionStateBoolean* st) {
    return with_action(h, gi, XR_ACTION_TYPE_BOOLEAN_INPUT, [&](bool act, float v, float, bool ch, int64_t t) {
        st->isActive = act;
        st->currentState = v > 0.5f;
        st->changedSinceLastSync = ch;
        st->lastChangeTime = t;
    });
}
XrResult XRAPI_CALL GetActionStateFloat(XrSession h, const XrActionStateGetInfo* gi, XrActionStateFloat* st) {
    return with_action(h, gi, XR_ACTION_TYPE_FLOAT_INPUT, [&](bool act, float v, float, bool ch, int64_t t) {
        st->isActive = act;
        st->currentState = v;
        st->changedSinceLastSync = ch;
        st->lastChangeTime = t;
    });
}
XrResult XRAPI_CALL GetActionStateVector2f(XrSession h, const XrActionStateGetInfo* gi,
                                            XrActionStateVector2f* st) {
    return with_action(h, gi, XR_ACTION_TYPE_VECTOR2F_INPUT, [&](bool act, float v, float v2, bool ch, int64_t t) {
        st->isActive = act;
        st->currentState = {v, v2};
        st->changedSinceLastSync = ch;
        st->lastChangeTime = t;
    });
}
XrResult XRAPI_CALL GetActionStatePose(XrSession h, const XrActionStateGetInfo* gi, XrActionStatePose* st) {
    return with_action(h, gi, XR_ACTION_TYPE_POSE_INPUT,
                       [&](bool act, float, float, bool, int64_t) { st->isActive = act; });
}

XrResult XRAPI_CALL EnumerateBoundSourcesForAction(XrSession h, const XrBoundSourcesForActionEnumerateInfo* ei,
                                                    uint32_t cap, uint32_t* count, XrPath* out) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    Action* a = H<Action>((uint64_t)ei->action);
    if (!in->actions.count(a)) return XR_ERROR_HANDLE_INVALID;
    return fill(cap, count, out, a->bindings);
}

XrResult XRAPI_CALL GetInputSourceLocalizedName(XrSession h, const XrInputSourceLocalizedNameGetInfo* gi,
                                                 uint32_t cap, uint32_t* count, char* buf) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    std::lock_guard<std::mutex> lk(in->mu);
    return fill_str(cap, count, buf, in->str(gi->sourcePath));
}

XrResult XRAPI_CALL ApplyHapticFeedback(XrSession h, const XrHapticActionInfo* hi, const XrHapticBaseHeader* hb) {
    Instance* in = nullptr;
    Session* s = sess_of(h, &in);
    if (!s) return XR_ERROR_HANDLE_INVALID;
    std::vector<qxr_haptic> out;
    {
        std::lock_guard<std::mutex> lk(in->mu);
        Action* a = H<Action>((uint64_t)hi->action);
        if (!in->actions.count(a)) return XR_ERROR_HANDLE_INVALID;
        if (a->type != XR_ACTION_TYPE_VIBRATION_OUTPUT) return XR_ERROR_ACTION_TYPE_MISMATCH;
        if (hb->type != XR_TYPE_HAPTIC_VIBRATION) return XR_SUCCESS;
        const auto* vib = (const XrHapticVibration*)hb;
        for (XrPath b : a->bindings) {
            if (!sub_matches(in, b, hi->subactionPath)) continue;
            const std::string& p = in->str(b);
            qxr_haptic q{};
            q.hand = p.compare(0, 16, "/user/hand/right") == 0 ? 1u : 0u;
            q.amplitude = vib->amplitude;
            q.frequency = vib->frequency;
            q.duration_ns = vib->duration;
            out.push_back(q);
        }
    }
    for (auto& q : out) in->link.send_msg(QXR_HAPTIC, &q, sizeof q);
    return XR_SUCCESS;
}

XrResult XRAPI_CALL StopHapticFeedback(XrSession h, const XrHapticActionInfo*) {
    return sess_of(h) ? XR_SUCCESS : XR_ERROR_HANDLE_INVALID;
}

// ---------------------------------------------------------------- dispatch

struct Entry {
    const char* name;
    PFN_xrVoidFunction fn;
};
#define E(name, fn) {name, (PFN_xrVoidFunction)fn}
const Entry kEntries[] = {
    E("xrGetInstanceProcAddr", xrGetInstanceProcAddr_),
    E("xrEnumerateApiLayerProperties", EnumerateApiLayerProperties),
    E("xrEnumerateInstanceExtensionProperties", EnumerateInstanceExtensionProperties),
    E("xrCreateInstance", CreateInstance),
    E("xrDestroyInstance", DestroyInstance),
    E("xrGetInstanceProperties", GetInstanceProperties),
    E("xrPollEvent", PollEvent),
    E("xrResultToString", ResultToString),
    E("xrStructureTypeToString", StructureTypeToString),
    E("xrGetSystem", GetSystem),
    E("xrGetSystemProperties", GetSystemProperties),
    E("xrEnumerateEnvironmentBlendModes", EnumerateEnvironmentBlendModes),
    E("xrEnumerateViewConfigurations", EnumerateViewConfigurations),
    E("xrGetViewConfigurationProperties", GetViewConfigurationProperties),
    E("xrEnumerateViewConfigurationViews", EnumerateViewConfigurationViews),
    E("xrGetVulkanInstanceExtensionsKHR", GetVulkanInstanceExtensionsKHR),
    E("xrGetVulkanDeviceExtensionsKHR", GetVulkanDeviceExtensionsKHR),
    E("xrGetVulkanGraphicsDeviceKHR", GetVulkanGraphicsDeviceKHR),
    E("xrGetVulkanGraphicsRequirementsKHR", GetVulkanGraphicsRequirementsKHR),
    E("xrConvertTimespecTimeToTimeKHR", ConvertTimespecTimeToTimeKHR),
    E("xrConvertTimeToTimespecTimeKHR", ConvertTimeToTimespecTimeKHR),
    E("xrCreateSession", CreateSession),
    E("xrDestroySession", DestroySession),
    E("xrBeginSession", BeginSession),
    E("xrEndSession", EndSession),
    E("xrRequestExitSession", RequestExitSession),
    E("xrEnumerateReferenceSpaces", EnumerateReferenceSpaces),
    E("xrCreateReferenceSpace", CreateReferenceSpace),
    E("xrGetReferenceSpaceBoundsRect", GetReferenceSpaceBoundsRect),
    E("xrCreateActionSpace", CreateActionSpace),
    E("xrLocateSpace", LocateSpace),
    E("xrDestroySpace", DestroySpace),
    E("xrEnumerateSwapchainFormats", EnumerateSwapchainFormats),
    E("xrCreateSwapchain", CreateSwapchain),
    E("xrDestroySwapchain", DestroySwapchain),
    E("xrEnumerateSwapchainImages", EnumerateSwapchainImages),
    E("xrAcquireSwapchainImage", AcquireSwapchainImage),
    E("xrWaitSwapchainImage", WaitSwapchainImage),
    E("xrReleaseSwapchainImage", ReleaseSwapchainImage),
    E("xrWaitFrame", WaitFrame),
    E("xrBeginFrame", BeginFrame),
    E("xrEndFrame", EndFrame),
    E("xrLocateViews", LocateViews),
    E("xrStringToPath", StringToPath),
    E("xrPathToString", PathToString),
    E("xrCreateActionSet", CreateActionSet),
    E("xrDestroyActionSet", DestroyActionSet),
    E("xrCreateAction", CreateAction),
    E("xrDestroyAction", DestroyAction),
    E("xrSuggestInteractionProfileBindings", SuggestInteractionProfileBindings),
    E("xrAttachSessionActionSets", AttachSessionActionSets),
    E("xrGetCurrentInteractionProfile", GetCurrentInteractionProfile),
    E("xrSyncActions", SyncActions),
    E("xrGetActionStateBoolean", GetActionStateBoolean),
    E("xrGetActionStateFloat", GetActionStateFloat),
    E("xrGetActionStateVector2f", GetActionStateVector2f),
    E("xrGetActionStatePose", GetActionStatePose),
    E("xrEnumerateBoundSourcesForAction", EnumerateBoundSourcesForAction),
    E("xrGetInputSourceLocalizedName", GetInputSourceLocalizedName),
    E("xrApplyHapticFeedback", ApplyHapticFeedback),
    E("xrStopHapticFeedback", StopHapticFeedback),
};
#undef E

XrResult XRAPI_CALL xrGetInstanceProcAddr_(XrInstance inst, const char* name, PFN_xrVoidFunction* fn) {
    if (!name || !fn) return XR_ERROR_VALIDATION_FAILURE;
    *fn = nullptr;
    const bool global = strcmp(name, "xrEnumerateInstanceExtensionProperties") == 0 ||
                        strcmp(name, "xrEnumerateApiLayerProperties") == 0 ||
                        strcmp(name, "xrCreateInstance") == 0 || strcmp(name, "xrGetInstanceProcAddr") == 0;
    if (inst == XR_NULL_HANDLE && !global) return XR_ERROR_HANDLE_INVALID;
    for (const Entry& e : kEntries)
        if (strcmp(e.name, name) == 0) {
            *fn = e.fn;
            return XR_SUCCESS;
        }
    static std::set<std::string> told;
    static std::mutex told_mu;
    {
        std::lock_guard<std::mutex> lk(told_mu);
        if (told.insert(name).second) LOG("not implemented: %s", name);
    }
    return XR_ERROR_FUNCTION_UNSUPPORTED;
}

} // namespace

EXPORT XrResult XRAPI_CALL xrNegotiateLoaderRuntimeInterface(const XrNegotiateLoaderInfo* li,
                                                              XrNegotiateRuntimeRequest* rr) {
    if (!li || !rr || li->structType != XR_LOADER_INTERFACE_STRUCT_LOADER_INFO ||
        rr->structType != XR_LOADER_INTERFACE_STRUCT_RUNTIME_REQUEST)
        return XR_ERROR_INITIALIZATION_FAILED;
    if (li->minInterfaceVersion > XR_CURRENT_LOADER_RUNTIME_VERSION ||
        li->maxInterfaceVersion < XR_CURRENT_LOADER_RUNTIME_VERSION)
        return XR_ERROR_INITIALIZATION_FAILED;
    rr->runtimeInterfaceVersion = XR_CURRENT_LOADER_RUNTIME_VERSION;
    XrVersion v = XR_MAKE_VERSION(1, 0, 34);
    if (li->maxApiVersion < v) v = li->maxApiVersion;
    rr->runtimeApiVersion = v;
    rr->getInstanceProcAddr = xrGetInstanceProcAddr_;
    LOG("loader negotiated (runtime interface %u)", (unsigned)XR_CURRENT_LOADER_RUNTIME_VERSION);
    return XR_SUCCESS;
}

EXPORT XrResult XRAPI_CALL xrGetInstanceProcAddr(XrInstance inst, const char* name, PFN_xrVoidFunction* fn) {
    return xrGetInstanceProcAddr_(inst, name, fn);
}
