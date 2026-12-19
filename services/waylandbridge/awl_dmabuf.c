/* awl_dmabuf.c — zwp_linux_dmabuf_v1 v3, v4 when a DRM node can be named
 * (see awl_dmabuf_setup) (registers the buffer; a commit dup's
 * its fd into the surface's frame queue, awl_surface_apply_buffer, and the
 * renderer imports the EGLImage from the queue element) */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE   /* memfd_create */
#endif
#include "awl_internal.h"

#include "single-pixel-buffer-v1-server-protocol.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <string.h>
#include <sys/mman.h>   /* memfd_create: v4 format table */
#include <sys/stat.h>   /* fstat once at buffer creation: dma-buf inode */
#include <sys/sysmacros.h>
#include <unistd.h>

/* v3 event flow: params.created(buffer); create_immed builds the buffer directly */

struct awl_dmabuf_format {
    uint32_t format;
    uint64_t modifier;
};

static const struct awl_dmabuf_format k_supported[] = {
    { AWL_FORMAT_ARGB8888, DRM_FORMAT_MOD_INVALID },
    { AWL_FORMAT_ARGB8888, DRM_FORMAT_MOD_LINEAR },
    { AWL_FORMAT_XRGB8888, DRM_FORMAT_MOD_INVALID },
    { AWL_FORMAT_XRGB8888, DRM_FORMAT_MOD_LINEAR },
};

/* wl_buffer.destroy request: destroy the resource (triggers dmabuf_buffer_destroy_handler) */
static void dmabuf_wl_buffer_destroy(struct wl_client* c, struct wl_resource* res) {
    wl_resource_destroy(res);
}

static const struct wl_buffer_interface dmabuf_buffer_iface = {
    .destroy = dmabuf_wl_buffer_destroy,
};

static void dmabuf_buffer_destroy_handler(struct wl_resource* res) {
    struct awl_buffer* b = wl_resource_get_user_data(res);
    if (!b) return;
    /* Strip the surfaces' pending/current/latched references (dispatch
     * thread). Queued frames keep their own fd dup + wrapper reference: the
     * wrapper only loses its resource here (under g_bufref_lock — a release
     * being sent from another thread finishes first) and is freed by the
     * last frame that leaves a queue. */
    awl_surface_buffer_gone(res);
    pthread_mutex_lock(&g_bufref_lock);
    b->resource = NULL;
    pthread_mutex_unlock(&g_bufref_lock);
    wl_resource_set_user_data(res, NULL);
    awl_buffer_unref(b);
}

static struct awl_buffer* dmabuf_buffer_create(struct wl_client* client,
                                               uint32_t id, uint32_t version,
                                               int fd, uint32_t w, uint32_t h,
                                               uint32_t stride, uint32_t format,
                                               uint64_t modifier) {
    if (format != AWL_FORMAT_ARGB8888 && format != AWL_FORMAT_XRGB8888) {
        LOGE("dmabuf unsupported format 0x%08x", format);
        return NULL;
    }
    struct awl_buffer* b = calloc(1, sizeof(*b));
    if (!b) return NULL;
    atomic_init(&b->refs, 1);          /* the resource's reference */
    b->dmabuf_fd = fd;                 /* take over the fd */
    struct stat st;                    /* identity once, here — the queue element
                                        * carries it, the render side compares
                                        * inodes with no per-frame fstat */
    b->ino = fstat(fd, &st) == 0 ? (uint64_t)st.st_ino : 0;
    b->modifier = modifier;
    b->width = w;
    b->height = h;
    b->stride = stride;
    b->drm_format = format;

    b->resource = wl_resource_create(client, &wl_buffer_interface,
                                     version, id);
    if (!b->resource) {
        close(fd);
        free(b);
        return NULL;
    }
    wl_resource_set_implementation(b->resource, &dmabuf_buffer_iface, b,
                                   dmabuf_buffer_destroy_handler);
    LOGD("dmabuf buffer %ux%u stride=%u fmt=%c%c%c%c mod=0x%llx fd=%d",
            w, h, stride,
            (char)(format & 0xff), (char)((format >> 8) & 0xff),
            (char)((format >> 16) & 0xff), (char)((format >> 24) & 0xff),
            (unsigned long long)modifier, fd);
    return b;
}

/* ---------------- zwp_linux_buffer_params_v1 ---------------- */

struct awl_params {
    struct wl_resource* resource;
    uint64_t modifier;
    uint32_t width, height, stride;
    uint32_t format;
    int fd;
    int has_fd, has_geometry, has_format;
};

static void params_destroy(struct wl_client* c, struct wl_resource* res) {
    struct awl_params* p = wl_resource_get_user_data(res);
    if (p && p->fd >= 0) close(p->fd);
    wl_resource_destroy(res);
}

static void params_add(struct wl_client* c, struct wl_resource* res,
                       int32_t fd, uint32_t plane_idx, uint32_t offset,
                       uint32_t stride, uint32_t modifier_hi, uint32_t modifier_lo) {
    struct awl_params* p = wl_resource_get_user_data(res);
    LOGD("params_add fd=%d plane=%u off=%u stride=%u", fd, plane_idx, offset, stride);
    if (!p) {
        close(fd);
        return;
    }
    if (plane_idx != 0) {
        LOGE("multi-plane dmabuf unsupported (plane %u)", plane_idx);
        close(fd);
        wl_resource_post_error(res,
                ZWP_LINUX_BUFFER_PARAMS_V1_ERROR_PLANE_IDX,
                "only single plane supported");
        return;
    }
    if (p->fd >= 0) close(p->fd);   /* repeated add overwrites */
    p->fd = fd;
    p->has_fd = 1;
    (void)offset;
    p->stride = stride;
    p->modifier = ((uint64_t)modifier_hi << 32) | modifier_lo;
}

static void params_create(struct wl_client* c, struct wl_resource* res,
                          int32_t width, int32_t height, uint32_t format,
                          uint32_t flags) {
    struct awl_params* p = wl_resource_get_user_data(res);
    if (!p || !p->has_fd || width <= 0 || height <= 0) {
        wl_resource_post_error(res,
                ZWP_LINUX_BUFFER_PARAMS_V1_ERROR_INVALID_WL_BUFFER,
                "incomplete dmabuf params");
        return;
    }
    struct awl_buffer* b = dmabuf_buffer_create(c, 0, 1, p->fd, width, height,
                                                p->stride, format, p->modifier);
    if (!b) {
        zwp_linux_buffer_params_v1_send_failed(res);
        return;
    }
    p->fd = -1;   /* ownership transferred; params destroyed by the client afterwards */
    p->has_fd = 0;
    zwp_linux_buffer_params_v1_send_created(res, b->resource);
}

static void params_create_immed(struct wl_client* c, struct wl_resource* res,
                                uint32_t buffer_id, int32_t width, int32_t height,
                                uint32_t format, uint32_t flags) {
    struct awl_params* p = wl_resource_get_user_data(res);
    if (!p || !p->has_fd || width <= 0 || height <= 0) {
        wl_resource_post_error(res,
                ZWP_LINUX_BUFFER_PARAMS_V1_ERROR_INVALID_WL_BUFFER,
                "incomplete dmabuf params");
        return;
    }
    struct awl_buffer* b = dmabuf_buffer_create(c, buffer_id, 1, p->fd,
                                                width, height, p->stride,
                                                format, p->modifier);
    if (!b) {
        wl_resource_post_error(res,
                ZWP_LINUX_BUFFER_PARAMS_V1_ERROR_INVALID_WL_BUFFER,
                "unsupported format");
        close(p->fd);
        p->fd = -1;
        p->has_fd = 0;
        return;
    }
    p->fd = -1;
    p->has_fd = 0;
}

static const struct zwp_linux_buffer_params_v1_interface params_iface = {
    .destroy = params_destroy,
    .add = params_add,
    .create = params_create,
    .create_immed = params_create_immed,
};

static void params_res_destroy(struct wl_resource* res) {
    struct awl_params* p = wl_resource_get_user_data(res);
    if (p) {
        if (p->fd >= 0) close(p->fd);
        free(p);
    }
}

static void dmabuf_create_params(struct wl_client* c,
                                 struct wl_resource* dmabuf_res, uint32_t id) {
    LOGD("create_params id=%u", id);
    struct wl_resource* res = wl_resource_create(
            c, &zwp_linux_buffer_params_v1_interface,
            wl_resource_get_version(dmabuf_res), id);
    struct awl_params* p = calloc(1, sizeof(*p));
    if (!res || !p) {
        if (res) wl_resource_destroy(res);
        wl_resource_post_no_memory(dmabuf_res);
        return;
    }
    p->fd = -1;
    wl_resource_set_implementation(res, &params_iface, p, params_res_destroy);
}

static void dmabuf_destroy(struct wl_client* c, struct wl_resource* res) {
    wl_resource_destroy(res);
}

/* ---- v4 feedback ----------------------------------------------------------
 * A v4 client learns the formats from a table (shared memory, 16 bytes per
 * entry: format u32, pad u32, modifier u64) plus "tranches" of indices into
 * it, and is told which DRM device the compositor uses so it can allocate on
 * the same one. Nested compositors need this: KWin 6 refuses a host that
 * stops at v3 ("zwp_linux_dmabuf_v1 v4 or newer is needed").
 *
 * This daemon has no DRM device of its own (it composites with GLES on
 * AHardwareBuffers); the device named here is only the node the guest should
 * open for GBM. Guest and daemon share the kernel, so the node's dev_t is the
 * same on both sides. One static answer: a single tranche holding every
 * entry, identical for the default and for every per-surface feedback. */
static int g_fb_table_fd = -1;
static uint32_t g_fb_table_size = 0;
static dev_t g_fb_device = 0;

static void feedback_destroy(struct wl_client* c, struct wl_resource* res) {
    wl_resource_destroy(res);
}

static const struct zwp_linux_dmabuf_feedback_v1_interface feedback_iface = {
    .destroy = feedback_destroy,
};

static void feedback_create(struct wl_client* c, struct wl_resource* dmabuf_res, uint32_t id) {
    struct wl_resource* fb = wl_resource_create(
            c, &zwp_linux_dmabuf_feedback_v1_interface,
            wl_resource_get_version(dmabuf_res), id);
    if (!fb) {
        wl_resource_post_no_memory(dmabuf_res);
        return;
    }
    wl_resource_set_implementation(fb, &feedback_iface, NULL, NULL);

    const size_t n = sizeof(k_supported) / sizeof(k_supported[0]);
    struct wl_array dev, idx;
    wl_array_init(&dev);
    wl_array_init(&idx);
    dev_t* d = wl_array_add(&dev, sizeof(dev_t));
    uint16_t* ix = wl_array_add(&idx, n * sizeof(uint16_t));
    if (!d || !ix) {
        wl_array_release(&dev);
        wl_array_release(&idx);
        wl_resource_post_no_memory(dmabuf_res);
        return;
    }
    *d = g_fb_device;
    for (size_t i = 0; i < n; i++) ix[i] = (uint16_t)i;

    zwp_linux_dmabuf_feedback_v1_send_format_table(fb, g_fb_table_fd, g_fb_table_size);
    zwp_linux_dmabuf_feedback_v1_send_main_device(fb, &dev);
    zwp_linux_dmabuf_feedback_v1_send_tranche_target_device(fb, &dev);
    zwp_linux_dmabuf_feedback_v1_send_tranche_formats(fb, &idx);
    zwp_linux_dmabuf_feedback_v1_send_tranche_flags(fb, 0);
    zwp_linux_dmabuf_feedback_v1_send_tranche_done(fb);
    zwp_linux_dmabuf_feedback_v1_send_done(fb);
    wl_array_release(&dev);
    wl_array_release(&idx);
}

static void dmabuf_get_default_feedback(struct wl_client* c, struct wl_resource* res,
                                        uint32_t id) {
    feedback_create(c, res, id);
}

static void dmabuf_get_surface_feedback(struct wl_client* c, struct wl_resource* res,
                                        uint32_t id, struct wl_resource* surface) {
    feedback_create(c, res, id);
}

/* Builds the table and resolves the device; 0 = v4 can be offered. */
static int feedback_setup(void) {
    /* ANLAND_DRM_DEVICE: node the guest allocates on, when it is not the
     * first render node (same variable name the guest side already uses) */
    const char* env = getenv("ANLAND_DRM_DEVICE");
    const char* nodes[] = {env, "/dev/dri/renderD128", "/dev/dri/card0"};
    struct stat st;
    const char* used = NULL;
    for (size_t i = 0; i < sizeof(nodes) / sizeof(nodes[0]); i++) {
        if (!nodes[i] || !nodes[i][0]) continue;
        if (stat(nodes[i], &st) == 0 && S_ISCHR(st.st_mode)) {
            used = nodes[i];
            break;
        }
    }
    if (!used) {
        LOGI("dmabuf: no DRM node to name — staying at v3 (nested KWin will not start)");
        return -1;
    }

    struct entry {
        uint32_t format;
        uint32_t pad;
        uint64_t modifier;
    };
    const size_t n = sizeof(k_supported) / sizeof(k_supported[0]);
    const size_t size = n * sizeof(struct entry);
    int fd = memfd_create("awl-dmabuf-formats", MFD_CLOEXEC);
    if (fd < 0 || ftruncate(fd, (off_t)size) != 0) {
        LOGE("dmabuf: format table: %s", strerror(errno));
        if (fd >= 0) close(fd);
        return -1;
    }
    struct entry* t = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (t == MAP_FAILED) {
        LOGE("dmabuf: format table mmap: %s", strerror(errno));
        close(fd);
        return -1;
    }
    for (size_t i = 0; i < n; i++) {
        t[i].format = k_supported[i].format;
        t[i].pad = 0;
        t[i].modifier = k_supported[i].modifier;
    }
    munmap(t, size);
    g_fb_table_fd = fd;
    g_fb_table_size = (uint32_t)size;
    g_fb_device = st.st_rdev;
    LOGI("dmabuf: v4 feedback on, device %s (%u:%u), %zu formats", used,
         (unsigned)major(st.st_rdev), (unsigned)minor(st.st_rdev), n);
    return 0;
}

static const struct zwp_linux_dmabuf_v1_interface dmabuf_iface = {
    .destroy = dmabuf_destroy,
    .create_params = dmabuf_create_params,
    .get_default_feedback = dmabuf_get_default_feedback,
    .get_surface_feedback = dmabuf_get_surface_feedback,
};

/* ---- wp_single_pixel_buffer_manager_v1 ------------------------------------
 * Nested compositors (KWin 6) give their output's main surface a one-pixel
 * buffer stretched by a viewport and put the real content in subsurfaces;
 * they refuse to start without this global.
 *
 * Every buffer in this daemon is a dma-buf that the renderer imports, so the
 * pixel becomes a real one too: a small dma-heap allocation filled with the
 * colour, registered like a client's linux-dmabuf buffer. 64x64 rather than
 * 1x1 because importers have minimum sizes and stride alignments; a uniform
 * block scales to the same result. */
#define AWL_SPB_SIDE 64

struct awl_heap_alloc {   /* linux/dma-heap.h: struct dma_heap_allocation_data */
    uint64_t len;
    uint32_t fd;
    uint32_t fd_flags;
    uint64_t heap_flags;
};
#define AWL_DMA_HEAP_IOCTL_ALLOC _IOWR('H', 0x0, struct awl_heap_alloc)

static int spb_alloc(uint32_t argb) {
    static int heap = -2;   /* dispatch thread only */
    if (heap == -2) {
        heap = open("/dev/dma_heap/system", O_RDONLY | O_CLOEXEC);
        if (heap < 0) LOGE("single-pixel: open /dev/dma_heap/system: %s", strerror(errno));
    }
    if (heap < 0) return -1;
    const size_t len = (size_t)AWL_SPB_SIDE * AWL_SPB_SIDE * 4;
    struct awl_heap_alloc a = {.len = len, .fd_flags = O_RDWR | O_CLOEXEC};
    if (ioctl(heap, AWL_DMA_HEAP_IOCTL_ALLOC, &a) != 0) {
        LOGE("single-pixel: dma-heap alloc: %s", strerror(errno));
        return -1;
    }
    uint32_t* px = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, (int)a.fd, 0);
    if (px == MAP_FAILED) {
        LOGE("single-pixel: mmap: %s", strerror(errno));
        close((int)a.fd);
        return -1;
    }
    for (size_t i = 0; i < len / 4; i++) px[i] = argb;
    munmap(px, len);
    return (int)a.fd;
}

static void spb_destroy(struct wl_client* c, struct wl_resource* res) {
    wl_resource_destroy(res);
}

static void spb_create(struct wl_client* c, struct wl_resource* res, uint32_t id,
                       uint32_t r, uint32_t g, uint32_t b, uint32_t a) {
    /* premultiplied 32-bit channels → ARGB8888 */
    const uint32_t argb = (a >> 24) << 24 | (r >> 24) << 16 | (g >> 24) << 8 | (b >> 24);
    int fd = spb_alloc(argb);
    /* dmabuf_buffer_create owns the fd from here on, also when it fails */
    if (fd < 0 || !dmabuf_buffer_create(c, id, 1, fd, AWL_SPB_SIDE, AWL_SPB_SIDE,
                                        AWL_SPB_SIDE * 4, AWL_FORMAT_ARGB8888,
                                        DRM_FORMAT_MOD_LINEAR))
        wl_resource_post_no_memory(res);
}

static const struct wp_single_pixel_buffer_manager_v1_interface spb_iface = {
    .destroy = spb_destroy,
    .create_u32_rgba_buffer = spb_create,
};

static void spb_bind(struct wl_client* client, void* data, uint32_t version, uint32_t id) {
    struct wl_resource* res = wl_resource_create(
            client, &wp_single_pixel_buffer_manager_v1_interface, 1, id);
    if (!res) {
        wl_client_post_no_memory(client);
        return;
    }
    wl_resource_set_implementation(res, &spb_iface, NULL, NULL);
}

static uint32_t g_dmabuf_version = 3;

static void dmabuf_bind(struct wl_client* client, void* data,
                        uint32_t version, uint32_t id) {
    uint32_t v = version < g_dmabuf_version ? version : g_dmabuf_version;
    struct wl_resource* res = wl_resource_create(
            client, &zwp_linux_dmabuf_v1_interface, v, id);
    wl_resource_set_implementation(res, &dmabuf_iface, NULL, NULL);
    /* from v4 on the format/modifier events are replaced by feedback and
     * must not be sent */
    if (v >= ZWP_LINUX_DMABUF_V1_GET_DEFAULT_FEEDBACK_SINCE_VERSION) return;
    for (size_t i = 0; i < sizeof(k_supported) / sizeof(k_supported[0]); i++) {
        zwp_linux_dmabuf_v1_send_format(res, k_supported[i].format);
        if (v >= ZWP_LINUX_DMABUF_V1_MODIFIER_SINCE_VERSION)
            zwp_linux_dmabuf_v1_send_modifier(
                    res, k_supported[i].format,
                    (uint32_t)(k_supported[i].modifier >> 32),
                    (uint32_t)(k_supported[i].modifier & 0xffffffff));
    }
}

void awl_dmabuf_setup(void) {
    g_dmabuf_version = feedback_setup() == 0 ? 4 : 3;
    if (!wl_global_create(g_srv.display,
                          &zwp_linux_dmabuf_v1_interface, g_dmabuf_version,
                          NULL, dmabuf_bind))
        LOGE("zwp_linux_dmabuf_v1 global create failed");
    if (!wl_global_create(g_srv.display, &wp_single_pixel_buffer_manager_v1_interface, 1,
                          NULL, spb_bind))
        LOGE("wp_single_pixel_buffer_manager_v1 global create failed");
}
