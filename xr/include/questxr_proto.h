/*
 * questxr wire protocol: questvr (Quest app, aarch64 bionic) <-> questxr (an
 * OpenXR runtime loaded by a game in the container, x86_64 glibc under FEX).
 *
 * One TCP connection. questvr listens on the container bridge address only
 * (ds-br0, 172.28.0.1 by default) so nothing is exposed on the Wi-Fi side;
 * questxr connects. Both ends are little-endian LP64, every struct below has
 * explicit padding, so the bytes are the same on both sides.
 *
 * Every message is a qxr_hdr followed by `size` payload bytes.
 *
 *   questvr -> questxr
 *     QXR_CONFIG  once after connect: eye size, refresh rate, controller set
 *     QXR_STATE   every questvr frame: views (eye poses + fovs), controllers
 *   questxr -> questvr
 *     QXR_HELLO   once after connect
 *     QXR_FRAME   every game frame: the views it was rendered with + RGBA pixels,
 *                 then the quad layers (floating panels: loading screens, overlays)
 *     QXR_HAPTIC  a vibration request
 *     QXR_BYE     the game ended its session (questvr goes back to the desktop)
 *     QXR_SHM_OFFER  a memfd ring for projection pixels is waiting on a unix
 *                 socket in the shared runtime dir (questvr's /data/local/tmp/awl
 *                 = the container's /run/anland); questvr takes the fd with
 *                 SCM_RIGHTS and answers QXR_SHM_ACCEPT
 *   questvr -> questxr (shared memory)
 *     QXR_SHM_ACCEPT whether questvr mapped the ring
 *     QXR_SLOT_FREE  questvr is done with a ring slot
 *
 *     QXR_DMA_OFFER  GPU buffers (dma-bufs) the game's GPU copies each frame's
 *                 projection into, on a unix socket like QXR_SHM_OFFER (one fd
 *                 per slot); questvr samples them with its own GPU, no CPU
 *                 touches the pixels. Answered by QXR_DMA_ACCEPT.
 *
 * Without the ring (or until it is accepted) the pixels travel inline.
 *
 * qxr_frame.shm_slot / qxr_slot_free.slot values:
 *   0                  pixels inline
 *   1..32              shared-memory ring slot (value - 1)
 *   QXR_SLOT_DMA | k | id << 16 [| QXR_SLOT_BGRA]
 *                      dma-buf slot k of the GPU ring with that id; the two
 *                      eyes stacked (eye 0 rows first), pitch_px pixels per
 *                      row, rows top first, bytes B,G,R,A when QXR_SLOT_BGRA
 *                      else R,G,B,A; given back with QXR_SLOT_FREE once
 *                      questvr's GPU is done reading it
 *
 * Poses are in questvr's reference space (stage when the headset has one,
 * otherwise local), metres, +Y up, OpenXR conventions.
 */
#ifndef QUESTXR_PROTO_H
#define QUESTXR_PROTO_H

#include <stdint.h>

#define QXR_MAGIC 0x31525851u /* "QXR1" */
#define QXR_VERSION 2u
#define QXR_PORT 47960

enum {
    QXR_HELLO = 1,
    QXR_CONFIG = 2,
    QXR_STATE = 3,
    QXR_FRAME = 4,
    QXR_HAPTIC = 5,
    QXR_BYE = 6,
    QXR_SHM_OFFER = 7,
    QXR_SHM_ACCEPT = 8,
    QXR_SLOT_FREE = 9,
    QXR_DMA_OFFER = 10,
    QXR_DMA_ACCEPT = 11,
};

#define QXR_SLOT_DMA 0x100u
#define QXR_SLOT_BGRA 0x200u

typedef struct qxr_hdr {
    uint32_t magic;
    uint32_t type;
    uint32_t size; /* payload bytes after this header */
    uint32_t seq;
} qxr_hdr;

typedef struct qxr_pose {
    float qx, qy, qz, qw;
    float px, py, pz;
    uint32_t valid; /* 1 = orientation + position usable */
} qxr_pose;

typedef struct qxr_view {
    qxr_pose pose;
    float angle_left, angle_right, angle_up, angle_down; /* radians, OpenXR XrFovf */
} qxr_view;

/* Button bits of qxr_hand.buttons. Left hand: X/Y in the A/B slots. */
#define QXR_BTN_A (1u << 0)        /* A or X click */
#define QXR_BTN_B (1u << 1)        /* B or Y click */
#define QXR_BTN_MENU (1u << 2)     /* left menu click */
#define QXR_BTN_SYSTEM (1u << 3)
#define QXR_BTN_STICK (1u << 4)    /* thumbstick click */
#define QXR_TOUCH_A (1u << 8)
#define QXR_TOUCH_B (1u << 9)
#define QXR_TOUCH_TRIGGER (1u << 10)
#define QXR_TOUCH_STICK (1u << 11)
#define QXR_TOUCH_THUMBREST (1u << 12)

typedef struct qxr_hand {
    uint32_t active; /* 1 = controller connected and tracked */
    uint32_t buttons;
    float trigger, squeeze;
    float stick_x, stick_y;
    qxr_pose grip;
    qxr_pose aim;
} qxr_hand;

typedef struct qxr_hello {
    uint32_t version;
    uint32_t pid;
    char app[64];
} qxr_hello;

typedef struct qxr_config {
    uint32_t version;
    uint32_t eye_w, eye_h; /* recommended per-eye render size */
    float refresh_hz;
    uint32_t reserved[4];
} qxr_config;

typedef struct qxr_state {
    int64_t time_ns;   /* questvr's predicted display time, its own clock */
    int64_t period_ns; /* questvr's display period */
    qxr_view views[2];
    qxr_pose head;     /* between the eyes */
    qxr_hand hands[2]; /* 0 = left, 1 = right */
} qxr_state;

/* Pixel formats of a QXR_FRAME payload. */
#define QXR_FMT_RGBA8_SRGB 0u  /* sRGB-encoded bytes, R G B A in memory */
#define QXR_FMT_RGBA8_UNORM 1u /* linear bytes, R G B A in memory */

/*
 * QXR_FRAME payload: qxr_frame, then w*h*4*2 projection bytes (none when w or
 * h is 0: the game submitted no projection layer this frame), then quad_count
 * times { qxr_quad, then w*h*4 bytes if has_pixels }. The quads listed are all
 * the quads of the frame, back to front; a quad without pixels reuses the last
 * pixels sent for its id. Ids not listed are gone.
 */
#define QXR_MAX_QUADS 8u
typedef struct qxr_frame {
    uint32_t w, h;   /* per eye; pixels are eye 0 rows then eye 1 rows, top row first */
    uint32_t format; /* QXR_FMT_* */
    uint32_t frame;  /* game frame counter */
    qxr_view views[2];
    int64_t state_time_ns; /* time_ns of the QXR_STATE the views came from (0 = unknown) */
    uint32_t quad_count;   /* <= QXR_MAX_QUADS */
    uint32_t shm_slot;     /* 0: projection pixels inline; k+1: in ring slot k (not inline) */
} qxr_frame;

typedef struct qxr_shm_offer {
    char name[64];       /* socket file name in the shared runtime dir */
    uint32_t slots;
    uint32_t reserved;
    uint64_t slot_bytes; /* slot k starts at k * slot_bytes in the memfd */
} qxr_shm_offer;

typedef struct qxr_dma_offer {
    char name[64];     /* socket file name in the shared runtime dir */
    uint32_t id;       /* ring id, 1..65535 */
    uint32_t slots;    /* fds sent on the socket, slot order */
    uint32_t w, h;     /* per eye */
    uint32_t pitch_px; /* row pitch of the w x 2h buffer */
    uint32_t reserved;
} qxr_dma_offer;

/* also the QXR_DMA_ACCEPT payload: ok, reserved = ring id */
typedef struct qxr_shm_accept {
    uint32_t ok; /* 1: mapped, use it */
    uint32_t reserved;
} qxr_shm_accept;

typedef struct qxr_slot_free {
    uint32_t slot;
    uint32_t reserved;
} qxr_slot_free;

#define QXR_QUAD_SPACE_WORLD 0u /* pose in questvr's reference space */
#define QXR_QUAD_SPACE_HEAD 1u  /* pose relative to the head (between the eyes) */
typedef struct qxr_quad {
    qxr_pose pose;
    float size_x, size_y; /* metres */
    uint32_t id;          /* stable per game swapchain */
    uint32_t w, h;        /* pixels, top row first */
    uint32_t format;      /* QXR_FMT_* */
    uint32_t eye;         /* XrEyeVisibility: 0 both, 1 left, 2 right */
    uint32_t layer_flags; /* XrCompositionLayerFlags of the game's layer */
    uint32_t space;       /* QXR_QUAD_SPACE_* */
    uint32_t has_pixels;  /* 1 = w*h*4 bytes follow */
} qxr_quad;

typedef struct qxr_haptic {
    uint32_t hand; /* 0 left, 1 right */
    float amplitude;
    float frequency; /* Hz, 0 = runtime default */
    uint32_t reserved;
    int64_t duration_ns; /* <0 = minimal pulse */
} qxr_haptic;

#ifdef __cplusplus
static_assert(sizeof(qxr_hdr) == 16, "qxr_hdr");
static_assert(sizeof(qxr_pose) == 32, "qxr_pose");
static_assert(sizeof(qxr_view) == 48, "qxr_view");
static_assert(sizeof(qxr_hand) == 88, "qxr_hand");
static_assert(sizeof(qxr_state) == 16 + 96 + 32 + 176, "qxr_state");
static_assert(sizeof(qxr_frame) == 16 + 96 + 16, "qxr_frame");
static_assert(sizeof(qxr_quad) == 32 + 8 + 32, "qxr_quad");
static_assert(sizeof(qxr_haptic) == 24, "qxr_haptic");
static_assert(sizeof(qxr_shm_offer) == 80, "qxr_shm_offer");
static_assert(sizeof(qxr_dma_offer) == 88, "qxr_dma_offer");
static_assert(sizeof(qxr_shm_accept) == 8, "qxr_shm_accept");
static_assert(sizeof(qxr_slot_free) == 8, "qxr_slot_free");
#endif

#endif /* QUESTXR_PROTO_H */
