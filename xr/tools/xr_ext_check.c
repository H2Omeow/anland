/* xr_ext_check — inspect the blocks an external XR provider publishes.
 *
 * The provider (on Horizon OS: app/questvr, an OpenXR bridge app) cannot create
 * files in the daemon runtime dir (/data/local/tmp/awl is SELinux
 * shell_data_file, untrusted_app cannot write there), so it writes
 * anland-xr-pose-ext and anland-xr-input-ext into its own sandbox and the
 * daemon reads them through the xr_ext_dir config key. This tool validates
 * exactly what the daemon will see: seqlock consistency, the magic words, and
 * the 250 ms freshness window the daemon applies (kPoseFreshNs).
 *
 * Build (host, glibc):
 *   cc -O2 -std=c11 -I xr/include xr/tools/xr_ext_check.c -o /tmp/xr_ext_check
 * Build (pushed to a device, e.g. with the module's toolchain):
 *   aarch64-linux-android29-clang -O2 -I xr/include xr/tools/xr_ext_check.c -o /tmp/xr_ext_check
 *
 * Usage:
 *   xr_ext_check [DIR]           one-shot report (DIR defaults to
 *                                $ANLAND_RUNTIME_DIR or /data/local/tmp/awl)
 *   xr_ext_check -w [DIR]        watch: one compact line every 250 ms
 *
 * Exit status: 0 = pose and input both present and fresh, 1 otherwise.
 *
 * On a Quest the provider's directory is app-private; pull the files first:
 *   adb exec-out run-as com.anlandnext.questvr cat files/awl/anland-xr-pose-ext > pose.bin
 *   adb exec-out run-as com.anlandnext.questvr cat files/awl/anland-xr-input-ext > input.bin
 * and point the tool at the directory holding them.
 */

#define _DEFAULT_SOURCE 1
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "anland_xr_wire.h"

/* The daemon treats a provider block as live for this long (awl_xr.cpp:
 * kPoseFreshNs); older samples fall back to the IMU/binder pose. */
#define FRESH_NS 250000000ull

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

struct mapped {
    const uint8_t* base;
    size_t len;
};

static int map_ro(const char* dir, const char* name, struct mapped* m) {
    char path[512];
    snprintf(path, sizeof(path), "%s/%s", dir, name);
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        printf("%-22s missing (%s)\n", name, strerror(errno));
        return -1;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size < ANLAND_XR_BLOCK_BYTES) {
        printf("%-22s too small (%lld bytes, need %d)\n", name,
               (long long)st.st_size, ANLAND_XR_BLOCK_BYTES);
        close(fd);
        return -1;
    }
    void* p = mmap(NULL, ANLAND_XR_BLOCK_BYTES, PROT_READ, MAP_SHARED, fd, 0);
    close(fd); /* the mapping keeps the file alive */
    if (p == MAP_FAILED) {
        printf("%-22s mmap: %s\n", name, strerror(errno));
        return -1;
    }
    m->base = (const uint8_t*)p;
    m->len = ANLAND_XR_BLOCK_BYTES;
    return 0;
}

static void unmap(struct mapped* m) {
    if (m->base) munmap((void*)m->base, m->len);
    m->base = NULL;
}

/* Copy a block out under the seqlock. Returns 0 on success, -1 when the writer
 * kept the block busy or the magic does not match (the daemon refuses both). */
static int read_pose(const struct mapped* m, struct anland_xr_pose* out, uint32_t* seq_out) {
    const struct anland_xr_pose_block* b = (const struct anland_xr_pose_block*)m->base;
    const volatile uint32_t* seq = &b->seq;
    for (int i = 0; i < 16; i++) {
        uint32_t before = anland_xr_seq_read(seq);
        if (before & 1u) continue;
        if (b->magic != ANLAND_XR_POSE_MAGIC) return -1;
        memcpy(out, &b->pose, sizeof(*out));
        uint32_t after = anland_xr_seq_read(seq);
        if (!anland_xr_seq_stable(before, after)) continue;
        if (seq_out) *seq_out = after;
        return 0;
    }
    return -1;
}

static int read_input(const struct mapped* m, struct anland_xr_input* out, uint32_t* seq_out) {
    const struct anland_xr_input_block* b = (const struct anland_xr_input_block*)m->base;
    const volatile uint32_t* seq = &b->seq;
    for (int i = 0; i < 16; i++) {
        uint32_t before = anland_xr_seq_read(seq);
        if (before & 1u) continue;
        if (b->magic != ANLAND_XR_INPUT_MAGIC) return -1;
        memcpy(out, &b->input, sizeof(*out));
        uint32_t after = anland_xr_seq_read(seq);
        if (!anland_xr_seq_stable(before, after)) continue;
        if (seq_out) *seq_out = after;
        return 0;
    }
    return -1;
}

/* A sample_ns from a pulled copy lives on the device's CLOCK_MONOTONIC, which
 * starts at that device's boot; this binary's clock starts at *this* machine's
 * boot. Comparing them across machines only produces noise, so treat an age
 * above ten minutes as "different clock", report it as unknown, and lean on the
 * pose↔input skew and the format checks instead. Run on the device for a real
 * freshness verdict. */
#define SAME_CLOCK_MAX_NS 600000000000ull

static int age_on_this_clock(uint64_t sample_ns, uint64_t* age) {
    const uint64_t now = now_ns();
    if (sample_ns == 0) {
        *age = 0;
        return 1;
    }
    if (now >= sample_ns && now - sample_ns <= SAME_CLOCK_MAX_NS) {
        *age = now - sample_ns;
        return 1;
    }
    *age = 0;
    return 0;
}

static const char* verdict(uint64_t sample_ns, int comparable, uint64_t age) {
    if (sample_ns == 0) return "never written";
    if (!comparable) return "age n/a (another boot clock)";
    return age <= FRESH_NS ? "FRESH" : "STALE (>250 ms)";
}

static const char* handedness(uint32_t i) {
    /* the OpenXR bridge publishes left=0, right=1, the same order the driver
     * uses for c[0]/c[1] */
    return i == 0 ? "left " : "right";
}

static int report(const char* dir) {
    struct mapped pm = {0}, im = {0};
    int ok = 1;
    struct anland_xr_pose pose;
    struct anland_xr_input in;
    uint32_t pseq = 0, iseq = 0;
    uint64_t pose_ns = 0, input_ns = 0;
    int comparable = 1;

    printf("dir: %s\n", dir);
    if (map_ro(dir, ANLAND_XR_POSE_EXT_FILE, &pm) == 0) {
        if (read_pose(&pm, &pose, &pseq) != 0) {
            printf("anland-xr-pose-ext  unreadable (busy seqlock or bad magic)\n");
            ok = 0;
        } else {
            uint64_t age = 0;
            const int same = age_on_this_clock(pose.sample_ns, &age);
            pose_ns = pose.sample_ns;
            if (!same) comparable = 0;
            printf("anland-xr-pose-ext  seq=%u sample_ns=%llu age=", pseq,
                   (unsigned long long)pose.sample_ns);
            if (same) printf("%.1f ms  %s\n", (double)age / 1e6, verdict(pose.sample_ns, 1, age));
            else printf("n/a (another boot clock)\n");
            printf("  quat=(%.4f %.4f %.4f %.4f) pos=(%.3f %.3f %.3f) m\n",
                   pose.quat[0], pose.quat[1], pose.quat[2], pose.quat[3],
                   pose.pos[0], pose.pos[1], pose.pos[2]);
            printf("  ipd=%.4f m tracking=%u period=%.2f ms ang_vel=(%.2f %.2f %.2f)\n",
                   pose.ipd, pose.tracking, (double)pose.period_ns / 1e6,
                   pose.ang_vel[0], pose.ang_vel[1], pose.ang_vel[2]);
            if (pose.sample_ns == 0) ok = 0;
            else if (same && age > FRESH_NS) ok = 0;
        }
        unmap(&pm);
    } else {
        ok = 0;
    }

    if (map_ro(dir, ANLAND_XR_INPUT_EXT_FILE, &im) == 0) {
        if (read_input(&im, &in, &iseq) != 0) {
            printf("anland-xr-input-ext unreadable (busy seqlock or bad magic)\n");
            ok = 0;
        } else {
            uint64_t age = 0;
            const int same = age_on_this_clock(in.sample_ns, &age);
            input_ns = in.sample_ns;
            if (!same) comparable = 0;
            printf("anland-xr-input-ext seq=%u sample_ns=%llu age=", iseq,
                   (unsigned long long)in.sample_ns);
            if (same) printf("%.1f ms  %s n=%u\n", (double)age / 1e6,
                             verdict(in.sample_ns, 1, age), in.n);
            else printf("n/a (another boot clock) n=%u\n", in.n);
            for (uint32_t i = 0; i < in.n && i < ANLAND_XR_MAX_CONTROLLERS; i++) {
                const struct anland_xr_controller* c = &in.c[i];
                printf("  %s present=%u buttons=0x%03x trigger=%.2f grip=%.2f "
                       "stick=(%.2f %.2f) pad=%.2f\n",
                       handedness(i), c->present, c->buttons, c->trigger, c->grip,
                       c->stick_x, c->stick_y, c->pad_pressed);
                printf("        quat=(%.4f %.4f %.4f %.4f) pos=(%.3f %.3f %.3f) m\n",
                       c->quat[0], c->quat[1], c->quat[2], c->quat[3],
                       c->pos[0], c->pos[1], c->pos[2]);
            }
            if (in.sample_ns == 0) ok = 0;
            else if (same && age > FRESH_NS) ok = 0;
        }
        unmap(&im);
    } else {
        ok = 0;
    }
    if (pose_ns && input_ns) {
        /* the daemon merges the input slot only when it is fresh *on the device*;
         * a large pose↔input gap means the two writers disagree about the frame
         * even when both files are individually fine */
        const double skew_ms = (double)((int64_t)(input_ns > pose_ns ? input_ns - pose_ns
                                                                    : pose_ns - input_ns)) / 1e6;
        printf("pose↔input skew: %.1f ms\n", skew_ms);
        if (comparable && skew_ms > 250.0) ok = 0;
    }
    if (!comparable) {
        printf("note: ages are compared with this machine's CLOCK_MONOTONIC. A copy\n"
               "      pulled off the headset lives on another boot clock, so freshness\n"
               "      cannot be judged here; run this on the device (root) for that.\n");
    }
    printf("%s\n", ok ? (comparable ? "verdict: the daemon would use these blocks"
                                    : "verdict: format ok, freshness unverifiable here")
                       : "verdict: the daemon would fall back (missing/stale/unreadable)");
    return ok ? 0 : 1;
}

int main(int argc, char** argv) {
    int watch = 0;
    const char* dir = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-w") || !strcmp(argv[i], "--watch")) watch = 1;
        else dir = argv[i];
    }
    if (!dir) dir = anland_xr_runtime_dir();
    if (!watch) return report(dir);

    /* compact watch line: one per 250 ms, so a provider that dies between
     * two lines is visible as the age crossing 250 ms */
    for (;;) {
        struct mapped pm = {0}, im = {0};
        struct anland_xr_pose pose;
        struct anland_xr_input in;
        uint32_t pseq = 0, iseq = 0;
        int have_p = map_ro(dir, ANLAND_XR_POSE_EXT_FILE, &pm) == 0 && read_pose(&pm, &pose, &pseq) == 0;
        int have_i = map_ro(dir, ANLAND_XR_INPUT_EXT_FILE, &im) == 0 && read_input(&im, &in, &iseq) == 0;
        if (!have_p && !have_i) {
            printf("\rno provider blocks in %s            ", dir);
        } else {
            uint64_t pa = 0, ia = 0;
            const int p_ok = have_p && age_on_this_clock(pose.sample_ns, &pa);
            const int i_ok = have_i && age_on_this_clock(in.sample_ns, &ia);
            char pb[32] = "-", ib[32] = "-";
            if (have_p) {
                if (p_ok) snprintf(pb, sizeof(pb), "%.1f ms", (double)pa / 1e6);
                else snprintf(pb, sizeof(pb), "age n/a");
            }
            if (have_i) {
                if (i_ok) snprintf(ib, sizeof(ib), "%.1f ms", (double)ia / 1e6);
                else snprintf(ib, sizeof(ib), "age n/a");
            }
            printf("\rpose %-16s %-12s | in %-16s %-12s L=%u R=%u   ",
                   pb, have_p ? verdict(pose.sample_ns, p_ok, pa) : "-",
                   ib, have_i ? verdict(in.sample_ns, i_ok, ia) : "-",
                   have_i ? in.c[0].present : 0, have_i ? in.c[1].present : 0);
        }
        fflush(stdout);
        unmap(&pm);
        unmap(&im);
        usleep(250000);
    }
    return 0;
}
