/* SPDX-License-Identifier: MIT
 * Navi48 AVD driver: creation chain, pools, command scheduling and status.
 * See include/n48avd.h for the recovered ABI. Stage "record": every call is
 * logged, pictures are reported as finished without decoding (real_decode=0).
 */
#include "n48avd.h"
#include "record.h"
#include "bridge.h"
#include "native_iokit.h"
#include "surface_iokit.h"
#include "n48enc_kernel.h"
#include "n48keep.h"
#include <objc/runtime.h>
#include <mach/mach_time.h>
#include <IOSurface/IOSurface.h>
#include <fcntl.h>
#include <os/log.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

/* ---------------- logging: a file where the sandbox allows it, else os_log */
static os_log_t lg;
static int logfd = -1;
static _Atomic uint64_t lineno;
static pthread_once_t log_once = PTHREAD_ONCE_INIT;
static _Atomic int verbose; /* the switch file was present at load: full call log */
static _Atomic int complaints;
static pthread_mutex_t log_mu = PTHREAD_MUTEX_INITIALIZER;

static int try_open(const char *path) {
    int fd = open(path, O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0644);
    struct stat st;
    if (fd >= 0 && (fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_size > (64 << 20))) {
        close(fd);
        fd = -1;
    }
    return fd;
}
static void log_init(void) {
    lg = os_log_create("com.navi48.va", "avd");
    if (!atomic_load(&verbose)) return; /* quiet mode: os_log only, no file */
#ifdef N48_RECORD_TEST_PATHS
    char path[1100] = ".tmp/record-test/blob.log";
#else
    char path[1100] = "/private/tmp/n48va-blob.log";
#endif
    logfd = try_open(path);
    if (logfd < 0) {
        char dir[1024];
        size_t n = confstr(_CS_DARWIN_USER_TEMP_DIR, dir, sizeof dir);
        if (n && n < sizeof dir) {
            snprintf(path, sizeof path, "%sn48va-blob.log", dir);
            logfd = try_open(path);
        }
    }
    os_log_error(lg, "N48AVD log: pid=%{public}d file=%{public}s", getpid(), logfd >= 0 ? path : "(os_log only)");
}
static void emit(const char *text) {
    pthread_once(&log_once, log_init);
    char line[1024];
    int n = snprintf(line, sizeof line, "N48 %d %llu %s\n", getpid(),
                     (unsigned long long)atomic_fetch_add(&lineno, 1), text);
    if (n <= 0) return;
    if ((size_t)n >= sizeof line) n = sizeof line - 1;
    if (logfd >= 0) {
        pthread_mutex_lock(&log_mu);
        ssize_t w = write(logfd, line, (size_t)n);
        pthread_mutex_unlock(&log_mu);
        if (w == n) return;
    }
    line[n - 1] = 0;
    os_log_error(lg, "%{public}s", line);
}
void n48avd_verbose(int on) { atomic_store(&verbose, on); }
/* Always logged (os_log, at most 32 lines per process): what a user needs when a video fails. */
static void n48e(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void n48e(const char *format, ...) {
    char text[400];
    va_list ap;
    va_start(ap, format);
    vsnprintf(text, sizeof text, format, ap);
    va_end(ap);
    if (atomic_load(&verbose)) emit(text);
    else if (atomic_fetch_add(&complaints, 1) < 32) {
        pthread_once(&log_once, log_init);
        os_log_error(lg, "N48VA: %{public}s", text);
    }
}
void n48t(const char *format, ...) {
    if (!atomic_load(&verbose)) return;
    char text[900];
    va_list ap;
    va_start(ap, format);
    vsnprintf(text, sizeof text, format, ap);
    va_end(ap);
    emit(text);
}
void n48b(const char *tag, uintptr_t address, size_t bytes) {
    if (!atomic_load(&verbose)) return;
    static const char hex[] = "0123456789abcdef";
    for (size_t off = 0; off < bytes; off += 256) {
        uint8_t raw[256];
        size_t n = bytes - off < 256 ? bytes - off : 256;
        char text[700];
        int used = snprintf(text, sizeof text, "B %s %llx %zx ", tag, (unsigned long long)address, off);
        if (!address || !n48_vm_read(address + off, raw, n)) {
            snprintf(text + used, sizeof text - (size_t)used, "unreadable");
            emit(text);
            return;
        }
        for (size_t i = 0; i < n; i++) {
            text[used++] = hex[raw[i] >> 4];
            text[used++] = hex[raw[i] & 15];
        }
        text[used] = 0;
        emit(text);
    }
}
static int rd(uintptr_t address, void *copy, size_t bytes) {
    if (!address) return 0;
    for (size_t off = 0; off < bytes; off += 512) { /* n48_vm_read takes at most 512 bytes (0.5.6: 512 a step, was 256) */
        size_t n = bytes - off < 512 ? bytes - off : 512;
        if (!n48_vm_read(address + off, (uint8_t *)copy + off, n)) return 0;
    }
    return 1;
}
static uint64_t rd64(uintptr_t a) { uint64_t v = 0; rd(a, &v, 8); return v; }
static uint32_t rd32(uintptr_t a) { uint32_t v = 0; rd(a, &v, 4); return v; }

/* ---------------- capability object (static, process lifetime) */
#define N48_BANDWIDTH UINT64_C(0x7F800000) /* 8192 x 4352 x 60 (kernel 0.1.170, HEVC 8K; was 4096 x 2304 x 120, which it exceeds); fits the u32 replies */
static struct n48_avd_engine_cap eng_vcn, eng_gfx;
static struct n48_avd_function_cap fn_h264, fn_target, fn_chain, fn_pp, fn_hevc, fn_vp9, fn_chain_hevc, fn_enc264, fn_enc265;
static const struct n48_avd_engine_cap *engines[2];
static const struct n48_avd_function_cap *functions[9];
static struct n48_avd_capability_root root;
static pthread_once_t caps_once = PTHREAD_ONCE_INIT;
static void caps_init(void) {
    /* AMD's VCN numbering. AppleGVA takes the post-process engine from the
     * kind 2 / subtype 0x10 function (fn_pp, engine 1); without such a function
     * it looks up engine 0 and passes a NULL name to strcmp (card crash, run r1). */
    eng_vcn.id = 4;
    strcpy(eng_vcn.name, "vcn0 engine");
    eng_vcn.bandwidth88 = N48_BANDWIDTH;
    eng_gfx.id = 1;
    strcpy(eng_gfx.name, "graphics engine");
    eng_gfx.bandwidth88 = UINT64_C(0x500000000);
    fn_h264.kind = 1;
    fn_h264.subtype = 8;
    fn_h264.engine_id = 4;
    fn_h264.bandwidth18 = fn_h264.bandwidth20 = N48_BANDWIDTH;
    fn_h264.input_count = 1;
    fn_h264.inputs[0] = (struct n48_avd_format){0x72617762 /* rawb */, 1};
    fn_h264.output_count = 1;
    fn_h264.outputs[0] = (struct n48_avd_format){0x4e563132 /* NV12 */, 1};
    fn_h264.buddy = &fn_target;
    fn_target.kind = 0x10;
    fn_target.subtype = 1;
    fn_target.engine_id = 4;
    fn_target.bandwidth18 = fn_target.bandwidth20 = N48_BANDWIDTH;
    fn_target.input_count = 1;
    fn_target.inputs[0] = (struct n48_avd_format){0x4e563132, 1};
    fn_target.output_count = 1;
    fn_target.outputs[0] = (struct n48_avd_format){0x4e563132, 1};
    /* AppleGVA's function finder walks kind 0x80 records (subtype 1/2/4/8) and
     * takes the codec from their buddy: AMD records 9..18 (rawb in / rawb out). */
    fn_chain.kind = 0x80;
    fn_chain.subtype = 1;
    fn_chain.engine_id = 4;
    fn_chain.bandwidth18 = fn_chain.bandwidth20 = N48_BANDWIDTH;
    fn_chain.input_count = 1;
    fn_chain.inputs[0] = (struct n48_avd_format){0x72617762, 1};
    fn_chain.output_count = 1;
    fn_chain.outputs[0] = (struct n48_avd_format){0x72617762, 1};
    fn_chain.buddy = &fn_h264;
    /* AMD record 21 (its DitherImage): AppleGVA requires a kind 2 / subtype
     * 0x10 function that outputs the wanted format (card run r5, error 13). */
    fn_pp.kind = 2;
    fn_pp.subtype = 0x10;
    fn_pp.engine_id = 1;
    fn_pp.bandwidth18 = fn_pp.bandwidth20 = UINT64_C(0x500000000);
    fn_pp.input_count = 1;
    fn_pp.inputs[0] = (struct n48_avd_format){0x4e563132, 1};
    fn_pp.output_count = 1;
    fn_pp.outputs[0] = (struct n48_avd_format){0x4e563132, 1};
    engines[0] = &eng_vcn;
    engines[1] = &eng_gfx;
    functions[0] = &fn_h264;
    functions[1] = &fn_chain;
    functions[2] = &fn_target;
    functions[3] = &fn_pp;
    root.engine_count = 2;
    root.engines = engines;
    root.function_count = 4;
    /* Further codecs (AppleGVA codec code -> subtype: 0x20 -> 0x400 HEVC, 0x80 -> 0x1000 VP9). Published only in
     * RECORD mode (switch text "create") until their decode exists: every picture is logged, nothing is decoded. */
    /* HEVC (card run h2: with a kind 1 / subtype 0x400 record alone AppleGVA stops at "Couldn't set the stream
     * resolution"). The AMD table pairs its kind 0x80 chain records with decode records 0 (H.264), 5 (subtype 0x800:
     * HEVC, outputs NV12 / x420 / 420f / xf20), 1, 2, 3; never with record 4 (subtype 0x400). So HEVC = subtype 0x800 with
     * its own chain record. Only the 8-bit output formats are offered. */
    fn_hevc = fn_h264;
    fn_hevc.subtype = 0x800;
    fn_hevc.output_count = 4; /* AMD's record 5: NV12, x420, 420f, xf20 (the 10-bit formats serve Main10) */
    fn_hevc.outputs[1] = (struct n48_avd_format){0x78343230 /* x420 */, 1};
    fn_hevc.outputs[2] = (struct n48_avd_format){0x34323066 /* 420f */, 1};
    fn_hevc.outputs[3] = (struct n48_avd_format){0x78663230 /* xf20 */, 1};
    fn_chain_hevc = fn_chain;
    fn_chain_hevc.buddy = &fn_hevc;
    functions[6] = &fn_chain_hevc;
    fn_vp9 = fn_h264;
    fn_vp9.subtype = 0x1000;
    /* 0.5.7: VP9 profile 2 (10-bit, YouTube HDR). AppleGVA asks the VP9 function for 'x420' ("matchFunctionOutputFormat no match
     * ... (x420)" with NV12 alone); the same four outputs as the HEVC record. A kernel before 0.0.998 refuses the 10-bit session
     * at the creation below, so VideoToolbox decodes that stream in software as before. */
    fn_vp9.output_count = 4;
    fn_vp9.outputs[1] = (struct n48_avd_format){0x78343230 /* x420 */, 1};
    fn_vp9.outputs[2] = (struct n48_avd_format){0x34323066 /* 420f */, 1};
    fn_vp9.outputs[3] = (struct n48_avd_format){0x78663230 /* xf20 */, 1};
    functions[4] = &fn_vp9;
    functions[5] = &fn_hevc;
    /* ENCODE (17 Nov): AMD's records 25 / 40 = kind 0x20 / subtype 0x800 (H.264 encode: NV12 in, rawb out, no buddy);
     * AppleGVA's Branch_Encoder1_AMD2::createVCE takes exactly this record. Published only inside VTEncoderXPCService
     * (n48avd_publish), where no decoder runs. */
    fn_enc264.kind = 0x20;
    fn_enc264.subtype = 0x800;
    fn_enc264.engine_id = 4;
    fn_enc264.bandwidth18 = fn_enc264.bandwidth20 = N48_BANDWIDTH;
    fn_enc264.input_count = 1;
    fn_enc264.inputs[0] = (struct n48_avd_format){0x4e563132 /* NV12 */, 1};
    fn_enc264.output_count = 1;
    fn_enc264.outputs[0] = (struct n48_avd_format){0x72617762 /* rawb */, 1};
    functions[7] = &fn_enc264;
    /* HEVC ENCODE: AMD's records 26 / 39 = kind 0x20 / subtype 0x1000. */
    fn_enc265 = fn_enc264;
    fn_enc265.subtype = 0x1000;
    functions[8] = &fn_enc265;
    root.functions = functions;
}

/* ---------------- driver objects */
#define DRV_MAGIC UINT64_C(0x4e34384156444452) /* N48AVDDR */
#define CTX_MAGIC UINT64_C(0x4e34384156444358) /* N48AVDCX */
#define REF_MAGIC UINT64_C(0x4e34384156445243) /* N48AVDRC */
#define RING 1024u
struct pool {
    uint32_t live, type, count;
    size_t bytes;
    void *addr[32];
};
struct drv;
struct refcon {
    uint64_t magic;
    struct drv *drv;
    uintptr_t cmd;
    uint32_t done, status;
    uint64_t serial;
};
struct ctx {
    uint64_t magic;
    struct drv *drv;
    struct n48_avd_function_info info;
    uint64_t pictures, failures;
    uint64_t hevc_n, hevc_us, hevc_max_us, hevc_slow, hevc_kernel_us; /* per-context HEVC decode timing, logged at delete */
    uint64_t hevc_call_us, hevc_call_max_us, hevc_wait_us, hevc_wait_max_us, hevc_outside_max_us; /* call = kernel round trip, wait = its turn queue, outside = bridge time around the call */
    pthread_mutex_t mu;
    struct n48_bridge *bridge; /* real decode: parser + kernel VCN session */
    struct n48_h264 *dry;      /* record mode: parser only */
    struct n48_vp9 *dry_vp9;
    struct n48_hevc *dry_hevc;
    uint8_t *hevc_buf;         /* copies of AppleGVA's parsed SPS / PPS / slice header */
    int have_params;
    struct n48_sps_in sps;
    struct n48_pps_in pps;
    /* H.264 ENCODE context (kind 0x20 / subtype 0x800) */
    struct n48e_session enc;       /* kernel encode session (connected at CreateContexts, created at the first picture) */
    struct n48e_stream enc_stream;
    int enc_open, enc_fake;        /* enc_fake: development switch /private/tmp/n48va-enc-fake = software-made gray pictures */
    uint32_t enc_index, enc_keys;
    uint64_t enc_frames, enc_bytes, enc_us;
    uint8_t *enc_out;              /* one access unit with start codes */
    /* HEVC ENCODE context (kind 0x20 / subtype 0x1000): the plug-in's parsed parameter sets (handed over when they change) */
    uintptr_t hev_sps, hev_pps;
    int32_t hev_prev_frame, hev_prev_poc;
};
struct drv {
    uint64_t magic;
    int real_decode;
    pthread_mutex_t mu;
    struct pool bitstream[2], pixel[1];
    uint64_t window_q;
    uint32_t window_d;
    uint32_t ring_next;
    uint64_t serial, pictures, enc_frames;
    uint32_t fail_status, fail_from; /* dev: /private/tmp/n48va-fail "STATUS FROM" */
    struct refcon ring[RING];
};
static _Atomic int real_mode;

static struct drv *drv_of(void *p) {
    struct drv *d = p;
    return d && d->magic == DRV_MAGIC ? d : NULL;
}
static void pool_free(struct pool *p) {
    for (uint32_t i = 0; i < p->count && i < 32; i++)
        if (p->addr[i]) munmap(p->addr[i], p->bytes);
    memset(p, 0, sizeof *p);
}
static int pool_alloc(struct pool *p, uint32_t type, size_t bytes, uint32_t count) {
    pool_free(p);
    size_t page = (size_t)getpagesize();
    bytes = (bytes + page - 1) & ~(page - 1);
    if (!bytes || bytes > (256u << 20) || !count || count > 32) return 0;
    for (uint32_t i = 0; i < count; i++) {
        void *m = mmap(NULL, bytes, PROT_READ | PROT_WRITE, MAP_ANON | MAP_PRIVATE, -1, 0);
        if (m == MAP_FAILED) {
            p->count = i;
            p->bytes = bytes;
            pool_free(p);
            return 0;
        }
        p->addr[i] = m;
    }
    p->live = 1;
    p->type = type;
    p->count = count;
    p->bytes = bytes;
    return 1;
}

static int create_driver(void **out, const struct n48_avd_driver_create *args) {
    n48t("CreateDriver out=%p args=%p", (void *)out, (void *)args);
    n48b("CreateDriver.args", (uintptr_t)args, 16);
    if (!out || !args || !args->accelerator) return 5;
    struct drv *d = calloc(1, sizeof *d);
    if (!d) return 7;
    d->magic = DRV_MAGIC;
    d->real_decode = atomic_load(&real_mode);
    if (atomic_load(&verbose)) {
        FILE *f = fopen("/private/tmp/n48va-fail", "r");
        if (f) {
            unsigned a = 0, b = 0;
            if (fscanf(f, "%u %u", &a, &b) >= 1) { d->fail_status = a; d->fail_from = b; }
            fclose(f);
            n48t("failure injection: status %u from picture %u", d->fail_status, d->fail_from);
        }
    }
    pthread_mutex_init(&d->mu, NULL);
    *out = d;
    n48t("CreateDriver -> 0 driver=%p real=%d", (void *)d, d->real_decode);
    return 0;
}
static int delete_driver(void *driver) {
    struct drv *d = drv_of(driver);
    n48t("DeleteDriver driver=%p ok=%d", driver, d != NULL);
    if (!d) return 5;
    pool_free(&d->bitstream[0]);
    pool_free(&d->bitstream[1]);
    pool_free(&d->pixel[0]);
    d->magic = 0;
    pthread_mutex_destroy(&d->mu);
    free(d);
    return 0;
}

static int create_contexts(void *driver, struct n48_avd_context_create *init) {
    struct drv *d = drv_of(driver);
    n48t("CreateContexts driver=%p init=%p", driver, (void *)init);
    n48b("CreateContexts.init", (uintptr_t)init, 16);
    if (!d || !init) return 5;
    struct n48_avd_context_info *info = init->info;
    if (!info) return 5;
    n48b("CreateContexts.info", (uintptr_t)info, 24);
    for (uint32_t i = 0; i < info->count; i++) info->contexts[i] = NULL;
    for (uint32_t i = 0; i < info->count; i++) {
        struct n48_avd_function_info *f = info->functions[i];
        n48b("CreateContexts.function", (uintptr_t)f, 0x40);
        /* Sizes the kernel service cannot decode are refused HERE: a failed creation makes VideoToolbox use its
         * software decoder; a failure at the first picture would only give broken frames (AppleGVA ignores it). */
        /* 0.6.x (kernel 0.1.170): HEVC up to 8192x4352; the probe below then needs a kernel that says N48V_FLAG_HUGE. */
        const uint32_t max_w = f && f->subtype == 0x800 ? 8192u : 4096u, max_h = f && f->subtype == 0x800 ? 4352u : 2304u;
        if (f && f->kind == 1 && (f->width < 16 || f->width > max_w || f->height < 16 || f->height > max_h ||
                                  ((f->width | f->height) & 1))) {
            n48e("CreateContexts: %ux%u is outside the hardware decoder's range: refusing (software decode)", f->width, f->height);
            for (uint32_t k = 0; k < i; k++) { free(info->contexts[k]); info->contexts[k] = NULL; }
            return 10;
        }
        struct ctx *c = calloc(1, sizeof *c);
        if (!c || !f) {
            free(c);
            n48t("CreateContexts -> 10 (context %u)", i);
            return 10;
        }
        c->magic = CTX_MAGIC;
        c->drv = d;
        c->info = *f;
        pthread_mutex_init(&c->mu, NULL);
        if (f->kind == 0x20 && (f->subtype == 0x800 || f->subtype == 0x1000) && d->real_decode) {
            /* ENCODE: the kernel must have the encode service (Bringup 0.0.955+); refused here otherwise, so that
             * VideoToolbox reports "no hardware encoder" instead of failing at the first frame. */
            c->enc_fake = access("/private/tmp/n48va-enc-fake", F_OK) == 0;
            const int rc = c->enc_fake ? N48E_OK : n48e_connect(&c->enc);
            if (rc != N48E_OK || f->width < 128 || f->width > 4096 || f->height < 128 || f->height > 2304) {
                n48e("CreateContexts: no hardware %s encoder for %ux%u (rc %d, service flags 0x%x): refusing", f->subtype == 0x800 ? "H.264" : "HEVC", f->width, f->height, rc, c->enc.last_flags);
                n48e_close(&c->enc);
                pthread_mutex_destroy(&c->mu);
                free(c);
                for (uint32_t k = 0; k < i; k++) { free(info->contexts[k]); info->contexts[k] = NULL; }
                return 10;
            }
        }
        if (f->kind == 1 && d->real_decode) { /* the kernel connection is part of creating the decoder */
            struct n48_io io = n48_iokit_transport();
            c->bridge = n48_bridge_new(&io);
            int rc = c->bridge ? n48_bridge_connect(c->bridge) : N48_ERROR;
            /* VP9: the kernel session is created here, so a kernel without VP9 (before 0.0.939) refuses the creation. */
            if (rc == N48_OK && f->subtype == 0x1000) rc = n48_bridge_start_vp9(c->bridge, f->width, f->height,
                f->output.fourcc == 0x78343230u /* 'x420' */ || f->output.fourcc == 0x78663230u /* 'xf20' */);
            /* HEVC: the session is created at the first picture (its buffering comes from the SPS); a kernel before
             * 0.0.941 says so in its status flags and the creation is refused here. */
            else if (rc == N48_OK && f->subtype == 0x800) rc = (n48_bridge_service_flags(c->bridge) & N48V_FLAG_HEVC) ? N48_OK : N48_UNSUPPORTED;
            else if (rc == N48_OK && f->subtype != 8) rc = N48_UNSUPPORTED;
            /* 0.4.5 (17 Nov 2026: VLC showed a green picture): H.264 and HEVC make their kernel session at the first picture.
             * When the service has no room then (4 sessions, or its memory budget: a second 4K film beside Edge's), nothing
             * can be done any more. So the room is tried NOW with a session of this size and usual buffering (H.264: 4
             * reference frames; HEVC: 5), and a refusal refuses the decoder: VideoToolbox then decodes in software. */
            if (rc == N48_OK && (f->subtype == 8 || f->subtype == 0x800)) {
                const int big = (uint64_t)f->width * f->height > 1920u * 1088u;
                const int ten = f->output.fourcc == 0x78343230u /* 'x420' */ || f->output.fourcc == 0x78663230u /* 'xf20' */;
                const struct n48v_create probe = f->subtype == 8 ?
                    (struct n48v_create){N48V_VERSION, 1, f->width, f->height, 100, big ? 51 : 41, 5, 0} :
                    (struct n48v_create){N48V_VERSION, N48V_CODEC_HEVC, f->width, f->height, ten ? 2 : 1, 0, 6, 0};
                rc = n48_bridge_probe(c->bridge, &probe);
                if (rc != N48_OK) n48e("CreateContexts: the kernel decoder service has no room for a %ux%u %s session now (rc %d)", f->width, f->height,
                                       f->subtype == 8 ? "H.264" : ten ? "HEVC 10-bit" : "HEVC", rc);
            }
            if (rc != N48_OK) {
                n48e("CreateContexts: no kernel decode session available (rc %d): refusing (software decode)", rc);
                if (c->bridge) n48_bridge_free(c->bridge);
                pthread_mutex_destroy(&c->mu);
                free(c);
                for (uint32_t k = 0; k < i; k++) { /* earlier contexts of this call */
                    struct ctx *e = info->contexts[k];
                    if (e && e->bridge) n48_bridge_free(e->bridge);
                    free(e);
                    info->contexts[k] = NULL;
                }
                return 10;
            }
        }
        info->contexts[i] = c;
        n48t("CreateContexts[%u] kind=%x subtype=%llx engine=%u %ux%u in=%x out=%x ctx=%p", i, f->kind,
             (unsigned long long)f->subtype, f->engine_id, f->width, f->height, f->input.fourcc,
             f->output.fourcc, (void *)c);
    }
    init->capabilities = &root;
    n48t("CreateContexts -> 0");
    return 0;
}
static void hevc_timing_say(const struct ctx *c, const char *when) {
    pthread_once(&log_once, log_init);
    os_log_error(lg, "N48VA: HEVC session %p %ux%u %{public}s: %llu pictures, avg %llu us (kernel %llu, call %llu, turn wait %llu), worst %llu us (call %llu, turn wait %llu, outside call %llu), %llu over 33 ms",
                 (const void *)c, c->info.width, c->info.height, when, (unsigned long long)c->hevc_n, (unsigned long long)(c->hevc_us / c->hevc_n),
                 (unsigned long long)(c->hevc_kernel_us / c->hevc_n), (unsigned long long)(c->hevc_call_us / c->hevc_n), (unsigned long long)(c->hevc_wait_us / c->hevc_n),
                 (unsigned long long)c->hevc_max_us, (unsigned long long)c->hevc_call_max_us, (unsigned long long)c->hevc_wait_max_us,
                 (unsigned long long)c->hevc_outside_max_us, (unsigned long long)c->hevc_slow);
}
static int delete_contexts(void *driver, struct { uint32_t count, pad; void **contexts; } *list) {
    struct drv *d = drv_of(driver);
    n48t("DeleteContexts driver=%p list=%p", driver, (void *)list);
    if (!d || !list) return 5;
    for (uint32_t i = 0; i < list->count; i++) {
        struct ctx *c = list->contexts ? list->contexts[i] : NULL;
        n48t("DeleteContexts[%u] ctx=%p", i, (void *)c);
        if (c && c->magic == CTX_MAGIC) {
            pthread_mutex_lock(&c->mu);
            if (c->bridge) n48t("DeleteContexts[%u] bridge free rc=%d pictures=%llu failures=%llu", i,
                                n48_bridge_free(c->bridge), (unsigned long long)c->pictures,
                                (unsigned long long)c->failures);
            if (c->hevc_n) hevc_timing_say(c, "done");
            if (c->info.kind == 0x20) {
                n48t("DeleteContexts[%u] encoder: %llu frames, %llu bytes, %.2f ms per frame, %llu keep-awake pulses", i, (unsigned long long)c->enc_frames, (unsigned long long)c->enc_bytes,
                     c->enc_frames ? (double)c->enc_us / (double)c->enc_frames / 1000.0 : 0.0, (unsigned long long)n48keep_pulses());
                n48e_close(&c->enc);
                free(c->enc_out);
            }
            n48_h264_free(c->dry);
            n48_vp9_free(c->dry_vp9);
            n48_hevc_free(c->dry_hevc);
            free(c->hevc_buf);
            c->magic = 0;
            pthread_mutex_unlock(&c->mu);
            pthread_mutex_destroy(&c->mu);
            free(c);
        }
    }
    return 0;
}

static int get_bitstream_info(void *driver, uint8_t *info) {
    n48t("GetBitstreamBufferInfo driver=%p info=%p", driver, (void *)info);
    n48b("GetBitstreamBufferInfo.in", (uintptr_t)info, 0x40);
    if (!drv_of(driver) || !info) return 5;
    uint32_t kind, flag;
    memcpy(&kind, info, 4);
    memcpy(&flag, info + 0xc, 4);
    if (kind != 1 && kind != 2 && kind != 0x80) return 1;
    if (flag == 1) return 1;
    const uint32_t out[6] = {0x40, 0x80, 0, 0, 0, 0x80};
    memcpy(info + 0x1c, out, sizeof out);
    n48t("GetBitstreamBufferInfo -> 0");
    return 0;
}
static int allocate_bitstream(void *driver, uint8_t *info) {
    struct drv *d = drv_of(driver);
    n48t("AllocateBitstreamBufferPool driver=%p info=%p", driver, (void *)info);
    n48b("AllocateBitstreamBufferPool.in", (uintptr_t)info, 0x40);
    if (!d || !info) return 5;
    uint32_t type, size, count;
    void **out;
    memcpy(&type, info, 4);
    memcpy(&size, info + 8, 4);
    memcpy(&count, info + 0x14, 4);
    memcpy(&out, info + 0x18, 8);
    if (type != 0 && type != 0x16 && type != 5) return 5;
    if (!out || !count || count > 32) return 5;
    struct pool *p = &d->bitstream[type == 5];
    if (!pool_alloc(p, type, size, count)) return 7;
    for (uint32_t i = 0; i < count; i++) out[i] = p->addr[i];
    n48t("AllocateBitstreamBufferPool -> 0 type=%u size=%u count=%u first=%p", type, size, count, p->addr[0]);
    return 0;
}
static int free_bitstream(void *driver, uint32_t type) {
    struct drv *d = drv_of(driver);
    n48t("FreeBitstreamBufferPool driver=%p type=%u", driver, type);
    if (!d || (type != 0 && type != 0x16 && type != 5)) return 5;
    pool_free(&d->bitstream[type == 5]);
    return 0;
}

static uint32_t up256(uint32_t v) { return (v + 255u) & ~255u; }
static int get_pixel_info(void *driver, uint8_t *info) {
    n48t("GetPixelBufferInfo driver=%p info=%p", driver, (void *)info);
    n48b("GetPixelBufferInfo.in", (uintptr_t)info, 0x48);
    if (!drv_of(driver) || !info) return 5;
    uint32_t kind, sub, flag, w, h, fourcc, planes;
    uint32_t *pw, *ph, *pp, *pa;
    memcpy(&kind, info, 4);
    memcpy(&sub, info + 4, 4);
    memcpy(&flag, info + 0xc, 4);
    memcpy(&w, info + 0x10, 4);
    memcpy(&h, info + 0x14, 4);
    memcpy(&fourcc, info + 0x18, 4);
    memcpy(&planes, info + 0x20, 4);
    memcpy(&pw, info + 0x28, 8);
    memcpy(&ph, info + 0x30, 8);
    memcpy(&pp, info + 0x38, 8);
    memcpy(&pa, info + 0x40, 8);
    int known = (kind == 1 && sub == 8) || (kind == 0x80 && (sub == 1 || sub == 2)) || (kind == 0x10 && sub == 1) ||
                (kind == 2 && sub == 0x10) ||
                (kind == 1 && (sub == 0x400 || sub == 0x1000) && !atomic_load(&real_mode));
    if (!known) { n48t("GetPixelBufferInfo -> 1 (kind %x subtype %x)", kind, sub); return 1; }
    if ((kind == 1 || kind == 0x80) && !flag) { n48t("GetPixelBufferInfo -> 5 (flag 0)"); return 5; }
    if (fourcc != 0x4e563132 || planes != 2 || !pw || !ph || !pp || !pa) {
        n48t("GetPixelBufferInfo -> 3 (fourcc %x planes %u)", fourcc, planes);
        return 3;
    }
    pw[0] = w;
    ph[0] = (h + 15u) & ~15u;
    pp[0] = up256(w);
    pa[0] = 256;
    pw[1] = w >> 1;
    ph[1] = ph[0] >> 1;
    pp[1] = up256(w);
    pa[1] = 256;
    n48t("GetPixelBufferInfo -> 0 %ux%u pitch=%u", w, ph[0], pp[0]);
    return 0;
}
static int allocate_pixel(void *driver, uint8_t *info) {
    struct drv *d = drv_of(driver);
    n48t("AllocatePixelBufferPool driver=%p info=%p", driver, (void *)info);
    n48b("AllocatePixelBufferPool.in", (uintptr_t)info, 0x20);
    if (!d || !info) return 5;
    uint32_t type, a, b, count;
    uintptr_t *entries;
    memcpy(&type, info, 4);
    memcpy(&a, info + 8, 4);
    memcpy(&b, info + 0xc, 4);
    memcpy(&count, info + 0x10, 4);
    memcpy(&entries, info + 0x18, 8);
    if ((type != 0xe && type != 0x1b) || !entries || !count || count > 32) return 5;
    n48b("AllocatePixelBufferPool.entries", (uintptr_t)entries, (size_t)count * 0x38);
    for (uint32_t i = 0; i < count; i++)
        if (!entries[6 + 7 * (size_t)i]) return 5;
    if (!pool_alloc(&d->pixel[0], type, (size_t)a * b, count)) return 7;
    for (uint32_t i = 0; i < count; i++) *(void **)entries[6 + 7 * (size_t)i] = d->pixel[0].addr[i];
    n48t("AllocatePixelBufferPool -> 0 type=%u bytes=%u count=%u", type, a * b, count);
    return 0;
}
static int free_pixel(void *driver, uint32_t type) {
    struct drv *d = drv_of(driver);
    n48t("FreePixelBufferPool driver=%p type=%u", driver, type);
    if (!d || (type != 0xe && type != 0x1b)) return 5;
    pool_free(&d->pixel[0]);
    return 0;
}

/* ---------------- commands */
static void surface_note(const char *tag, uintptr_t value) {
    IOSurfaceRef s = (IOSurfaceRef)value;
    if (!s) { n48t("%s surface=NULL", tag); return; }
    uint64_t probe;
    if (!rd(value, &probe, 8)) { n48t("%s surface=%p unreadable", tag, (void *)s); return; }
    if (CFGetTypeID(s) != IOSurfaceGetTypeID()) { n48t("%s %p is not an IOSurface", tag, (void *)s); return; }
    n48t("%s surface=%p id=%u %zux%zu fmt=%x planes=%zu p0=%zux%zu bpr=%zu p1=%zux%zu bpr=%zu alloc=%zu", tag,
         (void *)s, IOSurfaceGetID(s), IOSurfaceGetWidth(s), IOSurfaceGetHeight(s), IOSurfaceGetPixelFormat(s),
         IOSurfaceGetPlaneCount(s), IOSurfaceGetWidthOfPlane(s, 0), IOSurfaceGetHeightOfPlane(s, 0),
         IOSurfaceGetBytesPerRowOfPlane(s, 0), IOSurfaceGetWidthOfPlane(s, 1), IOSurfaceGetHeightOfPlane(s, 1),
         IOSurfaceGetBytesPerRowOfPlane(s, 1), IOSurfaceGetAllocSize(s));
}
static void record_h264(struct drv *d, uintptr_t cmd, uint64_t n) {
    uintptr_t payload = rd64(cmd + 0x20), target = rd64(cmd + 0x30), dep = rd64(cmd + 0x28);
    n48b("h264.payload", payload, 0x2c0);
    uintptr_t sps = rd64(payload + 0x260), pps = rd64(payload + 0x268);
    uint32_t pool_type = rd32(payload + 0x270), pool_index = rd32(payload + 0x274), slices = rd32(payload + 0x278);
    n48t("h264 picture=%llu payload=%p sps=%p pps=%p pool=%u/%u slices=%u dep=%p target=%p",
         (unsigned long long)n, (void *)payload, (void *)sps, (void *)pps, pool_type, pool_index, slices,
         (void *)dep, (void *)target);
    if (n < 3 || n == 40) {
        n48b("h264.sps", sps, 0x900);
        n48b("h264.pps", pps, 0x500);
    } else {
        n48b("h264.sps", sps, 0x40);
        n48b("h264.pps", pps, 0x40);
    }
    uintptr_t arr288 = rd64(payload + 0x288), arr290 = rd64(payload + 0x290);
    n48b("h264.arr288", arr288, 8 * (slices < 8 ? slices : 8));
    n48b("h264.arr290", arr290, 8 * (slices < 8 ? slices : 8));
    for (uint32_t i = 0; i < slices && i < 2; i++) {
        uintptr_t s288 = rd64(arr288 + 8 * i), s290 = rd64(arr290 + 8 * i);
        n48b("h264.slice288", s288, n < 3 ? 0xe40 : 0x180);
        n48b("h264.slice290", s290, 0x40);
    }
    struct pool *p = pool_type == 5 ? &d->bitstream[1] : &d->bitstream[0];
    if (p->live && pool_index < p->count) {
        n48t("h264 bitstream buffer=%p bytes=%zu", p->addr[pool_index], p->bytes);
        n48b("h264.bitstream", (uintptr_t)p->addr[pool_index], n < 3 ? 0x400 : 0x80);
    } else n48t("h264 bitstream pool missing");
    if (target) {
        n48b("h264.target", target, 0x40);
        uintptr_t tp = rd64(target + 0x20);
        n48b("h264.target.payload", tp, 0x60);
        surface_note("h264.target", rd64(tp + 0x10));
    }
    if (dep) n48b("h264.dep", dep, 0x40);
}
static uint32_t avd_status_from_bridge(int rc) {
    if (rc == N48_OK) return 0u;
    if (rc == N48_RESOURCES) return 7u; /* AVD memory / resource exhaustion */
    if (rc == N48_ARGUMENT) return 5u;
    if (rc == N48_UNSUPPORTED) return 1u;
    return 3u;
}
/* ---------------- H.264 picture: AppleGVA payload -> parser -> kernel service */
static uint32_t gu(const uint8_t *p, size_t off) { uint32_t v; memcpy(&v, p + off, 4); return v; }
static void scaling_from(const uint8_t *p, size_t flag, size_t present, size_t l4, size_t l8, size_t def,
                         struct n48_scaling_in *o) {
    o->matrix_present = gu(p, flag) != 0;
    for (unsigned i = 0; i < 8; i++) {
        o->present[i] = gu(p, present + 4 * i) != 0;
        o->use_default[i] = gu(p, def + 4 * i) != 0;
    }
    for (unsigned i = 0; i < 6 * 16; i++) o->l4[i / 16][i % 16] = (uint8_t)gu(p, l4 + 4 * i);
    for (unsigned i = 0; i < 2 * 64; i++) o->l8[i / 64][i % 64] = (uint8_t)gu(p, l8 + 4 * i);
}
/* avc_seq_parameter_set_t / avc_pic_parameter_set_t as AMD's AvdAvcDecDataProcessor reads them
 * (SetDecodeMessageFields, AssignQuantParam): u32 fields in syntax order. */
static const char *params_from(const uint8_t *sps, const uint8_t *pps, struct n48_sps_in *a, struct n48_pps_in *b) {
    memset(a, 0, sizeof *a);
    memset(b, 0, sizeof *b);
    if (!gu(sps, 0) || !gu(pps, 0)) return "parameter set not valid";
    if (gu(sps, 0x2c) != 1 || gu(sps, 0x34) || gu(sps, 0x38)) return "not 8-bit 4:2:0";
    if (gu(sps, 0x830) != 1) return "interlaced (frame_mbs_only 0)";
    if (gu(pps, 0x14)) return "slice groups";
    a->profile = gu(sps, 0x04);
    a->level = gu(sps, 0x24);
    a->id = gu(sps, 0x28);
    a->log2_frame_minus4 = gu(sps, 0x404);
    a->poc_type = gu(sps, 0x408);
    a->log2_poc_minus4 = gu(sps, 0x40c);
    a->delta_zero = gu(sps, 0x410) != 0;
    a->nonref = (int32_t)gu(sps, 0x414);
    a->topbottom = (int32_t)gu(sps, 0x418);
    a->cycle = gu(sps, 0x41c);
    if (a->cycle > 255) return "poc cycle";
    for (unsigned i = 0; i < a->cycle; i++) a->offset[i] = (int32_t)gu(sps, 0x420 + 4 * i);
    a->refs = gu(sps, 0x820);
    a->gaps = gu(sps, 0x824) != 0;
    a->width_mbs = gu(sps, 0x828) + 1;
    a->height_mbs = gu(sps, 0x82c) + 1;
    a->direct8 = gu(sps, 0x838) != 0;
    if (gu(sps, 0x83c)) {
        if (gu(sps, 0x840) || gu(sps, 0x848)) return "left / top crop";
        a->crop_right = gu(sps, 0x844);
        a->crop_bottom = gu(sps, 0x84c);
    }
    scaling_from(sps, 0x40, 0x44, 0x64, 0x1e4, 0x3e4, &a->scaling);
    b->id = gu(pps, 0x04);
    b->sps_id = gu(pps, 0x08);
    b->flags = (gu(pps, 0x0c) ? 0x100u : 0) | (gu(pps, 0x10) ? 0x80u : 0) | (gu(pps, 0x98) ? 0x40u : 0) |
               ((gu(pps, 0x9c) & 3u) << 4) | (gu(pps, 0xac) ? 8u : 0) | (gu(pps, 0xb0) ? 4u : 0) |
               (gu(pps, 0xb4) ? 2u : 0) | (gu(pps, 0xb8) ? 1u : 0);
    b->l0 = gu(pps, 0x90);
    b->l1 = gu(pps, 0x94);
    b->qp = (int32_t)gu(pps, 0xa0);
    b->qs = (int32_t)gu(pps, 0xa4);
    b->cq = (int32_t)gu(pps, 0xa8);
    b->cq2 = (int32_t)gu(pps, 0x480);
    scaling_from(pps, 0xbc, 0xc0, 0xe0, 0x260, 0x460, &b->scaling);
    return NULL;
}
static uint32_t decode_h264(struct drv *d, uintptr_t cmd, uint64_t n) {
    struct ctx *c = (struct ctx *)rd64(cmd + 0x18);
    uint64_t probe;
    if (!c || !rd((uintptr_t)c, &probe, 8) || c->magic != CTX_MAGIC) {
        n48e("h264 picture=%llu FAILED: context %p", (unsigned long long)n, (void *)c);
        return 5;
    }
    uintptr_t payload = rd64(cmd + 0x20), target = rd64(cmd + 0x30);
    static _Thread_local uint8_t sps[0x850], pps[0x484];
    if (!rd(rd64(payload + 0x260), sps, sizeof sps) || !rd(rd64(payload + 0x268), pps, sizeof pps)) {
        n48e("h264 picture=%llu FAILED: parameter sets unreadable", (unsigned long long)n);
        return 5;
    }
    struct n48_sps_in *a = malloc(sizeof *a);
    struct n48_pps_in *b = malloc(sizeof *b);
    uint32_t status = 3;
    const char *why = a && b ? params_from(sps, pps, a, b) : "memory";
    uint32_t slices = rd32(payload + 0x278), pool_type = rd32(payload + 0x270), pool_index = rd32(payload + 0x274);
    uintptr_t arr = rd64(payload + 0x290);
    uint64_t total = 0, first = rd32(rd64(arr) + 4);
    if (!why && (!slices || slices > 4096)) why = "slice count";
    for (uint32_t i = 0; !why && i < slices; i++) {
        uintptr_t desc = rd64(arr + 8 * (uintptr_t)i);
        uint32_t size = rd32(desc), offset = rd32(desc + 4);
        if (!desc || !size || offset != first + total) why = "slice data not contiguous";
        total += size;
    }
    struct pool *p = pool_type == 5 ? &d->bitstream[1] : &d->bitstream[0];
    if (!why && (!p->live || pool_index >= p->count || first > p->bytes || total > p->bytes - first ||
                 total > N48V_MAX_BITSTREAM)) why = "bitstream bounds";
    const uint8_t *au = why ? NULL : (const uint8_t *)p->addr[pool_index] + first;
    pthread_mutex_lock(&c->mu);
    int changed = !why && (!c->have_params || memcmp(&c->sps, a, sizeof *a) || memcmp(&c->pps, b, sizeof *b));
    if (!why && !d->real_decode) { /* record mode: parser only */
        if (!c->dry) c->dry = n48_h264_new();
        const struct n48_h264_picture *pic = NULL;
        if (!c->dry) why = "memory";
        else if (changed && !n48_h264_inject(c->dry, a, b)) why = "parameter sets refused";
        else if (!n48_h264_prepare(c->dry, au, (size_t)total, &pic)) why = "parser refused the picture";
        else {
            const struct n48v_picture *q = &pic->request.pic;
            n48t("dry picture=%llu %ux%u profile=%u level=%u frame=%u poc=%d,%d slot=%u flags=%x refs=%u type=%u "
                 "l0=%u l1=%u bytes=%u slices=%u sps=%x pps=%x", (unsigned long long)n, pic->config.width,
                 pic->config.height, pic->config.profile, pic->config.level, q->frame_num, q->poc[0], q->poc[1],
                 q->slot, q->flags, q->ref_count, q->slice_type, q->l0_count, q->l1_count, pic->bytes, pic->slices,
                 q->sps_flags, q->pps_flags);
            n48b("dry.record", (uintptr_t)q, 96);
            if (!n48_h264_commit(c->dry)) why = "commit";
            else status = 0;
        }
    } else if (!why) {
        uintptr_t tp = rd64(target + 0x20), sv = rd64(tp + 0x10);
        IOSurfaceRef surface = (IOSurfaceRef)sv;
        if (!c->bridge) {
            struct n48_io io = n48_iokit_transport();
            c->bridge = n48_bridge_new(&io);
        }
        struct n48_nv12_view view;
        int lock = N48_ERROR, rc = N48_ERROR;
        if (!c->bridge) why = "bridge";
        else if (!sv || !rd(sv, &probe, 8) || CFGetTypeID(surface) != IOSurfaceGetTypeID()) why = "target surface";
        else if (changed && !n48_h264_inject(n48_bridge_parser(c->bridge), a, b)) why = "parameter sets refused";
        else if ((lock = n48_surface_lock_view(surface, &view)) != N48_OK) why = "surface lock";
        else {
            struct n48_completion done;
            uint64_t t0 = mach_absolute_time();
            rc = n48_bridge_decode(c->bridge, au, (size_t)total, &view, n, &done);
            uint64_t t1 = mach_absolute_time();
            if (rc != N48_OK) n48_nv12_clear_neutral(&view, IOSurfaceGetPixelFormat(surface));
            n48_surface_unlock(surface);
            uint64_t call_ns = 0, cp_ns = 0, kernel_us = 0;
            n48_bridge_timing(c->bridge, &call_ns, &cp_ns, &kernel_us);
            n48t("decode picture=%llu rc=%d fence=%llu poc=%d bytes=%llu total_us=%llu call_us=%llu kernel_us=%llu copy_us=%llu",
                 (unsigned long long)n, rc, (unsigned long long)done.fence, done.poc, (unsigned long long)total,
                 (unsigned long long)(t1 - t0) / 1000, (unsigned long long)call_ns / 1000,
                 (unsigned long long)kernel_us, (unsigned long long)cp_ns / 1000);
            status = avd_status_from_bridge(rc);
            if (rc != N48_OK) why = rc == N48_RESOURCES ? "kernel resources exhausted" : "decode";
        }
    }
    if (!why && changed) {
        c->sps = *a;
        c->pps = *b;
        c->have_params = 1;
    }
    c->pictures++;
    if (why) {
        c->failures++;
        n48e("h264 picture=%llu FAILED: %s", (unsigned long long)n, why);
    }
    pthread_mutex_unlock(&c->mu);
    free(a);
    free(b);
    return status;
}
/* VP9 (card records v2 / v3). AppleGVA splits superframes and sends one command per frame: payload+0x00 = pointer to
 * the frame inside the bitstream pool, +0x08 = its size, +0x1250 = the IOSurface this frame is decoded into (an
 * Objective-C IOSurface object; AppleGVA keeps its own reference list of these surfaces and handles
 * show_existing_frame itself). The rest of the payload is AppleGVA's parsed header: not used, the frame header is
 * parsed here (src/vp9_stream.c) and the references live in the kernel session. */
static IOSurfaceRef vp9_target(uintptr_t payload) {
    uint64_t object = rd64(payload + 0x1250), head[2];
    if (!object || (object & 7) || !rd((uintptr_t)object, head, sizeof head)) return NULL;
    /* An IOSurface object: its class pointer (plain or packed isa) is the IOSurface class. Nothing is called on it before. */
    static uint64_t cls;
    if (!cls) cls = (uint64_t)(uintptr_t)objc_getClass("IOSurface");
    if (!cls || (head[0] & UINT64_C(0x00007ffffffffff8)) != cls) return NULL;
    return (IOSurfaceRef)(uintptr_t)object;
}
static uint32_t decode_vp9(struct drv *d, uintptr_t cmd, uint64_t n) {
    struct ctx *c = (struct ctx *)rd64(cmd + 0x18);
    uint64_t probe;
    if (!c || !rd((uintptr_t)c, &probe, 8) || c->magic != CTX_MAGIC) {
        n48e("vp9 picture=%llu FAILED: context %p", (unsigned long long)n, (void *)c);
        return 5;
    }
    uintptr_t payload = rd64(cmd + 0x20);
    const uintptr_t frame = rd64(payload);
    const uint32_t bytes = rd32(payload + 8);
    const char *why = NULL;
    int inside = 0;
    for (unsigned k = 0; k < 2 && !inside; k++) if (d->bitstream[k].live)
        for (uint32_t i = 0; i < d->bitstream[k].count && !inside; i++) {
            const uintptr_t base = (uintptr_t)d->bitstream[k].addr[i];
            inside = frame >= base && bytes && bytes <= N48V_MAX_BITSTREAM && frame - base <= d->bitstream[k].bytes &&
                bytes <= d->bitstream[k].bytes - (frame - base);
        }
    if (!inside) why = "bitstream bounds";
    IOSurfaceRef surface = why ? NULL : vp9_target(payload);
    uint32_t status = 3;
    pthread_mutex_lock(&c->mu);
    if (!why && !d->real_decode) { /* record mode: parser only */
        struct n48_vp9_info info;
        struct n48v_decode request;
        if (!c->dry_vp9) c->dry_vp9 = n48_vp9_new();
        const int kind = c->dry_vp9 ? n48_vp9_prepare(c->dry_vp9, (const uint8_t *)frame, bytes, &info, &request) : N48_VP9_BAD;
        n48t("dry vp9 picture=%llu kind=%d %ux%u key=%u intra=%u show=%u existing=%u slot=%u fence=%llu header=%u+%u bytes=%u "
             "refresh=%02x target=%p class=%p", (unsigned long long)n, kind, info.width, info.height, info.key, info.intra_only,
             info.show_frame, info.show_existing, info.slot, (unsigned long long)info.fence, info.header_bytes,
             info.compressed_bytes, bytes, info.refresh, (void *)surface, (void *)objc_getClass("IOSurface"));
        if (surface) surface_note("vp9.target", (uintptr_t)surface);
        if (kind == N48_VP9_DECODE) { n48b("dry.vp9", (uintptr_t)&request.pic, sizeof(struct n48v_vp9)); n48_vp9_commit(c->dry_vp9); }
        if (kind == N48_VP9_BAD) why = "parser refused the frame";
        else if (kind == N48_VP9_DECODE && !surface) why = "target surface";
        else status = 0;
    } else if (!why) {
        struct n48_nv12_view view;
        int rc = N48_ERROR;
        if (!c->bridge) why = "bridge";
        else if (!surface) why = "target surface";
        else if (n48_surface_lock_view(surface, &view) != N48_OK) why = "surface lock";
        else {
            struct n48_vp9_result done;
            uint64_t t0 = mach_absolute_time();
            rc = n48_bridge_decode_vp9(c->bridge, (const uint8_t *)frame, bytes, &view, &done);
            uint64_t t1 = mach_absolute_time();
            if (rc != N48_OK) n48_nv12_clear_neutral(&view, IOSurfaceGetPixelFormat(surface));
            n48_surface_unlock(surface);
            uint64_t call_ns = 0, cp_ns = 0, kernel_us = 0;
            n48_bridge_timing(c->bridge, &call_ns, &cp_ns, &kernel_us);
            n48t("decode vp9 picture=%llu rc=%d fence=%llu slot=%u decoded=%u show=%u existing=%u key=%u bytes=%u total_us=%llu "
                 "call_us=%llu kernel_us=%llu copy_us=%llu", (unsigned long long)n, rc, (unsigned long long)done.fence, done.slot,
                 done.decoded, done.show, done.show_existing, done.key, bytes, (unsigned long long)(t1 - t0) / 1000,
                 (unsigned long long)call_ns / 1000, (unsigned long long)kernel_us, (unsigned long long)cp_ns / 1000);
            if (rc != N48_OK) { status = avd_status_from_bridge(rc); why = rc == N48_RESOURCES ? "kernel resources exhausted" : "decode"; }
            else if (done.show_existing) why = "show_existing_frame reached the driver"; /* AppleGVA shows those itself */
            else status = 0;
        }
    }
    c->pictures++;
    if (why) {
        c->failures++;
        n48e("vp9 picture=%llu FAILED: %s", (unsigned long long)n, why);
    }
    pthread_mutex_unlock(&c->mu);
    return status;
}
/* HEVC Main (card record h3; field offsets as the AMD driver's AvdHevcDecDataProcessor reads AppleGVA's structures).
 * Command payload: +0x04 PicOrderCntVal, +0x10 target IOSurface object, +0x18 parsed SPS, +0x20 parsed PPS, +0x28 slice
 * count, +0x30 slice array (0x328 bytes each: +0x00 bitstream base, +0x10 offset, +0x18 size, +0x20 parsed slice header).
 * The bitstream holds the slice segment NAL units (Annex B). The reference picture set arrives parsed in the slice
 * header (delta counts with "used" flags, long-term entries); the picture buffer itself is kept in src/hevc_stream.c. */
#define HEVC_SPS 0x8e84u
#define HEVC_PPS 0x19e8u
#define HEVC_HDR 0x850u
static int rdn(uintptr_t address, uint8_t *copy, size_t bytes) {
    for (size_t at = 0; at < bytes; at += 256) if (!rd(address + at, copy + at, bytes - at < 256 ? bytes - at : 256)) return 0;
    return 1;
}
static int32_t gi(const uint8_t *p, size_t off) { int32_t v; memcpy(&v, p + off, 4); return v; }
static uint8_t list_value(const uint8_t *s, size_t off) { int32_t v = gi(s, off); return (uint8_t)(v < 1 || v > 255 ? 16 : v); }
static const char *hevc_from(struct ctx *c, struct drv *d, uintptr_t payload, struct n48_hevc_in *in, uint8_t lists[992],
                             int *have_lists, const uint8_t **au, size_t *bytes) {
    static const uint8_t scan4[16] = {0, 4, 1, 8, 5, 2, 12, 9, 6, 3, 13, 10, 7, 14, 11, 15};
    static const uint8_t scan8[64] = {0, 8, 1, 16, 9, 2, 24, 17, 10, 3, 32, 25, 18, 11, 4, 40, 33, 26, 19, 12, 5, 48, 41, 34, 27, 20,
        13, 6, 56, 49, 42, 35, 28, 21, 14, 7, 57, 50, 43, 36, 29, 22, 15, 58, 51, 44, 37, 30, 23, 59, 52, 45, 38, 31, 60, 53, 46,
        39, 61, 54, 47, 62, 55, 63};
    memset(in, 0, sizeof *in);
    *have_lists = 0;
    if (!c->hevc_buf && !(c->hevc_buf = malloc(HEVC_SPS + HEVC_PPS + HEVC_HDR))) return "memory";
    uint8_t *sps = c->hevc_buf, *pps = sps + HEVC_SPS, *hdr = pps + HEVC_PPS;
    const uint32_t slices = rd32(payload + 0x28);
    const uintptr_t array = rd64(payload + 0x30);
    if (!slices || slices > 600 || !array) return "slice count";
    /* Slice record: +0x00 pointer to its data, +0x10 the same position as an offset into the bitstream buffer, +0x18 size. */
    const uintptr_t data = rd64(array);
    const uint64_t first = rd64(array + 0x10);
    uint64_t total = 0;
    for (uint32_t i = 0; i < slices; i++) {
        const uintptr_t one = array + 0x328 * (uintptr_t)i;
        const uint32_t size = rd32(one + 0x18);
        if (!size || rd64(one) != data + total || rd64(one + 0x10) != first + total) return "slice data not contiguous";
        total += size;
    }
    int inside = 0;
    for (unsigned k = 0; k < 2 && !inside; k++) if (d->bitstream[k].live)
        for (uint32_t i = 0; i < d->bitstream[k].count && !inside; i++)
            inside = data == (uintptr_t)d->bitstream[k].addr[i] + first && first <= d->bitstream[k].bytes && total <= d->bitstream[k].bytes - first;
    if (!inside || total < 6 || total > N48V_MAX_BITSTREAM) return "bitstream bounds";
    *au = (const uint8_t *)data;
    *bytes = (size_t)total;
    const uint8_t *nal = *au;
    size_t at = 0;
    while (at + 5 < total && !(nal[at] == 0 && nal[at + 1] == 0 && nal[at + 2] == 1)) at++;
    if (at + 5 >= total) return "no start code";
    in->nal_type = (nal[at + 3] >> 1) & 63u;
    if (!rdn(rd64(payload + 0x18), sps, HEVC_SPS) || !rdn(rd64(payload + 0x20), pps, HEVC_PPS) ||
        !rdn(rd64(array + 0x20), hdr, HEVC_HDR)) return "parsed structures unreadable";
    struct n48v_hevc *p = &in->pic;
    if (sps[0xe0c]) return "separate colour planes";
    p->sps_flags = (sps[0x1154] ? 1u : 0) | (sps[0x2a34] ? 2u : 0) | (sps[0x2a35] ? 4u : 0) | (sps[0x2a36] ? 8u : 0) |
        (sps[0x2a48] ? 16u : 0) | (sps[0x8dd8] ? 32u : 0) | (sps[0x8e80] ? 64u : 0) | (sps[0x8e81] ? 128u : 0);
    static const uint16_t pps_bit[20] = {0x08, 0x09, 0x10, 0x11, 0x20, 0x21, 0x22, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x40, 0xec,
        0xed, 0xef, 0xf0, 0x19dc, 0x19e4};
    for (unsigned i = 0; i < 20; i++) if (pps[pps_bit[i]]) p->pps_flags |= 1u << i;
    p->coded_width = gu(sps, 0xe10);
    p->coded_height = gu(sps, 0xe14);
    p->chroma_format = sps[0xe08];
    p->bit_depth_luma_minus8 = sps[0xe2c];
    p->bit_depth_chroma_minus8 = sps[0xe30];
    p->log2_max_pic_order_cnt_lsb_minus4 = sps[0xe34];
    const uint32_t layers = gu(sps, 4);
    if (layers > 6) return "sub-layer count";
    p->sps_max_dec_pic_buffering_minus1 = sps[0xe3c + 4 * layers];
    p->log2_min_luma_coding_block_size_minus3 = sps[0x113c];
    p->log2_diff_max_min_luma_coding_block_size = sps[0x1140];
    p->log2_min_transform_block_size_minus2 = sps[0x1144];
    p->log2_diff_max_min_transform_block_size = sps[0x1148];
    p->max_transform_hierarchy_depth_inter = sps[0x114c];
    p->max_transform_hierarchy_depth_intra = sps[0x1150];
    p->pcm_sample_bit_depth_luma_minus1 = sps[0x2a38];
    p->pcm_sample_bit_depth_chroma_minus1 = sps[0x2a3c];
    p->log2_min_pcm_luma_coding_block_size_minus3 = sps[0x2a40];
    p->log2_diff_max_min_pcm_luma_coding_block_size = sps[0x2a44];
    p->num_extra_slice_header_bits = pps[0x0c];
    p->num_short_term_ref_pic_sets = sps[0x2a4c];
    p->num_long_term_ref_pic_sps = sps[0x8ddc];
    p->num_ref_idx_l0_default_active_minus1 = pps[0x14];
    p->num_ref_idx_l1_default_active_minus1 = pps[0x18];
    p->pps_cb_qp_offset = (int8_t)pps[0x28];
    p->pps_cr_qp_offset = (int8_t)pps[0x2c];
    p->pps_beta_offset_div2 = (int8_t)pps[0xf4];
    p->pps_tc_offset_div2 = (int8_t)pps[0xf8];
    p->diff_cu_qp_delta_depth = pps[0x24];
    p->num_tile_columns_minus1 = pps[0x38];
    p->num_tile_rows_minus1 = pps[0x3c];
    p->log2_parallel_merge_level_minus2 = pps[0x19e0];
    p->init_qp_minus26 = (int8_t)pps[0x1c];
    p->highest_tid = 0xff; /* Mesa: every temporal layer */
    if (pps[0x34]) {
        for (unsigned i = 0; i < 19 && i < gu(pps, 0x38); i++) p->column_width_minus1[i] = (uint16_t)gu(pps, 0x44 + 4 * i);
        for (unsigned i = 0; i < 21 && i < gu(pps, 0x3c); i++) p->row_height_minus1[i] = (uint16_t)gu(pps, 0x94 + 4 * i);
    }
    /* AMD: the reference set's delta count when the picture's short-term set is coded in the slice header. */
    if (!hdr[0x24]) {
        const int idx = (int)gu(sps, 0x2a4c) - 1 - (int)gu(hdr, 0x30);
        if (idx >= 0 && idx < 64) p->num_delta_pocs_ref_rps_idx = sps[0x2b34 + 0x188 * (size_t)idx];
    }
    if (p->sps_flags & 1u) {
        const uint8_t *s = pps[0xfc] ? pps + 0x100 : sps + 0x1158;
        for (unsigned i = 0; i < 6; i++) for (unsigned j = 0; j < 16; j++) lists[16 * i + j] = list_value(s, 0xac + 0x100 * i + 4 * scan4[j]);
        for (unsigned i = 0; i < 6; i++) for (unsigned j = 0; j < 64; j++) {
            lists[96 + 64 * i + j] = list_value(s, 0x6ac + 0x100 * i + 4 * scan8[j]);
            lists[480 + 64 * i + j] = list_value(s, 0xcac + 0x100 * i + 4 * scan8[j]);
        }
        for (unsigned i = 0; i < 2; i++) for (unsigned j = 0; j < 64; j++) lists[864 + 64 * i + j] = list_value(s, 0x12ac + 0x100 * i + 4 * scan8[j]);
        for (unsigned i = 0; i < 6; i++) p->dc16[i] = list_value(s, 0x18ac + 4 * i);
        p->dc32[0] = list_value(s, 0x18c4);
        p->dc32[1] = list_value(s, 0x18c8);
        *have_lists = 1;
    }
    in->poc = (int32_t)rd32(payload + 4);
    const unsigned log2_lsb = (unsigned)sps[0xe34] + 4u;
    if (log2_lsb > 16) return "picture order count size";
    in->max_poc_lsb = 1u << log2_lsb;
    const uint32_t neg = gu(hdr, 0x108), pos = gu(hdr, 0x10c), lt = gu(hdr, 0x1b4) + gu(hdr, 0x1b8);
    if (neg > 16 || pos > 16 || lt > 16) return "reference picture set size";
    for (uint32_t i = 0; i < neg; i++) {
        const int32_t v = in->poc + gi(hdr, 0x134 + 4 * i);
        if (hdr[0x114 + i]) in->before[in->n_before++] = v; else if (in->n_foll < 16) in->foll[in->n_foll++] = v;
    }
    for (uint32_t i = 0; i < pos; i++) {
        const int32_t v = in->poc + gi(hdr, 0x174 + 4 * i);
        if (hdr[0x124 + i]) in->after[in->n_after++] = v; else if (in->n_foll < 16) in->foll[in->n_foll++] = v;
    }
    for (uint32_t i = 0; i < lt; i++) {
        int32_t v = gi(hdr, 0x7bc + 4 * i);
        const uint8_t msb = hdr[0x24c + i] ? 1 : 0;
        if (msb) v += in->poc - (int32_t)((uint32_t)gi(hdr, 0x80c + 4 * i) << log2_lsb) - gi(hdr, 0x20);
        if (hdr[0x7fc + i]) { in->lt_curr[in->n_lt_curr] = v; in->lt_curr_msb[in->n_lt_curr++] = msb; }
        else { in->lt_foll[in->n_lt_foll] = v; in->lt_foll_msb[in->n_lt_foll++] = msb; }
    }
    return NULL;
}
static uint32_t decode_hevc(struct drv *d, uintptr_t cmd, uint64_t n) {
    struct ctx *c = (struct ctx *)rd64(cmd + 0x18);
    uint64_t probe;
    if (!c || !rd((uintptr_t)c, &probe, 8) || c->magic != CTX_MAGIC) {
        n48e("hevc picture=%llu FAILED: context %p", (unsigned long long)n, (void *)c);
        return 5;
    }
    const uintptr_t payload = rd64(cmd + 0x20);
    struct n48_hevc_in *in = malloc(sizeof *in);
    static _Thread_local uint8_t lists[992];
    int have_lists = 0;
    const uint8_t *au = NULL;
    size_t bytes = 0;
    uint32_t status = 3;
    pthread_mutex_lock(&c->mu);
    const char *why = in ? hevc_from(c, d, payload, in, lists, &have_lists, &au, &bytes) : "memory";
    /* The target: the same kind of IOSurface object as VP9's, at payload+0x10. */
    uint64_t object = why ? 0 : rd64(payload + 0x10), head[2] = {0, 0};
    IOSurfaceRef surface = NULL;
    if (!why && object && !(object & 7) && rd((uintptr_t)object, head, sizeof head) &&
        (head[0] & UINT64_C(0x00007ffffffffff8)) == (uint64_t)(uintptr_t)objc_getClass("IOSurface")) surface = (IOSurfaceRef)(uintptr_t)object;
    if (!why && !surface) why = "target surface";
    if (!why) { in->width = (uint32_t)IOSurfaceGetWidth(surface); in->height = (uint32_t)IOSurfaceGetHeight(surface); }
    if (!why && !d->real_decode) { /* record mode: mapping + picture buffer only */
        struct n48v_create config;
        struct n48v_decode request;
        unsigned missing = 0;
        if (!c->dry_hevc) c->dry_hevc = n48_hevc_new();
        const int ok = c->dry_hevc && n48_hevc_prepare(c->dry_hevc, in, &config, &request, &missing);
        const struct n48v_hevc *p = (const struct n48v_hevc *)(const void *)&request.pic;
        n48t("dry hevc picture=%llu ok=%d nal=%u poc=%d %ux%u coded=%ux%u dpb=%u slot=%u refs=%u missing=%u before=%u after=%u foll=%u "
             "lt=%u+%u sps=%x pps=%x ctb=%u+%u rps=%u ndp=%u lists=%d bytes=%zu", (unsigned long long)n, ok, in->nal_type, in->poc,
             in->width, in->height, in->pic.coded_width, in->pic.coded_height, config.max_dpb, p->slot, p->ref_count, missing,
             in->n_before, in->n_after, in->n_foll, in->n_lt_curr, in->n_lt_foll, in->pic.sps_flags, in->pic.pps_flags,
             in->pic.log2_min_luma_coding_block_size_minus3, in->pic.log2_diff_max_min_luma_coding_block_size,
             in->pic.num_short_term_ref_pic_sets, in->pic.num_delta_pocs_ref_rps_idx, have_lists, bytes);
        surface_note("hevc.target", (uintptr_t)surface);
        if (ok) { n48b("dry.hevc", (uintptr_t)p, sizeof *p); n48_hevc_commit(c->dry_hevc); status = 0; }
        else why = "picture buffer refused the picture";
    } else if (!why) {
        struct n48_nv12_view view;
        if (!c->bridge) why = "bridge";
        else if (n48_surface_lock_view(surface, &view) != N48_OK) why = "surface lock";
        else {
            struct n48_hevc_result done;
            uint64_t t0 = mach_absolute_time();
            const int rc = n48_bridge_decode_hevc(c->bridge, in, au, bytes, have_lists ? lists : NULL, &view, &done);
            uint64_t t1 = mach_absolute_time();
            if (rc != N48_OK) n48_nv12_clear_neutral(&view, IOSurfaceGetPixelFormat(surface));
            n48_surface_unlock(surface);
            uint64_t call_ns = 0, cp_ns = 0, kernel_us = 0;
            n48_bridge_timing(c->bridge, &call_ns, &cp_ns, &kernel_us);
            n48t("decode hevc picture=%llu rc=%d fence=%llu nal=%u poc=%d slot=%u missing=%u bytes=%zu total_us=%llu call_us=%llu "
                 "kernel_us=%llu wait_us=%llu copy_us=%llu", (unsigned long long)n, rc, (unsigned long long)done.fence, in->nal_type,
                 in->poc, done.slot, done.missing, bytes, (unsigned long long)(t1 - t0) / 1000, (unsigned long long)call_ns / 1000,
                 (unsigned long long)kernel_us, (unsigned long long)n48_bridge_wait_us(c->bridge), (unsigned long long)cp_ns / 1000);
            const uint64_t us = (t1 - t0) / 1000;
            c->hevc_n++; c->hevc_us += us; c->hevc_kernel_us += kernel_us;
            const uint64_t call_us = call_ns / 1000, wait_us = n48_bridge_wait_us(c->bridge), outside_us = us > call_us ? us - call_us : 0;
            c->hevc_call_us += call_us; c->hevc_wait_us += wait_us;
            if (call_us > c->hevc_call_max_us) c->hevc_call_max_us = call_us;
            if (wait_us > c->hevc_wait_max_us) c->hevc_wait_max_us = wait_us;
            if (outside_us > c->hevc_outside_max_us) c->hevc_outside_max_us = outside_us;
            if (us > 1000000) { /* a stall: timestamped by os_log, to line up with the kernel log */
                pthread_once(&log_once, log_init);
                os_log_error(lg, "N48VA: HEVC stall ctx=%p picture=%llu nal=%u: %llu us (call %llu, kernel %llu, turn wait %llu, outside call %llu)", (void *)c,
                             (unsigned long long)n, in->nal_type, (unsigned long long)us, (unsigned long long)call_us, (unsigned long long)kernel_us,
                             (unsigned long long)wait_us, (unsigned long long)outside_us);
            }
            if (us > c->hevc_max_us) c->hevc_max_us = us;
            if (us > 33000) c->hevc_slow++; /* longer than one 30 fps frame */
            if (c->hevc_n % 600 == 0) hevc_timing_say(c, "so far");
            status = avd_status_from_bridge(rc);
            if (rc != N48_OK) why = rc == N48_RESOURCES ? "kernel resources exhausted" : "decode";
        }
    }
    c->pictures++;
    if (why) {
        c->failures++;
        n48e("hevc picture=%llu FAILED: %s", (unsigned long long)n, why);
    }
    pthread_mutex_unlock(&c->mu);
    free(in);
    return status;
}
/* Record mode, a codec whose payload is not mapped yet: the payload, everything its pointers name (one level, and one
 * more for the first pictures), the whole bitstream buffer of the picture and the target. */

/* ---------------- H.264 ENCODE for AppleGVA's export encoder (Branch_Encoder1_AMD2), card records enc1/card/g1 (17 Nov).
 * One command per frame, kind 0x20 / subtype 0x800. Payload (cmd+0x20):
 *   +0x00 bitstream pool type (0x16), +0x04 buffer index, +0x08 ring size, +0x0c READ offset, +0x10 WRITE offset:
 *         the frame goes to base + read offset (wrapping at the ring size) and the new write offset is stored at +0x10
 *         (AppleGVA outputFrame 0x7ffa0c60e052 copies [read, write) and hands the write offset to the next command);
 *   +0x20 the source picture: an Objective-C IOSurface object (NV12);
 *   +0x2f0 -> sequence values (+4 profile_idc, +0x24 level_idc); +0x310 -> slice values (+0xc nal_unit_type: 5 = IDR);
 *   +0x328 -> rate values (+0x10 = this frame's QP: AppleGVA's own rate control decides it per frame);
 *   +0x330 -> result: +0x6c = BITS of the frame (AMD AVDAvcEncDataProcessor 0x7ffb10b240f9: bytes * 8), +0x3c = a frame
 *         statistic of AMD's firmware feedback that AppleGVA keeps as a double (its meaning is not established; the
 *         frame's bit count is stored there as a stand-in).
 * AppleGVA takes SPS / PPS out of this output (Annex B; NAL header bytes 0x27 SPS, 0x28 PPS, 0x25 IDR, 0x21 / 0x01 slices,
 * 0x09 delimiter: its walker at 0x7ffa0c6199ef refuses anything else), so the stream is entirely ours: parameter sets and
 * slice headers from n48enc_bits.c, slice data from the kernel VCN encode session (one reference, no reordering). */
static IOSurfaceRef objc_surface(uint64_t object) {
    uint64_t head[2];
    if (!object || (object & 7) || !rd((uintptr_t)object, head, sizeof head)) return NULL;
    static uint64_t cls;
    if (!cls) cls = (uint64_t)(uintptr_t)objc_getClass("IOSurface");
    if (!cls || (head[0] & UINT64_C(0x00007ffffffffff8)) != cls) return NULL;
    return (IOSurfaceRef)(uintptr_t)object;
}
static void enc_plane(uint8_t *dst, uint32_t pitch, const uint8_t *src, size_t src_pitch, uint32_t width, uint32_t rows,
                      uint32_t coded_width, uint32_t coded_rows, int pairs) {
    for (uint32_t y = 0; y < rows; y++) {
        uint8_t *o = dst + (size_t)y * pitch;
        const uint8_t *r = src + (size_t)y * src_pitch;
        memcpy(o, r, width);
        if (pairs) for (uint32_t x = width; x < coded_width; x += 2) { o[x] = r[width - 2]; o[x + 1] = r[width - 1]; }
        else if (coded_width > width) memset(o + width, r[width - 1], coded_width - width);
    }
    for (uint32_t y = rows; y < coded_rows; y++) memcpy(dst + (size_t)y * pitch, dst + (size_t)(rows - 1) * pitch, coded_width);
}
#define ENC_OUT_BYTES ((size_t)N48V_ENC_MAX_OUTPUT + 1024u)
/* Above 1440p the encoder is 2 - 6 times slower whenever the card has had a few milliseconds without graphics work (n48keep.c;
 * 17 Nov, kernel 0.0.958, quiet card, a picture every 8 ms: H.264 3840x2160 19.8 ms instead of 5.3, HEVC 29 ms instead of 6;
 * 2560x1440 and below are not slowed): keep it awake while pictures arrive. HEVC keeps the 1080p threshold of 0.5.1.
 * Off switch: /private/tmp/n48va-nokeep or /private/var/tmp/n48va-nokeep. */
/* 0.5.5 (17 Nov 2026): OFF by default. The cause was found in the kernel: data-fabric C-states (Bringup 0.0.962 hint 0xa0000000:
 * SetExternalClientDfCstateAllow 0 while the VCN is powered) together with the DCLK minimum give 3840x2160 HEVC 3.9 ms a picture
 * (max 6 - 7 ms) and H.264 5.3 ms on a quiet card, with no graphics jobs at all; the keep-awake (14 % of a CPU core) adds nothing
 * on top. Opt-in file for a kernel without that hint: /private/tmp/n48va-keep or /private/var/tmp/n48va-keep. */
static void enc_keep_awake(const struct ctx *c) {
    const uint64_t pixels = (uint64_t)c->info.width * c->info.height;
    if (pixels <= (c->info.subtype == 0x1000 ? 1920u * 1088u : 2560u * 1440u)) return;
    static int keep = -1;
    if (keep < 0) keep = access("/private/tmp/n48va-keep", F_OK) == 0 || access("/private/var/tmp/n48va-keep", F_OK) == 0;
    if (keep) n48keep_touch();
}
static uint32_t encode_h264(struct drv *d, uintptr_t cmd, uint64_t n) {
    struct ctx *c = (struct ctx *)(uintptr_t)rd64(cmd + 0x18);
    const uintptr_t payload = rd64(cmd + 0x20);
    uint32_t head[5] = {0, 0, 0, 0, 0}, magic_probe = 0;
    if (!c || !rd((uintptr_t)c, &magic_probe, 4) || c->magic != CTX_MAGIC || !payload || !rd(payload, head, sizeof head)) {
        n48e("encode frame=%llu: bad command", (unsigned long long)n);
        return 3;
    }
    const uint64_t t0 = mach_absolute_time();
    enc_keep_awake(c);
    const uintptr_t seq = rd64(payload + 0x2f0), slice = rd64(payload + 0x310), rate = rd64(payload + 0x328), stats = rd64(payload + 0x330);
    IOSurfaceRef surface = objc_surface(rd64(payload + 0x20));
    struct pool *pool = &d->bitstream[head[0] == 5];
    const uint32_t ring = head[2], at = head[3];
    const char *why = NULL;
    uint32_t status = 0, probe = 0;
    size_t total = 0;
    int key = 0;
    pthread_mutex_lock(&c->mu);
    if (!pool->live || head[1] >= pool->count || !ring || ring > pool->bytes || at >= ring) why = "output ring";
    else if (!surface) why = "source is not an IOSurface";
    else if (!stats || !rd(stats + 0x6c, &probe, 4)) why = "result struct";
    else {
        const uint32_t w = (uint32_t)IOSurfaceGetWidth(surface), h = (uint32_t)IOSurfaceGetHeight(surface);
        const OSType format = IOSurfaceGetPixelFormat(surface);
        if ((format != 0x34323076 /* 420v */ && format != 0x34323066 /* 420f */) || IOSurfaceGetPlaneCount(surface) != 2) why = "source pixel format";
        else if (w < 128 || w > 4096 || h < 128 || h > 2304 || ((w | h) & 1)) why = "source size";
        else if (c->enc_open && (c->enc_stream.width != w || c->enc_stream.height != h)) why = "source size changed";
        if (!why && !c->enc_open) {
            struct n48e_stream s;
            memset(&s, 0, sizeof s);
            s.codec = N48V_CODEC_H264_ENC; s.width = w; s.height = h;
            s.profile = seq ? rd32(seq + 4) : 100; s.level = seq ? rd32(seq + 0x24) : 0;
            if (c->enc_fake) s.profile = 66;
            s.fps_num = 30; s.fps_den = 1;
            s.full_range = format == 0x34323066;
            /* The range flag belongs in the stream too: with no video signal type in our SPS the output's format description
             * said FullRangeVideo = false for a full-range source (17 Nov 2026). No colour description here: AppleGVA adds
             * the session's primaries / transfer / matrix to the description itself. */
            s.colour = s.full_range;
            s.ref_idc_one = 1;
            n48e_stream_defaults(&s);
            c->enc_out = malloc(ENC_OUT_BYTES);
            const int rc = !c->enc_out ? N48E_FAILED : c->enc_fake ? N48E_OK : n48e_open(&c->enc, &s);
            if (rc != N48E_OK) { why = "kernel encode session"; n48e("encode: no kernel session for %ux%u profile %u level %u (rc %d, reason 0x%x)", w, h, s.profile, s.level, rc, c->enc.last_reason); }
            else { c->enc_stream = s; c->enc_open = 1; n48t("encode session %ux%u profile %u level %u fake=%d", w, h, s.profile, s.level, c->enc_fake); }
        }
        if (!why) {
            const struct n48e_stream *s = &c->enc_stream;
            uint32_t qp = rate ? rd32(rate + 0x10) : 26;
            if (qp > 51) qp = 51;
            key = !c->enc_index || (slice && rd32(slice + 0xc) == 5);
            const uint8_t *data = NULL;
            size_t bytes = 0;
            int was_key = key;
            uint8_t *out = c->enc_out;
            static const uint8_t sc[4] = {0, 0, 0, 1};
            if (c->enc_fake) {
                if (key) c->enc_index = 0;
                bytes = n48e_fake_h264(s, c->enc_index, c->enc_keys, out + 512, ENC_OUT_BYTES - 512);
                if (!bytes) why = "fake picture";
            } else {
                const uint32_t cw = n48e_coded_width(s), ch = n48e_coded_height(s);
                if (IOSurfaceLock(surface, kIOSurfaceLockReadOnly, NULL) != kIOReturnSuccess) why = "source lock";
                else {
                    enc_plane(n48e_luma(&c->enc), c->enc.pitch, IOSurfaceGetBaseAddressOfPlane(surface, 0), IOSurfaceGetBytesPerRowOfPlane(surface, 0), w, h, cw, ch, 0);
                    enc_plane(n48e_chroma(&c->enc), c->enc.pitch, IOSurfaceGetBaseAddressOfPlane(surface, 1), IOSurfaceGetBytesPerRowOfPlane(surface, 1), w, h / 2u, cw, ch / 2u, 1);
                    IOSurfaceUnlock(surface, kIOSurfaceLockReadOnly, NULL);
                    const struct n48e_rate r = {0, 0, 0, 0, qp, qp, 0, 51, 0}; /* preset 0 (card, 17 Nov, 1080p QP 28): 1.9 ms a frame; preset 2: 5.5 - 8.5 ms for 1.6 % fewer bytes at the same PSNR */
                    const int rc = n48e_encode(&c->enc, key, &r, &data, &bytes, &was_key);
                    if (rc != N48E_OK) { why = "kernel encode"; n48e("encode frame=%llu: kernel rc %d reason 0x%x", (unsigned long long)n, rc, c->enc.last_reason); }
                }
            }
            if (!why) {
                if (was_key) {
                    memcpy(out + total, sc, 4); total += 4; total += n48e_h264_sps(s, out + total, 200);
                    memcpy(out + total, sc, 4); total += 4; total += n48e_h264_pps(s, out + total, 100);
                }
                if (c->enc_fake) { memcpy(out + total, sc, 4); memmove(out + total + 4, out + 512, bytes); total += 4 + bytes; c->enc_index++; if (was_key) c->enc_keys++; }
                else if (bytes > ENC_OUT_BYTES - total) why = "frame too large";
                else { memcpy(out + total, data, bytes); total += bytes; c->enc_index = c->enc.index; }
            }
            if (!why && total >= ring) why = "frame larger than the ring";
            if (!why) {
                uint8_t *base = pool->addr[head[1]];
                const size_t first = total < ring - at ? total : ring - at;
                memcpy(base + at, out, first);
                if (first < total) memcpy(base, out + first, total - first);
                const uint32_t write = (uint32_t)((at + total) % ring), bits = (uint32_t)(total * 8u);
                memcpy((void *)(payload + 0x10), &write, 4);
                memcpy((void *)(stats + 0x6c), &bits, 4);
                memcpy((void *)(stats + 0x3c), &bits, 4);
                c->enc_frames++; c->enc_bytes += total;
                static mach_timebase_info_data_t tb;
                if (!tb.denom) mach_timebase_info(&tb);
                const uint64_t us = (mach_absolute_time() - t0) * tb.numer / tb.denom / 1000;
                c->enc_us += us;
                n48t("encode frame=%llu %s qp=%u bytes=%zu ring %u -> %u of %u, %llu us (kernel %llu us)", (unsigned long long)n, was_key ? "KEY" : "P", qp, total, at, write, ring,
                     (unsigned long long)us, (unsigned long long)c->enc.last_kernel_us);
            }
        }
    }
    if (why) { status = 3; c->failures++; n48e("encode frame=%llu FAILED: %s", (unsigned long long)n, why); }
    pthread_mutex_unlock(&c->mu);
    return status;
}
/* ---------------- HEVC ENCODE for Apple's HEVC hardware-encoder plug-in (AppleGVAHEVCEncoder.bundle, its AMDHevcEncodeDriver),
 * card records enc1/card/v3 (17 Nov) + the plug-in's own dump routines (field names and offsets).
 * The plug-in writes VPS / SPS / PPS itself and keeps the picture order, the reference structure and the rate control; the
 * driver codes ONE slice segment per picture that must agree with those parameter sets. One command per frame, kind 0x20 /
 * subtype 0x1000, payload (cmd+0x20, 0x3c8 bytes):
 *   +0x000 current picture {frameIndex, PicOrderCnt, marking, +0x10 source IOSurface}; +0x018 list 0 (24 bytes an entry,
 *          same layout); +0x198 list 1;
 *   +0x318 -> VPS, +0x320 -> SPS, +0x328 -> PPS (parsed; zero when unchanged since the last command);
 *   +0x33c nal_unit_type, +0x344 nuh_temporal_id_plus1, +0x34c slice count, +0x350 -> slice segment header (parsed);
 *   +0x380 reconstructed picture {frameIndex, PicOrderCnt, marking, +0x10 IOSurface}: the plug-in's bookkeeping only (our
 *          reconstructed pictures stay in the kernel session: the reference of a P picture must be the previous picture);
 *   +0x398 bitstream pool, +0x39c buffer, +0x3a0 READ offset, +0x3a8 WRITE offset: the data goes to base + read offset
 *          (wrapping at the buffer size), the new write offset is stored at +0x3a8 (plug-in 0x15d6c takes [read, write));
 *   +0x3b0 -> {+0x10 the picture's QP}; +0x3b8 -> result (0x160 bytes, type 0x4004): +0x3c "Picture Complexity".
 * Parsed structures: SPS +0xe10 width, +0xe14 height, +0xe34 log2_max_pic_order_cnt_lsb_minus4, +0x113c ..  +0x1150 block
 * sizes, +0x1154 scaling lists, +0x2a34 amp, +0x2a35 sao, +0x2a36 pcm, +0x2a4c short-term set count, +0x8dd8 long-term,
 * +0x8e80 temporal mvp, +0x8e81 strong intra smoothing; PPS and slice header: see the names below. */
static uint32_t encode_hevc(struct drv *d, uintptr_t cmd, uint64_t n) {
    struct ctx *c = (struct ctx *)(uintptr_t)rd64(cmd + 0x18);
    const uintptr_t p = rd64(cmd + 0x20);
    uint32_t magic_probe = 0, probe = 0;
    if (!c || !rd((uintptr_t)c, &magic_probe, 4) || c->magic != CTX_MAGIC || !p || !rd(p + 0x3c4, &probe, 4)) {
        n48e("hevc encode frame=%llu: bad command", (unsigned long long)n);
        return 3;
    }
    const uint64_t t0 = mach_absolute_time();
    const int verbose_now = n < 8;
    enc_keep_awake(c);
    IOSurfaceRef surface = objc_surface(rd64(p + 0x10));
    const uintptr_t hdr = rd64(p + 0x350), qpp = rd64(p + 0x3b0), stats = rd64(p + 0x3b8);
    const uint32_t pool_type = rd32(p + 0x398), buffer = rd32(p + 0x39c);
    const uint64_t at = rd64(p + 0x3a0);
    struct pool *pool = &d->bitstream[pool_type == 5];
    const char *why = NULL;
    uint32_t status = 0;
    pthread_mutex_lock(&c->mu);
    if (rd64(p + 0x320)) c->hev_sps = rd64(p + 0x320);
    if (rd64(p + 0x328)) c->hev_pps = rd64(p + 0x328);
    const uintptr_t sps = c->hev_sps, pps = c->hev_pps;
    if (!pool->live || buffer >= pool->count || !pool->bytes || at >= pool->bytes) why = "output buffer";
    else if (!surface) why = "source is not an IOSurface";
    else if (!sps || !pps || !hdr || !rd(sps + 0x8e84, &probe, 4) || !rd(pps + 0x19e8, &probe, 4) || !rd(hdr + 0x7a0, &probe, 4)) why = "parameter structures";
    else {
        const uint32_t w = (uint32_t)IOSurfaceGetWidth(surface), h = (uint32_t)IOSurfaceGetHeight(surface);
        const OSType format = IOSurfaceGetPixelFormat(surface);
        const uint32_t nal = rd32(p + 0x33c), tid1 = rd32(p + 0x344), slice_type = rd32(hdr + 0x14);
        const int32_t frame = (int32_t)rd32(p + 0), poc = (int32_t)rd32(p + 4);
        const int32_t ref_frame = (int32_t)rd32(p + 0x18), ref_poc = (int32_t)rd32(p + 0x1c);
        uint8_t sb[4] = {0, 0, 0, 0}, pb[0x34], hb[4] = {0, 0, 0, 0};
        memset(pb, 0, sizeof pb);
        rd(sps + 0x2a34, sb, 3); rd(pps, pb, sizeof pb); rd(hdr + 0x29c, hb, 4);
        const uint32_t sw = rd32(sps + 0xe10), sh = rd32(sps + 0xe14);
        if (verbose_now) {
            n48t("hevc frame=%llu nal=%u tid+1=%u type=%u frameIndex=%d poc=%d | L0[0] frameIndex=%d poc=%d num_ref_l0-1=%u | recon frameIndex=%d | source %ux%u %08x",
                 (unsigned long long)n, nal, tid1, slice_type, frame, poc, ref_frame, ref_poc, rd32(hdr + 0x2a0), (int32_t)rd32(p + 0x380), w, h, (unsigned)format);
            n48t("hevc sps %ux%u conf=%u (%u %u %u %u) depth8=%u poc_bits=%u mincb-3=%u ctbdiff=%u mintb-2=%u tbdiff=%u depth %u/%u scaling=%u amp=%u sao=%u pcm=%u rps_sets=%u lt=%u (lt_sps=%u) tmvp=%u sis=%u",
                 sw, sh, rd32(sps + 0xe18) & 0xff, rd32(sps + 0xe1c), rd32(sps + 0xe20), rd32(sps + 0xe24), rd32(sps + 0xe28), rd32(sps + 0xe2c), rd32(sps + 0xe34) + 4,
                 rd32(sps + 0x113c), rd32(sps + 0x1140), rd32(sps + 0x1144), rd32(sps + 0x1148), rd32(sps + 0x114c), rd32(sps + 0x1150), rd32(sps + 0x1154) & 0xff,
                 sb[0], sb[1], sb[2], rd32(sps + 0x2a4c), rd32(sps + 0x8dd8) & 0xff, rd32(sps + 0x8ddc), rd32(sps + 0x8e80) & 0xff, (rd32(sps + 0x8e80) >> 8) & 0xff);
            n48t("hevc pps id=%u dep=%u outflag=%u extra=%u sdh=%u cabac_init_present=%u init_qp-26=%d cip=%u tskip=%u cuqpd=%u depth=%u cb=%d cr=%d slice_chroma=%u wp=%u wbp=%u tqb=%u tiles=%u wpp=%u lf_slices=%u dbk_ctl=%u dbk_ovr=%u dbk_off=%u beta=%d tc=%d lists_mod=%u ext=%u",
                 rd32(pps), pb[8], pb[9], rd32(pps + 0xc), pb[0x10], pb[0x11], (int32_t)rd32(pps + 0x1c), pb[0x20], pb[0x21], pb[0x22], rd32(pps + 0x24), (int32_t)rd32(pps + 0x28),
                 (int32_t)rd32(pps + 0x2c), pb[0x30], pb[0x31], pb[0x32], pb[0x33], rd32(pps + 0x34) & 0xff, (rd32(pps + 0x34) >> 8) & 0xff, (rd32(pps + 0xec) >> 8) & 0xff,
                 (rd32(pps + 0xec) >> 16) & 0xff, rd32(pps + 0xec) >> 24, rd32(pps + 0xf0) & 0xff, (int32_t)rd32(pps + 0xf4), (int32_t)rd32(pps + 0xf8), rd32(pps + 0x19dc) & 0xff, rd32(pps + 0x19e4) & 0xff);
            n48t("hevc slice no_out=%u pps=%u out=%u poc_lsb=%u rps_sps=%u rps_idx=%u lt_sps=%u lt_pics=%u tmvp=%u sao=%u/%u ovr=%u l0-1=%u mod0=%u cabac_init=%u merge5-=%u qpd=%d cb=%d cr=%d dbk_ovr=%u dbk_off=%u beta=%d tc=%d lf=%u | qp=%u",
                 (rd32(hdr) >> 8) & 0xff, rd32(hdr + 4), rd32(hdr + 0x18) & 0xff, rd32(hdr + 0x20), rd32(hdr + 0x24) & 0xff, rd32(hdr + 0x28), rd32(hdr + 0x1b4), rd32(hdr + 0x1b8),
                 hb[0], hb[1], hb[2], hb[3], rd32(hdr + 0x2a0), rd32(hdr + 0x2a8) & 0xff, (rd32(hdr + 0x32c) >> 8) & 0xff, rd32(hdr + 0x77c), (int32_t)rd32(hdr + 0x780),
                 (int32_t)rd32(hdr + 0x784), (int32_t)rd32(hdr + 0x788), (rd32(hdr + 0x78c) >> 8) & 0xff, (rd32(hdr + 0x78c) >> 16) & 0xff, (int32_t)rd32(hdr + 0x790),
                 (int32_t)rd32(hdr + 0x794), rd32(hdr + 0x798) & 0xff, qpp ? rd32(qpp + 0x10) : 0);
            if (atomic_load(&verbose)) { n48b("hevc.slice.rps", hdr + 0x20, 0x1a0); n48b("hevc.sps.rps", sps + 0x2a4c, 0x100); }
        }
        if ((format != 0x34323076 /* 420v */ && format != 0x34323066 /* 420f */) || IOSurfaceGetPlaneCount(surface) != 2) why = "source pixel format";
        else if (w < 384 || w > 4096 || h < 128 || h > 2304 || ((w | h) & 1)) why = "source size";
        else if (c->enc_open && (c->enc_stream.width != w || c->enc_stream.height != h)) why = "source size changed";
        if (!why && !c->enc_open) {
            /* The stream is entirely ours (as for H.264): the plug-in takes VPS / SPS / PPS out of the driver's output (its
             * NAL walker 0x26d61 + VTEncoderSessionCreateVideoFormatDescriptionFromHEVCParameterSets at 0x6c3f), so parameter
             * sets and slice headers come from n48enc_bits.c and agree with what the hardware codes; the plug-in's own parsed
             * SPS / PPS (logged above) never reach the stream. From the plug-in per picture: key or not, and the QP. */
            struct n48e_stream st;
            memset(&st, 0, sizeof st);
            st.codec = N48V_CODEC_HEVC_ENC; st.width = w; st.height = h; st.profile = 1;
            st.full_range = format == 0x34323066;
            /* Colour signalling. The format description of an HEVC session is made from OUR parameter sets, so what the stream
             * does not say, the file does not say (17 Nov 2026: OBS's 4K HEVC recordings held full-range samples tagged as
             * nothing: "yuv420p(tv)", while the H.264 route, whose description AppleGVA builds, was right). The session's
             * colour properties are in the plug-in's own parsed SPS: vui_parameters_present_flag at +0x8e82, the VUI
             * structure at +0x8e84 (its dump routine 0x105ff: +0x12 video_signal_type_present_flag, +0x18
             * video_full_range_flag, +0x19 colour_description_present_flag, +0x1c / +0x20 / +0x24 primaries / transfer /
             * matrix). The RANGE follows the source pixel format (it is what the samples are); the three codes are taken
             * only when each is a defined value. */
            {
                const uint32_t v0 = rd32(sps + 0x8e80), v1 = rd32(sps + 0x8e94), v2 = rd32(sps + 0x8e9c);
                const int p_vui = (v0 >> 16) & 0xff, p_signal = p_vui && ((v1 >> 16) & 0xff);
                const int p_full = p_signal && (v2 & 0xff), p_desc = p_signal && ((v2 >> 8) & 0xff);
                const uint32_t pr = rd32(sps + 0x8ea0), tr = rd32(sps + 0x8ea4), mx = rd32(sps + 0x8ea8);
                if (p_desc && pr >= 1 && pr <= 22 && tr >= 1 && tr <= 18 && mx <= 14) {
                    st.primaries = (uint8_t)pr; st.transfer = (uint8_t)tr; st.matrix = (uint8_t)(mx ? mx : 2);
                }
                st.colour = st.full_range || p_signal;
                n48t("hevc colour: source %s range; plug-in VUI present=%d signal=%d full=%d description=%d (%u / %u / %u) -> stream colour=%u full=%u %u / %u / %u",
                     st.full_range ? "full" : "video", p_vui, p_signal, p_full, p_desc, pr, tr, mx, st.colour, st.full_range, st.primaries, st.transfer, st.matrix);
            }
            n48e_stream_defaults(&st);
            c->enc_out = malloc(ENC_OUT_BYTES);
            const int rc = !c->enc_out ? N48E_FAILED : n48e_open(&c->enc, &st);
            if (rc != N48E_OK) { why = "kernel encode session"; n48e("hevc encode: no kernel session for %ux%u (rc %d, reason 0x%x)", w, h, rc, c->enc.last_reason); }
            else { c->enc_stream = st; c->enc_open = 1; c->hev_prev_frame = -1; n48t("hevc encode session %ux%u (plug-in SPS %ux%u)", w, h, sw, sh); }
        }
        if (!why) {
            const struct n48e_stream *st = &c->enc_stream;
            const int key = slice_type == 2 || (nal >= 16 && nal <= 21) || !c->enc_index;
            if (!key && c->hev_prev_frame >= 0 && ref_frame != c->hev_prev_frame && c->failures < 4)
                n48t("hevc frame=%llu: the plug-in's reference is frameIndex %d (poc %d), the hardware uses the previous picture %d (poc %d)", (unsigned long long)n, ref_frame, ref_poc, c->hev_prev_frame, c->hev_prev_poc);
            uint32_t qp = qpp ? rd32(qpp + 0x10) : 26;
            if (qp > 51) qp = 51;
            const uint32_t cw = n48e_coded_width(st), ch = n48e_coded_height(st);
            const uint8_t *data = NULL;
            size_t bytes = 0, total = 0;
            int was_key = key;
            uint8_t *out = c->enc_out;
            static const uint8_t sc[4] = {0, 0, 0, 1};
            if (IOSurfaceLock(surface, kIOSurfaceLockReadOnly, NULL) != kIOReturnSuccess) why = "source lock";
            else {
                enc_plane(n48e_luma(&c->enc), c->enc.pitch, IOSurfaceGetBaseAddressOfPlane(surface, 0), IOSurfaceGetBytesPerRowOfPlane(surface, 0), w, h, cw, ch, 0);
                enc_plane(n48e_chroma(&c->enc), c->enc.pitch, IOSurfaceGetBaseAddressOfPlane(surface, 1), IOSurfaceGetBytesPerRowOfPlane(surface, 1), w, h / 2u, cw, ch / 2u, 1);
                IOSurfaceUnlock(surface, kIOSurfaceLockReadOnly, NULL);
                const struct n48e_rate r = {0, 0, 0, 0, qp, qp, 0, 51, 0};
                const int rc = n48e_encode(&c->enc, key, &r, &data, &bytes, &was_key);
                if (rc != N48E_OK) { why = "kernel encode"; n48e("hevc encode frame=%llu: kernel rc %d reason 0x%x", (unsigned long long)n, rc, c->enc.last_reason); }
            }
            if (!why) {
                if (was_key) {
                    memcpy(out + total, sc, 4); total += 4; total += n48e_hevc_vps(st, out + total, 200);
                    memcpy(out + total, sc, 4); total += 4; total += n48e_hevc_sps(st, out + total, 300);
                    memcpy(out + total, sc, 4); total += 4; total += n48e_hevc_pps(st, out + total, 100);
                }
                if (bytes > ENC_OUT_BYTES - total) why = "frame too large";
                else { memcpy(out + total, data, bytes); total += bytes; c->enc_index = c->enc.index; }
            }
            if (!why && total >= pool->bytes) why = "frame larger than the buffer";
            if (!why) {
                uint8_t *base = pool->addr[buffer];
                const size_t ring = pool->bytes, first = total < ring - at ? total : ring - (size_t)at;
                memcpy(base + at, out, first);
                if (first < total) memcpy(base, out + first, total - first);
                const uint64_t write = (at + total) % ring;
                const uint32_t bits = (uint32_t)(total * 8u);
                memcpy((void *)(p + 0x3a8), &write, 8);
                if (stats && rd(stats + 0x3c, &probe, 4)) memcpy((void *)(stats + 0x3c), &bits, 4);
                c->hev_prev_frame = frame; c->hev_prev_poc = poc;
                c->enc_frames++; c->enc_bytes += total;
                static mach_timebase_info_data_t tb;
                if (!tb.denom) mach_timebase_info(&tb);
                const uint64_t us = (mach_absolute_time() - t0) * tb.numer / tb.denom / 1000;
                c->enc_us += us;
                n48t("hevc encode frame=%llu %s nal=%u poc=%d qp=%u bytes=%zu at %llu -> %llu of %zu, %llu us (kernel %llu us)", (unsigned long long)n, was_key ? "KEY" : "P", nal, poc, qp,
                     total, (unsigned long long)at, (unsigned long long)write, ring, (unsigned long long)us, (unsigned long long)c->enc.last_kernel_us);
            }
        }
    }
    if (why) { status = 3; c->failures++; n48e("hevc encode frame=%llu FAILED: %s", (unsigned long long)n, why); }
    pthread_mutex_unlock(&c->mu);
    return status;
}
static int looks_like_pointer(uint64_t v) { return v >= 0x100000000ull && v < 0x7fffffffffffull && !(v & 7); }
static void record_other(struct drv *d, uintptr_t cmd, uint64_t n, uint64_t sub) {
    uintptr_t payload = rd64(cmd + 0x20), target = rd64(cmd + 0x30);
    char tag[48];
    n48b("other.cmd", cmd, 0x80);
    n48b("other.payload.tail", payload + 0x1200, 0x100);
    snprintf(tag, sizeof tag, "c%llx.payload", (unsigned long long)sub);
    n48t("other picture=%llu subtype=%llx payload=%p target=%p dep=%p", (unsigned long long)n, (unsigned long long)sub,
         (void *)payload, (void *)target, (void *)rd64(cmd + 0x28));
    n48b(tag, payload, 0x600);
    unsigned followed = 0;
    for (unsigned off = 0; off < 0x600 && followed < 24; off += 8) {
        uint64_t v = rd64(payload + off), probe;
        if (!looks_like_pointer(v) || !rd(v, &probe, 8)) continue;
        followed++;
        snprintf(tag, sizeof tag, "c%llx.p%03x", (unsigned long long)sub, off);
        size_t bytes = n < 4 ? 0x1800 : 0x200;
        for (unsigned k = 0; k < 2; k++) if (d->bitstream[k].live)
            for (uint32_t i = 0; i < d->bitstream[k].count; i++)
                if (v >= (uintptr_t)d->bitstream[k].addr[i] && v < (uintptr_t)d->bitstream[k].addr[i] + d->bitstream[k].bytes) bytes = 0x100;
        n48b(tag, (uintptr_t)v, bytes);
        if (n < 2) for (unsigned o2 = 0; o2 < 0x100; o2 += 8) { /* second level, first pictures only */
            uint64_t w = rd64((uintptr_t)v + o2);
            if (!looks_like_pointer(w) || !rd(w, &probe, 8)) continue;
            snprintf(tag, sizeof tag, "c%llx.p%03x.q%03x", (unsigned long long)sub, off, o2);
            n48b(tag, (uintptr_t)w, 0x200);
        }
    }
    for (unsigned k = 0; k < 2; k++) if (d->bitstream[k].live && d->bitstream[k].count) {
        snprintf(tag, sizeof tag, "c%llx.bitstream%u", (unsigned long long)sub, k);
        n48b(tag, (uintptr_t)d->bitstream[k].addr[0], n < 64 ? 0x40000 : 0x100); /* whole frames of the first pictures: the stream can be rebuilt */
    }
    if (target) {
        n48b("other.target", target, 0x40);
        uintptr_t tp = rd64(target + 0x20);
        n48b("other.target.payload", tp, 0x60);
        surface_note("other.target", rd64(tp + 0x10));
    }
}
static int schedule(void *driver, struct n48_avd_command_list *cmds, struct n48_avd_refcon_list *refs) {
    struct drv *d = drv_of(driver);
    n48t("ScheduleAVDCommands driver=%p cmds=%p refs=%p", driver, (void *)cmds, (void *)refs);
    if (!d || !cmds || !refs) return 5;
    if (cmds->count != refs->count) return 5;
    for (uint32_t i = 0; i < cmds->count; i++) {
        uintptr_t cmd = (uintptr_t)cmds->entries[i];
        uint32_t kind = rd32(cmd);
        uint64_t sub = rd64(cmd + 8);
        pthread_mutex_lock(&d->mu);
        struct refcon *r = &d->ring[d->ring_next];
        d->ring_next = (d->ring_next + 1) % RING;
        memset(r, 0, sizeof *r);
        r->magic = REF_MAGIC;
        r->drv = d;
        r->cmd = cmd;
        r->serial = ++d->serial;
        uint64_t picture = d->pictures;
        if (kind == 1) d->pictures++;
        pthread_mutex_unlock(&d->mu);
        n48t("Schedule[%u] cmd=%p kind=%x subtype=%llx ctx=%p payload=%p refcon=%p", i, (void *)cmd, kind,
             (unsigned long long)sub, (void *)rd64(cmd + 0x18), (void *)rd64(cmd + 0x20), (void *)r);
        n48b("Schedule.cmd", cmd, 0x40);
        uint32_t status = 0;
        if (kind == 1 && sub == 8) {
            if (!d->real_decode) record_h264(d, cmd, picture);
            if (d->fail_status && picture >= d->fail_from) {
                status = d->fail_status;
                n48t("h264 picture=%llu injected failure status=%u", (unsigned long long)picture, status);
            } else status = decode_h264(d, cmd, picture);
            if (!d->real_decode) status = 0; /* record mode reports every picture as finished */
        } else if (kind == 1 && sub == 0x1000) {
            if (!d->real_decode) { n48b("other.cmd", cmd, 0x80); n48b("vp9.payload", rd64(cmd + 0x20), 0x140); n48b("vp9.payload.tail", rd64(cmd + 0x20) + 0x1200, 0x80); }
            status = decode_vp9(d, cmd, picture);
            if (!d->real_decode) status = 0;
        } else if (kind == 1 && sub == 0x800) {
            if (!d->real_decode && picture < 2) record_other(d, cmd, picture, sub);
            status = decode_hevc(d, cmd, picture);
            if (!d->real_decode) status = 0;
        } else if (kind == 1 && !d->real_decode) record_other(d, cmd, picture, sub);
        else if (kind == 0x20) { /* encode command: recorded in full while the call log is on; nothing is encoded yet */
            pthread_mutex_lock(&d->mu);
            const uint64_t frame = d->enc_frames++;
            pthread_mutex_unlock(&d->mu);
            if (atomic_load(&verbose) && frame < 2) record_other(d, cmd, frame, 0x20000000u | sub);
            if (sub == 0x800 && d->real_decode) status = encode_h264(d, cmd, frame);
            else if (sub == 0x1000 && d->real_decode) status = encode_hevc(d, cmd, frame);
        }
        else n48b("Schedule.payload", rd64(cmd + 0x20), 0x60);
        r->done = 1;
        r->status = status;
        refs->entries[i] = (struct n48_avd_refcon *)r;
    }
    n48t("ScheduleAVDCommands -> 0 (%u)", cmds->count);
    return 0;
}
static int query_status(void *driver, struct n48_avd_query_list *list) {
    struct drv *d = drv_of(driver);
    if (!d || !list || !list->entries) return 5;
    for (uint32_t i = 0; i < list->count; i++) {
        struct n48_avd_query *q = &list->entries[i];
        struct refcon *r = (struct refcon *)q->refcon;
        if (!r || r->magic != REF_MAGIC) {
            n48t("Query[%u] refcon=%p invalid", i, (void *)r);
            return 5;
        }
        q->result10 = r->done ? 1 : (q->mode0c ? 1 : 2);
        q->result14 = r->done ? r->status : (q->mode0c ? 3 : 0);
        n48t("Query[%u] refcon=%p serial=%llu word8=%x mode=%u -> %u %u", i, (void *)r,
             (unsigned long long)r->serial, q->unknown08, q->mode0c, q->result10, q->result14);
    }
    return 0;
}

struct ctx_param {
    uint32_t kind, pad4;
    uint64_t subtype, word10;
    void *context;
    uint32_t selector, pad24;
    void *data;
};
struct ctx_param_list { uint32_t count, pad; struct ctx_param *entries; };
static int set_context(void *driver, struct ctx_param_list *list) {
    n48t("SetContextParameter driver=%p list=%p", driver, (void *)list);
    if (!drv_of(driver) || !list || !list->entries) return 5;
    for (uint32_t i = 0; i < list->count; i++) {
        struct ctx_param *e = &list->entries[i];
        n48t("SetContext[%u] kind=%x subtype=%llx ctx=%p selector=%u data=%p", i, e->kind,
             (unsigned long long)e->subtype, e->context, e->selector, e->data);
        n48b("SetContext.entry", (uintptr_t)e, 0x30);
        n48b("SetContext.data", (uintptr_t)e->data, e->kind == 0x20 ? 0x400 : 0x40);
    }
    return 0;
}
static int get_context(void *driver, struct ctx_param_list *list) {
    n48t("GetContextParameter driver=%p list=%p", driver, (void *)list);
    if (!drv_of(driver) || !list || !list->entries) return 5;
    for (uint32_t i = 0; i < list->count; i++) {
        struct ctx_param *e = &list->entries[i];
        n48t("GetContext[%u] kind=%x subtype=%llx ctx=%p selector=%u data=%p", i, e->kind,
             (unsigned long long)e->subtype, e->context, e->selector, e->data);
        n48b("GetContext.entry", (uintptr_t)e, 0x30);
        if (e->kind == 0x20) n48b("GetContext.data", (uintptr_t)e->data, 0x100);
        if (e->kind == 1 && e->selector == 11 && e->data) {
            uint32_t out[7] = {0, 0, 0, 0, 0, 0, 0};
            if (e->subtype == 8) {
                out[3] = 64;
                out[4] = 64;
                out[5] = 4096;
                out[6] = 2304;
            }
            memcpy(e->data, out, sizeof out);
        }
    }
    return 0;
}

static int set_driver(void *driver, struct n48_avd_driver_parameter_list *list) {
    struct drv *d = drv_of(driver);
    n48t("SetDriverParameter driver=%p list=%p", driver, (void *)list);
    if (!d || !list || !list->entries) return 5;
    int result = 0;
    for (uint32_t i = 0; i < list->count; i++) {
        struct n48_avd_driver_parameter *e = &list->entries[i];
        n48t("SetDriver[%u] type=%u value=%p", i, e->type, e->value);
        n48b("SetDriver.value", (uintptr_t)e->value, 0x20);
        result = 1;
        if (e->type == 1 && e->value) {
            memcpy(&d->window_q, e->value, 8);
            memcpy(&d->window_d, (uint8_t *)e->value + 8, 4);
            result = 0;
        } else if (e->type == 13 && e->value) result = 0;
    }
    n48t("SetDriverParameter -> %d", result);
    return result;
}
static int get_driver(void *driver, struct n48_avd_driver_parameter_list *list) {
    struct drv *d = drv_of(driver);
    n48t("GetDriverParameter driver=%p list=%p", driver, (void *)list);
    if (!d || !list || !list->entries) return 5;
    for (uint32_t i = 0; i < list->count; i++) {
        struct n48_avd_driver_parameter *e = &list->entries[i];
        n48t("GetDriver[%u] type=%u value=%p", i, e->type, e->value);
        if (e->type == 1 && e->value) {
            memcpy(e->value, &d->window_q, 8);
            memcpy((uint8_t *)e->value + 8, &d->window_d, 4);
        } else if (e->type == 14) {
            e->value = &root;
        } else if (e->type == 13 && e->value) {
            uint32_t limit = (uint32_t)N48_BANDWIDTH;
            memcpy(e->value, &limit, 4);
        } else if (e->type == 9 && e->value) {
            uint32_t q[4];
            memcpy(q, e->value, sizeof q);
            n48t("GetDriver availability kind=%x subtype=%x engine=%u", q[0], q[1], q[2]);
            q[3] = 0;
            for (uint32_t f = 0; f < root.function_count; f++)
                if (functions[f]->kind == q[0] && functions[f]->subtype == q[1] && functions[f]->engine_id == q[2])
                    q[3] = (uint32_t)functions[f]->bandwidth18;
            memcpy(e->value, q, sizeof q);
            if (!q[3]) return 1;
        } else {
            n48t("GetDriverParameter -> 1 (type %u)", e->type);
            return 1;
        }
    }
    n48t("GetDriverParameter -> 0");
    return 0;
}

static const struct n48_avd_api table = {
    .create_driver = (uintptr_t)create_driver,
    .delete_driver = (uintptr_t)delete_driver,
    .create_contexts = (uintptr_t)create_contexts,
    .delete_contexts = (uintptr_t)delete_contexts,
    .get_bitstream_info = (uintptr_t)get_bitstream_info,
    .allocate_bitstream_pool = (uintptr_t)allocate_bitstream,
    .free_bitstream_pool = (uintptr_t)free_bitstream,
    .get_pixel_info = (uintptr_t)get_pixel_info,
    .allocate_pixel_pool = (uintptr_t)allocate_pixel,
    .free_pixel_pool = (uintptr_t)free_pixel,
    .schedule_commands = (uintptr_t)schedule,
    .query_status = (uintptr_t)query_status,
    .set_context_parameter = (uintptr_t)set_context,
    .get_context_parameter = (uintptr_t)get_context,
    .set_driver_parameter = (uintptr_t)set_driver,
    .get_driver_parameter = (uintptr_t)get_driver,
};

int n48avd_publish(struct n48_avd_api **out, struct n48_avd_caps *caps, int real_decode) {
    if (!out || !caps) return -1;
    pthread_once(&caps_once, caps_init);
    atomic_store(&real_mode, real_decode);
    root.function_count = 7; /* H.264, VP9, HEVC (+ chain records); a kernel without a codec refuses it at CreateContexts */
    /* + H.264 encode (proven on the card 17 Nov, kernel 0.0.956: direct test PSNR 45 - 48 dB, VideoToolbox 320p .. 2160p).
     * Switch for a bad day: /private/tmp/n48va-enc-off (or /private/var/tmp/n48va-enc-off, which survives a restart) = the
     * encoder is not offered and VideoToolbox uses its software encoder. */
    if (!strcmp(getprogname(), "VTEncoderXPCService") && access("/private/tmp/n48va-enc-off", F_OK) != 0 &&
        access("/private/var/tmp/n48va-enc-off", F_OK) != 0) root.function_count = 9;   /* + HEVC encode (proven 17 Nov, kernel 0.0.957) */
    struct n48_avd_caps result;
    memset(&result, 0, sizeof result);
    result.renderer_id = UINT32_C(0x01020002);
    result.capability_object = &root;
    result.unknown10 = 1;
    memcpy(result.driver_name, "Navi48VADriver", sizeof "Navi48VADriver");
    *caps = result;
    *out = (struct n48_avd_api *)&table;
    n48t("AVD_CreateAVDAccelerator -> 0 table=%p root=%p real=%d", (void *)&table, (void *)&root, real_decode);
    return 0;
}
int n48avd_destroy(struct n48_avd_api *api) {
    n48t("AVD_DestroyAVDAccelerator api=%p", (void *)api);
    return !api || api == &table ? 0 : -1;
}
