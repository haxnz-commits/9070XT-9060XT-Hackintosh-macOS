#include "native_iokit.h"
#include "native_subset.h"
#include "vcn_service_abi.h"
#include <IOKit/IOKitLib.h>
#include <CoreFoundation/CoreFoundation.h>
#include <os/log.h>
#include <pthread.h>
#include <time.h>
#include <mach/mach.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>

_Static_assert((uint32_t)kIOReturnBusy == N48_NATIVE_BUSY, "native Busy matches the installed SDK");

static os_log_t logger;
static pthread_once_t log_once = PTHREAD_ONCE_INIT;
static void init_log(void) { logger = os_log_create("com.navi48.va", "native"); }
static void log_event(void *opaque, const char *stage, int status, uint32_t reason) {
    (void)opaque;
    pthread_once(&log_once, init_log);
    os_log_error(logger, "%{public}s rc=%{public}d reason=%{public}u (%{public}s)",
                 stage, status, reason, n48_reason_name(reason));
}
/* Reviewer (16 Nov, card run m1): the kernel has eight native sessions for WindowServer and every GPU application
 * together. All decoders of this process share ONE connection (the VCN service keeps up to four decode sessions per
 * owner); it is closed when the last decoder goes. */
static pthread_mutex_t shared_mu = PTHREAD_MUTEX_INITIALIZER;
static uint32_t shared_connection, shared_users, hello_count;
static uint64_t hello_out[4];
static int hello_done;
static int open_native_once(uint32_t *connection);
/* 16 Nov (card: the kernel has eight GPU sessions for WindowServer and every GPU application; a decoder service took TWO
 * of them: the Metal bundle's own native client, opened when VideoToolbox asks for the Metal device, and this bridge's).
 * When this process already holds a native client connection that has said Hello and answers the VCN status call, the
 * bridge borrows it instead of opening a second one: the VCN selectors and the two small buffer objects ride on the
 * session the Metal bundle already has. Found among the task's own ports: kernel-object type 29 = an IOKit connection
 * (probe sess/portprobe.c); any other connection refuses selector 43 with this argument shape. A borrowed connection is
 * never closed here and gets no second Hello. */
extern kern_return_t mach_port_kobject(ipc_space_t task, mach_port_name_t name, natural_t *object_type, mach_vm_address_t *object_addr);
static int shared_borrowed;
static uint32_t borrow_connection(void) {
    mach_port_name_array_t names = NULL;
    mach_port_type_array_t types = NULL;
    mach_msg_type_number_t n = 0, tn = 0;
    if (mach_port_names(mach_task_self(), &names, &n, &types, &tn) != KERN_SUCCESS) return 0;
    uint32_t found = 0;
    for (mach_msg_type_number_t i = 0; i < n && i < tn && !found; i++) {
        natural_t kind = 0;
        mach_vm_address_t address = 0;
        if (!(types[i] & MACH_PORT_TYPE_SEND) ||
            mach_port_kobject(mach_task_self(), names[i], &kind, &address) != KERN_SUCCESS || kind != 29) continue;
        struct n48v_reply reply;
        size_t bytes = sizeof reply;
        const uint64_t handle = 0;
        memset(&reply, 0, sizeof reply);
        if (IOConnectCallMethod(names[i], N48V_STATUS, &handle, 1, NULL, 0, NULL, NULL, &reply, &bytes) == kIOReturnSuccess &&
            bytes == sizeof reply && reply.version == N48V_VERSION && (reply.flags & 1u) && !(reply.flags & 4u)) found = names[i];
    }
    if (names) vm_deallocate(mach_task_self(), (vm_address_t)names, n * sizeof *names);
    if (types) vm_deallocate(mach_task_self(), (vm_address_t)types, tn * sizeof *types);
    return found;
}
static int open_native(void *opaque, uint32_t *connection) {
    (void)opaque;
    /* A connection per decoder (0.5.15). On one shared connection, a slow BoFree/DESTROY of one decoder (the kernel's own_wait under
     * the session lock) stalled every other decoder of the process for seconds (19 Dec: aerial screensaver on 3 displays, up to 52 s).
     * Switch file /private/tmp/n48va-shared-connection: the old shared connection. */
    if (access("/private/tmp/n48va-shared-connection", F_OK) != 0) return open_native_once(connection);
    pthread_mutex_lock(&shared_mu);
    int rc = kIOReturnSuccess;
    if (!shared_connection) {
        shared_borrowed = 0;
        /* OFF by default (16 Nov: the first card run with it on ended in CREATE "no resources" and failed pictures; not
         * understood yet, the GPU sessions were nearly full at the time). Opt in for experiments with the switch file. */
        if (access("/private/tmp/n48va-share-session", F_OK) == 0 && (shared_connection = borrow_connection())) {
            shared_borrowed = 1;
            pthread_once(&log_once, init_log);
            os_log_error(logger, "open: using the native client connection this process already has (0x%{public}x)", shared_connection);
        } else rc = open_native_once(&shared_connection);
    }
    if (rc == kIOReturnSuccess && shared_connection) shared_users++;
    else shared_connection = 0;
    *connection = shared_connection;
    pthread_mutex_unlock(&shared_mu);
    return rc;
}
static int open_native_once(uint32_t *connection) {
    *connection = 0;
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault,
        IOServiceMatching("Navi48Bringup"));
    if (!svc) return kIOReturnNotFound;
    CFTypeRef prop = IORegistryEntryCreateCFProperty(svc, CFSTR("Navi48,VCNService"),
                                                    kCFAllocatorDefault, 0);
    int enabled = 0;
    if (prop && CFGetTypeID(prop) == CFNumberGetTypeID())
        CFNumberGetValue((CFNumberRef)prop, kCFNumberIntType, &enabled);
    /* 0.2.1 (2 Dec 2026, Safari): com.apple.WebKit.GPU decodes VP9 in-process and its sandbox denies iokit-get-properties on
     * Navi48Bringup ("deny(1) iokit-get-properties ... property:Navi48,VCNService"), so the property cannot be read there. An
     * unreadable property is "unknown", not "off": the accelerator open below is still tried, and the service's own STATUS /
     * CREATE answer decides (a kernel with the service off refuses there). A property that reads as anything but 1 still refuses. */
    const int unknown = !prop;
    if (prop) CFRelease(prop);
    IOReturn rc = kIOReturnUnsupported;
    if (enabled == 1 || unknown) {
        /* Reviewer (16 Nov, card run x1): a sandboxed process (VTDecoderXPCService) may open user clients
         * only on IOAccelerator services ("deny iokit-open-user-client IOAccelNavi48NativeClient" on
         * Navi48Bringup). The accelerator route creates the same native client as an application session,
         * which the kernel admits to the VCN selectors. The owner route stays as the fall-back (root tools). */
        io_service_t accel = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("Navi48Accelerator"));
        IOReturn accel_rc = kIOReturnNotFound;
        if (accel) {
            accel_rc = rc = IOServiceOpen(accel, mach_task_self(), N48N_UC_TYPE, connection);
            IOObjectRelease(accel);
        }
        if (rc != kIOReturnSuccess) {
            *connection = 0;
            rc = IOServiceOpen(svc, mach_task_self(), N48N_UC_TYPE, connection);
        }
        pthread_once(&log_once, init_log);
        os_log_error(logger, "open: accelerator service %{public}s rc=0x%{public}x, final rc=0x%{public}x",
                     accel ? "found" : "NOT found", (unsigned)accel_rc, (unsigned)rc);
    }
    IOObjectRelease(svc);
    return rc;
}
static int close_native(void *opaque, uint32_t connection) {
    (void)opaque;
    int rc = kIOReturnSuccess;
    pthread_mutex_lock(&shared_mu);
    if (connection && connection != shared_connection) { /* a per-decoder connection (the default since 0.5.15) */
        pthread_mutex_unlock(&shared_mu);
        return IOServiceClose(connection);
    }
    if (connection && connection == shared_connection && shared_users && !--shared_users) {
        if (!shared_borrowed) rc = IOServiceClose(connection); /* a borrowed connection belongs to the Metal bundle */
        shared_borrowed = 0;
        shared_connection = 0;
        hello_done = 0;
    }
    pthread_mutex_unlock(&shared_mu);
    return rc;
}
static int call_native(void *opaque, uint32_t c, uint32_t selector,
                       const uint64_t *si, uint32_t ni, const void *in, size_t bytes,
                       uint64_t *so, uint32_t *no, void *out, size_t *outbytes) {
    (void)opaque;
    if (selector == N48N_SEL_HELLO && so && no) { /* one Hello per shared connection; later decoders get its answer */
        pthread_mutex_lock(&shared_mu);
        int rc = kIOReturnSuccess;
        if (shared_borrowed && c == shared_connection) { /* its owner has said Hello; this is the answer the bridge checks */
            hello_out[0] = N48N_ABI_VERSION; hello_out[1] = hello_out[2] = hello_out[3] = 0;
            hello_count = 4;
        } else if (!(hello_done && c == shared_connection)) {
            uint32_t n = 4;
            rc = IOConnectCallMethod(c, selector, si, ni, in, bytes, hello_out, &n, out, outbytes);
            hello_done = rc == kIOReturnSuccess && n == 4 && c == shared_connection;
            hello_count = n;
        }
        uint32_t give = *no < hello_count ? *no : hello_count;
        for (uint32_t i = 0; i < give; i++) so[i] = hello_out[i];
        *no = give;
        pthread_mutex_unlock(&shared_mu);
        return rc;
    }
    const uint64_t t0 = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
    const int rc = IOConnectCallMethod(c, selector, si, ni, in, bytes, so, no, out, outbytes);
    const uint64_t ms = (clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - t0) / 1000000u;
    if (ms >= 500) { /* a call that held up the others: which selector, on which connection */
        pthread_once(&log_once, init_log);
        os_log_error(logger, "slow call: selector %{public}u on connection 0x%{public}x took %{public}llu ms (rc 0x%{public}x, scalar0 %{public}llu)",
                     selector, c, (unsigned long long)ms, rc, ni && si ? (unsigned long long)si[0] : 0ull);
    }
    return rc;
}
static int map_native(void *opaque, uint32_t c, uint32_t bo, uint8_t **p, size_t *n) {
    (void)opaque;
    mach_vm_address_t address = 0;
    mach_vm_size_t size = 0;
    /* Reviewer (16 Nov): the default mapping of a VRAM object is uncached (555 ms to read one 4K picture).
     * Ask for a write-combined mapping; streaming loads (nv12.c) then read whole lines. Fall back to the
     * default if the kernel refuses the cache mode. */
    int rc = IOConnectMapMemory64(c, bo, mach_task_self(), &address, &size, kIOMapAnywhere | kIOMapWriteCombineCache);
    if (rc) {
        address = 0;
        size = 0;
        rc = IOConnectMapMemory64(c, bo, mach_task_self(), &address, &size, kIOMapAnywhere);
    }
    *p = (uint8_t *)(uintptr_t)address;
    *n = (size_t)size;
    return rc;
}
static int unmap_native(void *opaque, uint32_t c, uint32_t bo, uint8_t *p) {
    (void)opaque;
    return IOConnectUnmapMemory64(c, bo, mach_task_self(), (mach_vm_address_t)(uintptr_t)p);
}
static void diagnostic_native(void *opaque, uint32_t c, uint32_t selector) {
    (void)opaque;
    pthread_once(&log_once, init_log);
    io_service_t svc = IO_OBJECT_NULL;
    if (IOConnectGetService(c, &svc) || !svc) return;
    CFTypeRef prop = IORegistryEntryCreateCFProperty(svc, CFSTR("Navi48,VCNServiceLastReply"),
                                                    kCFAllocatorDefault, 0);
    char line[256];
    if (prop && CFGetTypeID(prop) == CFStringGetTypeID() &&
        CFStringGetCString((CFStringRef)prop, line, sizeof line, kCFStringEncodingUTF8))
        os_log_error(logger, "selector=%{public}u last-reply advisory (may belong to another caller): %{public}s",
                     selector, line);
    if (prop) CFRelease(prop);
    IOObjectRelease(svc);
}
static int wait_native(void *opaque, unsigned milliseconds) {
    (void)opaque;
    if (milliseconds != N48_BUSY_DELAY_MS) return EINVAL;
    const struct timespec delay = {0, (long)milliseconds * 1000000};
    /* A signal interrupts the retry rather than introducing an unbounded loop. */
    return nanosleep(&delay, NULL) ? errno : 0;
}
static int wait_native_us(void *opaque, unsigned microseconds) {
    (void)opaque;
    if (!microseconds || microseconds > 1000u) return EINVAL;
    const struct timespec delay = {0, (long)microseconds * 1000};
    return nanosleep(&delay, NULL) ? errno : 0;
}
struct n48_io n48_iokit_transport(void) {
    return (struct n48_io){.open = open_native, .close = close_native, .call = call_native,
        .map = map_native, .unmap = unmap_native, .log = log_event,
        .diagnostic = diagnostic_native, .wait_ms = wait_native, .wait_us = wait_native_us};
}
