//
//  native_s1c.cpp - native-stack step S1c (kext 0.0.601): the engine behind Navi48NativeClient. See native_s1c.h for the shape and
//  native_s1c_pure.h for the arithmetic (host-tested by tests/native_s1c_test.cpp, which drives the same pure functions).
//
//  What this file WRITES (and nothing else): VRAM pages it allocated from the two VRAM pools (through BAR0 for the visible pool); the
//  native VMID's own registers CONTEXT8 BASE_LO/HI + START/END (open, and the park at close); GART PTEs inside its own 16-page fence
//  window; system memory it allocated; the kernel GFX ring (the KGQ) and its wptr shadow / doorbell; the native seqno slot in the CP
//  write-back page (kCPWBOffsetNativeSeq, zeroed at open). It writes no other hardware register, and the TLB flushes are the existing
//  gmc_flush_gpu_tlb. It never calls native_s1b_refuse.
//
// (ABI 1.9) BoImportHost (n1c_bo_import_host) wires a page-aligned range of the CALLER's address space and maps its scattered physical pages into VMID 8 as SYSTEM|SNOOPED
//  entries (the GTT leaf flags). The only new writes: the VMID-8 PTEs of such a BO (in the client's own tree) and, from the HUNG latch, the "Navi48,Ready" property on the Metal nub.
//
// (GPU-apps G1, boot-arg navi48-g1=1, default OFF) the hang-recovery verbs (n1c_g1_verb, the block at the end of this file). With the boot-arg ON they ALSO write:
//  kernel GFX ring dwords outside the live range (NOPs) and, after an ACKED MES unmap, the whole ring (NOPs), the CP write-back rptr / wptr words and the MQD memory
//  (cp_gfx_mqd_init); they send MES RESET / REMOVE_QUEUE / ADD_QUEUE frames for GFX pipe 0 queue 0 (the doorbell writes are mes_submit_pkt's and ring_emit's own); and they clear the HUNG latch after a verified probe. REGISTER WRITES (0.0.626 correction of the 0.0.623 text "No MMIO register write", which was wrong): none of their own, but the paths they call write registers, all in the graphics block, the VM/TLB block or HDP: the doorbells (MES and ring), GRBM_GFX_CNTL twice (cp_map_gfx_kgq_mes -> cp_dump_gfx_hqd), the VMID-8 TLB-invalidate registers (setup_bo -> flush_vmid), the CONTEXT8 registers (program_root at open and close) and the HDP flush (amdgpu_hdp_flush). Nothing in DCN, PSP or SMU.
//
// (GPU-apps G2, boot-arg navi48-multisession=1, default OFF) up to four sessions, slot i on VMID 8 + i, each with its own tree, BO / map tables, fence window, caps,
//  lock and last seqno; one shared in-order ring. With the switch ON this file ALSO writes: the CONTEXT9..11 registers (CNTL once to the S1b geometry with cntl_native,
//  then BASE / START / END at open and the park at close, exactly as CONTEXT8), those VMIDs' TLB invalidates, their slots' fence-window GART PTEs, and - on a stall whose
//  oldest unretired submission belongs to a non-WindowServer session - the G1 recovery on its own initiative: ring dwords outside the live range (NOPs), one MES RESET
//  (reset_legacy_gfx) frame and one kernel probe RELEASE_MEM on the ring. Nothing in DCN, PSP or SMU. With the switch OFF the behaviour is 0.0.626's (one session, VMID 8).
//
#include <string.h>
#include "card_profile.h"   // Amdgpu::tester_desktop()
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOUserClient.h>   // IOUserClient::removeMappingForDescriptor (n1c_unmap_for_close)
#include <kern/clock.h>
#include <kern/thread_call.h>   // The surface cache timer (vcn_service_native.inc)
#include <libkern/OSAtomic.h>

// VCN48-BEGIN
#include "vcn_service.h"
// VCN50-BEGIN
#include "vcn50.h"
// VCN50-END
#include "Navi48Bringup.hpp"
#include "regs.hpp"
// VCN48-END
#include "native_s1c.h"
#include "native_startup_trace.h"
#include "Navi48DpSnapshotCopy.h"
#include "native_dp_path_pure.h"   // review fix: 672's lock-free present / close unless the DP producer protocol is qualified
#include "native_scan_retention.h"
#include "native_hostimport_pure.h"   // (ABI 1.9) BoImportHost
#include "native_shadow_pure.h"       // 0.1.164: a shadow is attached only with its token
#include <sys/random.h>               // read_random: the shadow tokens
#include "n48_quar_pure.h"            // roadmap-4k160 889: system memory an application session gives back is held before it is unwired
#include "Navi48MetalNub.hpp"        // hungLatched() writes Navi48,Ready = 0
#include <IOKit/IOMemoryDescriptor.h>
#include "dcn/navi48_dcn.hpp"     // N48dcn::scan* (the scanout path behind selectors 9..14)
#include "dcn/navi48_dp_abort.h"
#include "dcn/navi48_scanout_pure.h"
#include "dcn/navi48_scanx_flow.h"   // (M6 Stage 1b) teardown (the instances restored before any BO is touched); 0.0.662: teardown_all, three instances
#include "native_disp.h"          // N48m6_latched_on / n48m6flip_latched_on (the selectors 22..26 latch)
#include "smu_dal.h"          // dal_run_step (selector 15, the DISPCLK/DPPCLK experiment)
#include "amdgpu_log.h"
#include "amdgpu_field_defs.h"
#include "amdgpu_gfx.h"
#include "amdgpu_pm4.h"
#include "cp_pm4_gfx12.h"
#include "native_d2pin_pure.h" // The monitor B pair's pin / free / alloc decisions (host-tested)
#include "native_g1_pure.h"   // (G1) hang recovery (boot-arg navi48-g1=1, default OFF)
#include "native_g2_pure.h"   // (G2) several sessions (boot-arg navi48-multisession=1, default OFF)
#include "dp_late_pure.h"     // roadmap-4k160 0.0.810 (C2b + C2c): late / stale DP frames are skipped; the recovery window
#include "dp_retain_pure.h"   // roadmap-4k160 0.0.813 (M2): a stopped DP producer freezes only the DP hand-off buffers
#include "native_reclaim_pure.h"   // roadmap-4k160 0.0.814 (C2d): a DEAD slot comes back once its GPU work is provably over
#include "n48_relax_pure.h"         // roadmap-4k160 0.0.815 (C3c-1): waits nap instead of spinning
#include "n48_xreserve_pure.h"      // roadmap-4k160 881: the second display's slot reserve
#include "n48_vmfault_pure.h"       // roadmap-4k160 0.0.817 (C3d): GPU page faults charged to their session
#include "n48_userq_pure.h"         // roadmap-4k160 0.0.819 (C5 / K1): the MES user-queue proof experiment
#include "n48_userq_sess_pure.h"    // roadmap-4k160 0.0.820 (C5 / K2): an application session on its own MES user queue
#include "amdgpu_mes.h"
#include "native_g5_pure.h"   // (G5 Stage 1) the application credit (boot-arg navi48-g5=1, default OFF)
#include "../dcn/navi48_dp160_rounds.h"   // (D1b-2) the round re-arm rules (pure)
#include "native_c4c_pure.h"  // (C4c-1) a refused VRAM request of an application spills into system memory
#include "native_g4_pure.h"   // (G4) the APP role, the allow-list, the budget report, the close-path mapping rule (boot-arg navi48-apps=1, default OFF)
#include "native_reserve_pure.h"   // 0.1.165: card memory that applications cannot take from WindowServer (boot-arg navi48-wsreserve)
#include <pexpert/pexpert.h>  // PE_parse_boot_argn (navi48-g1)

#define N1C_LOG(fmt, ...) AMDGPU_LOG("native-s1c", fmt, ##__VA_ARGS__)

namespace n48 { uint64_t hw_hook_ramtop_derived_or_zero(); }   // apple/AppleHardwareHook.cpp (0.0.612 review item A): the EFI-map RAM top, 0 = not read cleanly
IOService *navi48_bringup_service(void);                       // Navi48Bringup.cpp (0.1.178 3B1: publishes Navi48,WsHiFirst4to16M)

// VCN45-BEGIN
#include "vcn_runtime.h"
#include "vcn_runtime45.h"
// VCN46-BEGIN
#include "vcn_runtime46.h"
// VCN46-END
// VCN45-END
namespace amdgpu {

using namespace n48native;
using namespace n48native::s1c;

// The pure header's codes are the kernel's.
static_assert(kOk == (uint32_t)kIOReturnSuccess && kBadArg == (uint32_t)kIOReturnBadArgument && kNotFound == (uint32_t)kIOReturnNotFound &&
              kUnsupported == (uint32_t)kIOReturnUnsupported && kNoMemory == (uint32_t)kIOReturnNoMemory &&
              kNoResources == (uint32_t)kIOReturnNoResources && kNotReady == (uint32_t)kIOReturnNotReady &&
              kExclusive == (uint32_t)kIOReturnExclusiveAccess && kNotPrivileged == (uint32_t)kIOReturnNotPrivileged &&
              kNotPermitted == (uint32_t)kIOReturnNotPermitted && kTimeout == (uint32_t)kIOReturnTimeout &&
              kAborted == (uint32_t)kIOReturnAborted, "the contract's return codes are the IOReturn.h values");
static_assert(kNativeVmid == 8u, "S1c runs on VMID 8");
static_assert(n48native::g2::kBusy == (uint32_t)kIOReturnBusy, "R6's refusal is kIOReturnBusy");
static_assert(n48scan::kOk == (uint32_t)kIOReturnSuccess && n48scan::kBadArg == (uint32_t)kIOReturnBadArgument && n48scan::kNotFound == (uint32_t)kIOReturnNotFound &&
              n48scan::kUnsupported == (uint32_t)kIOReturnUnsupported && n48scan::kNoResources == (uint32_t)kIOReturnNoResources &&
              n48scan::kNotReady == (uint32_t)kIOReturnNotReady && n48scan::kBusy == (uint32_t)kIOReturnBusy &&
              n48scan::kNotPermitted == (uint32_t)kIOReturnNotPermitted && n48scan::kNoDevice == (uint32_t)kIOReturnNoDevice,
              "the scanout pure header's codes are the IOReturn.h values");

// ---- state --------------------------------------------------------------------------------------------------------------------
enum : uint8_t { kBoNone = 0, kBoVis = 1, kBoHi = 2, kBoGtt = 3, kBoHost = 4 };   // kBoHost: 0.0.612, an import of the caller's memory (hmd / hpages)
struct Bo {
    uint8_t   kind;
    bool      uc;          // created UNCACHED
    uint64_t  size;        // 4 KiB rounded (what the caller asked for)
    uint64_t  mc;          // VRAM MC address (vis / hi)
    VRAMAllocation a;      // vis / hi
    uint8_t   pinMask;     // Bit i = this BO hosts scanout slot i (ScanoutRegister). Set and cleared ONLY under gCliLock; a set bit whose pinGen is older than n48dcn::scanGeneration() is STALE (its acquisition ended)
    uint32_t  pinGen;      // the scan generation the pins were recorded under
    uint8_t   pinMask1;    // (M6 Stage 2) bit k = this BO hosts INSTANCE 1's (the monitor A's) slot 0x10|k (SCANX_REGISTER); under gCliLock; stale when pinGen1 != n48dcn::scanXGeneration(1)
    uint32_t  pinGen1;
    uint8_t   pinMask2;    // (M6 Stage 1b) bit k = this BO hosts INSTANCE 2's slot 0x20|k (SCANX_REGISTER); under gCliLock; stale when pinGen2 != n48dcn::scanXGeneration(2)
    uint32_t  pinGen2;
    uint8_t   hostRO;      // 840: a host import of READ-ONLY caller memory (wired for reading only): its GPU mappings never get the write permission
    uint8_t   pinLeak;     // the console restore did NOT verify while this BO was pinned: it may still be scanned, so it is LEAKED (like HUNG), never freed
    uint8_t   budgeted;    // (G2) this VRAM BO is counted in gVramOthers (a non-WindowServer session, switch ON); taken off when its memory is freed
    uint8_t   sysCounted;  // (R4) this GTT / host-import BO is counted in gSysHeld (switch ON, any session); taken off only when its memory is really freed
    uint8_t   visCounted;  // (G4 review) this VISIBLE-pool BO is counted in gVisOthers (a non-WindowServer session, apps ON); taken off when its memory is freed
    SysMem    sm;          // gtt
    IODeviceMemory *vmd;   // vis: the ONE CPU-map descriptor of this BO, created on first clientMemoryForType, released at BoFree / close, leaked with the BO when HUNG
    IOMemoryDescriptor *hmd;   // host: the prepare()d descriptor of the caller's range; complete() + release() at BoFree / close, LEAKED when HUNG
    uint64_t *hpages;          // host: the physical page list (heap, hpageCount entries), freed with the descriptor
    uint32_t  hpageCount;
    uint32_t  shadowRid;   // roadmap-4k160 0.0.963: != 0 = this VRAM BO's memory is the SHARED shadow record `shadowRid` (gShadow; refcounted, freed by shadow_put, never by this record)
};
using n48native::g2::kMaxSessions;
static_assert(n48vcn48::kNativeSlots == kMaxSessions, "0.0.944: the decoder service tracks a closed owner per native slot");
constexpr uint32_t kArenaBlocks = (uint32_t)(kPtCap / 16384ull);   // 2048 blocks of 16 KiB (the pool's minimum allocation): one session's page-table cap
constexpr uint32_t kArenaBlockBytes = 16384u;
// With 64 sessions every session's cap no longer fits the uint16_t lists: the reserve is capped at 0xFFFF blocks (~1 GiB of
// page tables for all sessions together; each session keeps its own 32 MiB cap). Blocks are allocated lazily as before.
constexpr uint32_t kArenaReserve = (kArenaBlocks * kMaxSessions) < 0xFFFFu ? kArenaBlocks * kMaxSessions : 0xFFFFu;    // (G2) the per-boot reserve can hold every session's cap (with the switch OFF only kArenaBlocks are ever used)
static_assert(kArenaReserve <= 0xFFFFu, "page-table block indices fit the uint16_t lists");
struct Session {
    bool dpClosing; // one-way for this session; excludes ATTACH before legacy close/disarm
    bool wsBlanked; // set once when a closing WindowServer session zeroes its retained scanout surfaces
    bool dpOwnerExported; // sticky before a coordinator receives this session's token; closes the owner-discovery/request race
    uint64_t dpDrainRequest, dpDrainSeq; // ACK-bound native-ring completion watermark
    bool dpDrainProven;                  // (C2c) the drain was seen retired OUTSIDE every recovery window (stays proven)
    bool deadReclaim;                    // (C2d) this DEAD slot may be reclaimed (decided at close; n48reclaim::reclaimable_at_close)
    uint64_t deadEpoch;                  // The seqno epoch (gSeqEpoch) at that close
    uint64_t vmFaults;                   // (C3d) GPU page faults of this session (IH UTCL2 / VMC entries of its VMID); zeroed at open
    // (C5 / K2) this session's own MES user queue (n48_userq_sess_pure.h; native_userq_sess.inc). All zero at open.
    volatile uint32_t uqState;           // n48uqs::State (atomics)
    uint32_t uqDoorbell, uqPasid;        // written once at creation
    bool     uqBudget;                   // This session holds one place of the queue budget (gUqBudgetUsed); under gCliLock or the session lock
    uint64_t uqWc;                       // the queue's write counter in dwords, monotonic WITHIN one queue (under the session lock)
    uint64_t uqBase;                     // Everything queued in this session's earlier queues (it grows when the queue is parked); atomics, written under the session lock
    uint64_t uqLastSubmitNs;             // When this session last queued a job (the parking order); atomics
    uint64_t uqEmitted;                  // the seqno of the last job = uqBase + uqWc after it (atomics)
    uint64_t uqLastRetired, uqProgressNs;   // the stall clock: the last fence value seen and when it changed or the queue became busy (atomics)
    volatile UInt32 uqStalling;          // CAS: one thread runs uq_stall
    uint64_t uqCheckNs;                  // (C5 / K3) when the pipe was last looked at on this queue's behalf (atomics); the stall check counts from max(progress, check)
    uint64_t uqBusyStartNs;              // (busy boost) when this queue last went from idle to busy; 0 once that period has been counted (atomics)
    n48dp_gate dpPause; // session lock -> gCliLock; no hardware traffic
    IOService *dpProvider; // retained on negotiated attach; never released while scan ownership is unresolved
    struct {uint32_t state,lease;uint64_t startUs,endUs;} dpAbort; // 0 fresh,1 cancelling,2 resumed; sticky
    struct {
        VRAMAllocation allocation;
        N1cDpSnapshot info;
        uint64_t holdToken;
        uint32_t state; // 0 empty, 1 allocated, 2 copy attempted, 3 sealed, 4 active, 5 fault
    } dpSnapshot; // private to kernel, no BO/VA/fence handle; never freed on failure/close

    struct { n48n_scan_reg reg; uint32_t generation; uint64_t mc; } dpStaging[3];
    struct {
        VRAMAllocation allocation[3]; // snapshot extent aliases exactly one entry
        N1cDpFramePool info;
        uint64_t holdToken,lastTicket[3],busyTicket;
        uint32_t state; // 0 empty, 1 retained preparation, 2 ready, 3 live, 4 fault, 5 return held
        bool busy; // one fixed-watermark copy/flip; held across all lock-free waits
        bool returnRequested;
        uint64_t returnDeadlineNs,returnDrainSeq;
    } dpFrames;
    // roadmap-4k160 827 (D1b-2): the three private frame buffers of a FINISHED round (go + completed return), kept for the next
    // round of the same boot. n1c_dp_round_rearm moves them here and empties dpSnapshot / dpFrames; the prepare functions take
    // from here before they ask the allocator. Like the buffers themselves they are never freed (session close leaks them).
    struct { VRAMAllocation a[3]; uint32_t count, rounds; } dpSpare;

    n48native::scanretention::State scanRetention; // sticky until reboot after unverified scanout restoration
    bool      hello;
    uint8_t   boUsed[N48N_MAX_BOS];
    Bo        bo[N48N_MAX_BOS];
    uint32_t  bosHi;           // One past the highest handle in use; every boUsed[] at or above it is 0. The DP transport's guard scans the table three times on every display register access (measured 36 us of a 46 us guard with 16384 entries); those scans stop here
    VaEnt     maps[kMaxMaps];
    uint32_t  mapsHi;          // One past the highest maps[] slot ever filled since the table was last empty at the top; every entry at or above it is free. Scans stop here (the table is 16384 entries now). Under the session lock, like maps[].
    uint8_t   ctxUsed[N48N_MAX_CTX + 1];
    FenceSlot fslot[N48N_FENCE_SLOTS];
    uint16_t  blk[kArenaBlocks];   // indices into gPt (the per-boot page-table reserve)
    uint32_t  nblk;
    uint32_t  pagesInBlk;      // 4 KiB pages handed out from the newest block (4 = full)
    uint32_t  ptPages;         // table pages handed out (the root included)
    uint64_t  rootPa;
    uint64_t  gttUsed;
    uint64_t  vramBytes;       // vis + hi bytes held
    uint64_t  importedBytes;   // Host-import bytes held (cap kImportCap, separate from the GTT cap)
    uint32_t  nBos;
    uint64_t  emitted;         // seqno of THIS session's last Submit (0.0.627: the global count is gEmitted). Written under gRingLock; atomics
    // (G2) identity. lock / slot / vmid never change once the slot exists; id / open / ws are written under gCliLock at open and close.
    IOLock   *lock;            // THIS session's lock: its tables and counters (the old client lock's job for one session). Allocated with the slot, never freed
    uint32_t  slot, vmid, id;  // id: unique per open (1, 2, 3 ...), the client's N1cRef carries it; 0 = never opened
    bool      open, ws;        // ws: admitted by the uid-88 (WindowServer) rule
    bool      app;             // (G4) admitted by the allow-list rule (an ordinary user application); set once by n1c_mark_app right after the open, never ReadRegs / scanout
    uint64_t  appKey;          // The executable-name key (Navi48AppKey.h) of an APP session, for the strike count; written once with `app`
    volatile UInt32 poisoned;  // 1 once an automatic recovery named this session guilty (switch ON): Submit refused, waits and GPU calls Aborted
    uint64_t  faultAtOpen;     // (R5) n48native::g2::fault_word read (never cleared) at this session's open, for sessstat
    n48native::startuptrace::State startupTrace; // CPU timestamps only; first four admitted WS sessions this boot
};
static Session gSess;          // slot 0 (VMID 8): STATIC and never freed: a selector racing a close can never touch freed memory
// (G2) the session slots. Slot 0 is gSess; slots 1..3 (switch ON only) are allocated on first use and NEVER freed, for the same reason.
static Session *gSlot[kMaxSessions] = { &gSess };   // The other slots start null (allocated at their first open)
static uint8_t gSlotState[kMaxSessions];   // n48native::g2::SlotState; written under gCliLock. A DEAD slot's VMID is never handed out again this boot
// The per-boot page-table reserve: blocks taken from vram_alloc for page tables are NEVER returned to it (a user CPU mapping kept
// after BoFree can therefore never alias a page table); a closing client returns its blocks to this list and the next client reuses them.
static VRAMAllocation gPt[kArenaReserve];
static uint16_t gPtFree[kArenaReserve];
static uint32_t gPtN, gPtFreeN;
// The native write counter: 64 bits, monotonically increasing, initialised from cp.wptr at the first native open. `& mask` is only the ring
// index and the space check; the FULL value goes to the wptr shadow and the doorbell (upstream gfx12 support_64bit_ptrs).
static uint64_t gWc;
static bool gWcInit;
static uint64_t gEmitted;      // (G2) the global seqno of the last submission on the ring (any session, or a kernel probe); written under gRingLock, atomics. Restarts at 0 with the first session
static BringupContext *gCtx;
// ---- roadmap-4k160 0.0.820 (C5 / K2): the per-slot queue memory and the accessors own_wait needs (the rest: native_userq_sess.inc) ----
// One kernel block per slot (n48userq layout: MQD, context pages, fence page, pointer pages, ring, shadow, CSA), bound into GART once per
// boot and reused by the next session of that slot. `stuck`: a removal was not acknowledged; the block is never used again.
struct UqBlk { SysMem mem; uint64_t mc; bool stuck; };
static UqBlk gUqBlk[kMaxSessions];
static uint32_t gUqJob[kMaxSessions][n48uqs::kJobMaxDwords];   // a session's job builder buffer (under that session's lock)
static uint64_t gUqCreated, gUqFallbacks, gUqStalls;
static uint64_t gExtOpens;   // Sessions opened in an extended slot this boot
// The queue budget (n48_userq_sess_pure.h): places taken = queues in the MES + extended sessions that will make one.
static volatile uint32_t gUqBudgetUsed;
static uint64_t gUqBudgetRefused;
static bool uq_budget_take() {
    const uint32_t budget = n48uqs::queue_budget(mes_userq_wide());
    uint32_t used = __atomic_load_n(&gUqBudgetUsed, __ATOMIC_ACQUIRE);
    for (;;) {
        const uint32_t next = n48uqs::budget_take(used, budget);
        if (next == 0u) { __atomic_add_fetch(&gUqBudgetRefused, 1ull, __ATOMIC_RELAXED); return false; }
        if (__atomic_compare_exchange_n(&gUqBudgetUsed, &used, next, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return true;
    }
}
static void uq_budget_give() {
    uint32_t used = __atomic_load_n(&gUqBudgetUsed, __ATOMIC_ACQUIRE);
    while (!__atomic_compare_exchange_n(&gUqBudgetUsed, &used, n48uqs::budget_give(used), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {}
}
static inline uint32_t uq_state(const Session *s) { return __atomic_load_n(&s->uqState, __ATOMIC_ACQUIRE); }
static inline bool uq_active(const Session *s) { return uq_state(s) == (uint32_t)n48uqs::kActive; }
static inline uint64_t uq_emitted(const Session *s) { return __atomic_load_n(&s->uqEmitted, __ATOMIC_ACQUIRE); }
// The kernel fence page of the slot's queue: the monotonic read pointer PROTECTED_FENCE_SIGNAL wrote at the last finished job.
static inline uint64_t uq_fence(const Session *s) {
    const void *cpu = gUqBlk[s->slot].mem.cpu;
    if (cpu == nullptr) return 0ull;
    sysmem_rmb();
    return *reinterpret_cast<const volatile uint64_t *>(static_cast<const uint8_t *>(cpu) + (size_t)n48userq::kPgFence * kPage);
}
// Seqnos run on across the queues of one session (n48uqs::seq_of): the fence page counts from 0 in every new queue.
static inline uint64_t uq_base(const Session *s) { return __atomic_load_n(&s->uqBase, __ATOMIC_ACQUIRE); }
static inline uint64_t uq_retired(const Session *s) { return n48uqs::retired_seq(uq_base(s), uq_fence(s), uq_emitted(s)); }
static inline bool uq_queue_space(const Session *s) { return n48uqs::queue_space(uq_state(s)); }
static bool uq_own_wait(Session *s);
// (C5 / K3) who holds the pipe (n48_userq_sess_pure.h): the arbitration lock (one look at the pipe at a time) and the
// time of the last user-queue reset. (0.0.821's MES query and its array are gone.)
static uint64_t gUqLastResetNs, gUqPipeChecks;
static IOLock *gUqArbLock;
static uint32_t uq_unblock(const char *where, bool kernelStalled);
static volatile UInt32 gOpenFlag;   // the number of open sessions: 0 or 1 with the switch OFF (OSCompareAndSwap, as 0.0.626), 0..4 with it ON (under gCliLock)
static Hang gHang;             // boot-wide: hung survives the client
// THE LOCK MAP (0.0.627, G2). Order: a session's own lock -> gCliLock -> gRingLock -> gHangLock; gTlbLock is a leaf (nothing is taken under it).
//   Session::lock  one per session: that session's BO / map / ctx / fence-slot tables, its counters and hello. Held for a whole selector body, INCLUDING
//                  its own-seqno waits (own_wait), and NEVER while another session's lock is wanted.
//   gCliLock       the SHARED state, never held across a GPU wait: the slot table (open / close, VMID hand-out, gOpenFlag with the switch ON, gSessWs),
//                  the page-table reserve (gPt / gPtFree, PtMem::alloc_page), the VRAM pools (vram_alloc / vram_alloc_hi alloc and free) and the VRAM
//                  budget, the GART fence windows (reservation and PTE writes), CONTEXTn programming and the park root, the scanout pins and owner.
//                  The G1 block (a kernel-owned test context, exclusive by construction) still uses it as before.
//   gRingLock      the ring: seqno assignment (gEmitted), gSubmitBuf, the ring dwords, gWc, the owner log, a session's `emitted`, the doorbell. The space
//                  wait (2 s) runs under it, as before. An automatic recovery holds it for its whole bounded run (emission frozen).
//   gHangLock      gHang and gRecovering.
//   gTlbLock       gmc_flush_gpu_tlb (one invalidation engine for every VMID; 0.0.626 only ever flushed under the one client lock).
// A GPU-dependent check that may RUN a recovery (gpu_gate, hang_poll, own_wait, stall_from_wait) is called with at most the caller's own session lock:
// never with gCliLock or gRingLock held.
static IOLock *gCliLock, *gRingLock, *gHangLock, *gTlbLock;
// (C3c-1) the nap lock of wait_relax. Nobody wakes its event yet (C3c-2: the end-of-pipe interrupt will); a nap ends at its deadline.
static IOLock *gNapLock;
static uint32_t gNapEvent;
// One step of a bounded wait that has been running for elapsedNs: spin briefly, then nap, then IOSleep(1) (n48_relax_pure.h). Every caller
// may already block here (they all reached IOSleep(1) after 5 ms before 0.0.815), so a nap adds no new blocking context.
// (C3c-2) the kernel seqno's RELEASE_MEM asks for the end-of-pipe interrupt when interrupts are armed this boot (boot-arg
// navi48-interrupts=1 AND the MSI source armed: BringupContext::wantInterrupts, which also enabled the CP's EOP interrupt source).
// Without them nothing changes: no interrupt is requested and every nap simply runs to its deadline.
static inline bool fence_irq() { return gCtx != nullptr && gCtx->wantInterrupts; }
static uint64_t gFenceWakes;   // EOP drains that woke the nappers (statistics only)
static void wait_relax(uint64_t elapsedNs) {
    switch (n48relax::kind(elapsedNs)) {
    case n48relax::kSpin: IODelay(1); break;
    case n48relax::kNap: {
        IOLock *const l = __atomic_load_n(&gNapLock, __ATOMIC_ACQUIRE);
        if (l == nullptr) { IODelay(1); break; }   // before the first open: the old spin
        uint64_t now = 0, nap = 0;
        clock_get_uptime(&now);
        nanoseconds_to_absolutetime(n48relax::kNapNs, &nap);
        IOLockLock(l);
        (void)IOLockSleepDeadline(l, &gNapEvent, now + nap, THREAD_UNINT);
        IOLockUnlock(l);
        break;
    }
    default: IOSleep(1); break;
    }
}
static uint32_t gSessSeqCounter = 0;   // The session identity (1, 2, 3 ... per open); 0.0.627: carried per session (Session::id)
static uint32_t gStartupTraceSessions; // gCliLock; never reset on close/reopen
// (G1) 1 while an open native session was admitted by the uid-88 (WindowServer) rule. 0.0.627: set by n1c_open (under gCliLock) for that
// session and cleared by its close. Read by `hangtest`, which refuses on it by name.
static volatile UInt32 gSessWs;
static volatile UInt32 gSessWsEver;   // roadmap-4k160: sticky, a WindowServer session was EVER opened this boot
static volatile UInt32 gWsClosing;    // 1 once an active WindowServer session enters close teardown; reset to 0 on next WS open
static volatile UInt32 gSystemShuttingDown; // 1 once kernel halt / power-off / restart begins; gates WS scanout zeroing
// (review item A) this GPU's PCI BARs (the FULL sizes), latched once at start by n1c_latch_pci_bars. gBarsState: 0 = not latched, 1 = latched. Read without a lock after the acquire load.
static PciBar gBars[kMaxPciBars];
static uint32_t gNBars;
static volatile UInt32 gBarsState;
static volatile UInt32 gBar0Conflict;   // (ReBAR item 5) 0 = not latched, 1 = agree, 2 = IOPCIFamily and config space DISAGREE on BAR0 (n1c_open refuses)
static bool gLegacyLogged[8];
static uint32_t gSubmitBuf[280];   // one Submit's dwords; 0.0.627: used only under gRingLock (ring_submit)

struct FenceWindow { bool reserved; uint64_t gartOff; uint64_t mc; };
static FenceWindow gWin[kMaxSessions];   // (G2) one 16-page window per slot (slot 0's is the 0.0.626 window)
struct ParkRoot { bool have; VRAMAllocation a; uint64_t pa; };
static ParkRoot gPark;
// 0.0.627 (G2) state.
static n48native::g2::OwnerLog gOwners;   // the owner of every seqno (written under gRingLock before the seqno is published)
// (C2c) was `gDpRecoverySeen`, a sticky flag that refused every DP pause / snapshot / frame / cursor check after the first
// recovery (at live 160 the output died with it). Now the window of seqnos a recovery's probe may have retired WITHOUT their work
// (dp_late_pure.h): lo = retired at the recovery's start + 1, hi = its probe; widened over the boot; hi == 0 = none. Written under
// gRingLock before the RESET (seq_cst), read after the retired value.
static uint64_t gDpAmbLo, gDpAmbHi;
static uint64_t gDpFrameSkips, gDpFrameSkipLogs;   // (C2b) DP frames skipped (late / stale), and the lines logged about it
static n48late::Window dp_amb_window() { return n48late::Window{ __atomic_load_n(&gDpAmbLo,__ATOMIC_SEQ_CST), __atomic_load_n(&gDpAmbHi,__ATOMIC_SEQ_CST) }; }
static bool dp_recovery_seen() { return __atomic_load_n(&gDpAmbHi,__ATOMIC_SEQ_CST) != 0ull; }
// (C2c) the pause drain is proven (retired already read by the caller, BEFORE this reads the window). Sticky once true.
struct Session;
static bool dp_drain_ok(Session *s, uint64_t retired);
static volatile UInt32 gRecovering;       // 1 while an automatic recovery runs (set and cleared under gHangLock)
static uint64_t gVramOthers;              // VRAM bytes held by non-WindowServer sessions (switch ON), under gCliLock
static volatile UInt32 gScanOwner;        // switch ON: the session id that holds the scanout plane (0 = none), under gCliLock
// VCN55-BEGIN
uint32_t vcn55ScanOwner(){return __atomic_load_n(&gScanOwner,__ATOMIC_ACQUIRE);}
// VCN55-END
struct G2Stat { uint64_t recoveries, failed, lastGuiltySeq, collateralTotal; uint32_t lastGuiltySlot; };
static G2Stat gG2;
static uint64_t gSysHeld;                 // (R4) GTT + host-import bytes held by ALL sessions (switch ON), under gCliLock; cap n48native::g2::kSysGlobalCap
static uint64_t gFaultPrev;               // (R5) the fault word at the previous `sessstat 4` (0 before the first); written only by n1c_g2_stat, under gCliLock
// 0.0.640 (G4) state.
static uint64_t gAppAllow[n48native::g4::kMaxEntries];   // the APP allow-list (Navi48AppKey.h keys, 0 = empty slot); static = zero at every boot, never persisted; lock-free (CAS)
static uint64_t gMappedLeakBytes;         // visible-VRAM bytes leaked at a session close because a CPU mapping outlived it (switch ON), under gCliLock; they stay counted in gVramOthers
static uint32_t gMappedLeakBos;           // ... and how many BOs
static uint64_t gVisOthers;               // (G4 review) VISIBLE-pool bytes held by non-WindowServer sessions (apps ON), under gCliLock; leaked bytes stay counted. Cap: appvis_cap()
static n48native::g4::StrikeTab gStrikes; // Automatic recoveries blamed on an APP session, per executable-name key (atomics; zero at every boot)
// 0.0.650 (G5 Stage 1) state. All of it is written only with navi48-g5=1 (OFF: never touched).
static volatile UInt32 gWsId;             // the WindowServer session id (0 = none); set in n1c_open / cleared in n1c_close beside gSessWs, under gCliLock; read with atomics
static uint64_t gWsLastNs;                // the time of WindowServer's last submit (atomics; 0 = never)
static uint64_t gG5Since[n48native::g2::kMaxSessions];   // per slot: when that slot's app Submit began waiting for its turn (0 = not waiting); guarded by gRingLock
static n48native::g5::Stat gG5;           // the counters of sessstat page 5; guarded by gRingLock
static n48native::g5::AdmitIn gG5In;     // ring_submit_app_g5's verdict inputs, rebuilt on every try; guarded by gRingLock (a file-scope static keeps the Submit path's stack frame small)
static uint64_t gLogGate;                 // The "open refused" log rate limiter (n48native::g4::log_gate_step); a log-only word

// ---- helpers ------------------------------------------------------------------------------------------------------------------
static IOLock *lazy_lock(IOLock **slot) {
    if (*slot == nullptr) {
        IOLock *l = IOLockAlloc();
        if (l != nullptr && !OSCompareAndSwapPtr(nullptr, l, (void *volatile *)slot)) IOLockFree(l);
    }
    return *slot;
}
static uint64_t now_ns() {
    uint64_t t = 0, ns = 0;
    clock_get_uptime(&t);
    absolutetime_to_nanoseconds(t, &ns);
    return ns;
}
static inline uint64_t pa_of_mc(uint64_t mc) { return gCtx->gmc.vram_base_offset + mc - gCtx->gmc.vram_start; }
static inline volatile uint64_t *seq_slot() { return reinterpret_cast<volatile uint64_t *>(static_cast<uint8_t *>(gCtx->cp.wb_cpu) + kWbOffsetNativeSeq); }
static inline uint32_t hub_rd(uint32_t off) {
    const HubContext &h = gCtx->gmc.gfxhub;
    return RREG32(*gCtx->dev, SOC15_REG_OFFSET_BIDX(*gCtx->dev, h.ip, h.base_idx, off));
}
static inline uint64_t emitted_now() { return __atomic_load_n(&gEmitted, __ATOMIC_ACQUIRE); }
static inline uint64_t retired_now(uint64_t emitted) {
    sysmem_rmb();
    return retired_clamped(*seq_slot(), emitted);
}
static inline bool hung_now() { return __atomic_load_n(&gHang.hung, __ATOMIC_ACQUIRE); }
// (Photoshop lag) the kernel ring (WindowServer's queue) holds work that has not retired. Read by the idle poke (mes_v12_1.cpp):
// while the busy boost holds it skips its poke, and a stuck core then left WindowServer's frames waiting 7..15 ms (230 of them a second).
bool n1c_kq_pending() { if (gCtx == nullptr || gCtx->cp.wb_cpu == nullptr) return false; const uint64_t em = emitted_now(); return em != 0ull && retired_now(em) < em; }

// ---- the sessions (0.0.627, G2) ------------------------------------------------------------------------------------------------------
static bool multi_on();   // boot-arg navi48-multisession=1 (latched once; below)
static bool g5_on();      // (G5 Stage 1) navi48-g5=1 AND navi48-multisession=1 (latched once; below)
static uint32_t g5_credit();   // K, navi48-g5credit (1..4, default 1; latched once; below)
static bool apps_on();    // (G4) navi48-apps=1 AND navi48-multisession=1 (latched once; below)
static uint64_t appvis_cap();   // The non-WindowServer visible-pool cap in bytes (boot-arg navi48-appvis, latched once; below)
static bool g1_holds();   // a G1 test context holds the GPU (the G1 block)
static inline Session *slot_ptr(uint32_t slot) { return slot < kMaxSessions ? __atomic_load_n(&gSlot[slot], __ATOMIC_ACQUIRE) : nullptr; }
// The caller's session without a lock: open and still the SAME session (the id of its open). A Session is never freed, so a stale reference reads a
// closed or re-opened record and is refused.
static inline Session *sess_peek(const N1cRef &r) {
    Session *s = slot_ptr(r.slot);
    if (s == nullptr || r.id == 0u || !__atomic_load_n(&s->open, __ATOMIC_ACQUIRE) || __atomic_load_n(&s->id, __ATOMIC_ACQUIRE) != r.id) return nullptr;
    return s;
}
static inline bool sess_hello(const N1cRef &r) { Session *g = sess_peek(r); return g != nullptr && __atomic_load_n(&g->hello, __ATOMIC_ACQUIRE); }
// VCN55-BEGIN
// Slots are never freed. The retained operation excludes token replacement;
// close/fault remain one-way revocations, rechecked after the atomic snapshot.
bool vcn55PresentationOwner(const N1cRef&r,const n48dp_msg&token){
 auto*s=sess_peek(r);if(!s||vcn55ScanOwner()!=r.id)return false;
 const auto&m=s->dpPause.m;
 const bool ok=__atomic_load_n(&s->hello,__ATOMIC_ACQUIRE)&&__atomic_load_n(&s->ws,__ATOMIC_ACQUIRE)&&
  !__atomic_load_n(&s->dpClosing,__ATOMIC_ACQUIRE)&&__atomic_load_n(&s->dpProvider,__ATOMIC_ACQUIRE)&&
  __atomic_load_n(&s->dpPause.attached,__ATOMIC_ACQUIRE)&&!__atomic_load_n(&s->dpPause.retained,__ATOMIC_ACQUIRE)&&
  __atomic_load_n(&m.epoch,__ATOMIC_ACQUIRE)==token.epoch&&__atomic_load_n(&m.session,__ATOMIC_ACQUIRE)==token.session&&
  __atomic_load_n(&m.generation,__ATOMIC_ACQUIRE)==token.generation&&__atomic_load_n(&m.request,__ATOMIC_ACQUIRE)==token.request&&
  __atomic_load_n(&m.phase,__ATOMIC_ACQUIRE)==N48DP_ACKED&&!__atomic_load_n(&m.fault,__ATOMIC_ACQUIRE);
 return ok&&sess_peek(r)==s&&vcn55ScanOwner()==r.id&&!__atomic_load_n(&s->dpClosing,__ATOMIC_ACQUIRE)&&
  !__atomic_load_n(&m.fault,__ATOMIC_ACQUIRE);
}
// VCN55-END
// VCN60-BEGIN
bool vcn60PresentationOwner(const N1cRef&r,const n48dp_msg&token,n48vcn60::Failure&f){
 using namespace n48vcn60;
#define C60(c,id,raw) if(!check((c),id,uint32_t(raw),f))return false
 auto*s=slot_ptr(r.slot);
 C60(s,NativeSlot,r.slot);
 C60(r.id,NativeSession,r.id);
 {const auto raw=__atomic_load_n(&s->open,__ATOMIC_ACQUIRE);C60(raw,NativeOpen,raw);}
 {const auto raw=__atomic_load_n(&s->id,__ATOMIC_ACQUIRE);C60(raw==r.id,NativeId,raw);}
 {const auto raw=__atomic_load_n(&s->hello,__ATOMIC_ACQUIRE);C60(raw,NativeHello,raw);}
 {const auto raw=__atomic_load_n(&s->ws,__ATOMIC_ACQUIRE);C60(raw,NativeWs,raw);}
 {const auto raw=__atomic_load_n(&s->dpClosing,__ATOMIC_ACQUIRE);C60(!raw,NativeClosing,raw);}
 {const auto raw=__atomic_load_n(&s->dpProvider,__ATOMIC_ACQUIRE);C60(raw,NativeProvider,bool(raw));}
 C60(vcn55ScanOwner()==r.id,NativeScanOwner,vcn55ScanOwner());
 {const auto raw=__atomic_load_n(&s->dpPause.attached,__ATOMIC_ACQUIRE);C60(raw,NativeAttached,raw);}
 {const auto raw=__atomic_load_n(&s->dpPause.retained,__ATOMIC_ACQUIRE);C60(!raw,NativeRetained,raw);}
 const auto&m=s->dpPause.m;
 {const auto raw=__atomic_load_n(&m.epoch,__ATOMIC_ACQUIRE);C60(raw==token.epoch,NativeEpoch,raw);}
 {const auto raw=__atomic_load_n(&m.session,__ATOMIC_ACQUIRE);C60(raw==token.session,NativeTokenSession,raw);}
 {const auto raw=__atomic_load_n(&m.generation,__ATOMIC_ACQUIRE);C60(raw==token.generation,NativeGeneration,raw);}
 {const auto raw=__atomic_load_n(&m.request,__ATOMIC_ACQUIRE);C60(raw==token.request,NativeRequest,raw);}
 {const auto raw=__atomic_load_n(&m.phase,__ATOMIC_ACQUIRE);C60(raw==N48DP_ACKED,NativePhase,raw);}
 {const auto raw=__atomic_load_n(&m.fault,__ATOMIC_ACQUIRE);C60(!raw,NativeFault,raw);}
 C60(sess_peek(r)==s&&vcn55ScanOwner()==r.id,NativeRecheck,vcn55ScanOwner());
 C60(!__atomic_load_n(&s->dpClosing,__ATOMIC_ACQUIRE),NativeClosing,s->dpClosing);
 C60(!__atomic_load_n(&m.fault,__ATOMIC_ACQUIRE),NativeFault,m.fault);
 return true;
#undef C60
}

// VCN60-END
// Take the caller's session lock and re-check under it. Returns the session LOCKED, or null with nothing held.
static Session *sess_lock(const N1cRef &r, bool needHello) {
    Session *s = slot_ptr(r.slot);
    IOLock *l = s != nullptr ? __atomic_load_n(&s->lock, __ATOMIC_ACQUIRE) : nullptr;
    if (l == nullptr) return nullptr;
    IOLockLock(l);
    if (!s->open || r.id == 0u || s->id != r.id || (needHello && !s->hello)) { IOLockUnlock(l); return nullptr; }
    return s;
}
static inline void sess_unlock(Session *s) { IOLockUnlock(s->lock); }
static inline bool sess_poisoned(const Session *s) { return __atomic_load_n(&s->poisoned, __ATOMIC_SEQ_CST) != 0u; }
// (G4) defence in depth. The client class already keeps an APP session off ReadRegs, the scanout set and selectors 15..20 (native_open_policy_pure.h
// selector_allowed_for_app); each engine function behind them asks again, so a future mistake in the dispatch cannot open them. True = refuse (NotPrivileged).
static inline bool app_refused(const N1cRef &r, uint32_t call) {
    const Session *g = sess_peek(r);
    return g != nullptr && !n48native::g4::app_call_allowed(__atomic_load_n(&g->app, __ATOMIC_ACQUIRE), call);
}
static inline uint64_t vram_total() { return gCtx->gmc.vram_alloc.size() + (gCtx->gmc.vram_alloc_hi.is_inited() ? gCtx->gmc.vram_alloc_hi.size() : 0ull); }

bool n1c_is_open() { return __atomic_load_n(&gOpenFlag, __ATOMIC_SEQ_CST) != 0u; }

bool n1c_refuse_legacy(uint32_t site) {
    if (!native_s1b_latched()) return false;
    if (site < 8 && !gLegacyLogged[site]) {
        gLegacyLogged[site] = true;
        N1C_LOG("REFUSING legacy client site %u (%s): the native VM self-test ran on this boot; the legacy GFX-ring writers and the "
                "unlocked VRAM pool users are off (reboot without navi48-native=1 for that path)", site,
                site == kN1cSiteSelfTest ? "SelfTest" : site == kN1cSiteAllocVRAM ? "AllocVRAM" : site == kN1cSiteFreeVRAM ? "FreeVRAM" :
                site == kN1cSiteWriteVRAM ? "WriteVRAM" : "?");
    }
    return true;
}

// ---- the HUNG latch -----------------------------------------------------------------------------------------------------------
static void hang_log(uint64_t emitted, uint64_t retired) {
    CPContext &cp = gCtx->cp;
    N1C_LOG("HUNG: seq emitted %llu retired %llu rptr %u wptr %u CP_STAT %#x GCVM_L2_PROTECTION_FAULT_STATUS_LO32 %#x",
            (unsigned long long)emitted, (unsigned long long)retired, cp.rptr_cpu ? *cp.rptr_cpu : 0u, cp.wptr,
            RREG32(*gCtx->dev, SOC15_REG_OFFSET_BIDX(*gCtx->dev, IPBlock::GC, 0, 0x0F40u)), hub_rd(0x15d0));   // CP_STAT, GC base idx 0
}
// (W3) the ONE place a latch is announced. Every latch site calls it only after hang_detect / hang_latch_wait returned true (gHang.hung is set),
// and it writes Navi48,Ready = 0 on the Metal nub (sticky: never back to 1 this boot). Called with no hang lock held.
static void hang_announce(uint64_t emitted, uint64_t retired) {
    hang_log(emitted, retired);
    Navi48MetalNub::hungLatched();
}
static bool stall_handle(uint64_t em, uint64_t re);   // (G2) below the ring
static void dead_reclaim_locked();                    // (C2d) below n1c_open, before n1c_close
static uint64_t gSeqEpoch, gDeadReclaims;             // Seqno restarts this boot (under gCliLock), DEAD slots reclaimed
// Rule 6.3(b), on any GPU-dependent call: true when THIS call latched the hang. 0.0.627 (G2): with the switch ON a detected stall goes to stall_handle
// first (which may recover a non-WindowServer session instead of latching); with it OFF this is the 0.0.626 function.
static bool hang_poll() {
    const uint64_t em = emitted_now(), re = retired_now(em), now = now_ns();
    if (multi_on()) {
        bool expired = false;
        IOLockLock(gHangLock);
        if (!gHang.hung && __atomic_load_n(&gRecovering, __ATOMIC_SEQ_CST) == 0u) {
            hang_note(gHang, re, em, now);
            expired = hang_expired(gHang, re, em, now);
            if (expired) __atomic_store_n(&gRecovering, 1u, __ATOMIC_SEQ_CST);   // this call owns the stall
        }
        IOLockUnlock(gHangLock);
        return expired ? stall_handle(em, re) : false;
    }
    IOLockLock(gHangLock);
    const bool det = hang_detect(gHang, re, em, now);
    IOLockUnlock(gHangLock);
    if (det) hang_announce(em, re);
    return det;
}
// Rule 6.3(a): a bounded internal wait reached 2 s. Used as is for a TLB flush that did not acknowledge (never attributable to a session).
static void hang_from_wait() {
    const uint64_t em = emitted_now(), re = retired_now(em);
    IOLockLock(gHangLock);
    const bool det = hang_latch_wait(gHang);
    IOLockUnlock(gHangLock);
    if (det) hang_announce(em, re);
}
// (G2) a wait for the RING (an own-seqno wait or the ring-space wait) reached its bound. Switch OFF: hang_from_wait, as 0.0.626 (returns kBoundStalled).
// Switch ON (0.0.629, G2 review fix R2): the 2 s of THAT wait blame nobody by themselves. The hang clock is noted and the stall goes to stall_handle ONLY when
// hang_expired (no change of the retired seqno for kHangNs, measured from the last observed change or idle kick, not from the start of the wait); otherwise
// kBoundNoBlame: the caller returns Timeout and nobody is reset or poisoned. kBoundBusy: HUNG is latched or a recovery already runs (the caller re-checks).
static uint32_t stall_from_wait() {
    if (!multi_on()) { hang_from_wait(); return n48native::g2::kBoundStalled; }
    const uint64_t em = emitted_now(), re = retired_now(em), now = now_ns();
    bool mine = false;
    IOLockLock(gHangLock);
    const bool busy = gHang.hung || __atomic_load_n(&gRecovering, __ATOMIC_SEQ_CST) != 0u;
    if (!busy) {
        hang_note(gHang, re, em, now);
        mine = hang_expired(gHang, re, em, now);   // R2: the hang threshold since the last progress, never the waiter's own 2 s
        if (mine) __atomic_store_n(&gRecovering, 1u, __ATOMIC_SEQ_CST);   // this call owns the stall
    }
    IOLockUnlock(gHangLock);
    if (mine) (void)stall_handle(em, re);
    return n48native::g2::bound_verdict(busy, mine);
}
// The prologue of every GPU-dependent call: Aborted after a latch (or for a poisoned session), Timeout for the call that detects it, else kOk.
static uint32_t gpu_gate(const Session *s) {
    if (hung_now()) return hang_rc(true, false);
    if (s != nullptr && sess_poisoned(s)) return n48native::g2::poison_rc(true);
    const uint32_t rc = hang_rc(false, hang_poll());
    if (rc == kOk && s != nullptr && sess_poisoned(s)) return n48native::g2::poison_rc(true);   // this very call's stall named the caller guilty
    return rc;
}
// (G2) wait for retired >= THIS session's own last seqno (the ring runs in order, so that is sufficient), bounded at 2 s, plus up to one recovery's
// bound when the 2 s ran out (a stall that another session caused may be recovered meanwhile). Called with the session's own lock only. true = idle.
// false = not idle (already hung, this wait latched the hang, or the work did not retire): the caller leaks. 0.0.629 (R2): *noBlame (optional) is set when the
// 2 s ran out while the GPU was still making progress (switch ON only): nobody was blamed, the work is merely not retired yet (BoFree then keeps the BO).
constexpr uint64_t kRecoverWaitNs = 6000000000ull;   // RESET 2 s + ring space 2 s + verify 1 s + slack
static bool own_wait(Session *s, bool *noBlame = nullptr) {
    if (n48uqs::had_queue(uq_state(s))) {   // (C5 / K2) its own queue's fence, not the kernel ring's
        const bool ok = uq_own_wait(s);
        // 889 (audit F8): the wait ran out while the queue is still Active and nothing is HUNG = work in progress, nobody to blame. BoFree
        // then KEEPS the BO (handle, mapping records, memory) instead of forgetting the records of mappings the GPU still uses.
        if (noBlame != nullptr) *noBlame = n48quar::queue_timeout_keeps_bo(ok, uq_active(s), hung_now());
        return ok;
    }
    const uint64_t own = __atomic_load_n(&s->emitted, __ATOMIC_ACQUIRE);
    const uint64_t start = now_ns();
    bool stalled = false;
    if (noBlame != nullptr) *noBlame = false;
    for (;;) {
        if (n48native::g2::own_idle(retired_now(emitted_now()), own)) return true;
        if (hung_now()) return false;
        const uint64_t el = now_ns() - start;
        if (!stalled && el >= kWaitCapNs) {
            if (!multi_on()) { hang_from_wait(); return false; }   // switch OFF: exactly the 0.0.626 idle wait (latch, not idle)
            if (stall_from_wait() == n48native::g2::kBoundNoBlame) { if (noBlame != nullptr) *noBlame = true; return false; }   // R2: progress within kHangNs: Timeout, no blame
            stalled = true; continue;
        }
        if (stalled && el >= kWaitCapNs + kRecoverWaitNs) return false;
        wait_relax(el);   // (C3c-1) was IODelay(1) for 5 ms, then IOSleep(1)
    }
}

// ---- the ring -------------------------------------------------------------------------------------------------------------------
// Everything that goes on the ring goes through here: the space check, the write, the owner record, the emitted-seq update and the kick. Caller holds
// gRingLock. Returns kOk, or kTimeout when the space wait reached 2 s (the CALLER decides what that means, after dropping the lock).
static uint32_t ring_put_locked(const uint32_t *dw, uint32_t n, uint64_t seq, uint8_t ownerSlot, uint32_t ownerId, Session *owner) {
    DeviceContext &dev = *gCtx->dev;
    CPContext &cp = gCtx->cp;
    const uint32_t mask = cp.ring_ptr_mask;
    if (n > cp.ring_size_dwords / 2u) return kBadArg;
    const uint64_t t0 = now_ns();
    for (;;) {
        sysmem_rmb();
        const uint32_t r = *cp.rptr_cpu & mask;
        if (ring_has_space(ring_free64(r, gWc, mask), n)) break;
        const uint64_t el = now_ns() - t0;
        if (el >= kWaitCapNs) {
            N1C_LOG("ring space: need %u dwords (+%u slack), rptr %u wptr %u, no room in 2 s", n, kRingSlack, r, (uint32_t)(gWc & mask));
            return kTimeout;
        }
        wait_relax(el);   // (C3c-1) was IODelay(1) for 5 ms, then IOSleep(1)
    }
    // Existing WS submission holds Session::lock. Other ring writers either
    // pass nullptr (recovery) or a non-WS session (G1). No IOLog inside the ring
    // critical section: retain two CPU timestamps and report after it returns.
    const bool traceKick = owner && owner->ws &&
        n48native::startuptrace::claim(owner->startupTrace, n48native::startuptrace::Kick);
    if (traceKick) {
        owner->startupTrace.kickBeginUs = now_ns() / 1000ull;
        owner->startupTrace.kickSeq = seq;
    }
    auto *ring = static_cast<uint32_t *>(cp.ring_cpu);
    const uint64_t startWc = gWc;
    uint64_t wc = gWc;
    for (uint32_t i = 0; i < n; i++) { ring[ring_idx(wc, mask)] = dw[i]; wc++; }
    gWc = wc;
    cp.wptr = ring_idx(wc, mask);
    // The clock for rule 6.3(b) starts at the kick that makes an idle ring busy; emitted goes up BEFORE the doorbell so retired can never
    // be observed above emitted. 0.0.627: the owner is recorded before the seqno is published.
    const uint64_t emBefore = emitted_now();
    const uint64_t reNow = retired_now(emBefore);
    IOLockLock(gHangLock);
    hang_kick(gHang, reNow, emBefore, now_ns());
    IOLockUnlock(gHangLock);
    n48native::g2::owner_note(gOwners, seq, ownerSlot, ownerId, startWc);
    if (owner != nullptr) __atomic_store_n(&owner->emitted, seq, __ATOMIC_RELEASE);
    __atomic_store_n(&gEmitted, seq, __ATOMIC_RELEASE);
    amdgpu_hdp_flush(dev);
    const uint64_t wptr64 = wc;   // the FULL 64-bit counter, never masked
    *reinterpret_cast<volatile uint64_t *>(static_cast<uint8_t *>(cp.wb_cpu) + kCPWBOffsetWptr) = wptr64;
    sysmem_wmb();
    const uint64_t off = (uint64_t)cp.doorbell_index * kCPDoorbellStride;
    WDOORBELL64(dev, off, wptr64);
    (void)RDOORBELL32(dev, off);
    if (traceKick) owner->startupTrace.kickEndUs = now_ns() / 1000ull;
    return kOk;
}
// One submission of session `s` (its VMID): the seqno is assigned, the packet built and put on the ring under ONE hold of gRingLock, so two sessions can
// never take the same seqno. Returns kOk (*seqOut set), BadArg / InternalError for an unusable packet, or Timeout when the space wait reached 2 s (that
// latches HUNG, or with the switch ON goes to stall_handle, AFTER the ring lock is dropped and before anything was written).
static uint32_t ring_submit(Session *s, const uint64_t *va, const uint32_t *by, uint32_t nIbs, bool hasFence, uint64_t fenceAddr, uint64_t *seqOut) {
    IOLockLock(gRingLock);
    const uint64_t seq = emitted_now() + 1ull;
    const uint32_t n = build_submit(gSubmitBuf, (uint32_t)(sizeof(gSubmitBuf) / sizeof(gSubmitBuf[0])), va, by, nIbs, s->vmid, hasFence,
                                    fenceAddr, gCtx->cp.wb_bus + kWbOffsetNativeSeq, seq, fence_irq());
    if (n == 0u) { IOLockUnlock(gRingLock); return (uint32_t)kIOReturnInternalError; }
    const uint32_t er = ring_put_locked(gSubmitBuf, n, seq, (uint8_t)s->slot, s->id, s);
    IOLockUnlock(gRingLock);
    if (er == kTimeout) { (void)stall_from_wait(); return kTimeout; }   // (R2) blames only when the hang clock expired; Timeout either way
    if (er != kOk) return er;
    *seqOut = seq;
    return kOk;
}

// The verdict's inputs, read under ONE hold of gRingLock (the caller holds it): the ring space, the retired / emitted seqnos, WindowServer's id and last submit, the
// waiters' clocks. A separate function and a file-scope static keep ring_submit_app_g5's stack frame small.
__attribute__((noinline)) static void g5_fill_in_locked(const Session *s, uint32_t K, uint32_t need) {
    const uint64_t now = now_ns();
    sysmem_rmb();
    const uint32_t mask = gCtx->cp.ring_ptr_mask;
    const uint32_t rp = *gCtx->cp.rptr_cpu & mask;
    const uint64_t em = emitted_now(), re = retired_now(em);
    const uint32_t wsId = __atomic_load_n(&gWsId, __ATOMIC_SEQ_CST);
    gG5In = n48native::g5::AdmitIn{ true, false, wsId != 0u, __atomic_load_n(&gWsLastNs, __ATOMIC_ACQUIRE), now, K, re, em, wsId, ring_free64(rp, gWc, mask), need, gG5Since, s->slot };
}
// (G5 Stage 1; navi48-g5=1 only) the Submit of a session that is NOT WindowServer. Called with ONLY the session's own lock held (the lock order of own_wait).
// The admission verdict (n48native::g5::admission: ring reserve, the credit while WindowServer is active, first come first served) and the seqno are taken in ONE hold of
// gRingLock; the wait for a Wait verdict runs OUTSIDE it (no sleep under the lock), bounded by kG5WaitBoundNs. Every exit clears this slot's gG5Since entry.
static uint32_t ring_submit_app_g5(Session *s, const uint64_t *va, const uint32_t *by, uint32_t nIbs, bool hasFence, uint64_t fenceAddr, uint64_t *seqOut) {
    using namespace n48native::g5;
    const uint32_t need = submit_dwords(nIbs, hasFence);
    const uint32_t K = g5_credit();
    uint32_t rc = kOk;
    bool waiting = false, stallDone = false, timedOut = false;
    uint64_t t0 = 0;
    for (;;) {
        IOLockLock(gRingLock);
        g5_fill_in_locked(s, K, need);
        const uint64_t now = gG5In.now;
        if (admission(gOwners, gG5In) == kAdmit) {
            const uint64_t waitedNs = gG5Since[s->slot] != 0ull && now > gG5Since[s->slot] ? now - gG5Since[s->slot] : 0ull;
            since_clear(gG5Since, s->slot); waiting = false;
            const uint64_t seq = emitted_now() + 1ull;
            const uint32_t n = build_submit(gSubmitBuf, (uint32_t)(sizeof(gSubmitBuf) / sizeof(gSubmitBuf[0])), va, by, nIbs, s->vmid, hasFence,
                                            fenceAddr, gCtx->cp.wb_bus + kWbOffsetNativeSeq, seq, fence_irq());
            if (n == 0u) { IOLockUnlock(gRingLock); rc = (uint32_t)kIOReturnInternalError; break; }
            const uint32_t er = ring_put_locked(gSubmitBuf, n, seq, (uint8_t)s->slot, s->id, s);
            if (er == kOk) stat_admit(gG5, waitedNs);
            IOLockUnlock(gRingLock);
            if (er == kTimeout) { (void)stall_from_wait(); rc = kTimeout; break; }   // as ring_submit (R2): blames only when the hang clock expired
            if (er != kOk) { rc = er; break; }
            *seqOut = seq;
            break;
        }
        since_mark(gG5Since, s->slot, now); waiting = true; t0 = gG5Since[s->slot];
        IOLockUnlock(gRingLock);
        if (hung_now()) { rc = hang_rc(true, false); break; }
        if (sess_poisoned(s)) { rc = n48native::g2::poison_rc(true); break; }
        const uint64_t el = now_ns() - t0;
        const uint32_t step = wait_step(el, stallDone);
        if (step == kGiveUp) { timedOut = true; rc = kTimeout; break; }   // the app gets DEVICE_LOST, but only after a stall that recovery did not clear
        if (step == kStallNow) { stallDone = true; (void)stall_from_wait(); continue; }   // kBoundNoBlame / Busy: keep waiting
        wait_relax(el);   // (C3c-1) was IODelay(1) for 5 ms, then IOSleep(1)
    }
    if (waiting) {   // the single exit of every path that left while still waiting
        IOLockLock(gRingLock);
        since_clear(gG5Since, s->slot);
        if (timedOut) stat_timeout(gG5);
        IOLockUnlock(gRingLock);
    }
    return rc;
}

// ---- the automatic recovery (0.0.627, G2; switch ON only) ----------------------------------------------------------------------------
// NOP every ring dword outside the live range [liveStart, gWc) - the G1 scrub rule (the older dwords have run; the free space must not hold stale
// packets if the RESET moves the read pointer). Caller holds gRingLock.
static void g2_scrub_locked(uint64_t liveStart) {
    CPContext &cp = gCtx->cp;
    const uint32_t mask = cp.ring_ptr_mask;
    auto *ring = static_cast<volatile uint32_t *>(cp.ring_cpu);
    uint32_t n = 0;
    if (gWc - liveStart <= (uint64_t)cp.ring_size_dwords) {
        for (uint32_t i = 0; i < cp.ring_size_dwords; i++)
            if (!n48native::g1::in_live_range(i, liveStart, gWc, mask)) { ring[i] = cp_p3_nop1(); n++; }
    }
    sysmem_wmb();
    N1C_LOG("g2 recovery: ring scrub: %u of %u dwords outside the live range [%llu, %llu) set to NOP", n, cp.ring_size_dwords, (unsigned long long)liveStart, (unsigned long long)gWc);
}
// The G1 recovery (MES RESET reset_legacy_gfx, proven by G1 on this firmware: notes), run on the kernel's own initiative for a
// guilty NON-WindowServer session, then proven by a kernel-only probe fence (one RELEASE_MEM of the next seqno: no IB, no VMID). gRingLock is held for the
// whole run, so no session emits meanwhile. The guilty session is poisoned BEFORE the RESET (its seqno can retire only after it, so its waiter sees the
// poison first). Returns recovery_ok.
static bool g2_recover(const n48native::g2::Guilty &g, Session *gs) {
    using namespace n48native::g2;
    DeviceContext &dev = *gCtx->dev;
    CPContext &cp = gCtx->cp;
    IOLockLock(gRingLock);
    const uint64_t emAt = emitted_now();
    {   // (C2c) (retired now, probe] may retire through the probe without their work. Published before the RESET.
        const n48late::Window w = n48late::widen(dp_amb_window(), retired_now(emAt), emAt + 1ull);
        __atomic_store_n(&gDpAmbLo, w.lo, __ATOMIC_SEQ_CST); __atomic_store_n(&gDpAmbHi, w.hi, __ATOMIC_SEQ_CST);
        N1C_LOG("g2 recovery: DP proof window now [%llu, %llu] (seqnos in it retire through the probe; their work is unproven)",
                (unsigned long long)w.lo, (unsigned long long)w.hi);
    }
    g2_scrub_locked(g.startWc);
    __atomic_store_n(&gs->poisoned, 1u, __ATOMIC_SEQ_CST);
    const uint64_t t0 = now_ns();
    const kern_return_t r = mes_reset_legacy_gfx_queue(dev, gCtx->mes, 0u, 0u, gs->vmid, cp.mqd_bus, cp.doorbell_index, cp.wptr_gpu_addr);
    const uint64_t actNs = now_ns() - t0;
    bool put = false, ret = false;
    uint64_t probe = 0, verifyNs = 0;
    if (r == kIOReturnSuccess) {
        uint32_t dw[8];
        probe = emAt + 1ull;
        (void)emit_release_mem(dw, cp.wb_bus + kWbOffsetNativeSeq, probe, fence_irq());
        put = ring_put_locked(dw, 8u, probe, kOwnerKernel, 0u, nullptr) == kOk;
        const uint64_t t1 = now_ns();
        while (put && !ret) {
            ret = retired_now(emitted_now()) >= probe;
            verifyNs = now_ns() - t1;
            if (!ret && verifyNs >= kVerifyNs) break;
            if (!ret) wait_relax(verifyNs);   // C3c-1
        }
    }
    IOLockUnlock(gRingLock);
    const bool ok = recovery_ok(r == kIOReturnSuccess, put, ret);
    if (ok) { gG2.recoveries++; gG2.lastGuiltySlot = g.slot; gG2.lastGuiltySeq = g.seq; gG2.collateralTotal += collateral(g.seq, emAt); }
    else gG2.failed++;
    N1C_LOG("g2 recovery: MES RESET(reset_legacy_gfx, vmid %u) %s (%#x, %llu us); probe seq %llu %s (%llu us); guilty slot %u session %u seq %llu POISONED; "
            "%llu later submission(s) of other sessions were queued behind it (executed or dropped: not known): %s", gs->vmid, r == kIOReturnSuccess ? "ACKED" : "NOT acked", r,
            (unsigned long long)(actNs / 1000ull), (unsigned long long)probe, ret ? "RETIRED" : put ? "did NOT retire" : "not emitted", (unsigned long long)(verifyNs / 1000ull),
            g.slot, g.sessId, (unsigned long long)g.seq, (unsigned long long)collateral(g.seq, emAt), ok ? "RECOVERED, the other sessions continue" : "FAILED: latching HUNG");
    return ok;
}
// A stall was detected and THIS call owns it (it set gRecovering). The owner of the oldest unretired seqno is the guilty session; a non-WindowServer user
// session is recovered (switch ON), everything else latches HUNG exactly as before. Clears gRecovering. Returns true when THIS call latched HUNG.
// Called with at most the caller's own session lock (never gCliLock / gRingLock).
static bool stall_handle(uint64_t em, uint64_t re) {
    using namespace n48native::g2;
    // (C5 / K3) the pipe may be held by a hung job of a USER queue (one pipe runs one queue; K3, 19:06: that queue was reset and
    // the ring ran on, but this handler had already blamed WindowServer). Look at the user queues first: when one was reset just now or a
    // moment ago, nobody of the kernel ring is blamed and its clock starts again (uq_unblock restarted it).
    if (n48uqs::kernel_stands_down(uq_unblock("the kernel ring stalled", true))) {
        __atomic_store_n(&gRecovering, 0u, __ATOMIC_SEQ_CST);
        return false;
    }
    const Guilty g = guilty_of(gOwners, re, em);
    Session *gs = (g.known && g.slot < kMaxSessions) ? slot_ptr(g.slot) : nullptr;
    const bool user = gs != nullptr && __atomic_load_n(&gs->open, __ATOMIC_ACQUIRE) && __atomic_load_n(&gs->id, __ATOMIC_ACQUIRE) == g.sessId &&
                      __atomic_load_n(&gs->hello, __ATOMIC_ACQUIRE);
    const bool ws = user && __atomic_load_n(&gs->ws, __ATOMIC_ACQUIRE);
    const uint64_t tried = gG2.recoveries + gG2.failed;   // (R3) attempts this boot (gRecovering, held by this call, serialises the counters)
    const uint32_t act = stall_action_budgeted(multi_on(), g.known, g.slot, user, ws, mes_timeout_seen(), g1_holds(), tried);
    N1C_LOG("stall: seq emitted %llu retired %llu; the oldest unretired seq %llu belongs to %s (slot %u, session %u%s): %s", (unsigned long long)em, (unsigned long long)re,
            (unsigned long long)g.seq, !g.known ? "an unknown owner" : g.slot == kOwnerKernel ? "the kernel" : user ? "a user session" : "a non-user context", g.slot, g.sessId,
            ws ? ", WindowServer" : "", act == kStallRecover ? "recovering that session alone" : !recovery_budget_left(tried) ? "latching HUNG (the automatic-recovery budget of this boot is spent)" : "latching HUNG (today's behaviour)");
    if (act == kStallRecover && __atomic_load_n(&gs->app, __ATOMIC_ACQUIRE)) {   // One strike against the executable name of an APP session an automatic recovery is blamed on (gs->app is set only with apps ON)
        const uint32_t strikes = n48native::g4::strike_add(gStrikes, gs->appKey);
        N1C_LOG("stall: strike %u of %u for the application key %#llx (session %u)%s", strikes, n48native::g4::kStrikeLimit, (unsigned long long)gs->appKey, g.sessId,
                n48native::g4::strike_refused(strikes) ? ": that name is now REFUSED at open for the rest of this boot" : "");
    }
    if (act == kStallRecover && g2_recover(g, gs)) {
        const uint64_t em2 = emitted_now(), re2 = retired_now(em2);
        IOLockLock(gHangLock);
        gHang.lastRetired = re2; gHang.tProgress = now_ns();
        __atomic_store_n(&gRecovering, 0u, __ATOMIC_SEQ_CST);
        IOLockUnlock(gHangLock);
        return false;
    }
    IOLockLock(gHangLock);
    const bool det = hang_latch_wait(gHang);
    __atomic_store_n(&gRecovering, 0u, __ATOMIC_SEQ_CST);
    IOLockUnlock(gHangLock);
    if (det) hang_announce(em, re);
    return det;
}

#include "native_s1c_reserve.inc"   // 0.1.165: what applications must leave WindowServer (VRAM, the visible pool, page tables)

// ---- the page tables ------------------------------------------------------------------------------------------------------------
struct PtMem {
    Session *s;   // The session whose tree (and page-table cap) this is
    uint64_t rd(uint64_t pa, uint32_t idx) { return RBAR0_64(*gCtx->dev, pa - gCtx->gmc.vram_base_offset + (uint64_t)idx * 8u); }
    void wr(uint64_t pa, uint32_t idx, uint64_t v) { WBAR0_64(*gCtx->dev, pa - gCtx->gmc.vram_base_offset + (uint64_t)idx * 8u, v); }
    // (native_s1c_pure.h pt_wr_leaf / pt_sync) a leaf store without its own fence, and the one fence for a run of them.
    // Same bounds rule as WBAR0_64; the aperture is mapped write-combining (Navi48Bringup.cpp).
    void wr_nf(uint64_t pa, uint32_t idx, uint64_t v) {
        const DeviceContext &d = *gCtx->dev; const uint64_t off = pa - gCtx->gmc.vram_base_offset + (uint64_t)idx * 8u;
        if (!d.bar0 || off + 8 > d.bar0Size) return;
        *reinterpret_cast<volatile uint64_t *>(d.bar0 + off) = v;
    }
    void sync() { storeFence(); }
    // A zeroed 4 KiB table page from the session's arena (16 KiB blocks of the visible pool: the pool's minimum allocation), or 0 at the cap.
    // The reserve and vram_alloc are shared: the caller holds gCliLock.
    uint64_t alloc_page() {
        if (s->pagesInBlk >= 4u) {
            if (s->nblk >= kArenaBlocks || would_exceed((uint64_t)s->nblk * kArenaBlockBytes, kArenaBlockBytes, kPtCap)) return 0ull;
            if (!reserve_pt_ok(s, gPtFreeN == 0)) return 0ull;   // 0.1.165: all applications' page tables together have a cap, and a new block leaves WindowServer its part of the visible pool
            uint32_t idx;
            if (gPtFreeN > 0) idx = gPtFree[--gPtFreeN];
            else {
                if (gPtN >= kArenaReserve) return 0ull;
                VRAMAllocation a {};
                if (!gCtx->gmc.vram_alloc.alloc(kArenaBlockBytes, kArenaBlockBytes, &a)) return 0ull;
                const uint64_t off = a.gpu_va - gCtx->gmc.vram_start;
                if (a.size < kArenaBlockBytes || off + a.size > gCtx->dev->bar0Size) { gCtx->gmc.vram_alloc.free(a); return 0ull; }
                gPt[gPtN] = a;
                idx = gPtN++;
            }
            bar0_memset_vram(*gCtx->dev, gPt[idx].gpu_va - gCtx->gmc.vram_start, 0, kArenaBlockBytes);   // a reused block is zeroed again
            s->blk[s->nblk++] = (uint16_t)idx;
            s->pagesInBlk = 0;
        }
        const uint64_t pa = pa_of_mc(gPt[s->blk[s->nblk - 1]].gpu_va) + (uint64_t)s->pagesInBlk * kPage;
        s->pagesInBlk++;
        s->ptPages++;
        return pa;
    }
};

// Return a session's page-table blocks to the reserve (never to vram_alloc). Caller holds gCliLock.
static void pt_release_blocks(Session *s) {
    for (uint32_t i = 0; i < s->nblk; i++) gPtFree[gPtFreeN++] = s->blk[i];
    s->nblk = 0;
}
static uint32_t flush_vmid_mask(uint32_t mask) {
    mask &= 0xFFFFu;
    if (mask == 0u) return kOk;
    if (gTlbLock != nullptr) IOLockLock(gTlbLock);
    const kern_return_t r = gmc_flush_gpu_tlb_mask(*gCtx->dev, gCtx->gmc, gCtx->gmc.gfxhub, mask, 0);
    if (gTlbLock != nullptr) IOLockUnlock(gTlbLock);
    if (r != kIOReturnSuccess) {
        N1C_LOG("TLB flush for VMID mask %#x did not acknowledge (kr=%#x): treating as a hang", mask, r);
        hang_from_wait();
        return kTimeout;
    }
    return kOk;
}
static uint32_t flush_vmid(uint32_t vmid) {
    return vmid < 16u ? flush_vmid_mask(1u << vmid) : kBadArg;
}
// The CONTEXTn register addresses of a session VMID (the same arithmetic as native_s1b.cpp, which programs CONTEXT8).
struct CtxRegs { uint32_t cntl, baseLo, baseHi, stLo, stHi, enLo, enHi; };
static CtxRegs ctx_regs(uint32_t vmid) {
    const HubContext &h = gCtx->gmc.gfxhub;
    DeviceContext &dev = *gCtx->dev;
    CtxRegs r;
    r.cntl   = SOC15_REG_OFFSET_BIDX(dev, h.ip, h.base_idx, h.ctx1_cntl) + (vmid - 1u) * h.ctx_distance;
    r.baseLo = SOC15_REG_OFFSET_BIDX(dev, h.ip, h.base_idx, h.ctx0_pt_base_lo) + vmid * h.ctx_addr_distance;
    r.baseHi = SOC15_REG_OFFSET_BIDX(dev, h.ip, h.base_idx, h.ctx0_pt_base_hi) + vmid * h.ctx_addr_distance;
    r.stLo   = SOC15_REG_OFFSET_BIDX(dev, h.ip, h.base_idx, h.ctx1_pt_start_lo) + (vmid - 1u) * h.ctx_addr_distance;
    r.stHi   = SOC15_REG_OFFSET_BIDX(dev, h.ip, h.base_idx, h.ctx1_pt_start_hi) + (vmid - 1u) * h.ctx_addr_distance;
    r.enLo   = SOC15_REG_OFFSET_BIDX(dev, h.ip, h.base_idx, h.ctx1_pt_end_lo) + (vmid - 1u) * h.ctx_addr_distance;
    r.enHi   = SOC15_REG_OFFSET_BIDX(dev, h.ip, h.base_idx, h.ctx1_pt_end_hi) + (vmid - 1u) * h.ctx_addr_distance;
    return r;
}
// DEPTH 3 / BLOCK 0 / RETRY 0 with the context enabled (the S1b geometry).
static inline bool ctx_geometry_ok(uint32_t cntl) {
    return (cntl & kCntlEnableMask) != 0u && ((cntl & kCntlDepthMask) >> kCntlDepthShift) == kCtxDepth && (cntl & kCntlRetryMask) == 0u &&
           ((cntl & kCntlBlockMask) >> kCntlBlockShift) == kCtxBlockSize;
}
// Point CONTEXT<vmid> at `rootPa` (VALID set, START 0, END max_pfn - 1) and flush that VMID's TLB. Caller holds gCliLock.
static uint32_t program_root(uint32_t vmid, uint64_t rootPa) {
    DeviceContext &dev = *gCtx->dev;
    if (!n48native::g2::vmid_programmable(vmid)) {   // Never the kernel's context 0, MES' 1..7 or an extended slot's "no VMID" (callers go through sess_park / the open's own check)
        N1C_LOG("program_root REFUSED: VMID %u is not a session VMID (8..15)", vmid);
        return kBadArg;
    }
    const CtxRegs r = ctx_regs(vmid);
    const uint64_t root = rootPa | kPteValid;
    WREG32(dev, r.baseLo, (uint32_t)(root & 0xFFFFFFFFu));
    WREG32(dev, r.baseHi, (uint32_t)(root >> 32));
    WREG32(dev, r.stLo, 0u);
    WREG32(dev, r.stHi, 0u);
    WREG32(dev, r.enLo, (uint32_t)((kMaxPfn - 1u) & 0xFFFFFFFFu));
    WREG32(dev, r.enHi, (uint32_t)((kMaxPfn - 1u) >> 32));
    return flush_vmid(vmid);
}

// ---- open / close -------------------------------------------------------------------------------------------------------------------
// (G2) n1c_open's helpers, out of line so its frame stays within the stack rule (+0x40).
// CONTEXT<vmid> must carry the S1b geometry (DEPTH 3 / BLOCK 0 / RETRY 0): a context that lost it must not be pointed at a tree.
// VMIDs 9..11 (slots 1..3, switch ON only) still carry the boot geometry with RETRY 1 (hub_setup_vmid_config): their CNTL gets cntl_native exactly as
// native_s1b.cpp set CONTEXT8, then is read back. CONTEXT8 itself is never written here (the S1b self-test owns it). Returns the CNTL read; *ok = usable.
static __attribute__((noinline)) uint32_t ctx_prepare(uint32_t slot, uint32_t vmid, bool *ok) {
    DeviceContext &dev = *gCtx->dev;
    const CtxRegs r = ctx_regs(vmid);
    uint32_t cntl = RREG32(dev, r.cntl);
    if (slot != 0u && !ctx_geometry_ok(cntl)) {
        const uint32_t before = cntl;
        WREG32(dev, r.cntl, cntl_native(before));
        cntl = RREG32(dev, r.cntl);
        N1C_LOG("CONTEXT%u CNTL %#010x -> %#010x (cntl_native: DEPTH 3 / BLOCK 0 / RETRY 0, as S1b set CONTEXT8)", vmid, before, cntl);
    }
    *ok = ctx_geometry_ok(cntl);
    if (!*ok) N1C_LOG("open refused (NotReady): CONTEXT%u CNTL %#010x is not the native geometry (DEPTH 3 / BLOCK 0 / RETRY 0)", vmid, cntl);
    return cntl;
}
// An extended slot's open: CONTEXT8's control word, READ only.
static __attribute__((noinline)) uint32_t ctx_peek_native(bool *ok) {
    const uint32_t cntl = RREG32(*gCtx->dev, ctx_regs(kNativeVmid).cntl);
    *ok = ctx_geometry_ok(cntl);
    if (!*ok) N1C_LOG("open refused (NotReady): CONTEXT%u CNTL %#010x is not the native geometry (an extended slot takes its queue's geometry from it)", kNativeVmid, cntl);
    return cntl;
}
// Point a closing session's context at the park page. An extended slot has no context register: its root was only ever known to the
// MES through its queue, which has left the MES (or the close leaks) before this is reached.
static uint32_t sess_park(const Session *s) {
    return n48native::g2::slot_static(s->slot) ? program_root(s->vmid, gPark.pa) : kOk;
}
// (G2 review fix R5) READ the GCVM L2 protection-fault registers of the GFXHUB - STATUS_LO32 0x15d0, STATUS_HI32 0x15d1, ADDR_LO32 0x15d2, ADDR_HI32
// 0x15d3, the four native_s1b.cpp's fault leg reads - log them, and return n48native::g2::fault_word(STATUS_LO32, ADDR_LO32). NEVER written or cleared here (the
// S1b self-test's VMID-8 fault stays latched: a new fault is told only by a CHANGE of this word). Register reads only.
static __attribute__((noinline)) uint64_t fault_snap(const char *when, uint32_t slot) {
    const uint32_t sLo = hub_rd(0x15d0), sHi = hub_rd(0x15d1), aLo = hub_rd(0x15d2), aHi = hub_rd(0x15d3);
    // roadmap-4k160 804 (A1): the read-only session report (sessstat) is polled up to 4x a second by the black box and the
    // watchdog; logging every poll filled the 2 MiB RAM log in minutes and buried the 11:25 evidence. For sessstat the
    // registers are logged only when they CHANGE (every other caller logs as before).
    static uint64_t sLastStat = UINT64_MAX;   // racing pollers may both log one change: harmless
    const uint64_t word = ((uint64_t)sLo << 32) ^ ((uint64_t)sHi << 16) ^ aLo ^ ((uint64_t)aHi << 48);
    const bool stat = when[0] == 's' && when[1] == 'e' && when[2] == 's';
    if (stat && __atomic_exchange_n(&sLastStat, word, __ATOMIC_RELAXED) == word) return n48native::g2::fault_word(sLo, aLo);
    N1C_LOG("gcvm fault (%s, slot %u): STATUS_LO32 %#010x (vmid %u) HI32 %#010x ADDR_LO32 %#010x HI32 %#010x (read only, never cleared)", when, slot, sLo,
            n48native::g2::fault_word_vmid(n48native::g2::fault_word(sLo, aLo)), sHi, aLo, aHi);
    return n48native::g2::fault_word(sLo, aLo);
}
#include "native_userq_sess.inc"   // roadmap-4k160 0.0.820 (C5 / K2)
static __attribute__((noinline)) void open_refused_log(bool multi, bool ws, uint32_t openNow, bool apps, bool wsOpen) {
    N1C_LOG("open refused (ExclusiveAccess): %s (%u session(s) open, switch %s)", !multi ? "the session slot is not free" : g1_holds() ? "a G1 test context holds the GPU" :
            apps ? (ws && wsOpen) ? "a WindowServer session is already open" : (!ws && !wsOpen) ? "the last free slot is reserved for WindowServer" : "every session slot is in use or DEAD" :
            (ws && openNow != 0u) ? "a WindowServer client opens only when no session is open" : "every session slot is in use or DEAD", openNow, multi ? "ON" : "OFF");
}
static __attribute__((noinline)) void opened_log(const Session *s, uint32_t cntl, uint64_t winMc) {
    const CPContext &cp = gCtx->cp;
    N1C_LOG("client opened: slot %u VMID %u (session %u%s), fresh root pa %#llx (visible pool), CONTEXT%u CNTL %#010x, ring %u dwords rptr %u wptr %u, fence window mc %#llx",
            s->slot, s->vmid, s->id, s->ws ? ", WindowServer" : "", (unsigned long long)s->rootPa, s->vmid, cntl, cp.ring_size_dwords, *cp.rptr_cpu, cp.wptr, (unsigned long long)winMc);
}
static void dp_reserve_fill_locked();   // 838 (defined with the DP private frame code)
static void scanx_reserve_fill_locked();   // 881 (amd/n48_xreserve_pure.h)

// ---- 0.1.178 (Batch 3B1, v3 review line 107): WindowServer [4 MiB, 16 MiB) hi_first telemetry (under gCliLock) ----
static n48native::g4::WsMidHiTelemetry gWsMidHi;
static uint64_t gWsMidHiLastPublishNs;

static void ws_mid_hi_snapshot_pools_locked(n48native::g4::WsMidHiTelemetry *out) {
    if (gCtx != nullptr) {
        const uint64_t visMax = gCtx->gmc.vram_alloc.is_inited() ? gCtx->gmc.vram_alloc.largest_free() : 0ull;
        const uint64_t hiMax  = gCtx->gmc.vram_alloc_hi.is_inited() ? gCtx->gmc.vram_alloc_hi.largest_free() : 0ull;
        n48native::g4::ws_mid_hi_sample_pools(gWsMidHi, visMax, hiMax);
    }
    if (out != nullptr) *out = gWsMidHi;
}

static void ws_mid_hi_note_locked(bool appsNow, bool isWs, bool hiOk, uint64_t size,
                                  bool placedHi, bool placedVis, uint64_t t0Ns,
                                  n48native::g4::WsMidHiTelemetry *snapOut, bool *publishOut) {
    const uint64_t nowNs = now_ns();
    const uint64_t durNs = nowNs >= t0Ns ? (nowNs - t0Ns) : 0ull;
    const uint64_t visMax = (gCtx != nullptr && gCtx->gmc.vram_alloc.is_inited()) ? gCtx->gmc.vram_alloc.largest_free() : 0ull;
    const uint64_t hiMax  = (gCtx != nullptr && gCtx->gmc.vram_alloc_hi.is_inited()) ? gCtx->gmc.vram_alloc_hi.largest_free() : 0ull;
    const n48native::g4::WsMidHiOutcome out = n48native::g4::ws_mid_hi_record(
        gWsMidHi, appsNow, isWs, hiOk, size, placedHi, placedVis, durNs, visMax, hiMax);
    if (out == n48native::g4::kWsMidHiNotEligible) return;
    const uint64_t sinceNs = nowNs >= gWsMidHiLastPublishNs ? (nowNs - gWsMidHiLastPublishNs) : 0ull;
    if (n48native::g4::ws_mid_hi_should_publish(gWsMidHi, out, sinceNs)) {
        gWsMidHiLastPublishNs = nowNs;
        if (snapOut != nullptr) *snapOut = gWsMidHi;
        if (publishOut != nullptr) *publishOut = true;
    }
    const bool logThis = out == n48native::g4::kWsMidHiHitHi
        ? n48native::g4::wsvram_log(gWsMidHi.hiHitCount - 1ull)
        : n48native::g4::wsvram_log(gWsMidHi.visFallbackCount + gWsMidHi.unplacedCount - 1ull);
    if (logThis) {
        N1C_LOG("ws-hi-4to16m: size=%llu KiB outcome=%s alloc_us=%llu eligible=%llu hi_hit=%llu vis_fallback=%llu unplaced=%llu vis_max_contig=%llu KiB hi_max_contig=%llu KiB",
                (unsigned long long)(size >> 10),
                out == n48native::g4::kWsMidHiHitHi ? "hi_hit" : (out == n48native::g4::kWsMidHiVisFallback ? "vis_fallback" : "unplaced"),
                (unsigned long long)(durNs / 1000ull),
                (unsigned long long)gWsMidHi.eligibleCount,
                (unsigned long long)gWsMidHi.hiHitCount,
                (unsigned long long)gWsMidHi.visFallbackCount,
                (unsigned long long)gWsMidHi.unplacedCount,
                (unsigned long long)(visMax >> 10),
                (unsigned long long)(hiMax >> 10));
    }
}

static __attribute__((noinline)) void ws_mid_hi_publish_unlocked(const n48native::g4::WsMidHiTelemetry &snap, bool logSummary = false) {
    char buf[384];
    n48native::g4::ws_mid_hi_format(snap, buf, sizeof(buf));
    if (IOService *svc = ::navi48_bringup_service()) svc->setProperty(n48native::g4::kWsMidHiPropKey, buf);
    if (logSummary) N1C_LOG("ws-hi-4to16m summary: %s", buf);
}

IOReturn n1c_open(BringupContext &ctx, bool ws, N1cRef *out, bool app) {
    const uint64_t traceOpenBeginUs = ws ? now_ns() / 1000ull : 0ull;
    using namespace n48native::g2;
    DeviceContext *dev = ctx.dev;
    const NativeS1bState &s1b = native_s1b_state();
    // (1) the ladder: stage 17 reached, CP up, the compute test passed.
    if (dev == nullptr || ctx.reached != BringupStage::ComputeDispatch || !ctx.cp.inited || !ctx.computePassed || ctx.cp.wb_cpu == nullptr ||
        ctx.cp.ring_cpu == nullptr || ctx.cp.rptr_cpu == nullptr || dev->bar0 == nullptr || dev->bar2 == nullptr ||
        !ctx.gmc.gfxhub.inited || !ctx.gmc.vram_alloc.is_inited()) {
        N1C_LOG("open refused (NotReady): the ladder did not reach stage 17 with CP, the compute test, BAR0/BAR2 and the GFXHUB up "
                "(reached %u, cp %d, compute %d)", (unsigned)ctx.reached, (int)ctx.cp.inited, (int)ctx.computePassed);
        return kIOReturnNotReady;
    }
    // (1b) 0.0.663 (ReBAR item 5): BAR0 as IOPCIFamily sees it and as config space / the ReBAR capability describe it must agree, or the host-import guard's BAR list cannot be trusted.
    if (__atomic_load_n(&gBar0Conflict, __ATOMIC_ACQUIRE) == 2u) {
        N1C_LOG("open refused (NotReady): IOPCIFamily and config space disagree on BAR0 (see the 'BAR0 latch' and 'pci bars: BAR0 union' lines)");
        return kIOReturnNotReady;
    }
    // (2) the S1b gate: accepted, ran, POSITIVE PASS, no latched stop.
    if (s1b.gate != kGateOn || !s1b.ran || !s1b.positivePass || s1b.stopped) {
        N1C_LOG("open refused (NotReady): native-s1b gate %u ran %d positive %d stopped %d (need gate ON, ran, POSITIVE PASS, not stopped)",
                s1b.gate, (int)s1b.ran, (int)s1b.positivePass, (int)s1b.stopped);
        return kIOReturnNotReady;
    }
    // (3) not HUNG this boot.
    if (gHang.hung) {
        N1C_LOG("open refused (NotReady): the GPU was declared HUNG earlier this boot; reboot");
        return kIOReturnNotReady;
    }
    // (4) exclusivity. Switch OFF: exactly one client, by this compare-and-swap. Switch ON (0.0.627, G2): open_pick under the client lock below.
    const bool multi = multi_on();
    if (!multi && !OSCompareAndSwap(0, 1, &gOpenFlag)) {
        N1C_LOG("open refused (ExclusiveAccess): a native client is already open");
        return kIOReturnExclusiveAccess;
    }
    lazy_lock(&gCliLock); lazy_lock(&gRingLock); lazy_lock(&gHangLock); lazy_lock(&gTlbLock); lazy_lock(&gNapLock);   // gNapLock (optional: without it a nap is the old spin)
    if (!gCliLock || !gRingLock || !gHangLock || !gTlbLock) { if (!multi) OSCompareAndSwap(1, 0, &gOpenFlag); return kIOReturnNoMemory; }
    gCtx = &ctx;

    // The whole open runs under the client lock so a racing close cannot see a half-built session.
    IOLockLock(gCliLock);
    dp_reserve_fill_locked();   // 838: once per boot, before this (first) client holds any buffer
    scanx_reserve_fill_locked();   // 881: the second display's slots + margin, while its plane is held and its scan-out was never acquired
    IOReturn rc = kIOReturnSuccess;
    Session *s = nullptr;
    do {
        CPContext &cp = ctx.cp;
        const uint32_t openNow = multi ? __atomic_load_n(&gOpenFlag, __ATOMIC_SEQ_CST) : 0u;
        const bool appsNow = apps_on(), wsOpen = __atomic_load_n(&gSessWs, __ATOMIC_SEQ_CST) != 0u;   // Apps ON = a WindowServer slot is always available and the last free slot is its
        if (multi) dead_reclaim_locked();   // (C2d) a DEAD slot whose work has since retired is FREE again before the pick
        // An allow-listed application whose session will run on its own MES queue (navi48-userq=3) may get an EXTENDED slot when the static ones are taken.
        const bool queueApp = app && !ws && appsNow && mes_userq_mode() == (uint32_t)n48uqs::kModeAllApps;
        // Such an application gets an extended slot. It takes its place in the MES when it makes its queue (its first
        // Submit; another session's idle queue is parked for it when the budget is used up), so nothing is reserved here.
        const OpenPick pk = open_pick(multi, gSlotState, openNow, ws, g1_holds(), appsNow, wsOpen, queueApp);
        if (pk.rc != kOk) { open_refused_log(multi, ws, openNow, appsNow, wsOpen); rc = kIOReturnExclusiveAccess; break; }
        const uint32_t slot = pk.slot, vmid = vmid_of_slot(slot);
        const bool ext = !slot_static(slot);
        // The ring must be idle for the FIRST session: S1b's (or the last session's) work has retired and the seqno restarts. 0.0.627: a later session
        // (switch ON) opens next to the running ones.
        if (openNow == 0u) {
            const uint64_t t0 = now_ns();
            for (;;) {
                sysmem_rmb();
                if ((*cp.rptr_cpu & cp.ring_ptr_mask) == cp.wptr) break;
                if (now_ns() - t0 >= kWaitCapNs) { N1C_LOG("open refused (NotReady): the kernel ring is not idle (rptr %u wptr %u)", *cp.rptr_cpu, cp.wptr); rc = kIOReturnNotReady; break; }
                IOSleep(1);
            }
        }
        if (rc != kIOReturnSuccess) break;
        bool ctxOk = false;
        // CONTEXT<vmid>: the S1b geometry, set once for VMIDs 9..15, read back. 0.0.944: an extended slot has no context of its own: nothing is
        // written; the geometry its queue is given (uq_create) is CONTEXT8's, which S1b set and no open ever rewrites.
        const uint32_t cntl = ext ? ctx_peek_native(&ctxOk) : ctx_prepare(slot, vmid, &ctxOk);
        if (!ctxOk) { rc = kIOReturnNotReady; break; }
        // The slot's fence window: 16 GART pages reserved once per boot from the same bump allocator the ring, MQD and write-back page came from.
        FenceWindow &win = gWin[slot];
        if (!win.reserved) {
            GMCContext &gmc = ctx.gmc;
            const uint64_t bytes = (uint64_t)N48N_FENCE_SLOTS * kPage;
            if (gmc.gart_size == 0 || gmc.gart_pt_bus == 0 || gmc.gart_bump_offset + bytes > gmc.gart_size) {
                N1C_LOG("open refused (NoMemory): no GART room for the fence window"); rc = kIOReturnNoMemory; break;
            }
            win.gartOff = gmc.gart_bump_offset;
            gmc.gart_bump_offset += bytes;
            win.mc = gmc.gart_start + win.gartOff;
            win.reserved = true;
            const uint64_t zero = 0;
            for (uint32_t i = 0; i < N48N_FENCE_SLOTS; i++)
                bar0_memcpy_to_vram(*dev, gmc.gart_pt_vram_offset + (win.gartOff / kPage + i) * 8ull, &zero, sizeof(zero));
            amdgpu_hdp_flush(*dev);
            N1C_LOG("fence window reserved: %u GART pages at mc %#llx (offset %#llx), every PTE invalid until a GTT fence target binds it",
                    N48N_FENCE_SLOTS, (unsigned long long)win.mc, (unsigned long long)win.gartOff);
        }
        // The park root: a kernel-owned zeroed page a context is pointed at while no client owns a tree.
        if (!gPark.have) {
            if (!ctx.gmc.vram_alloc.alloc(kArenaBlockBytes, kArenaBlockBytes, &gPark.a)) { rc = kIOReturnNoMemory; break; }
            const uint64_t off = gPark.a.gpu_va - ctx.gmc.vram_start;
            if (off + gPark.a.size > dev->bar0Size) { ctx.gmc.vram_alloc.free(gPark.a); rc = kIOReturnNoMemory; break; }
            bar0_memset_vram(*dev, off, 0, gPark.a.size);
            amdgpu_hdp_flush(*dev);
            gPark.pa = pa_of_mc(gPark.a.gpu_va);
            gPark.have = true;
        }
        if (!gWcInit) { gWc = cp.wptr; gWcInit = true; }   // the ring is idle: the counter starts at the hardware wptr and never restarts
        // The session record. Slot 0 is the static gSess; slots 1..3 are allocated once (switch ON) and never freed. Its lock is kept across opens.
        if (gSlot[slot] == nullptr) {
            Session *ns = static_cast<Session *>(IOMalloc(sizeof(Session)));
            if (ns == nullptr) { rc = kIOReturnNoMemory; break; }
            bzero(ns, sizeof(Session));
            __atomic_store_n(&gSlot[slot], ns, __ATOMIC_RELEASE);
        }
        s = gSlot[slot];
        // (G2 review fix R1) the record is wiped WITHOUT its lock field. A closing thread may still hold (and is about to release) that lock: it
        // was never NULL once created, and it is created exactly once per slot, here, before the slot's first open publishes the session.
        if (s->lock == nullptr) {
            IOLock *nl = IOLockAlloc();
            if (nl == nullptr) { s = nullptr; rc = kIOReturnNoMemory; break; }
            __atomic_store_n(&s->lock, nl, __ATOMIC_RELEASE);
        }
        n48native::g2::sess_wipe_keep_lock(s);
        s->slot = slot; s->vmid = vmid; s->ws = ws;
        s->uqBudget = false;   // Taken with the queue (uq_create), given back at a park or the close
        s->faultAtOpen = fault_snap("open", slot);   // R5: read only
        s->pagesInBlk = 4u;   // forces the first block
        PtMem mem{ s };
        s->rootPa = mem.alloc_page();
        if (s->rootPa == 0ull) { N1C_LOG("open refused (NoMemory): no VRAM for the root table"); rc = kIOReturnNoMemory; break; }
        amdgpu_hdp_flush(*dev);
        if (openNow == 0u) {
            // The first session: zero the native seqno slot while the ring is idle, restart the count, and start the clock.
            *seq_slot() = 0ull;
            sysmem_wmb();
            __atomic_store_n(&gEmitted, 0ull, __ATOMIC_RELEASE);
            gHang.lastRetired = 0; gHang.tProgress = now_ns();
            // A new seqno epoch (the ring is idle: everything ever submitted has been consumed). A reclaimable DEAD slot of an
            // earlier epoch is idle by that fact; and the DP proof window of 0.0.810 named seqnos of the OLD count: it must not mark the
            // same numbers of the new count as unproven (a pause drain falling into it could never be proven).
            gSeqEpoch++;
            __atomic_store_n(&gDpAmbLo, 0ull, __ATOMIC_SEQ_CST); __atomic_store_n(&gDpAmbHi, 0ull, __ATOMIC_SEQ_CST);
        }
        if (!ext && program_root(vmid, s->rootPa) != kOk) { rc = kIOReturnNotReady; break; }   // An extended slot's root goes to the MES with its queue (its first Submit, 0.0.945)
        __atomic_store_n(&s->id, ++gSessSeqCounter, __ATOMIC_SEQ_CST);
        n48native::startuptrace::admit(s->startupTrace, gStartupTraceSessions, ws);
        __atomic_store_n(&s->open, true, __ATOMIC_RELEASE);
        gSlotState[slot] = kSlotOpen;
        if (multi) __atomic_add_fetch(&gOpenFlag, 1u, __ATOMIC_SEQ_CST);
        if (ws) { __atomic_store_n(&gWsClosing, 0u, __ATOMIC_SEQ_CST); __atomic_store_n(&gSessWsEver, 1u, __ATOMIC_SEQ_CST); __atomic_store_n(&gSessWs, 1u, __ATOMIC_SEQ_CST); }   // 0.0.623 (G1) note, 0.0.627: set with the open itself
        if (ws) __atomic_store_n(&gWsId, s->id, __ATOMIC_SEQ_CST);   // (G5) WindowServer is found by its session id, never by its slot
        if (out != nullptr) { out->slot = slot; out->id = s->id; }
        opened_log(s, cntl, win.mc);
        if (ext) {
            const uint64_t n = __atomic_add_fetch(&gExtOpens, 1ull, __ATOMIC_RELAXED);
            if (n <= 64ull || (n & 255ull) == 0ull)   // 949: every Metal process opens two or three times; not a line for each for ever
            N1C_LOG("extended slot %u: session %u has no VMID of its own: it runs only on its own MES queue, made at its first Submit; %u of %u queues in the MES now; %llu extended open(s) this boot",
                    slot, s->id, __atomic_load_n(&gUqBudgetUsed, __ATOMIC_ACQUIRE), n48uqs::queue_budget(mes_userq_wide()), (unsigned long long)n);
        }
        if (s->startupTrace.ordinal)
            N1C_LOG("ws-startup open ordinal=%u session=%u slot=%u begin_us=%llu ready_us=%llu",
                s->startupTrace.ordinal, s->id, s->slot,
                (unsigned long long)traceOpenBeginUs, (unsigned long long)(now_ns() / 1000ull));
    } while (false);
    if (rc != kIOReturnSuccess) {
        if (s != nullptr) pt_release_blocks(s);
        if (!multi) OSCompareAndSwap(1, 0, &gOpenFlag);
    }
    n48native::g4::WsMidHiTelemetry wsOpenMidSnap{};
    if (rc == kIOReturnSuccess && ws) ws_mid_hi_snapshot_pools_locked(&wsOpenMidSnap);
    IOLockUnlock(gCliLock);
    if (rc == kIOReturnSuccess && ws) {
        ws_mid_hi_publish_unlocked(wsOpenMidSnap, false);
    }
    return rc;
}

enum RelMode : uint32_t { kRelNormal = 0, kRelLeak = 1, kRelClosing = 2 };
static_assert(kRelNormal == kHostRelNormal && kRelLeak == kHostRelLeak && kRelClosing == kHostRelClosing, "the pure header's release modes are RelMode");
struct QuarEnt {
    IOBufferMemoryDescriptor *smMd; void *smCpu; uint64_t smBus, smSize;   // a GTT buffer's SysMem
    IOMemoryDescriptor *hmd;                                                 // a host import's prepared descriptor
    uint64_t *hpages; uint32_t hpageCount, slot, sid; uint64_t size, t; uint8_t gtt, canary, ws;
};
static void quar_ingest_unlocked(QuarEnt &e);
static void bo_release(Session *s, uint32_t h, RelMode mode, QuarEnt *deferOut = nullptr, bool *hasDefer = nullptr);

// ---- the scanout pins -------------------------------------------------------------------------------------------------
// A BO that hosts scanout slots (ScanoutRegister) carries pinMask / pinGen, written ONLY under gCliLock. The console plane goes back BEFORE
// such a BO is freed or leaked, on every path: BoFree, the HUNG leak, and the close of the whole session (lock order gCliLock -> the DCN lock).
// (M6 Stage 1b) BOTH instances are restored (instance 0, then instance 2's A) before any BO is touched: n48scanx::teardown_both (host-tested with a call recorder) owns the order.
// (M6 Stage 2) ALL THREE (instance 0, the monitor A's A, the monitor B's A): n48scanx::teardown_all.
struct TeardownEnv {
    Session *s;
    void restore0(const char *how, uint64_t r[2]) { (void)n48dcn::scanRelease(how, r); }
    void restore1(const char *how, uint64_t r[2]) { (void)n48dcn::scanXRelease(1u, how, r); }   // Inert (no register, no lock) with navi48-m6flip1 (or a Stage-1b latch) OFF
    void restore2(const char *how, uint64_t r[2]) { (void)n48dcn::scanXRelease(2u, how, r); }   // inert (no register, no lock) with a Stage-1b latch OFF
    uint32_t nbo() { return N48N_MAX_BOS; }
    bool used(uint32_t h) { return s->boUsed[h]; }
    uint32_t pin0(uint32_t h) { return s->bo[h].pinMask; }
    uint32_t pin1(uint32_t h) { return s->bo[h].pinMask1; }
    uint32_t pin2(uint32_t h) { return s->bo[h].pinMask2; }
    void mark_leak(uint32_t h) { s->bo[h].pinLeak = 1u; s->scanRetention.note_unverified(); }
    void clear_pins(uint32_t h) { s->bo[h].pinMask = 0; s->bo[h].pinMask1 = 0; s->bo[h].pinMask2 = 0; }
};
// Experimental protocol is negotiated only on an explicitly opted-in boot.
// This admits the private producer handshake, not a modeset: selector21 still
// earns the actual owner/memory/transport/cursor proofs before its GO path.
static uint32_t gDpProducerMode; //0 unlatched,1 legacy boot,2 opted-in
static bool dp_producer_enabled(){
 uint32_t mode=__atomic_load_n(&gDpProducerMode,__ATOMIC_ACQUIRE);
 if(!mode){
  uint32_t value=0;
  const bool legacy=PE_parse_boot_argn("navi48-dp120-linktest",&value,sizeof(value))&&value==1u;
  value=0;
  const bool trial160=PE_parse_boot_argn("navi48-dp160-trial",&value,sizeof(value))&&value==1u;
  const uint32_t chosen=legacy||trial160||amdgpu::tester_desktop()?2u:1u; // (981) tester step 4 opts the DP producer in
  uint32_t empty=0;
  __atomic_compare_exchange_n(&gDpProducerMode,&empty,chosen,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE);
  mode=__atomic_load_n(&gDpProducerMode,__ATOMIC_ACQUIRE);
 }
 return mode==2u;
}
static struct {
 VRAMAllocation allocation; N1cDpCursorStorage info; bool held,faulted,uploading;
 bool spare;   // 827: n1c_dp_round_rearm marked the retained storage reusable by the next round's n1c_dp_cursor_prepare
} gDpCursorStorage; // never released or mapped, even if its owner closes
static uint64_t gDpSnapshotNonce; // gCliLock; never wraps or reused this boot
static uint64_t gDpProducerEpoch; // monotonic attachment epoch under gCliLock; connection session also binds each token
// roadmap-4k160 804 (A1/K1): the 11:25 reset began with a PRESENT that returned NotReady (-19) and left NO trace: every
// path below was silent. Each refusal now names its path once in the RAM log (bounded: 64 lines per boot in all).
static uint32_t gDpFrameNotReadyLogs, gDpRetainLogs;   // under gCliLock (the logger) / any (retain: counters only)
static __attribute__((noinline)) void dp_frame_notready_log(uint64_t op,uint32_t why,uint32_t slot,uint64_t ticket,uint64_t detail,uint64_t t0) {
    if (gDpFrameNotReadyLogs >= 64u) return;
    ++gDpFrameNotReadyLogs;
    static const char *const kWhy[] = { "?", "no hello", "session closed", "stale token", "abort, not owner", "returned, not owner",
        "return, not owner", "pre-ACK status refused", "snapshot owner / state", "frames inactive", "scan status failed",
        "staging unknown", "wait: session closed", "wait: check failed", "copy: session closed", "copy not verified",
        "present refused", "status after present failed" };
    N1C_LOG("dp frame %s NotReady: %s (path %u) slot %u ticket %llu detail 0x%llx after %llu us; refusals logged %u of 64",
        op == N48DPF_PRESENT ? "PRESENT" : op == N48DPF_STATUS ? "STATUS" : "CAPS", why < sizeof kWhy / sizeof kWhy[0] ? kWhy[why] : "?", why,
        slot, (unsigned long long)ticket, (unsigned long long)detail, (unsigned long long)((now_ns() - t0) / 1000ull), gDpFrameNotReadyLogs);
}
static void dp_pause_retain(Session *s, uint32_t why) {
    if (__atomic_fetch_add(&gDpRetainLogs, 1u, __ATOMIC_RELAXED) < 16u)
        N1C_LOG("dp pause RETAINED: fault %u (session %u, frames state %u); the DP producer stops here", why, s->id, (unsigned)s->dpFrames.state);
    n48dp_gate_fault(&s->dpPause, why);
    s->scanRetention.note_unverified();
    for (uint32_t h=1; h<s->bosHi; ++h)
        if (s->boUsed[h] && s->bo[h].pinMask) s->bo[h].pinLeak=1;
}
static bool dp_pause_cpu_unknown(const Session *s) {
    for (uint32_t h=1; h<s->bosHi; ++h)
        if (s->boUsed[h] && s->bo[h].pinMask && s->bo[h].vmd) return true;
    return false; // ever mapped, including apparently unmapped descriptors, is refused
}
static bool dp_pause_registration_known(const Session *s) {
    const uint32_t gen=n48dcn::scanGeneration(); uint32_t mask=0;
    for (uint32_t h=1; h<s->bosHi; ++h) if (s->boUsed[h] && s->bo[h].pinMask) {
        if (s->bo[h].pinGen!=gen || (mask & s->bo[h].pinMask)) return false;
        mask |= s->bo[h].pinMask;
    }
    return mask==((1u<<N48DP_SLOTS)-1u); // rejects stale/partial registration; full owner still proves live acquisition
}
// Caller holds the session lock through the eventual Submit. ACK takes that same
// lock, freezes emitted_now(), and changes phase before another Submit can enter.
// REQUESTED permits already planned copies to finish; ACKED admits NO raw IBs:
// EXEC mapping alone proves neither their writes nor a supposed HDMI-only scope.
// Only a sealed snapshot ALREADY verified as the held physical scanout permits
// continuation. Original client scan buffers then remain writable, but are no
// longer fetched. This relies on native nonprivileged client-VM isolation (not
// a new hostile-PM4 validator); qualification remains OFF pending integration.
static bool dp_frame_active_locked(Session *s);
static bool dp_snapshot_active_locked(Session *s); // requires session + gCliLock
static bool dp_frame_return_owned_locked(Session *s);
static bool dp_frame_returned_locked(Session *s);
static bool dp_snapshot_fence_refused(const Session *s,uint32_t handle,uint32_t off);
static bool dp_pause_submit_refused(Session *s) {
    if (!s->dpPause.attached) return false; // installed/old clients: no new lock
    IOLockLock(gCliLock);
    n48dp_gate_check(&s->dpPause,now_ns(),n48dcn::scanGeneration());
    if (s->dpClosing) dp_pause_retain(s,N48DP_F_CLOSED);
    else if (dp_pause_cpu_unknown(s)) dp_pause_retain(s,N48DP_F_CPU_MAPPING);
    else if (!s->dpProvider || !dp_pause_registration_known(s)) dp_pause_retain(s,N48DP_F_STALE);
    if (s->dpPause.m.fault) dp_pause_retain(s,s->dpPause.m.fault);
    const uint32_t phase=s->dpPause.m.phase;
    const bool continuation=phase==N48DP_ACKED && !s->dpFrames.returnRequested && !s->dpPause.retained && !s->dpPause.m.fault &&
        dp_snapshot_active_locked(s);
    // A dead producer no longer refuses the session's submissions (dp_retain_pure.h).
    const bool refused=n48retain::submit_refused(n48retain::producer_dead(s->dpPause.retained,s->dpPause.m.fault!=0u),
        phase!=N48DP_IDLE && phase!=N48DP_REQUESTED && phase!=N48DP_RESUMED, continuation);
    IOLockUnlock(gCliLock); return refused;
}
// Session lock + gCliLock held, with dpClosing already latched. An ATTACH is
// only negotiation: if no coordinator has ever obtained its token and no DP
// work has started, closing may use the original scanout teardown. In
// particular, the normal pre-login pipereload/WindowServer restart must not
// leave a dead negotiated session as gScanOwner. This does not restore a DP
// trial, clear a fault, release a hardware lease, or cancel an owner attempt.
// dpOwnerExported is set under these same locks BEFORE returning a token; a
// bare request==0 check would race scanDpHoldBegin before the first request.
static IOService *dp_pause_detach_untouched_close(Session *s) {
    const n48dp_gate &g=s->dpPause;
    if (!s->dpClosing || !s->ws || !s->dpProvider || s->dpOwnerExported ||
        g.attached!=1u || g.retained || g.m.phase!=N48DP_IDLE || g.m.fault ||
        g.m.request || g.m.deadline_ns || !g.m.epoch || g.m.session!=s->id ||
        !g.m.generation || g.m.flags!=N48DP_CAP_PROTOCOL || g.m.reserved ||
        s->dpDrainRequest || s->dpDrainSeq || s->scanRetention.retain_context(false) ||
        s->dpSnapshot.state || s->dpSnapshot.holdToken || s->dpSnapshot.allocation.size ||
        s->dpFrames.state || s->dpFrames.holdToken || s->dpFrames.busy || s->dpFrames.busyTicket ||
        s->dpSpare.count || s->dpSpare.rounds ||   // 827: a session that finished a round is never "untouched"
        gDpCursorStorage.held || gDpCursorStorage.faulted || gDpCursorStorage.uploading ||
        hung_now() || sess_poisoned(s) || __atomic_load_n(&gRecovering,__ATOMIC_ACQUIRE)) return nullptr;   // Nothing was drained (dpDrainSeq 0): no proof needed
    for (unsigned i=0;i<3u;++i)
        if (s->dpFrames.allocation[i].size || s->dpFrames.lastTicket[i]) return nullptr;
    for (uint32_t h=1;h<s->bosHi;++h)
        if (s->boUsed[h] && s->bo[h].pinLeak) return nullptr;
    if (g.m.generation!=n48dcn::scanGeneration() || !dp_pause_registration_known(s) ||
        dp_pause_cpu_unknown(s) || n48dcn::scanDpHoldBlocksStop()) return nullptr;
    IOService *provider=s->dpProvider;
    s->dpProvider=nullptr;
    bzero(&s->dpPause,sizeof s->dpPause);
    return provider; // caller drops this negotiation reference only after both locks are released
}
static void ws_zero_scanout_unlocked(const VRAMAllocation allocs[4]) {
    if (!gCtx || !gCtx->dev || !gCtx->dev->bar0 || __atomic_load_n(&gN48NoHwAccess, __ATOMIC_ACQUIRE)) return;
    DeviceContext &dev = *gCtx->dev;
    const uint64_t vramStart = gCtx->gmc.vram_start;
    for (unsigned i = 0; i < 4u; ++i) {
        const VRAMAllocation &a = allocs[i];
        if (!a.size || a.gpu_va < vramStart) continue;
        bool dup = false;
        for (unsigned j = 0; j < i; ++j) if (allocs[j].gpu_va == a.gpu_va && allocs[j].size == a.size) { dup = true; break; }
        if (dup) continue;
        const uint64_t off = a.gpu_va - vramStart;
        if (off <= dev.bar0Size && a.size <= dev.bar0Size - off) bar0_memset_vram(dev, off, 0, a.size);
    }
    n48dcn::zeroConsoleIfGraphical(vramStart);
    amdgpu_hdp_flush(dev);
}
bool n1c_dp_pause_closing(const N1cRef &ref) {
    if (!n48native::dppath::close_needs_lock(dp_producer_enabled())) {
        // Unqualified protocol: nothing can ATTACH, so nothing can be held. Set the latch without taking a lock and return at once:
        // the WindowServer close then disarms the display pipe FIRST with no lock held, exactly as 0.0.672 (0.0.617 K1).
        Session *g=sess_peek(ref);
        if (g) {
            if (__atomic_load_n(&g->ws, __ATOMIC_ACQUIRE)) __atomic_store_n(&gWsClosing, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&g->dpClosing,true,__ATOMIC_RELEASE);
        }
        return false;
    }
    Session *s=sess_lock(ref,false); if (!s) return false;
    IOLockLock(gCliLock);
    s->dpClosing=true;
    VRAMAllocation zeroAllocs[4]{};
    bool doZero = false;
    if (s->ws) {
        __atomic_store_n(&gWsClosing, 1u, __ATOMIC_RELEASE);
        if (n48native::s1c::ws_close_should_zero_scanout(true, s->wsBlanked, n1c_system_shutting_down())) {
            s->wsBlanked = true;
            doZero = true;
            for (unsigned i = 0; i < 3u; ++i) zeroAllocs[i] = s->dpFrames.allocation[i];
            zeroAllocs[3] = s->dpSnapshot.allocation;
        }
    }
    IOService *provider=dp_pause_detach_untouched_close(s);
    const bool held=s->dpPause.attached != 0;
    if (held) dp_pause_retain(s,N48DP_F_CLOSED);
    IOLockUnlock(gCliLock); sess_unlock(s);
    if (doZero) ws_zero_scanout_unlocked(zeroAllocs);
    if (provider) {
        N1C_LOG("DP120 untouched IDLE negotiation detached at close: slot %u id %u; legacy teardown permitted",ref.slot,ref.id);
        provider->release();
    }
    return held;
}
static void scan_teardown(Session *s, const char *how, uint64_t r[2]) {
    // Negotiated DP release/owner death retains the session. Never call restore0/1/2.
    if (s->dpPause.attached) { dp_pause_retain(s,N48DP_F_RELEASE); r[0]=r[1]=0; return; }
    r[0] = 1; r[1] = 0;
    uint64_t r1[2] = { 1, 0 }, r2[2] = { 1, 0 };
    TeardownEnv te { s };
    n48scanx::teardown_all(te, how, r, r1, r2);
    if (r[0] == 0ull) N1C_LOG("scanout: the console restore at %s was NOT verified (plane %#llx): run `navi48test accel dcnflip 0`, reboot if it persists", how, (unsigned long long)r[1]);
    if (r1[0] == 0ull) N1C_LOG("scanx: the restore of instance 1's (the monitor A's) A at %s was NOT verified (plane %#llx): its BOs are LEAKED, reboot if it persists", how, (unsigned long long)r1[1]);
    if (r2[0] == 0ull) N1C_LOG("scanx: the restore of instance 2's A at %s was NOT verified (plane %#llx): its BOs are LEAKED, reboot if it persists", how, (unsigned long long)r2[1]);
}
// BoFree / release of a BO with pins. n48scan::unpin_plan (via n48dcn::scanBoGone) decides: Normal - a slot that is neither shown nor pending is
// simply dropped, one the hardware is fetching (or has pending) needs the full restore first. Leak (HUNG) and Closing: ALWAYS the full restore
// first, then the caller leaks or frees. Either way the console is back before the BO's memory is freed or leaked.
static bool scan_unpin(uint32_t h, Bo &b, RelMode mode) {
    uint64_t r[2] = { 1, 0 };
    const uint32_t res = n48dcn::scanBoGone(b.pinMask, b.pinGen, mode != kRelNormal, r);
    if (res != 0u) {
        N1C_LOG("BO %u hosted scanout slot(s) %#x and is going away (%s): the console restore %s", h, (unsigned)b.pinMask,
                mode == kRelNormal ? "BoFree while shown or pending" : "leak / close", res == 1u ? "ran FIRST and VERIFIED" : "did NOT verify: the BO is LEAKED, not freed");
    }
    b.pinMask = 0;
    return res == 2u;   // true = the plane may still scan this BO: leak it
}
// The same for an HDMI instance's slots (pinMask1 / pinMask2): n48scanx::bo_gone, judged with THAT instance's EARLIEST and generation. true = A is not verified back: LEAK the BO.
static bool scan_unpinx(uint32_t inst, uint32_t h, Bo &b, RelMode mode) {
    uint8_t &mask = inst == 1u ? b.pinMask1 : b.pinMask2;
    const uint32_t pgen = inst == 1u ? b.pinGen1 : b.pinGen2;
    uint64_t r[2] = { 1, 0 };
    const uint32_t res = n48dcn::scanXBoGone(inst, mask, pgen, mode != kRelNormal, r);
    if (res != 0u) N1C_LOG("BO %u hosted instance-%u slot(s) %#x and is going away (%s): the restore of A %s", h, (unsigned)inst, (unsigned)mask,
                           mode == kRelNormal ? "BoFree while shown or pending" : "leak / close", res == 1u ? "ran FIRST and VERIFIED" : "did NOT verify: the BO is LEAKED, not freed");
    mask = 0;
    return res == 2u;
}
static bool scan_unpin1(uint32_t h, Bo &b, RelMode mode) { return scan_unpinx(1u, h, b, mode); }
static bool scan_unpin2(uint32_t h, Bo &b, RelMode mode) { return scan_unpinx(2u, h, b, mode); }

// The second half of a close whose context is already parked: release every BO, clear the slot's fence PTEs, return the page-table
// blocks. Caller holds gCliLock and either the session's lock (n1c_close) or knows the record is quiescent (a DEAD slot: closed, never
// re-opened, its closing thread no longer touches it after its last gCliLock release).
static void sess_free_parked(Session *s, DeviceContext &dev, QuarEnt *deferArr = nullptr, uint32_t deferCap = 0u, uint32_t *deferN = nullptr) {
    for (uint32_t h = 1; h < N48N_MAX_BOS; h++) {
        if (!s->boUsed[h]) continue;
        bool hasDefer = false;
        QuarEnt *slot = (deferArr != nullptr && deferN != nullptr && *deferN < deferCap) ? &deferArr[*deferN] : nullptr;
        bo_release(s, h, kRelClosing, slot, slot != nullptr ? &hasDefer : nullptr);
        if (hasDefer) (*deferN)++;
    }
    while (s->mapsHi > 0u && !va_ent_used(s->maps[s->mapsHi - 1u])) s->mapsHi--;   // The next owner of this slot starts with a short scan again
    bool slots = false;
    const FenceWindow &win = gWin[s->slot];
    for (uint32_t i = 0; i < N48N_FENCE_SLOTS; i++) {
        if (!s->fslot[i].used) continue;
        const uint64_t zero = 0;
        bar0_memcpy_to_vram(dev, gCtx->gmc.gart_pt_vram_offset + (win.gartOff / kPage + i) * 8ull, &zero, sizeof(zero));
        s->fslot[i].used = 0; slots = true;
    }
    if (slots) { amdgpu_hdp_flush(dev); (void)flush_vmid(0); }
    pt_release_blocks(s);   // into the reserve, not vram_alloc
}
// (C2d) run the deferred close of every reclaimable DEAD slot whose work is over (native_reclaim_pure.h). Called from n1c_open
// under gCliLock, before the slot pick. No GPU wait: the only GPU-dependent step is the park's TLB flush, as in every close.
static void dead_reclaim_locked() {
    if (gCtx == nullptr || gCtx->dev == nullptr || !gPark.have) return;
    const bool hung = hung_now(), recovering = __atomic_load_n(&gRecovering, __ATOMIC_SEQ_CST) != 0u;
    const uint64_t em = emitted_now(), re = retired_now(em);
    for (uint32_t i = 0; i < kMaxSessions; i++) {
        Session *s = slot_ptr(i);
        if (s == nullptr || gSlotState[i] != n48native::g2::kSlotDead) continue;
        if (!n48reclaim::reclaim_ok(true, s->deadReclaim, hung, recovering, gSeqEpoch != s->deadEpoch, re, s->emitted)) continue;
        if (sess_park(s) != kOk) {   // the flush did not acknowledge: HUNG is latched now; the slot stays DEAD
            s->deadReclaim = false;
            N1C_LOG("DEAD slot %u VMID %u: reclaim abandoned (the park did not complete)", i, s->vmid);
            continue;
        }
        uint32_t nBos = 0;
        for (uint32_t h = 1; h < N48N_MAX_BOS; h++) if (s->boUsed[h]) nBos++;
        const uint32_t ptPages = s->ptPages;
        s->deadReclaim = false;   // claim exclusive teardown before sess_free_parked may drop gCliLock in quarantine
        sess_free_parked(s, *gCtx->dev);
        gSlotState[i] = n48native::g2::kSlotFree;
        gDeadReclaims++;
        N1C_LOG("DEAD slot %u VMID %u RECLAIMED: its last seq %llu has retired (retired %llu%s); %u BOs and %u PT pages freed; reclaimed %llu this boot",
                i, s->vmid, (unsigned long long)s->emitted, (unsigned long long)re, gSeqEpoch != s->deadEpoch ? ", seqno count restarted" : "",
                nBos, ptPages, (unsigned long long)gDeadReclaims);
    }
}
void n1c_close(const N1cRef &ref, const char *how) {
    if (gCliLock == nullptr) return;
    Session *s = sess_lock(ref, false);
    if (s == nullptr) return;
// VCN48-BEGIN
    n48vcn48::close((uint64_t(ref.slot)<<32)|ref.id);
    n48vcn48::surfaceDrop((uint64_t(ref.slot)<<32)|ref.id,0);   // Its cached picture surfaces are unwired (this thread holds its session lock)
// VCN48-END
    // Read the session only while its lock is held, before close publishes the
    // slot as reusable. No delayed access after the final gCliLock release.
    if (n48native::startuptrace::claim(s->startupTrace, n48native::startuptrace::Close))
        N1C_LOG("ws-startup close ordinal=%u session=%u slot=%u begin_us=%llu",
            s->startupTrace.ordinal, s->id, s->slot, (unsigned long long)(now_ns() / 1000ull));
    IOLock *const sl = s->lock;   // (G2 review fix R1) the lock this thread holds, kept LOCAL: after the last gCliLock below the record may be re-opened
    using namespace n48native::g2;
    const bool multi = multi_on();
    DeviceContext &dev = *gCtx->dev;
    IOLockLock(gCliLock);
    s->dpClosing=true;
    VRAMAllocation wsCloseAllocs[4]{};
    bool wsDoZero = false;
    if (s->ws) {
        __atomic_store_n(&gWsClosing, 1u, __ATOMIC_RELEASE);
        if (n48native::s1c::ws_close_should_zero_scanout(true, s->wsBlanked, n1c_system_shutting_down())) {
            s->wsBlanked = true;
            wsDoZero = true;
            for (unsigned i = 0; i < 3u; ++i) wsCloseAllocs[i] = s->dpFrames.allocation[i];
            wsCloseAllocs[3] = s->dpSnapshot.allocation;
        }
    }
    IOService *dpProviderToRelease=dp_pause_detach_untouched_close(s); // also covers direct close callers
    // The console plane FIRST - before the own wait, before the HUNG decision, before anything is freed or leaked. 0.0.627 (G2): with the switch ON only the
    // session that holds the plane restores it (another client's close never takes WindowServer's plane away).
    if (!multi || __atomic_load_n(&gScanOwner, __ATOMIC_ACQUIRE) == s->id) { uint64_t tr[2]; scan_teardown(s, how, tr); if (multi && !s->dpPause.attached) __atomic_store_n(&gScanOwner, 0u, __ATOMIC_RELEASE); }
    if (!s->dpPause.attached) n48dcn::modeHoldSessionClosed(s->id);   // A row-120 hold owned by this session ends (or, HANDOFF, passes on) - AFTER the plane is back; atomic words only
    IOLockUnlock(gCliLock);
    if (wsDoZero) ws_zero_scanout_unlocked(wsCloseAllocs);
    // pinLeak can survive RELEASE, or its BO record may already be gone after BoFree.
    for (uint32_t h = 1; h < N48N_MAX_BOS; ++h)
        if (s->boUsed[h] && s->bo[h].pinLeak) s->scanRetention.note_unverified();
    const bool scanLeak = s->scanRetention.retain_context(hung_now());
    bool leak = scanLeak;
    bool ownUnproven = false;                          // (C2d) the reason, for the reclaim decision below
    if (!leak && !own_wait(s)) { leak = true; ownUnproven = true; }   // a timeout here latched the hang (switch ON: or left this slot's work unproven)
    // (C5 / K2) a session with its own queue: the queue leaves the MES before anything is freed; an unconfirmed removal leaks.
    const bool uqHad = n48uqs::had_queue(uq_state(s));
    if (uqHad && !uq_close(s, !leak)) leak = true;
    // 0.1.176: extended slots (slot >= 8) have no dedicated CONTEXTn register, so sess_park() is a no-op for them. Flush MES VMIDs 1..7
    // outside gCliLock once REMOVE_QUEUE has retired the queue, before sess_free_parked unwires host imports or returns rootPa to gPtFree.
    if (n48uqs::close_needs_mes_tlb_flush(uqHad, leak)) {
        amdgpu_hdp_flush(dev);
        if (!memory_may_free_after_flush(uq_flush_mes_vmids())) leak = true;
    }
    const bool ownIdle = !leak;
    uint32_t nBos = 0, nHost = 0, nSys = 0; uint64_t vramB = 0, gttB = 0, hostB = 0;
    for (uint32_t h = 1; h < N48N_MAX_BOS; h++) {
        if (!s->boUsed[h]) continue;
        nBos++;
        if (s->bo[h].kind == kBoGtt) { gttB += s->bo[h].size; nSys++; }
        else if (s->bo[h].kind == kBoHost) { hostB += s->bo[h].size; nHost++; nSys++; }
        else vramB += s->bo[h].size;
    }
    const uint64_t seqs = s->emitted;
    const uint32_t ptPages = s->ptPages;
    QuarEnt *closeDefer = (!leak && nSys != 0u) ? static_cast<QuarEnt *>(IOMalloc((vm_size_t)nSys * sizeof(QuarEnt))) : nullptr;
    uint32_t closeDeferN = 0u;
    IOLockLock(gCliLock);
    bool parked = false;
    if (!leak) {
        // No client owns this tree from here: park the context on the kernel's zeroed page, then free everything.
        if (sess_park(s) != kOk) leak = true; else parked = true;
    }
    if (!leak) {
        sess_free_parked(s, dev, closeDefer, closeDefer != nullptr ? nSys : 0u, &closeDeferN);   // The same steps the reclaim of a DEAD slot runs later
        N1C_LOG("client closed (%s): slot %u VMID %u: %u BOs (%llu MiB VRAM, %llu MiB GTT), %u PT pages, %llu seqs, freed", how, s->slot, s->vmid, nBos,
                (unsigned long long)(vramB >> 20), (unsigned long long)(gttB >> 20), ptPages, (unsigned long long)seqs);
        if (nHost != 0u) N1C_LOG("client closed (%s): %u host imports (%llu KiB) unmapped, then completed and released", how, nHost, (unsigned long long)(hostB >> 10));
    } else {
        // HUNG (or this slot's own work not proven retired): nothing the GPU might still read is freed; the context stays as it is, and the slot is DEAD.
        N1C_LOG("client closed (%s): slot %u VMID %u: %u BOs (%llu MiB VRAM, %llu MiB GTT), %u PT pages, %llu seqs, LEAKED (GPU work or scanout restore unverified)", how, s->slot, s->vmid, nBos,
                (unsigned long long)(vramB >> 20), (unsigned long long)(gttB >> 20), ptPages, (unsigned long long)seqs);
        if (nHost != 0u) N1C_LOG("client closed (%s): %u host imports (%llu KiB) LEAKED (HUNG): pages stay wired, never completed or released", how, nHost, (unsigned long long)(hostB >> 10));
        // (C2d) may this DEAD slot come back? Only when the one reason is its own work not yet retired (dead_reclaim_locked looks again at every open).
        bool anyPinned = false;
        for (uint32_t h = 1; h < N48N_MAX_BOS; h++) if (s->boUsed[h] && (s->bo[h].pinMask || s->bo[h].pinLeak)) anyPinned = true;
        s->deadReclaim = multi && n48uqs::reclaim_allowed(uq_state(s)) &&   // The reclaim watches the kernel ring; never a slot whose session had a queue
                         n48reclaim::reclaimable_at_close(ownUnproven, scanLeak, hung_now(), s->ws, s->dpPause.attached != 0u, anyPinned);
        s->deadEpoch = gSeqEpoch;
        N1C_LOG("client closed (%s): slot %u is DEAD: %s", how, s->slot, s->deadReclaim ? "its own work had not retired yet; it is reclaimed once the ring has passed it" : "not reclaimable this boot");
    }
    __atomic_store_n(&s->hello, false, __ATOMIC_RELEASE);
    __atomic_store_n(&s->open, false, __ATOMIC_RELEASE);          // the Session itself is static (slot 0) or never freed (slots 1..3)
    gSlotState[s->slot] = slot_after_close(parked, ownIdle);       // (G2) a VMID that may still be in use is never handed out again
    // This session's place in the queue budget goes back, unless the MES may still hold its queue.
    if (s->uqBudget) {
        if (n48uqs::budget_returns(uq_state(s), gUqBlk[s->slot].stuck)) uq_budget_give();
        else N1C_LOG("queue budget: slot %u session %u: its place is NOT given back (the MES did not confirm that its queue is gone); %u of %u taken", s->slot, s->id,
                     __atomic_load_n(&gUqBudgetUsed, __ATOMIC_ACQUIRE), n48uqs::queue_budget(mes_userq_wide()));
        s->uqBudget = false;
    }
    // An extended slot whose queue memory is held by an unconfirmed MES request can never carry a session again this boot: DEAD, so
    // that the pick moves on to the next extended slot instead of handing this one out for an open that must fail.
    if (!slot_static(s->slot) && gUqBlk[s->slot].stuck && gSlotState[s->slot] == kSlotFree) {
        gSlotState[s->slot] = kSlotDead;
        N1C_LOG("extended slot %u: its queue memory is held by an unconfirmed MES request: the slot is DEAD for this boot (its session's memory was freed)", s->slot);
    }
    const bool wsClosingThis = s->ws;
    n48native::g4::WsMidHiTelemetry wsCloseMidSnap{};
    if (wsClosingThis) ws_mid_hi_snapshot_pools_locked(&wsCloseMidSnap);
    if (s->ws) __atomic_store_n(&gSessWs, 0u, __ATOMIC_SEQ_CST);   // (G1) no WindowServer session any more
    if (s->ws) __atomic_store_n(&gWsId, 0u, __ATOMIC_SEQ_CST);     // G5
    if (!multi) OSCompareAndSwap(1, 0, &gOpenFlag);
    else __atomic_sub_fetch(&gOpenFlag, 1u, __ATOMIC_SEQ_CST);
    IOLockUnlock(gCliLock);
    if (wsClosingThis) {
        ws_mid_hi_publish_unlocked(wsCloseMidSnap, true);
    }
    IOLockUnlock(sl);   // R1: through the local, never the record: a racing n1c_open may already be re-initialising it (it never writes the lock field)
    if (closeDefer != nullptr) {
        for (uint32_t qi = 0u; qi < closeDeferN; qi++) quar_ingest_unlocked(closeDefer[qi]);
        IOFree(closeDefer, (vm_size_t)nSys * sizeof(QuarEnt));
    }
    if (dpProviderToRelease) {
        N1C_LOG("DP120 untouched IDLE negotiation detached at %s: slot %u id %u; legacy teardown used",how,ref.slot,ref.id);
        dpProviderToRelease->release();
    }
}

// ---- BOs ------------------------------------------------------------------------------------------------------------------------
// The memory of a host-import BO. Called ONLY where the PTEs are already gone and the TLB flushed (kRelNormal: after pt_unmap + flush_vmid; kRelClosing: after program_root(park)),
// and NEVER in kRelLeak (bo_release's leak branch does not reach it: host_may_release). complete() before release(); the page list goes last.
// roadmap-4k160 808: a GTT BO's memory goes back: its descriptor and, for a scattered one, its page list.
static void gtt_release(Bo &b) {
    sysmem_free(b.sm);
    if (b.hpages != nullptr) { IOFree(b.hpages, (vm_size_t)b.hpageCount * sizeof(uint64_t)); b.hpages = nullptr; b.hpageCount = 0; }
}
static uint64_t gGttScattered, gGttScatteredBytes;   // 808: GTT BOs that needed the scattered fallback (under gCliLock)
static uint64_t gSpillCount, gSpillBytes, gSysBudgetRefusals;   // 823 (C4c-1): VRAM requests built in system memory; bounded log of the global-cap refusal (under gCliLock)
static void host_release(Bo &b) {
    if (b.hmd != nullptr) { b.hmd->complete(); b.hmd->release(); b.hmd = nullptr; }
    if (b.hpages != nullptr) { IOFree(b.hpages, (vm_size_t)b.hpageCount * sizeof(uint64_t)); b.hpages = nullptr; }
}
// ---- 889: the quarantine (n48_quar_pure.h). Everything here runs under gCliLock. -----------------------------------------------
// A GTT buffer or a host import an APPLICATION session gave back stays wired for n48quar::kHoldNs and is released by a later call
// (the next give-back, or the session statistics the black box polls). Its GPU mappings are already gone when it comes here.
static QuarEnt gQuar[n48quar::kMaxEntWide];
static uint32_t gQuarHead, gQuarN, gQuarLateLogs;
static uint64_t gQuarBytes, gQuarTotal, gQuarTotalBytes, gQuarChecked, gQuarLate, gQuarEarly, gQuarLastLogNs;
// Wide quarantine (n48_quar_pure.h). Set once from NVRAM navi48-quarnarrow before any session opens (n1c_set_quar_narrow).
static volatile UInt32 gQuarNarrow = 0;
void n1c_set_quar_narrow(bool narrow) { gQuarNarrow = narrow ? 1u : 0u; }
static inline bool quar_wide() { return gQuarNarrow == 0u; }
static inline uint32_t quar_cap() { return n48quar::kMaxEntWide; }   // the ring's storage; the narrow switch only lowers the room() limit, so a late switch never re-indexes it
// 0.1.174: the canary sweep (each held GTT buffer up to 16 / 32 MiB written, then read back by the CPU) is opt-in: boot-arg navi48-quarcanary=1, latched once.
// Default: the hold alone (the wired deferral that keeps a late GPU write in memory that is still ours stays exactly as it was); no CPU sweep.
static uint32_t gQuarCanaryLatch;   // 0 = unread, 1 = off, 2 = on
static bool quar_canary_on() {
    uint32_t l = __atomic_load_n(&gQuarCanaryLatch, __ATOMIC_ACQUIRE);
    if (l == 0u) {
        uint32_t v = 0;
        const bool present = PE_parse_boot_argn("navi48-quarcanary", &v, sizeof(v));
        l = n48quar::canary_opted_in(present, v) ? 2u : 1u;   // idempotent: every racing first reader computes the same value
        __atomic_store_n(&gQuarCanaryLatch, l, __ATOMIC_RELEASE);
    }
    return l == 2u;
}
// What the quarantine could not vouch for (under gCliLock): released at once (narrow WindowServer), early by the cap, host imports (no canary
// possible: the application owns the pages), GTT buffers held without a canary (shared or above the canary size), and WindowServer's held ones.
static uint64_t gQuarBypassN, gQuarBypassBytes, gQuarEarlyBytes, gQuarHostN, gQuarHostBytes, gQuarNoCanaryN, gQuarNoCanaryBytes, gQuarWsN, gQuarWsBytes;
static void quar_release_unlocked(const QuarEnt &e, bool &checked, uint64_t &bad, uint64_t &first, uint64_t &fw) {
    checked = false; bad = 0; first = 0; fw = 0;
    if (e.canary != 0u && e.smCpu != nullptr) {
        bad = n48quar::canary_changed(e.smCpu, e.size, &first); checked = true;
        if (bad != 0u) {
            const volatile uint64_t *w = static_cast<const volatile uint64_t *>(e.smCpu);
            fw = (first / 8u) < (e.size / 8u) ? w[first / 8u] : 0ull;
        }
    }
    if (e.gtt != 0u) { amdgpu::SysMem m; m.md = e.smMd; m.cpu = e.smCpu; m.bus = e.smBus; m.size = e.smSize; sysmem_free(m); }
    else if (e.hmd != nullptr) { e.hmd->complete(); e.hmd->release(); }
    if (e.hpages != nullptr) IOFree(e.hpages, (vm_size_t)e.hpageCount * sizeof(uint64_t));
}
static void quar_pop_free(uint64_t now, bool early) {
    QuarEnt e = gQuar[gQuarHead]; memset(&gQuar[gQuarHead], 0, sizeof(gQuar[gQuarHead]));
    gQuarHead = n48quar::ring_at(gQuarHead, 1u, quar_cap()); gQuarN--;
    gQuarBytes = gQuarBytes >= e.size ? gQuarBytes - e.size : 0ull;
    if (early) { gQuarEarly++; gQuarEarlyBytes += e.size; }
    IOLockUnlock(gCliLock);
    bool checked = false; uint64_t bad = 0, first = 0, fw = 0;
    quar_release_unlocked(e, checked, bad, first, fw);
    IOLockLock(gCliLock);
    if (checked) {
        gQuarChecked++;
        if (bad != 0u) {
            gQuarLate++;
            if (gQuarLateLogs < n48quar::kLateLogMax) {
                gQuarLateLogs++;
                N1C_LOG("QUARANTINE: LATE WRITE into a GTT buffer that slot %u (session %u%s) had given back: %llu KiB, %llu word(s) changed, the first at offset %#llx (now %#llx, bus %#llx), seen %llu ms after the release (late write %llu)",
                        e.slot, e.sid, e.ws ? ", WindowServer" : "", (unsigned long long)(e.size >> 10), (unsigned long long)bad, (unsigned long long)first, (unsigned long long)fw, (unsigned long long)(e.smBus + first),
                        (unsigned long long)((now >= e.t ? now - e.t : 0ull) / 1000000ull), (unsigned long long)gQuarLate);
            }
        }
    }
}
static void quar_drain() {
    uint64_t now = now_ns(); bool any = false; const bool wide = quar_wide();
    while (gQuarN != 0u && n48quar::due(now, gQuar[gQuarHead].t, n48quar::hold_ns(wide))) {
        quar_pop_free(now, false); any = true; now = now_ns();
    }
    if (any && n48quar::due(now, gQuarLastLogNs, n48quar::kSummaryNs)) {
        gQuarLastLogNs = now;
        N1C_LOG("quarantine (%s): %llu buffer(s) (%llu MiB) held %llu s before their release so far (WindowServer %llu / %llu MiB); %llu checked with a canary, %llu LATE WRITE(S); holding %u (%llu KiB) now",
                wide ? "wide" : "narrow", (unsigned long long)gQuarTotal, (unsigned long long)(gQuarTotalBytes >> 20), (unsigned long long)(n48quar::hold_ns(wide) / 1000000000ull),
                (unsigned long long)gQuarWsN, (unsigned long long)(gQuarWsBytes >> 20), (unsigned long long)gQuarChecked,
                (unsigned long long)gQuarLate, gQuarN, (unsigned long long)(gQuarBytes >> 10));
        N1C_LOG("quarantine NOT vouched for: released early (cap) %llu (%llu MiB), host imports %llu (%llu MiB), GTT without canary %llu (%llu MiB), released at once %llu (%llu MiB)",
                (unsigned long long)gQuarEarly, (unsigned long long)(gQuarEarlyBytes >> 20),
                (unsigned long long)gQuarHostN, (unsigned long long)(gQuarHostBytes >> 20), (unsigned long long)gQuarNoCanaryN, (unsigned long long)(gQuarNoCanaryBytes >> 20),
                (unsigned long long)gQuarBypassN, (unsigned long long)(gQuarBypassBytes >> 20));
    }
}
static void quar_detach(Session *s, Bo &b, QuarEnt &e) {
    const bool wide = quar_wide();
    e = QuarEnt{}; e.size = b.size; e.slot = s->slot; e.sid = s->id; e.ws = s->ws ? 1u : 0u;
    e.hpages = b.hpages; e.hpageCount = b.hpageCount; b.hpages = nullptr; b.hpageCount = 0;
    if (b.kind == kBoGtt) {
        e.gtt = 1u; e.smMd = b.sm.md; e.smCpu = b.sm.cpu; e.smBus = b.sm.bus; e.smSize = b.sm.size; b.sm = amdgpu::SysMem{};
        const uint64_t n = e.size <= e.smSize ? e.size : e.smSize;
        if (quar_canary_on() && n48quar::canary_wanted(true, e.smCpu != nullptr, e.smMd != nullptr ? (uint32_t)e.smMd->getRetainCount() : 0u, n, n48quar::canary_max(wide))) {
            e.size = n; e.canary = 1u;
        }
    } else {
        e.hmd = b.hmd; b.hmd = nullptr;
    }
}
static void quar_enqueue_locked(QuarEnt &e) {
    quar_drain();
    const bool wide = quar_wide();
    if (e.gtt != 0u) {
        if (e.canary == 0u) { gQuarNoCanaryN++; gQuarNoCanaryBytes += e.size; }
    } else {
        gQuarHostN++; gQuarHostBytes += e.size;
    }
    uint64_t now = now_ns();
    while (!n48quar::room(gQuarN, gQuarBytes, e.size, n48quar::max_ent(wide), n48quar::max_bytes(wide))) {
        quar_pop_free(now, true); now = now_ns();
    }
    e.t = now;
    if (e.ws) { gQuarWsN++; gQuarWsBytes += e.size; }
    gQuar[n48quar::ring_tail(gQuarHead, gQuarN, quar_cap())] = e;
    gQuarN++; gQuarBytes += e.size; gQuarTotal++; gQuarTotalBytes += e.size;
}
static void quar_ingest_unlocked(QuarEnt &e) {
    if (e.canary != 0u && e.smCpu != nullptr) n48quar::canary_fill(e.smCpu, e.size);
    IOLockLock(gCliLock);
    quar_enqueue_locked(e);
    IOLockUnlock(gCliLock);
}
static void quar_push(Session *s, Bo &b) {
    QuarEnt e {};
    quar_detach(s, b, e);
    if (e.canary != 0u && e.smCpu != nullptr) {
        IOLockUnlock(gCliLock); n48quar::canary_fill(e.smCpu, e.size); IOLockLock(gCliLock);
    }
    quar_enqueue_locked(e);
}
// The ONE place a BO's system memory goes back after its GPU mappings are gone.
static void sys_give_back(Session *s, Bo &b, QuarEnt *deferOut = nullptr, bool *hasDefer = nullptr) {
    if (n48quar::wanted(apps_on(), s->ws, quar_wide())) {
        if (deferOut != nullptr && hasDefer != nullptr) { quar_detach(s, b, *deferOut); *hasDefer = true; }
        else quar_push(s, b);
    }
    else { gQuarBypassN++; gQuarBypassBytes += b.size; if (b.kind == kBoGtt) gtt_release(b); else host_release(b); }
}
// The VRAM a BO held goes back to its pool: take it off the budget too. Caller holds gCliLock.
static inline void budget_release(Bo &b) {
    if (b.budgeted != 0u) { gVramOthers = gVramOthers >= b.size ? gVramOthers - b.size : 0ull; b.budgeted = 0u; }
    if (b.visCounted != 0u) { gVisOthers = gVisOthers >= b.size ? gVisOthers - b.size : 0ull; b.visCounted = 0u; }
}
// (R4) the GTT pages / host import of a BO were really freed (released, never leaked): off the global total. Caller holds gCliLock.
static inline void sys_release(Bo &b) { if (b.sysCounted != 0u) { gSysHeld = gSysHeld >= b.size ? gSysHeld - b.size : 0ull; b.sysCounted = 0u; } }
// Drop every mapping, fence slot and the memory of handle h of session s. leak = HUNG: forget the handle and the software state, touch nothing else.
// Caller holds the session's lock AND gCliLock (the pools, the budget and the fence window are shared).
// ---- roadmap-4k160 0.0.963: SHARED VRAM SHADOWS of big IOSurfaces (selectors 48 / 49; design IOSURFACE_VRAM_TASARIM.md) ---------------------------------------------
// One record per IOSurface (key: id, width, height, bytesPerRow, pixel format, allocation size): a VRAM range that every session holding a BO bound to it
// (n1c_shadow_bind) maps at its own GPU address. refs = how many BOs (in any session) are bound; the range goes back to its pool with the last one
// (shadow_put, from bo_release). The record also carries the IOSurface seed at which the shadow was last known equal to the surface's pages (seed / seedValid:
// the Metal bundle sets it after an upload or a write-back completed, reads it before trusting the shadow). Everything under gCliLock.
// 0.1.164: token = the 64 random bits a bind must present to attach (amd/native_shadow_pure.h). Never logged.
struct ShadowRec { uint32_t rid, refs, sid, w, h, bpr, pf, seed; uint8_t kind, seedValid; uint64_t alloc, size, created, token; VRAMAllocation a; };
constexpr uint32_t kShadowMax = 256u;
constexpr uint64_t kShadowMinBytes = 4ull << 20;      // smaller surfaces are not worth a shadow; 0.1.131: 4 MiB (was 16), for the 1080p display surfaces of WindowServer (Metal 272; the bundle still asks only from 16 MiB for everything else)
constexpr uint64_t kShadowCapBytes = 4096ull << 20;   // all shadows together (outside every session budget). 0.0.987: 1 -> 4 GiB (Premiere Pro keeps 9 - 36 RGBA16F surfaces of 75 MB; with 1 GiB the later ones were refused and drawn over PCIe)
static ShadowRec gShadow[kShadowMax];
static uint32_t gShadowNextRid = 1u;
static uint64_t gShadowBytes, gShadowCreated, gShadowAttached, gShadowFreed, gShadowRefused, gShadowLegacy;
static bool gShadowWsSeen;   // WindowServer's bundle has announced it uses shadows (selector 49 op 2): only then may an ordinary application create one
static ShadowRec *shadow_by_rid(uint32_t rid) {
    if (rid == 0u) return nullptr;
    for (uint32_t i = 0; i < kShadowMax; i++) if (gShadow[i].rid == rid) return &gShadow[i];
    return nullptr;
}
static void shadow_put(uint32_t rid) {
    ShadowRec *r = shadow_by_rid(rid);
    if (r == nullptr) return;
    if (r->refs > 0u) r->refs--;
    if (r->refs != 0u) return;
    if (r->kind == kBoHi) gCtx->gmc.vram_alloc_hi.free(r->a); else gCtx->gmc.vram_alloc.free(r->a);
    gShadowBytes = gShadowBytes >= r->size ? gShadowBytes - r->size : 0ull;
    gShadowFreed++;
    if (n48native::g4::wsvram_log(gShadowFreed - 1ull))
        N1C_LOG("shadow %u freed (IOSurface %u %ux%u, %llu KiB): %llu shadow(s) freed so far, %llu KiB still held", r->rid, r->sid, r->w, r->h, (unsigned long long)(r->size >> 10),
                (unsigned long long)gShadowFreed, (unsigned long long)(gShadowBytes >> 10));
    memset(r, 0, sizeof(*r));
}
static void bo_release(Session *s, uint32_t h, RelMode mode, QuarEnt *deferOut, bool *hasDefer) {
    Bo &b = s->bo[h];
    const bool dpRetain=n48retain::bo_frozen(s->dpPause.attached, b.pinMask!=0u, b.pinLeak!=0u);   // Was attached && (retained || pinMask)
    if (dpRetain) {
        dp_pause_retain(s,N48DP_F_RELEASE);
        // Keep software mappings/handles too: dropping them could allow a later
        // allocation/import to overwrite still-live PTEs or reuse a fence slot.
        // The BO can be shared with HDMI: do not run any display's unpin.
        return;
    } else if (b.pinMask != 0u && scan_unpin(h, b, mode)) b.pinLeak = 1u;   // The console before the memory, in every mode
    if (!dpRetain && b.pinMask1 != 0u && scan_unpin1(h, b, mode)) b.pinLeak = 1u; // And the monitor A's (instance 1) A before ITS slots' memory
    if (!dpRetain && b.pinMask2 != 0u && scan_unpin2(h, b, mode)) b.pinLeak = 1u; // And instance 2's A before ITS slots' memory
    if (b.pinLeak != 0u) { s->scanRetention.note_unverified(); mode = kRelLeak; }             // a restore that did not verify: keep the memory and the PTEs, like HUNG
    const FenceWindow &win = gWin[s->slot];
    QuarEnt localDefer {};
    bool localHasDefer = false;
    QuarEnt *effDefer = deferOut != nullptr ? deferOut : &localDefer;
    bool *effHas = hasDefer != nullptr ? hasDefer : &localHasDefer;
    if (mode == kRelClosing) {
        // The whole tree is being discarded (the context is parked / MES VMIDs flushed, the arena is freed by the caller) and the fence-window PTEs are cleared
        // by the caller in one pass: only the memory goes.
        // 0.0.640 (G4), R6 on the CLOSE path: read the descriptor's references BEFORE this record drops its own. A visible-VRAM BO that a process still has CPU-mapped (a reference
        // beyond the record's) must not go back to the shared pool: the mapping could read and write whoever is handed that range next. 0.0.641: keyed on apps_on() (BOTH latches); without
        // navi48-apps: as 0.0.632 (always freed). By now the client's close has already removed the mappings it could (n1c_unmap_for_close): what is still counted here is the fallback.
        const bool vramReturnOk = n48native::g4::close_vram_return_ok(apps_on(), b.kind == kBoVis, b.vmd != nullptr, b.vmd != nullptr ? (uint32_t)b.vmd->getRetainCount() : 0u);
        if (b.vmd != nullptr) { b.vmd->release(); b.vmd = nullptr; }   // the descriptor is released once, before the range it names is freed
        if (b.shadowRid != 0u) shadow_put(b.shadowRid);   // The shared shadow loses one holder (its memory goes with the last)
        else if (b.kind == kBoGtt) { sys_give_back(s, b, effDefer, effHas); sys_release(b); }   // 889 / 0.1.176: detached without dropping gCliLock mid-record
        else if (b.kind == kBoHi) { gCtx->gmc.vram_alloc_hi.free(b.a); budget_release(b); }
        else if (b.kind == kBoVis && !vramReturnOk) {
            // LEAKED until reboot, and still COUNTED: gVramOthers keeps these bytes (they are never taken off the budget), so the 25 % cap reflects what the pool really lost.
            gMappedLeakBytes += b.size; gMappedLeakBos++;
            N1C_LOG("close: slot %u BO %u (visible VRAM, %llu KiB at mc %#llx) is still CPU-mapped: its range is LEAKED until reboot (%u BO(s), %llu KiB leaked so far), not returned to the pool", s->slot, h,
                    (unsigned long long)(b.size >> 10), (unsigned long long)b.mc, gMappedLeakBos, (unsigned long long)(gMappedLeakBytes >> 10));
        }
        else if (b.kind == kBoVis) { gCtx->gmc.vram_alloc.free(b.a); budget_release(b); }
        else if (b.kind == kBoHost && host_may_release(kHostRelClosing)) { sys_give_back(s, b, effDefer, effHas); sys_release(b); }   // The context is parked / MES VMIDs flushed
    } else if (mode == kRelNormal) {
        bool touched = false;
        PtMem mem{ s };
        for (uint32_t i = 0; i < s->mapsHi; i++) {
            const VaEnt &e = s->maps[i];
            if (va_ent_used(e) && e.handle == h) { pt_unmap(s->rootPa, e.start, e.size / kPage, mem); touched = true; }
        }
        bool slotCleared = false;
        for (uint32_t i = 0; i < N48N_FENCE_SLOTS; i++) {
            if (s->fslot[i].used && s->fslot[i].handle == h) {
                const uint64_t zero = 0;
                bar0_memcpy_to_vram(*gCtx->dev, gCtx->gmc.gart_pt_vram_offset + (win.gartOff / kPage + i) * 8ull, &zero, sizeof(zero));
                s->fslot[i] = FenceSlot{ 0, 0, 0 };
                slotCleared = true;
            }
        }
        bool memOk = true;   // review item D: false once a TLB flush did not acknowledge (HUNG): the memory of this BO is then leaked, like the HUNG leak
        if (touched || slotCleared) {
            // 0.1.176: drop gCliLock across the HDP + GFXHUB TLB flush (caller still holds s->lock, and boUsed[h] / maps / backing pages stay
            // reserved until the flush completes), so WindowServer is never blocked on gCliLock behind an application TLB invalidation.
            IOLockUnlock(gCliLock);
            amdgpu_hdp_flush(*gCtx->dev);
            if (touched) memOk = memory_may_free_after_flush(sess_flush(s)) && memOk;
            if (slotCleared) memOk = memory_may_free_after_flush(flush_vmid(0)) && memOk;
            IOLockLock(gCliLock);
        }
        if (b.vmd != nullptr) { b.vmd->release(); b.vmd = nullptr; }   // the descriptor is released once, before the range it names is freed
        if (b.shadowRid != 0u) { if (memOk) shadow_put(b.shadowRid); }   // A flush that did not acknowledge leaks the holder's reference (the shadow stays)
        else if (b.kind == kBoGtt) { if (memOk) { sys_give_back(s, b, effDefer, effHas); sys_release(b); } }   // review item D: a flush that did not acknowledge leaks the GTT pages (they stay counted, R4)
        else if (b.kind == kBoHi) { gCtx->gmc.vram_alloc_hi.free(b.a); budget_release(b); }
        else if (b.kind == kBoVis) { gCtx->gmc.vram_alloc.free(b.a); budget_release(b); }
        else if (b.kind == kBoHost && host_may_release(kHostRelNormal) && memOk) { sys_give_back(s, b, effDefer, effHas); sys_release(b); }   // AFTER pt_unmap and flush_vmid above (unmap before complete)
    } else {
        // Leak: the memory, the PTEs and any fence-slot PTE stay; only the software records go.
        for (uint32_t i = 0; i < N48N_FENCE_SLOTS; i++) if (s->fslot[i].used && s->fslot[i].handle == h) s->fslot[i].used = 0;
    }
    va_remove_handle(s->maps, s->mapsHi, h);
    if (b.kind == kBoGtt) s->gttUsed -= b.size;
    else if (b.kind == kBoHost) s->importedBytes = import_after_free(s->importedBytes, b.size);   // a leaked host BO: its pages stay wired, only the software record goes
    else s->vramBytes -= b.size;
    s->nBos--;
    s->boUsed[h] = 0;
    while (s->bosHi > 0u && !s->boUsed[s->bosHi - 1u]) s->bosHi--;
    memset(&b, 0, sizeof(b));
    if (localHasDefer) {
        if (localDefer.canary != 0u && localDefer.smCpu != nullptr) {
            IOLockUnlock(gCliLock); n48quar::canary_fill(localDefer.smCpu, localDefer.size); IOLockLock(gCliLock);
        }
        quar_enqueue_locked(localDefer);
    }
}

// (ABI 1.8) read-only views for the Metal nub gate (that source file is the only user). 0.0.627: Hello done on ANY open session (one with the switch OFF).
bool n1c_hello_done() {
    for (uint32_t i = 0; i < kMaxSessions; i++) { Session *g = slot_ptr(i); if (g != nullptr && __atomic_load_n(&g->open, __ATOMIC_ACQUIRE) && __atomic_load_n(&g->hello, __ATOMIC_ACQUIRE)) return true; }
    return false;
}
bool n1c_hung() { return hung_now(); }

IOReturn n1c_hello(const N1cRef &ref, uint64_t clientAbi, uint64_t flags, uint64_t out[4]) {
    Session *s = sess_lock(ref, false);
    if (s == nullptr) return kIOReturnNotReady;
    IOReturn rc = kIOReturnSuccess;
    if ((flags & ~(uint64_t)N48N_HELLO_F_MINOR) != 0ull) rc = kIOReturnBadArgument;
    else if (clientAbi != N48N_ABI_VERSION) { N1C_LOG("hello: client ABI %llu, kernel ABI %u: refused", (unsigned long long)clientAbi, N48N_ABI_VERSION); rc = kIOReturnUnsupported; }
    else {
        __atomic_store_n(&s->hello, true, __ATOMIC_RELEASE);
        // ABI 1.1: the minor is reported only when the client asks for it; without the flag out[0] is exactly the major, as in 1.0.
        out[0] = ((flags & N48N_HELLO_F_MINOR) != 0ull) ? (uint64_t)N48N_ABI_VERSION | ((uint64_t)N48N_ABI_MINOR << 16) : (uint64_t)N48N_ABI_VERSION;
        out[1] = kN1cKextBuild; out[2] = N48N_MAX_IBS; out[3] = s->vmid;   // The session's own VMID (8 with the switch OFF)
    }
    sess_unlock(s);
    return rc;
}

// 0.1.167: the Mac's RAM, which the two system-memory limits of applications follow (native_s1c_pure.h gtt_cap_app_ram,
// native_g2_pure.h sys_global_cap_ram). Read once from the boot information (boot_args.PhysicalMemorySize through PE_state, the
// source AppleHardwareHook's RAM bound already uses; no kernel symbol outside the KPIs). 0 = not known, or boot-arg
// navi48-sysscale=0: the fixed limits of 0.1.166 (6 GiB one application, 10 GiB all).
static volatile UInt32 gSysRamLatch; static uint64_t gSysRam;
static uint64_t sys_ram() {
    if (__atomic_load_n(&gSysRamLatch, __ATOMIC_ACQUIRE) == 0u) {
        uint32_t v = 1;
        const bool off = PE_parse_boot_argn("navi48-sysscale", &v, sizeof(v)) && v == 0u;
        const boot_args *ba = reinterpret_cast<const boot_args *>(PE_state.bootArgs);
        uint64_t ram = ba != nullptr ? ba->PhysicalMemorySize : 0ull;
        if (ram < (1ull << 30) || ram > (4096ull << 30)) ram = 0ull;          // not a believable size: unknown
        gSysRam = off ? 0ull : ram;
        __atomic_store_n(&gSysRamLatch, 1u, __ATOMIC_RELEASE);
        N1C_LOG("system memory for the card: this Mac has %llu MiB of RAM (%s): one application may hold %llu MiB, all applications together %llu MiB",
                (unsigned long long)(ram >> 20), off ? "boot-arg navi48-sysscale=0: the fixed limits" : ram == 0ull ? "size not known: the fixed limits" : "the limits follow it",
                (unsigned long long)(gtt_cap_app_ram(gSysRam) >> 20), (unsigned long long)(n48native::g2::sys_global_cap_ram(gSysRam) >> 20));
    }
    return gSysRam;
}
static inline uint64_t gtt_cap_now(const Session *s) { return gtt_cap_ram(s->ws, sys_ram()); }
static inline uint64_t sys_cap_now() { return n48native::g2::sys_global_cap_ram(sys_ram()); }

// What ONE application may hold of the VRAM pools, in percent (n48native::g2::appvram_pct), latched from boot-arg navi48-appvram on
// first use (same pattern as wsvram_cap). Default 100: no cap below the pools themselves, as on Linux.
static volatile UInt32 gAppVramLatch; static uint32_t gAppVramPct = n48native::g2::kAppVramDefaultPct;
static uint32_t appvram_pct() {
    if (__atomic_load_n(&gAppVramLatch, __ATOMIC_ACQUIRE) == 0u) {
        uint32_t v = 0;
        const bool present = PE_parse_boot_argn("navi48-appvram", &v, sizeof(v));
        gAppVramPct = n48native::g2::appvram_pct(present, v);
        __atomic_store_n(&gAppVramLatch, 1u, __ATOMIC_RELEASE);
        N1C_LOG("boot-arg navi48-appvram %s: one application may hold %u %% of the VRAM pools, all applications together %u %%", !present ? "absent" :
            (v >= n48native::g2::kAppVramMinPct && v <= n48native::g2::kAppVramMaxPct) ? "read" : "out of range 25..100 (default used)", (unsigned)gAppVramPct,
            (unsigned)(gAppVramPct * 4u / 3u >= 100u ? 100u : gAppVramPct * 4u / 3u));
    }
    return gAppVramPct;
}
IOReturn n1c_query_info(const N1cRef &ref, n48n_info *o) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    Session *s = sess_peek(ref);
    if (s == nullptr) return kIOReturnNotReady;
    BringupContext &c = *gCtx;
    memset(o, 0, sizeof(*o));
    const IPVersion v = c.dev->ip.getVersion(IPBlock::GC);
    const uint64_t em = emitted_now();
    o->abi_version = N48N_ABI_VERSION; o->kext_build = kN1cKextBuild;
    o->flags = (hung_now() ? N48N_INFO_HUNG : 0u) | (native_s1b_state().positivePass ? N48N_INFO_S1B_POSITIVE : 0u) |
               (native_s1b_state().gate == kGateOn ? N48N_INFO_NATIVE_BOOT : 0u);
    o->vmid = s->vmid;
    o->gb_addr_config = RREG32(*c.dev, SOC15_REG_OFFSET_BIDX(*c.dev, IPBlock::GC, GFXRegBaseIdx::GB_ADDR_CONFIG, GFXRegs::GB_ADDR_CONFIG));
    o->gc_version = ((uint32_t)v.major << 16) | ((uint32_t)v.minor << 8) | v.rev;
    o->ring_size_dw = c.cp.ring_size_dwords; o->max_ibs = N48N_MAX_IBS;
    o->vram_vis_total = c.gmc.vram_alloc.size(); o->vram_vis_free = c.gmc.vram_alloc.bytes_free();
    o->vram_hi_total = c.gmc.vram_alloc_hi.is_inited() ? c.gmc.vram_alloc_hi.size() : 0;
    o->vram_hi_free = c.gmc.vram_alloc_hi.is_inited() ? c.gmc.vram_alloc_hi.bytes_free() : 0;
    o->gtt_cap = gtt_cap_now(s); o->gtt_used = s->gttUsed; o->gtt_max_bo = gtt_max_bo_ram(s->ws, sys_ram());   // 818: the session's own GTT cap
    o->pt_cap = kPtCap; o->pt_used = (uint64_t)s->nblk * kArenaBlockBytes;
    o->reserved[0] = (uint32_t)(gWc & 0xFFFFFFFFu); o->reserved[1] = (uint32_t)(gWc >> 32);   // the native write counter (a diagnostic; the contract leaves reserved[] unused)
    o->reserved[2] = N48N_ABI_MINOR;                                                          // ABI 1.1: the minor
    o->seq_emitted = em; o->seq_retired = retired_now(em);
    if (uq_queue_space(s)) { o->seq_emitted = uq_emitted(s); o->seq_retired = uq_retired(s); }   // (C5 / K2) a queue session's own seqnos (949: also while its queue is parked)
    {   // 0.0.640 (G4), ABI 1.10: the session's VRAM budget (reserved[3..7]); all zero for a WindowServer session and with the switch OFF. The two loads are a diagnostic, not under gCliLock.
        // 0.1.165: what is kept for WindowServer is not offered to an application (the available figure), and its cap is at most the card less the floor.
        // 0.1.167 (rule 4): nor the part kept for the sessions that hold little, unless this session is one of them.
        const uint64_t appKeep = (multi_on() && !s->ws) ? appkeep_bytes() : 0ull;
        const uint64_t poolFree = n48native::reserve::report_free_share(n48native::reserve::report_free(o->vram_vis_free + o->vram_hi_free, reserve_need_free()), s->vramBytes, appKeep);
        n48native::g4::BudgetReport br = n48native::g4::budget_report(multi_on(), s->ws, __atomic_load_n(&s->app, __ATOMIC_ACQUIRE), __atomic_load_n(&gVramOthers, __ATOMIC_RELAXED), s->vramBytes, vram_total(), poolFree, appvram_pct());
        br.cap = n48native::reserve::report_cap_share(n48native::reserve::report_cap(br.cap, vram_total(), wsreserve_floor()), appKeep);
        n48native::g4::budget_pack(br, o->reserved);
    }
    o->va_low_first = kVaFirst; o->va_low_last = 0x00007FFFFFFFFFFFull;
    o->va_high_first = 0xFFFF800000000000ull; o->va_high_last = 0xFFFFFFFFFFFFFFFFull;
    o->max_bos = N48N_MAX_BOS; o->fence_slots = N48N_FENCE_SLOTS;
    return kIOReturnSuccess;
}

IOReturn n1c_read_regs(const N1cRef &ref, uint64_t off, uint64_t count, uint64_t instance, uint32_t *out) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallReadRegs)) return kIOReturnNotPrivileged;   // (G4) an APP session never reads registers
    if (count < 1 || count > 16 || instance != 0xFFFFFFFFull) return kIOReturnBadArgument;
    if (!regs_allowed(off, count) || (off + count) * 4ull > gCtx->dev->rmmioSize) return kIOReturnBadArgument;   // allowlist 0x263e..0x2641 only
    for (uint64_t i = 0; i < count; i++) out[i] = RREG32(*gCtx->dev, (uint32_t)(off + i));
    return kIOReturnSuccess;
}

// 804 (A1/K2): WindowServer's VRAM ceiling, latched from boot-arg navi48-wsvram on first use (same pattern as appvis_cap).
static volatile UInt32 gWsVramLatch; static uint64_t gWsVramCap; static uint64_t gWsVramRefusals;   // refusals: under gCliLock
static uint64_t wsvram_cap() {
    if (__atomic_load_n(&gWsVramLatch, __ATOMIC_ACQUIRE) == 0u) {
        uint32_t v = 0;
        const bool present = PE_parse_boot_argn("navi48-wsvram", &v, sizeof(v));
        gWsVramCap = n48native::g4::wsvram_cap_bytes(present, v);
        __atomic_store_n(&gWsVramLatch, 1u, __ATOMIC_RELEASE);
        N1C_LOG("boot-arg navi48-wsvram %s: WindowServer may hold at most %llu MiB of VRAM (visible + hi)", !present ? "absent" :
            (v >= n48native::g4::kWsVramMinMiB && v <= n48native::g4::kWsVramMaxMiB) ? "read" : "out of range 2048..14336 (default used)", (unsigned long long)(gWsVramCap >> 20));
    }
    return gWsVramCap;
}
// roadmap-4k160 807 (B4, evidence first): every memory refusal of BoCreate / BoImportHost that used to return NoMemory or
// BadArg WITHOUT a line now names itself, bounded per kind (the first 8, then every 1024th: n48native::g4::wsvram_log).
// Behaviour is unchanged: same checks, same order, same return codes.
enum MemRefusal : uint32_t { kRefVramPools, kRefGttBo, kRefGttCap, kRefSysmem, kRefImportBo, kRefBoTable, kRefCount };
static uint64_t gMemRefusals[kRefCount];   // atomics: some callers hold gCliLock, the import pre-check holds nothing
static __attribute__((noinline)) void mem_refusal_log(MemRefusal k, const Session *s, uint64_t held, uint64_t cap, uint64_t asked) {
    const uint64_t n = __atomic_fetch_add(&gMemRefusals[k], 1ull, __ATOMIC_RELAXED);
    if (!n48native::g4::wsvram_log(n)) return;
    static const char *const kWhat[kRefCount] = { "both VRAM pools are full (visible + hi)", "a GTT BO larger than the per-BO limit",
        "the per-client GTT cap", "no physically contiguous system memory for a GTT BO", "an imported host range larger than the per-BO limit",
        "the session's BO table is full" };
    const unsigned sh = k == kRefBoTable ? 0u : 10u;   // the BO table counts handles, every other kind bytes (shown in KiB)
    N1C_LOG("memory refused: %s: slot %u (%s) held %llu %s, limit %llu %s, asked %llu KiB; refusal %llu of this kind",
            kWhat[k], s ? s->slot : 99u, s == nullptr ? "?" : s->ws ? "WindowServer" : __atomic_load_n(&s->app, __ATOMIC_RELAXED) ? "app" : "other",
            (unsigned long long)(held >> sh), sh ? "KiB" : "BOs", (unsigned long long)(cap >> sh), sh ? "KiB" : "BOs",
            (unsigned long long)(asked >> 10), (unsigned long long)n + 1ull);
}
IOReturn n1c_bo_create(const N1cRef &ref, const n48n_gem_create_in *in, uint64_t out[4]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    const Place p = place_decide(in->bo_size, in->alignment, in->domains, in->domain_flags);
    if (p.rc != kOk) return (IOReturn)p.rc;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;   // closed while we waited for the lock
    DeviceContext &dev = *gCtx->dev;
    IOReturn rc = (IOReturn)gpu_gate(s);
    const bool multi = multi_on();
    n48native::g4::WsMidHiTelemetry wsMidSnap{};
    bool wsMidPublish = false;
    IOLockLock(gCliLock);   // the VRAM pools and the budget are shared
    do {
        if (rc != kIOReturnSuccess) break;
        const uint32_t h = lowest_free(s->boUsed, 1, N48N_MAX_BOS - 1);
        if (h == 0) { mem_refusal_log(kRefBoTable, s, s->nBos, N48N_MAX_BOS - 1, p.size); rc = kIOReturnNoResources; break; }
        Bo b {};
        b.uc = p.uc; b.size = p.size;
        uint32_t placed = N48N_GEM_DOMAIN_GTT, bits = 0;
        // 823 (C4c-1): a VRAM placement that cannot be granted no longer ends the call for an application: `why` names the limit and
        // the request continues on the system-memory path below (n48native::c4c, Linux's allowed_domains |= GTT). WindowServer,
        // VRAM_CONTIGUOUS and DISCARDABLE requests are refused as before. A request that succeeds takes exactly the old path.
        uint32_t why = n48native::c4c::kWhyNone;
        const bool canSpill = n48native::c4c::can_spill(multi, s->ws, in->domain_flags);
        if (p.kind == kPlaceVis) do {
            // 804 (A1/K2): WindowServer's own ceiling (every budget below exempts it).
            if (!n48native::g4::wsvram_ok(s->ws, s->vramBytes, p.size, wsvram_cap())) {
                if (n48native::g4::wsvram_log(gWsVramRefusals++))
                    N1C_LOG("BoCreate refused (NoMemory): WindowServer slot %u is at its VRAM ceiling (%llu MiB held of %llu MiB, %llu KiB asked; refusal %llu; boot-arg navi48-wsvram)", s->slot,
                            (unsigned long long)(s->vramBytes >> 20), (unsigned long long)(wsvram_cap() >> 20), (unsigned long long)(p.size >> 10), (unsigned long long)gWsVramRefusals);
                why = n48native::c4c::kWhyWsCeiling; break;
            }
            // (G2) non-WindowServer sessions together stay within the global VRAM budget (switch ON; always true with it OFF).
            if (!n48native::g2::vram_budget_ok(multi, s->ws, gVramOthers, p.size, vram_total(), appvram_pct())) {
                if (!canSpill) N1C_LOG("BoCreate refused (NoMemory): slot %u is over the shared VRAM budget for non-WindowServer sessions (%llu MiB held of %llu MiB, %llu KiB asked)", s->slot,
                        (unsigned long long)(gVramOthers >> 20), (unsigned long long)(n48native::g2::others_vram_cap(vram_total(), appvram_pct()) >> 20), (unsigned long long)(p.size >> 10));
                why = n48native::c4c::kWhyGroup; break;
            }
            // 818 (C4b): and one non-WindowServer session alone stays within 3/8 of the pools, so it cannot take the whole group budget.
            if (!n48native::g2::session_budget_ok(multi, s->ws, s->vramBytes, p.size, vram_total(), appvram_pct())) {
                if (!canSpill) N1C_LOG("BoCreate refused (NoMemory): slot %u is over its own VRAM share (%llu MiB held of %llu MiB, %llu KiB asked)", s->slot,
                        (unsigned long long)(s->vramBytes >> 20), (unsigned long long)(n48native::g2::session_vram_cap(vram_total(), appvram_pct()) >> 20), (unsigned long long)(p.size >> 10));
                why = n48native::c4c::kWhyOwnShare; break;
            }
            // 0.1.165: and whatever the shares allow, the pools keep WindowServer's floor and headroom free (native_reserve_pure.h rule 1).
            if (!reserve_vram_ok(s, p.size)) { why = n48native::c4c::kWhyWsReserve; break; }
            // 0.1.167 (rule 4): and the last part of what applications may take stays for the sessions that hold little.
            if (!reserve_share_ok(s, p.size)) { why = n48native::c4c::kWhyAppKeep; break; }
            VRAMAllocation a {};
            // 0.0.641 (G4 review), apps ON: a non-WindowServer session's NO_CPU_ACCESS BO goes to the hi pool FIRST (the visible pool is WindowServer's), and a CPU-visible placement of such a
            // session must fit under the shared cap (appvis_cap(), default 64 MiB) or the request fails like any other out-of-memory. Everything else is as 0.0.640.
            const bool appsNow = apps_on();
            const bool wsMidBand = n48native::g4::ws_mid_hi_eligible(appsNow, s->ws, p.hiOk, p.size);
            const uint64_t wsMidT0 = wsMidBand ? now_ns() : 0ull;
            bool got = false;
            bool hiDone = n48native::g4::hi_first(appsNow, s->ws, p.hiOk, p.size) && gCtx->gmc.vram_alloc_hi.is_inited() && gCtx->gmc.vram_alloc_hi.alloc(p.size, p.align, &a);   // + WindowServer's large device-only BOs
            if (!hiDone) {
                if (!n48native::g4::appvis_ok(appsNow, s->ws, gVisOthers, p.size, appsNow ? appvis_cap() : 0ull)) {
                    if (!canSpill) N1C_LOG("BoCreate refused (NoMemory): slot %u is over the visible-VRAM cap for non-WindowServer sessions (%llu KiB held of %llu MiB, %llu KiB asked)", s->slot,
                            (unsigned long long)(gVisOthers >> 10), (unsigned long long)(appvis_cap() >> 20), (unsigned long long)(p.size >> 10));
                    why = n48native::c4c::kWhyAppVis; break;
                }
                if (!reserve_vis_ok(s, p.size, false)) { why = n48native::c4c::kWhyWsReserve; break; }   // 0.1.165 (rule 2): the visible pool keeps WindowServer's part
                got = gCtx->gmc.vram_alloc.alloc(p.size, p.align, &a);
                if (got) {
                    const uint64_t off = a.gpu_va - gCtx->gmc.vram_start;
                    if (off + a.size > dev.bar0Size) { gCtx->gmc.vram_alloc.free(a); got = false; }
                }
            }
            if (got) {
                b.kind = kBoVis; b.a = a; b.mc = a.gpu_va;
                bar0_memset_vram(dev, a.gpu_va - gCtx->gmc.vram_start, 0, a.size);
                amdgpu_hdp_flush(dev);
                placed = N48N_GEM_DOMAIN_VRAM; bits = N48N_PLACED_CPU_MAPPABLE | N48N_PLACED_ZEROED;
                if (n48native::g4::appvis_counts(appsNow, s->ws, true)) { b.visCounted = 1u; gVisOthers += p.size; }
            } else if (hiDone || (p.hiOk && gCtx->gmc.vram_alloc_hi.is_inited() && gCtx->gmc.vram_alloc_hi.alloc(p.size, p.align, &a))) {
                b.kind = kBoHi; b.a = a; b.mc = a.gpu_va;
                placed = N48N_GEM_DOMAIN_VRAM; bits = N48N_PLACED_HI_POOL;
            } else {
                if (wsMidBand) ws_mid_hi_note_locked(appsNow, s->ws, p.hiOk, p.size, false, false, wsMidT0, &wsMidSnap, &wsMidPublish);
                if (n48native::c4c::ws_spill_ok(multi, s->ws, n48native::c4c::kWhyPools, in->domain_flags)) {
                    static uint64_t gWsSpills; const uint64_t n_ = __atomic_fetch_add(&gWsSpills, 1ull, __ATOMIC_RELAXED);
                    if (n48native::g4::wsvram_log(n_)) N1C_LOG("BoCreate: WindowServer's CPU-visible request of %llu KiB goes to system memory: the visible VRAM pool is full (%llu KiB held; spill %llu)",
                            (unsigned long long)(p.size >> 10), (unsigned long long)(s->vramBytes >> 10), (unsigned long long)(n_ + 1ull));
                } else if (!canSpill) mem_refusal_log(kRefVramPools, s, s->vramBytes, vram_total(), p.size);
                why = n48native::c4c::kWhyPools; break; }
            if (wsMidBand) ws_mid_hi_note_locked(appsNow, s->ws, p.hiOk, p.size, b.kind == kBoHi, b.kind == kBoVis, wsMidT0, &wsMidSnap, &wsMidPublish);
            if (multi && !s->ws) { b.budgeted = 1u; gVramOthers += p.size; }
        } while (false);
        if (why != n48native::c4c::kWhyNone && !n48native::c4c::spill_ok(multi, s->ws, why, in->domain_flags)) { rc = kIOReturnNoMemory; break; }
        if (p.kind != kPlaceVis || why != n48native::c4c::kWhyNone) {   // a GTT request, or (823) a VRAM request that spills
            if (p.size > kGttMaxBo) { mem_refusal_log(kRefGttBo, s, s->gttUsed, kGttMaxBo, p.size); rc = kIOReturnNoMemory; break; }
            if (would_exceed(s->gttUsed, p.size, gtt_cap_now(s))) { mem_refusal_log(kRefGttCap, s, s->gttUsed, gtt_cap_now(s), p.size); rc = kIOReturnNoMemory; break; }
            if (!n48native::g2::sys_budget_ok_cap(multi, s->ws, gSysHeld, p.size, sys_cap_now())) {   // (R4) GTT + imports of all sessions <= 6 GiB (WindowServer: per-session caps only)
                if (n48native::g4::wsvram_log(gSysBudgetRefusals++))   // 823: bounded (a spilling application can ask many times)
                  N1C_LOG("BoCreate refused (NoMemory): slot %u: GTT + host imports of all sessions would pass the global %llu MiB (%llu MiB held, %llu KiB asked)", s->slot,
                        (unsigned long long)(sys_cap_now() >> 20), (unsigned long long)(gSysHeld >> 20), (unsigned long long)(p.size >> 10));
                rc = kIOReturnNoMemory; break;
            }
            SysMem sm {};
            // roadmap-4k160 808: the BO is built from scattered 4 KiB pages and mapped page by page, exactly like a host import
            // (pt_map_pages). 0.0.953: ALWAYS (kGttContigMax 0: see native_s1c_pure.h), and the memory is taken and zeroed WITHOUT
            // gCliLock: the budgets are booked first (so a second session cannot pass the caps meanwhile), the shared lock is given
            // up for the allocation, and a failure un-books. The session lock stays held throughout: the handle `h`, this session's
            // tables and its close are unaffected. Nothing between the two lock sections reads or writes shared state.
            s->gttUsed += p.size;
            if (multi) gSysHeld += p.size;
            IOLockUnlock(gCliLock);
            const uint64_t np = p.size / kPage;
            uint64_t *pl = nullptr;
            bool gotMem = false, contig = false;
            if (p.size <= kGttContigMax && sysmem_alloc(sm, p.size, p.align) == kIOReturnSuccess && sm.valid()) { gotMem = true; contig = true; }
            else {
                sysmem_free(sm);
                pl = (p.size % kPage) == 0ull && np <= kGttMaxBo / kPage ? static_cast<uint64_t *>(IOMalloc((vm_size_t)(np * sizeof(uint64_t)))) : nullptr;
                gotMem = pl != nullptr && sysmem_alloc_pages(sm, p.size, pl, np) == kIOReturnSuccess;
                if (!gotMem) { sysmem_free(sm); if (pl) { IOFree(pl, (vm_size_t)(np * sizeof(uint64_t))); pl = nullptr; } }
            }
            IOLockLock(gCliLock);
            if (!gotMem) {
                s->gttUsed -= p.size;
                if (multi) gSysHeld -= p.size;
                mem_refusal_log(kRefSysmem, s, s->gttUsed, gtt_cap_now(s), p.size); rc = kIOReturnNoMemory; break;
            }
            if (!contig) {
                b.hpages = pl; b.hpageCount = (uint32_t)np;
                gGttScattered++; gGttScatteredBytes += p.size;
                if (n48native::g4::wsvram_log(gGttScattered - 1ull))
                    N1C_LOG("GTT BO built from scattered pages (%llu KiB; 953: always, outside the shared lock): slot %u, %llu such BOs / %llu KiB so far", (unsigned long long)(p.size >> 10), s->slot,
                            (unsigned long long)gGttScattered, (unsigned long long)(gGttScatteredBytes >> 10));
            }
            b.kind = kBoGtt; b.sm = sm;
            if (multi) b.sysCounted = 1u;
            bits = N48N_PLACED_CPU_MAPPABLE | N48N_PLACED_ZEROED;
            if (why != n48native::c4c::kWhyNone) {   // 823 (C4c-1): the spill is counted and said (the first 8, then every 1024th)
                gSpillBytes += p.size;
                if (n48native::g4::wsvram_log(gSpillCount++))
                    N1C_LOG("BoCreate: slot %u: a VRAM request of %llu KiB could not be granted (%s) -> built in SYSTEM memory (spill %llu, %llu MiB spilled so far; the session now holds %llu of %llu MiB GTT)",
                            s->slot, (unsigned long long)(p.size >> 10), n48native::c4c::why_name(why), (unsigned long long)gSpillCount, (unsigned long long)(gSpillBytes >> 20),
                            (unsigned long long)(s->gttUsed >> 20), (unsigned long long)(gtt_cap_now(s) >> 20));
            }
        }
        if (b.kind != kBoGtt) s->vramBytes += p.size;
        s->bo[h] = b; s->boUsed[h] = 1; s->nBos++; if (h + 1u > s->bosHi) s->bosHi = h + 1u;
        out[0] = h; out[1] = p.size; out[2] = placed; out[3] = bits;
    } while (false);
    IOLockUnlock(gCliLock);
    sess_unlock(s);
    if (wsMidPublish) ws_mid_hi_publish_unlocked(wsMidSnap, false);
    return rc;
}

// ---- 0.0.635 (M4c): the monitor B plane's two scanout buffers (see native_s1c.h). 0.0.655: ONE PAIR PER INSTANCE (slot 0 = the monitor A, instance 1; slot 1 = the monitor B, instance 2): each instance holds, frees and pins its own pair; the monitor B's held
// (or pinned) pair never blocks the monitor A's allocation and the reverse; a second pair for the SAME instance is refused. Everything here runs under gCliLock, the lock every user of the shared VRAM pools holds; no register, no memory is touched. ----
static VRAMAllocation gD2Buf[2][2];
static bool gD2Held[2];            // under gCliLock
static bool gD2Pinned[2];          // 0.0.652 (M5), under gCliLock: `disp2 fbhold` pinned the pair for the rest of the boot (a reboot is the release); never cleared
static BringupContext *gD2Ctx[2];  // the context the pair came from (under gCliLock)
static inline uint32_t d2slot(uint32_t inst) { return inst == 1u ? 0u : 1u; }
IOReturn n1c_d2_alloc(BringupContext &ctx, uint32_t inst, uint64_t bytes, uint64_t mc[2], uint64_t off[2]) {
    if ((inst != 1u && inst != 2u) || bytes == 0 || (bytes & 0xFFFFull) != 0 || lazy_lock(&gCliLock) == nullptr) return kIOReturnBadArgument;
    const uint32_t sl = d2slot(inst);
    IOReturn rc = kIOReturnSuccess;
    IOLockLock(gCliLock);
    do {
        if (n48d2pin::alloc_refused(gD2Held[sl])) { rc = kIOReturnExclusiveAccess; break; }
        if (!ctx.dev || !ctx.gmc.vram_alloc.is_inited()) { rc = kIOReturnNotReady; break; }
        VRAMAllocation a[2] {};
        uint32_t got = 0;
        bool ok = true;
        for (uint32_t k = 0; k < 2 && ok; k++) {
            if (!ctx.gmc.vram_alloc.alloc(bytes, 65536, &a[k])) { ok = false; break; }
            got = k + 1;
            ok = (a[k].gpu_va & 0xFFFFull) == 0 && a[k].gpu_va >= ctx.gmc.vram_start && (a[k].gpu_va - ctx.gmc.vram_start) + a[k].size <= ctx.dev->bar0Size;     // 64 KiB aligned and INSIDE the BAR0 aperture, else give it back
        }
        if (!ok) {
            for (uint32_t k = 0; k < got; k++) ctx.gmc.vram_alloc.free(a[k]);
            rc = kIOReturnNoMemory;
            break;
        }
        gD2Buf[sl][0] = a[0]; gD2Buf[sl][1] = a[1]; gD2Held[sl] = true; gD2Ctx[sl] = &ctx;
        for (uint32_t k = 0; k < 2; k++) { mc[k] = a[k].gpu_va; off[k] = a[k].gpu_va - ctx.gmc.vram_start; }
    } while (false);
    IOLockUnlock(gCliLock);
    return rc;
}
void n1c_d2_free(uint32_t inst) {
    if ((inst != 1u && inst != 2u) || gCliLock == nullptr) return;
    const uint32_t sl = d2slot(inst);
    IOLockLock(gCliLock);
    if (n48d2pin::free_action(gD2Held[sl] && gD2Ctx[sl] != nullptr, gD2Pinned[sl]) == n48d2pin::kFreePinned) {      // The framebuffer scans buffer A and WindowServer maps it: a freed buffer that is still mapped would let its CPU writes corrupt whatever reuses that VRAM. A logged NO-OP while pinned.
        N1C_LOG("d2 free REFUSED: instance %u's pair is pinned (disp2 fbhold) for the rest of this boot; nothing was returned to the allocator", inst);
        IOLockUnlock(gCliLock);
        return;
    }
    if (n48d2pin::free_action(gD2Held[sl] && gD2Ctx[sl] != nullptr, gD2Pinned[sl]) == n48d2pin::kFreeDo) {
        gD2Ctx[sl]->gmc.vram_alloc.free(gD2Buf[sl][0]);
        gD2Ctx[sl]->gmc.vram_alloc.free(gD2Buf[sl][1]);
        gD2Buf[sl][0] = VRAMAllocation {}; gD2Buf[sl][1] = VRAMAllocation {};
        gD2Held[sl] = false; gD2Ctx[sl] = nullptr;
    }
    IOLockUnlock(gCliLock);
}

// `disp2 fbhold 2` pins the pair (0.0.655: of the instance). Under gCliLock: the allocator must hold exactly the pair the plane reports (A = mc[0], B = mc[1]) and it must not be pinned already. false = nothing changed.
bool n1c_d2_pin(uint32_t inst, const uint64_t mc[2]) {
    if ((inst != 1u && inst != 2u) || mc == nullptr || gCliLock == nullptr) return false;
    const uint32_t sl = d2slot(inst);
    bool ok = false;
    IOLockLock(gCliLock);
    if (n48d2pin::pin_ok(gD2Held[sl], gD2Ctx[sl] != nullptr, gD2Pinned[sl], mc[0] != 0u && gD2Buf[sl][0].gpu_va == mc[0], mc[1] != 0u && gD2Buf[sl][1].gpu_va == mc[1])) { gD2Pinned[sl] = true; ok = true; }
    IOLockUnlock(gCliLock);
    if (ok) N1C_LOG("d2 pair of instance %u PINNED (disp2 fbhold): A %#llx B %#llx stay allocated for the rest of this boot", inst, (unsigned long long)mc[0], (unsigned long long)mc[1]);
    return ok;
}
bool n1c_d2_pinned(uint32_t inst) { return (inst == 1u || inst == 2u) && __atomic_load_n(&gD2Pinned[d2slot(inst)], __ATOMIC_ACQUIRE); }

IOReturn n1c_bo_free(const N1cRef &ref, uint64_t handle) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;   // closed while we waited for the lock
    IOReturn rc = kIOReturnSuccess;
    QuarEnt defer {};
    bool hasDefer = false;
    if (handle > 0xFFFFFFFFull || !id_live(s->boUsed, N48N_MAX_BOS - 1, (uint32_t)handle)) rc = kIOReturnNotFound;
    else {
        const uint32_t h = (uint32_t)handle;
        RelMode m = kRelNormal;
        bool noBlame = false;
        const Bo &b0 = s->bo[h];
        if (n48retain::bo_frozen(s->dpPause.attached, b0.pinMask!=0u, b0.pinLeak!=0u)) {
            // Only the DP hand-off buffers (was: every BO once retained). An ordinary BO takes the normal path below (own_wait).
            IOLockLock(gCliLock); dp_pause_retain(s,N48DP_F_RELEASE); bo_release(s,h,kRelLeak); IOLockUnlock(gCliLock);
            sess_unlock(s); return kIOReturnSuccess; // do not run a GPU wait/recovery or any display unpin
        }
        // 0.0.629 (G2 review fix R6), switch ON: a visible-VRAM BO whose descriptor still has a user mapping (a reference beyond the record's own) is NOT freed:
        // Busy, nothing touched, the handle stays valid (unmap, then free again). Under HUNG the memory is leaked anyway, so the check is not needed there.
        const uint32_t mrc = hung_now() ? kOk : n48native::g2::bofree_mapping_rc(multi_on(), b0.kind == kBoVis, b0.vmd != nullptr, b0.vmd != nullptr ? (uint32_t)b0.vmd->getRetainCount() : 0u);
        if (mrc != kOk) {
            N1C_LOG("BoFree refused (Busy): slot %u BO %u (visible VRAM, %llu KiB) is still CPU-mapped (%d descriptor references): unmap it first", s->slot, h,
                    (unsigned long long)(b0.size >> 10), b0.vmd->getRetainCount());
            rc = (IOReturn)mrc;
        } else {
            if (hung_now()) m = kRelLeak;                                    // HUNG: drop the handle, leak the memory and the PTEs, succeed
            else if (!own_wait(s, &noBlame)) { m = kRelLeak; rc = kIOReturnTimeout; }  // THIS session's work only. Not retired: the handle is dropped and leaked
            if (noBlame) {
                // 0.0.629 (R2), switch ON: the 2 s ran out while the GPU was still making progress. Nobody was blamed; the BO is KEPT (handle valid, memory and PTEs
                // as they were) and the caller gets Timeout. Its close frees it after its own work retired.
                N1C_LOG("BoFree: slot %u BO %u: own work not retired within 2 s while the GPU is progressing: Timeout, the BO is kept (no blame)", s->slot, h);
            } else {
                IOLockLock(gCliLock);
                bo_release(s, h, m, &defer, &hasDefer);
                IOLockUnlock(gCliLock);
            }
        }
    }
    sess_unlock(s);
    if (hasDefer) quar_ingest_unlocked(defer);   // 0.1.174: canary fill/check + unwire drain run outside sess_lock(s)
    return rc;
}

// (review item A) the top of DRAM is NOT read from a kernel symbol: max_mem / mem_actual / sane_size exist in the kernel's own symbol table but are not in any KPI header or export list
// the SDK carries, so a reference could leave the kext unloadable. The kext's own derivation (the EFI memory map, gfx_ramtop.h) is used instead; 0 = it was not read cleanly = unknown.
void n1c_latch_pci_bars(const uint64_t *base, const uint64_t *size, uint32_t n) {
    if (base == nullptr || size == nullptr || n > kMaxPciBars) return;
    if (!OSCompareAndSwap(0, 2, &gBarsState)) return;          // first writer wins; 2 = being written
    for (uint32_t i = 0; i < n; i++) { gBars[i].base = base[i]; gBars[i].size = size[i]; }
    gNBars = n;
    __atomic_store_n(&gBarsState, 1u, __ATOMIC_RELEASE);
    N1C_LOG("pci bars latched: %u BAR range(s) will never be imported as host pages", n);
}

void n1c_latch_bar0_conflict(bool conflict) {
    if (OSCompareAndSwap(0, conflict ? 2u : 1u, &gBar0Conflict)) N1C_LOG("BAR0 latch: IOPCIFamily and config space %s on BAR0", conflict ? "DISAGREE (native client opens are refused)" : "agree");
}

// ---- BoImportHost (0.0.612, ABI 1.9) ----------------------------------------------------------------------------------------------------
// The pure collect_pages' segment source over a prepare()d descriptor: the address of byte `off` and the length of the contiguous run there.
// opt kIOMemoryMapperNone = CPU physical (the BAR / DRAM guards), 0 = the device address (the system mapper's IOVA under VT-d, CPU physical without).
struct DescSeg {
    IOMemoryDescriptor *md;
    IOOptionBits opt;
    uint64_t phys(uint64_t off, uint64_t *len) {
        IOByteCount seg = 0;
        const addr64_t pa = md->getPhysicalSegment((IOByteCount)off, &seg, opt);
        *len = pa != 0 ? (uint64_t)seg : 0ull;
        return (uint64_t)pa;
    }
};
// After the guards passed on the CPU physical list: under VT-d re-read it as device addresses for the GPU (once, right after prepare(): the first call maps the descriptor, unlocked).
static uint32_t device_pages(IOMemoryDescriptor *md, uint64_t size, uint64_t *pages, uint64_t cap) {
    if (!amdgpu::iommu_active()) return kOk;   // no IOMMU: CPU physical is the device address
    DescSeg seg { md, 0 };
    return collect_pages(seg, size, pages, cap);
}
// Order: (1) argument and advisory cap check, no lock, nothing touched; (2) wire the caller's range and read its physical pages OUTSIDE the client lock (prepare() may fault pages in and
// sleep: a racing close must not wait for a page-in); (3) under the session lock and gCliLock: the HUNG gate, the AUTHORITATIVE cap check, the handle, the optional map, the record. A failure before (3)
// completes leaves nothing mapped, so the descriptor is completed and released even under the HUNG latch (no PTE ever named those pages).
IOReturn n1c_bo_import_host(const N1cRef &ref, task_t task, uint64_t hostVa, uint64_t size, uint64_t flags, uint64_t gpuVa, uint64_t out[4]) {
    const uint32_t seq0 = ref.id;   // review item C: the session this import belongs to, fixed BEFORE anything is wired (0.0.627: the client's own reference)
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (task == nullptr || out == nullptr) return kIOReturnBadArgument;
    Session *s0 = sess_peek(ref);
    if (s0 == nullptr) return kIOReturnNotReady;
    const ImportChk pre = import_check(hostVa, size, flags, gpuVa, __atomic_load_n(&s0->importedBytes, __ATOMIC_RELAXED));
    if (pre.rc == kNoMemory) N1C_LOG("import refused: per-client cap of %llu MiB reached (%llu MiB held, %llu KiB asked)", (unsigned long long)(kImportCap >> 20), (unsigned long long)(__atomic_load_n(&s0->importedBytes, __ATOMIC_RELAXED) >> 20), (unsigned long long)(size >> 10));
    if (pre.rc == kBadArg && size > kImportMaxBo && ((hostVa | size) & (kPage - 1ull)) == 0ull)
        mem_refusal_log(kRefImportBo, s0, __atomic_load_n(&s0->importedBytes, __ATOMIC_RELAXED), kImportMaxBo, size);
    if (pre.rc != kOk) return (IOReturn)pre.rc;
    IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange((mach_vm_address_t)hostVa, (mach_vm_size_t)size, kIODirectionInOut, task);
    if (md == nullptr) return kIOReturnNoMemory;
    bool readOnly = false;
    if (md->prepare() != kIOReturnSuccess) {
        // 840: not wireable for writing. A READ-ONLY mapping of the caller is wired for reading only (kIODirectionOut: the device reads the
        // memory) and becomes a read-only BO; a range that is not (fully) mapped fails this second attempt too.
        md->release();
        md = IOMemoryDescriptor::withAddressRange((mach_vm_address_t)hostVa, (mach_vm_size_t)size, kIODirectionOut, task);
        if (md == nullptr) return kIOReturnNoMemory;
        if (md->prepare() != kIOReturnSuccess) { md->release(); return kIOReturnBadArgument; }   // the range is not (fully) mapped in the caller
        readOnly = true;
        static uint32_t roLogs;
        if (roLogs < 4u) { roLogs++; N1C_LOG("import: read-only caller memory %#llx + %llu KiB wired for reading only (read-only BO; its GPU mappings get no write permission)", (unsigned long long)hostVa, (unsigned long long)(size >> 10)); }
    }
    uint64_t *pages = static_cast<uint64_t *>(IOMalloc((vm_size_t)(pre.pages * sizeof(uint64_t))));
    if (pages == nullptr) { md->complete(); md->release(); return kIOReturnNoMemory; }
    DescSeg seg { md, kIOMemoryMapperNone };
    const uint32_t crc = collect_pages(seg, size, pages, kImportMaxPages);
    if (crc != kOk) {
        IOFree(pages, (vm_size_t)(pre.pages * sizeof(uint64_t)));
        md->complete(); md->release();
        N1C_LOG("import refused (%#x): the caller's range %#llx + %llu KiB has no usable physical page list", crc, (unsigned long long)hostVa, (unsigned long long)(size >> 10));
        return (IOReturn)crc;
    }
    {   // review item A: a page of device memory (any of this GPU's BARs, or above the top of DRAM when known) is never imported. Nothing is mapped yet, so the descriptor is completed and released.
        const bool barsOk = __atomic_load_n(&gBarsState, __ATOMIC_ACQUIRE) == 1u;
        const uint64_t dramTop = ::n48::hw_hook_ramtop_derived_or_zero();
        const uint64_t bad = import_first_refused(pages, pre.pages, barsOk ? gBars : nullptr, barsOk ? gNBars : 0u, dramTop);
        if (bad < pre.pages) {
            const uint64_t badPa = pages[bad];
            const PageVerdict v = import_page_verdict(badPa, barsOk ? gBars : nullptr, barsOk ? gNBars : 0u, dramTop);
            IOFree(pages, (vm_size_t)(pre.pages * sizeof(uint64_t)));
            md->complete(); md->release();
            N1C_LOG("import refused: device page (page %llu of %llu at pa %#llx: %s)", (unsigned long long)bad, (unsigned long long)pre.pages, (unsigned long long)badPa,
                    v == kPageInBar ? "inside a PCI BAR of this GPU" : v == kPageAboveDram ? "above the top of DRAM" : "no BAR list latched");
            return kIOReturnBadArgument;
        }
    }
    if (device_pages(md, size, pages, kImportMaxPages) != kOk) {
        IOFree(pages, (vm_size_t)(pre.pages * sizeof(uint64_t)));
        md->complete(); md->release();
        N1C_LOG("import refused: the caller's range %#llx + %llu KiB has no usable device (IOVA) page list", (unsigned long long)hostVa, (unsigned long long)(size >> 10));
        return kIOReturnNoMemory;
    }
    IOReturn rc = kIOReturnSuccess;
    bool taken = false;
    Session *s = sess_lock(ref, false);
    const uint32_t gate = (s != nullptr && s->hello) ? gpu_gate(s) : kOk;   // The HUNG / poison gate with only the session lock held (a stall poll may run a recovery: never under gCliLock)
    bool cliLocked = s != nullptr;
    if (cliLocked) IOLockLock(gCliLock);   // the page-table reserve is shared
    do {
        if (s == nullptr || !s->hello) { rc = kIOReturnNotReady; break; }   // closed while we waited for the lock
        if (!session_unchanged(seq0, s->id)) { rc = kIOReturnNotReady; break; }   // review item C: a different (or no) session now: these pages are the old client's
        if (gate != kOk) { rc = (IOReturn)gate; break; }
        const ImportChk c = import_check(hostVa, size, flags, gpuVa, s->importedBytes);   // authoritative: the total as of now
        if (c.rc == kNoMemory) N1C_LOG("import refused: per-client cap of %llu MiB reached under the lock (%llu MiB held, %llu KiB asked)", (unsigned long long)(kImportCap >> 20), (unsigned long long)(s->importedBytes >> 20), (unsigned long long)(size >> 10));
        if (c.rc != kOk) { rc = (IOReturn)c.rc; break; }
        if (!n48native::g2::sys_budget_ok_cap(multi_on(), s->ws, gSysHeld, size, sys_cap_now())) {   // (R4) under gCliLock, before anything is mapped
            N1C_LOG("import refused (NoMemory): slot %u: GTT + host imports of all sessions would pass the global %llu MiB (%llu MiB held, %llu KiB asked)", s->slot,
                    (unsigned long long)(sys_cap_now() >> 20), (unsigned long long)(gSysHeld >> 20), (unsigned long long)(size >> 10));
            rc = kIOReturnNoMemory; break;
        }
        const uint32_t h = lowest_free(s->boUsed, 1, N48N_MAX_BOS - 1);
        if (h == 0) { rc = kIOReturnNoResources; break; }
        uint32_t slot = 0xFFFFFFFFu;
        bool mapped = false;
        if (c.gpuStripped != 0ull) {
            if (n48uqs::map_refused(mes_userq_mode(), s->ws, c.gpuStripped, size)) { rc = kIOReturnBadArgument; break; }   // C5 / K2
            if (va_overlap(s->maps, s->mapsHi, c.gpuStripped, size) >= 0) { rc = kIOReturnBadArgument; break; }
            for (uint32_t i = 0; i < kMaxMaps; i++) if (!va_ent_used(s->maps[i])) { slot = i; break; }
            if (slot == 0xFFFFFFFFu) { rc = kIOReturnNoResources; break; }
            PtMem mem{ s };
            const uint32_t hf = host_map_flags((uint32_t)flags, readOnly);   // 840
            if (hf == 0u) { rc = kIOReturnBadArgument; break; }
            const uint32_t r = pt_map_pages(s->rootPa, c.gpuStripped, c.pages, pages, leaf_flags(hf, false, true), mem);   // SYSTEM | SNOOPED (+ R/W/X, MTYPE as asked)
            if (r != kOk) { rc = (IOReturn)r; break; }
            mapped = true;
        }
        Bo b {};
        b.kind = kBoHost; b.size = size; b.hmd = md; b.hpages = pages; b.hpageCount = (uint32_t)c.pages; b.hostRO = readOnly ? 1u : 0u;
        if (multi_on()) { b.sysCounted = 1u; gSysHeld += size; }   // R4
        s->bo[h] = b; s->boUsed[h] = 1; s->nBos++; if (h + 1u > s->bosHi) s->bosHi = h + 1u;
        s->importedBytes += size;
        taken = true;                                             // md and pages now belong to the BO record
        if (mapped) {
            s->maps[slot] = VaEnt{ c.gpuStripped, size, 0, h, (uint32_t)flags };
            if (slot + 1u > s->mapsHi) s->mapsHi = slot + 1u;
        }
        out[0] = h; out[1] = size; out[2] = mapped ? va_canonicalize(c.gpuStripped) : 0ull; out[3] = N48N_PLACED_HOST_IMPORT;
        IOLockUnlock(gCliLock); cliLocked = false;                // 0.1.176: flush outside gCliLock (matching n1c_gem_va) while holding s->lock
        if (mapped) {
            amdgpu_hdp_flush(*gCtx->dev);
            const uint32_t f = sess_flush(s);               // synchronous: the mapping is complete on return
            if (f != kOk) rc = (IOReturn)f;                        // a hang was latched: the BO stays recorded (leaked at close)
        }
    } while (false);
    if (cliLocked) IOLockUnlock(gCliLock);
    if (s != nullptr) sess_unlock(s);
    if (!taken) {
        IOFree(pages, (vm_size_t)(pre.pages * sizeof(uint64_t)));
        md->complete(); md->release();                            // never mapped: safe even when HUNG
    }
    return rc;
}

#include "native_s1c_shadow.inc"   // selectors 48 SHADOW_BIND / 49 SHADOW_SEED (the shared VRAM shadows; 0.1.164: attached only with the token)

// PRT ranges, CLEAR and REPLACE (Vulkan sparse resources). OFF only with the boot-arg navi48-noprt=1 (the pre-0.1.126 rules).
static bool prt_allowed() {
    static volatile int cached = -1;
    if (cached < 0) { uint32_t v = 0; cached = (PE_parse_boot_argn("navi48-noprt", &v, sizeof(v)) && v == 1u) ? 0 : 1; }
    return cached == 1;
}

IOReturn n1c_gem_va(const N1cRef &ref, const n48n_gem_va *in) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    const bool prtOk = prt_allowed();
    const VaReq q = gemva_check(in->operation, in->handle, in->_pad, in->flags, in->va_address, in->offset_in_bo, in->map_size,
                                in->vm_timeline_point, in->vm_timeline_syncobj_out, in->num_syncobj_handles, in->input_fence_syncobj_handles, prtOk);
    if (q.rc != kOk) return (IOReturn)q.rc;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;   // closed while we waited for the lock
    IOReturn rc = kIOReturnSuccess;
    const bool noBo = in->operation == N48N_VA_OP_CLEAR || (in->flags & N48N_VM_PAGE_PRT) != 0u;   // gemva_check: only with prtOk
    const bool repl = in->operation == N48N_VA_OP_REPLACE;
    do {
        if (!noBo && id_live(s->boUsed,N48N_MAX_BOS-1,in->handle) &&
            n48retain::bo_frozen(s->dpPause.attached, s->bo[in->handle].pinMask!=0u, s->bo[in->handle].pinLeak!=0u)) {   // Was every handle once retained
            IOLockLock(gCliLock); dp_pause_retain(s,N48DP_F_RELEASE); IOLockUnlock(gCliLock);
            rc=kIOReturnBusy; break; // never change a retained DP BO's GPU mappings
        }
        if (in->operation == N48N_VA_OP_UNMAP && hung_now()) {
            // HUNG: skip the wait and the tables; forget the software mapping (its PTEs are leaked with the BO).
            const int hit = va_find_exact(s->maps, s->mapsHi, in->handle, q.stripped, in->map_size);
            if (hit >= 0) s->maps[hit] = VaEnt{ 0, 0, 0, 0, 0 };
            break;
        }
        const uint32_t gate = gpu_gate(s);
        if (gate != kOk) { rc = (IOReturn)gate; break; }
        PtMem mem{ s };
        if (noBo || repl) {
            // CLEAR, REPLACE (BO or PRT) and a PRT MAP. A BO's REPLACE checks the BO like MAP does.
            Bo *bp = nullptr;
            if (!noBo) {
                if (!id_live(s->boUsed, N48N_MAX_BOS - 1, in->handle)) { rc = kIOReturnNotFound; break; }
                bp = &s->bo[in->handle];
                if (!range_in_bo(in->offset_in_bo, in->map_size, bp->size)) { rc = kIOReturnBadArgument; break; }
            }
            if (in->operation != N48N_VA_OP_CLEAR && n48uqs::map_refused(mes_userq_mode(), s->ws, q.stripped, in->map_size)) { rc = kIOReturnBadArgument; break; }
            const bool mapNew = in->operation != N48N_VA_OP_CLEAR;
            if (in->operation == N48N_VA_OP_MAP && va_overlap(s->maps, s->mapsHi, q.stripped, in->map_size) >= 0) { rc = kIOReturnBadArgument; break; }
            const bool carve = in->operation != N48N_VA_OP_MAP;
            const bool touched = carve && va_overlap(s->maps, s->mapsHi, q.stripped, in->map_size) >= 0;
            const uint32_t want = (carve ? va_carve_need(s->maps, s->mapsHi, q.stripped, in->map_size) : 0u) + (mapNew ? 1u : 0u);
            uint32_t slots[2] = { 0xFFFFFFFFu, 0xFFFFFFFFu };
            if (va_free_slots(s->maps, kMaxMaps, want, slots) < want) { rc = kIOReturnNoResources; break; }
            if (touched && !own_wait(s)) { rc = kIOReturnTimeout; break; }   // as UNMAP: never change live mappings under running work
            uint32_t mf = in->flags;
            bool host = false, sys = false; uint64_t basePa = 0ull;
            if (bp != nullptr) {
                host = bp->kind == kBoHost || (bp->kind == kBoGtt && bp->hpages != nullptr);
                sys = bp->kind == kBoGtt || host;
                basePa = host ? 0ull : (sys ? bp->sm.bus : pa_of_mc(bp->mc)) + in->offset_in_bo;
                mf = (bp->kind == kBoHost) ? host_map_flags(in->flags, bp->hostRO != 0u) : in->flags;
                if (mf == 0u) { rc = kIOReturnBadArgument; break; }
            }
            // Tables first (the only step that can fail), then the software map: a failure leaves both as they were.
            IOLockLock(gCliLock);
            uint32_t r = kOk;
            if (!mapNew) pt_unmap(s->rootPa, q.stripped, in->map_size / kPage, mem);
            else if (bp == nullptr) r = pt_fill(s->rootPa, q.stripped, in->map_size / kPage, pte_encode(0ull, kPrtLeafFlags), mem);
            else if (host) r = pt_map_pages(s->rootPa, q.stripped, in->map_size / kPage, bp->hpages + in->offset_in_bo / kPage, leaf_flags(mf, bp->uc, sys), mem);
            else r = pt_map(s->rootPa, q.stripped, in->map_size / kPage, basePa, leaf_flags(in->flags, bp->uc, sys), mem);
            IOLockUnlock(gCliLock);
            if (r != kOk) { rc = (IOReturn)r; break; }
            uint32_t used = 0;
            if (carve) {
                const uint32_t split = va_carve_need(s->maps, s->mapsHi, q.stripped, in->map_size) ? slots[used++] : 0xFFFFFFFFu;
                va_carve(s->maps, s->mapsHi, q.stripped, in->map_size, split);
                if (split != 0xFFFFFFFFu && split + 1u > s->mapsHi) s->mapsHi = split + 1u;
            }
            if (mapNew) {
                const uint32_t slot = slots[used];
                s->maps[slot] = VaEnt{ q.stripped, in->map_size, bp ? in->offset_in_bo : 0ull, bp ? in->handle : 0u, in->flags };
                if (slot + 1u > s->mapsHi) s->mapsHi = slot + 1u;
            }
            amdgpu_hdp_flush(*gCtx->dev);
            const uint32_t f = sess_flush(s);
            if (f != kOk) rc = (IOReturn)f;
            break;
        }
        if (!id_live(s->boUsed, N48N_MAX_BOS - 1, in->handle)) { rc = kIOReturnNotFound; break; }
        Bo &b = s->bo[in->handle];
        if (!range_in_bo(in->offset_in_bo, in->map_size, b.size)) { rc = kIOReturnBadArgument; break; }
        if (in->operation == N48N_VA_OP_MAP) {
            if (n48uqs::map_refused(mes_userq_mode(), s->ws, q.stripped, in->map_size)) { rc = kIOReturnBadArgument; break; }   // (C5 / K2) the queue's reserved megabyte (Mesa starts at 0x200000)
            if (va_overlap(s->maps, s->mapsHi, q.stripped, in->map_size) >= 0) { rc = kIOReturnBadArgument; break; }
            const bool host = b.kind == kBoHost || (b.kind == kBoGtt && b.hpages != nullptr);   // Scattered pages (b.hpages); 808: a scattered GTT BO too
            const bool sys = b.kind == kBoGtt || host;
            const uint64_t basePa = host ? 0ull : (sys ? b.sm.bus : pa_of_mc(b.mc)) + in->offset_in_bo;
            uint32_t slot = 0xFFFFFFFFu;
            for (uint32_t i = 0; i < kMaxMaps; i++) if (!va_ent_used(s->maps[i])) { slot = i; break; }
            if (slot == 0xFFFFFFFFu) { rc = kIOReturnNoResources; break; }
            const uint32_t mf = (b.kind == kBoHost) ? host_map_flags(in->flags, b.hostRO != 0u) : in->flags;   // 840: a read-only host BO is never mapped writable
            if (mf == 0u) { rc = kIOReturnBadArgument; break; }
            IOLockLock(gCliLock);   // The page-table reserve is shared
            const uint32_t r = host ? pt_map_pages(s->rootPa, q.stripped, in->map_size / kPage, b.hpages + in->offset_in_bo / kPage, leaf_flags(mf, b.uc, sys), mem)
                                    : pt_map(s->rootPa, q.stripped, in->map_size / kPage, basePa, leaf_flags(in->flags, b.uc, sys), mem);
            IOLockUnlock(gCliLock);
            if (r != kOk) { rc = (IOReturn)r; break; }
            s->maps[slot] = VaEnt{ q.stripped, in->map_size, in->offset_in_bo, in->handle, in->flags };
            if (slot + 1u > s->mapsHi) s->mapsHi = slot + 1u;
            amdgpu_hdp_flush(*gCtx->dev);
            const uint32_t f = sess_flush(s);      // synchronous: the mapping is complete on return
            if (f != kOk) rc = (IOReturn)f;
        } else {
            const int hit = va_find_exact(s->maps, s->mapsHi, in->handle, q.stripped, in->map_size);
            if (hit < 0) { rc = kIOReturnBadArgument; break; }
            if (!own_wait(s)) {
                // Not idle: leave the tables alone. This call's wait latched the hang, so it returns Timeout.
                rc = kIOReturnTimeout;
                break;
            }
            pt_unmap(s->rootPa, q.stripped, in->map_size / kPage, mem);
            s->maps[hit] = VaEnt{ 0, 0, 0, 0, 0 };
            amdgpu_hdp_flush(*gCtx->dev);
            const uint32_t f = sess_flush(s);
            if (f != kOk) rc = (IOReturn)f;
        }
    } while (false);
    sess_unlock(s);
    return rc;
}

IOReturn n1c_ctx(const N1cRef &ref, const n48n_ctx *in, n48n_ctx *out) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;   // closed while we waited for the lock
    memset(out, 0, sizeof(*out));
    IOReturn rc = kIOReturnSuccess;
    switch (in->op) {
    case N48N_CTX_OP_ALLOC: {
        const uint32_t id = lowest_free(s->ctxUsed, 1, N48N_MAX_CTX);
        if (id == 0) { rc = kIOReturnNoResources; break; }
        s->ctxUsed[id] = 1;
        out->op = id; out->flags = 0;          // dword0 = ctx_id, dword1 = 0
        break;
    }
    case N48N_CTX_OP_FREE:
        if (!id_live(s->ctxUsed, N48N_MAX_CTX, in->ctx_id)) rc = kIOReturnNotFound;
        else s->ctxUsed[in->ctx_id] = 0;
        break;
    case N48N_CTX_OP_QUERY_STATE2: {
        if (!id_live(s->ctxUsed, N48N_MAX_CTX, in->ctx_id)) { rc = kIOReturnNotFound; break; }
        const uint64_t fl = n48native::g2::ctx_state2(hung_now(), sess_poisoned(s));   // Also RESET | GUILTY for a poisoned session
        out->op = (uint32_t)(fl & 0xFFFFFFFFu); out->flags = (uint32_t)(fl >> 32);   // qword0
        break;
    }
    default:
        rc = kIOReturnBadArgument;
    }
    sess_unlock(s);
    return rc;
}

// The VMID-0 address of a user-fence target (contract 4.3): a VRAM BO by its MC address, a GTT BO through the slot's fence window. Caller holds the
// session's lock and gCliLock (the GART table and the VMID-0 TLB are shared).
static uint32_t resolve_fence(Session *s, uint32_t handle, uint32_t off, uint64_t *addr) {
    const Bo &b = s->bo[handle];
    const FenceWindow &win = gWin[s->slot];
    if (b.kind == kBoHost) return kNotPermitted;   // An imported range of the caller's memory is never a kernel-written fence target
    if (b.kind != kBoGtt) { *addr = fence_addr_vram(b.mc, off); return kOk; }
    const uint32_t page = off / (uint32_t)kPage;
    bool isNew = false;
    const int slot = fence_slot_pick(s->fslot, N48N_FENCE_SLOTS, handle, page, &isNew);
    if (slot < 0) return kNoResources;
    if (isNew) {
        // U3: gmc_bind_existing only bumps, gart_bind_existing runs a different allocator; so the slot's PTE is written directly with the
        // encoding gmc_bind_existing uses (PTEFlags::SYSMEM_RW on the page's bus address), inside the window reserved at first open.
        const uint64_t pagePa = b.hpages != nullptr ? (page < b.hpageCount ? b.hpages[page] : 0ull) : b.sm.bus + (uint64_t)page * kPage;   // 808: a scattered GTT BO names each page
        if (pagePa == 0ull) return kBadArg;
        const uint64_t pte = (pagePa & ~0xFFFull) | PTEFlags::SYSMEM_RW;
        bar0_memcpy_to_vram(*gCtx->dev, gCtx->gmc.gart_pt_vram_offset + (win.gartOff / kPage + (uint64_t)slot) * 8ull, &pte, sizeof(pte));
        amdgpu_hdp_flush(*gCtx->dev);
        const uint32_t f = flush_vmid(0);
        if (f != kOk) return f;
        s->fslot[slot] = FenceSlot{ handle, page, 1 };
    }
    *addr = fence_addr_gtt(win.mc, (uint32_t)slot, off);
    return kOk;
}

// A valid HDMI Vulkan submission arriving just after ACK must not receive Busy
// while the private image is being installed: callers can treat that as device
// loss. Wait only until the ORIGINAL owner deadline, with no lock held, so the
// prepare/copy/seal/activate thread can progress. On return the session lock is
// still held through the strict barrier and ring publication; ACK cannot slip in.
static Session *dp_submit_lock(const N1cRef &ref,IOReturn *rc) {
    if (!dp_producer_enabled()) return sess_lock(ref,true); // exact old fast path
    n48dp_msg expected{}; bool waiting=false;
    for (;;) {
        Session *s=sess_lock(ref,true); if (!s) { *rc=kIOReturnNotReady; return nullptr; }
        // 0.1.174: a non-WindowServer session with no producer attached (attach takes this session lock, which we hold) passes below on
        // its first look without waiting (not ACKED), so it skips the global gCliLock. Returns with the session lock only, as every path.
        if (!waiting && !s->ws && !__atomic_load_n(&s->dpPause.attached, __ATOMIC_ACQUIRE)) return s;
        IOLockLock(gCliLock);
        if (waiting && (!s->dpPause.attached || !n48dp_token(&s->dpPause.m,&expected))) {
            IOLockUnlock(gCliLock); sess_unlock(s); *rc=kIOReturnNotReady; return nullptr;
        }
        if (waiting && (!expected.deadline_ns || now_ns()>=expected.deadline_ns)) {
            dp_pause_retain(s,N48DP_F_TIMEOUT);
            IOLockUnlock(gCliLock); sess_unlock(s); *rc=kIOReturnBusy; return nullptr;
        }
        const bool ack=s->dpPause.attached && s->dpPause.m.phase==N48DP_ACKED;
        // A dead producer passes (was Busy below): nothing waits for its snapshot any more.
        if (n48retain::submit_lock_passes(ack, s->dpSnapshot.state==4u, n48retain::producer_dead(s->dpPause.retained,s->dpPause.m.fault!=0u))) { IOLockUnlock(gCliLock); return s; }
        if (!waiting) { expected=s->dpPause.m; waiting=true; }
        const bool expired=!expected.deadline_ns || now_ns()>=expected.deadline_ns;
        if (s->dpClosing || s->dpPause.retained || s->dpPause.m.fault || expired) {
            if (expired) dp_pause_retain(s,N48DP_F_TIMEOUT);
            else if (s->dpClosing) dp_pause_retain(s,N48DP_F_CLOSED);
            IOLockUnlock(gCliLock); sess_unlock(s); *rc=kIOReturnBusy; return nullptr;
        }
        IOLockUnlock(gCliLock); sess_unlock(s);
        IOSleep(1); // bounded by the existing request deadline; never while locked
    }
}
IOReturn n1c_submit(const N1cRef &ref, const uint8_t *in, uint32_t size, uint64_t *seqOut) {
    storeFence();   // 0.1.3 review: whatever this client wrote into a write-combined mapping (visible-VRAM BOs can be mapped that way) is in memory before its work is queued
    if (!sess_hello(ref)) return kIOReturnNotReady;
    CsView v;
    const uint32_t prc = cs_parse(in, size, &v);
    if (prc != kOk) return (IOReturn)prc;
    IOReturn rc = kIOReturnNotReady;
    Session *s = dp_submit_lock(ref,&rc);
    if (s == nullptr) return rc;
    const bool traceSubmit = n48native::startuptrace::claim(s->startupTrace, n48native::startuptrace::Submit);
    const uint64_t traceSubmitBeginUs = traceSubmit ? now_ns() / 1000ull : 0ull;
    rc = kIOReturnSuccess;
    do {
        // Refuse before even gpu_gate: it can initiate recovery, and fence
        // resolution / ring publication below can write memory or hardware.
        if (dp_pause_submit_refused(s)) { rc=kIOReturnBusy; break; }
        if ((v.flags & N48N_CS_HAS_FENCE) && id_live(s->boUsed,N48N_MAX_BOS-1,v.fenceHandle) &&
            dp_snapshot_fence_refused(s,v.fenceHandle,v.fenceOffset)) { rc=kIOReturnNotPermitted; break; }
        const uint32_t gate = gpu_gate(s);   // Also Aborted for a poisoned session
        if (gate != kOk) { rc = (IOReturn)gate; break; }
        if (!id_live(s->ctxUsed, N48N_MAX_CTX, v.ctx)) { rc = kIOReturnNotFound; break; }
        const bool hasFence = (v.flags & N48N_CS_HAS_FENCE) != 0u;
        if (hasFence) {
            if (!id_live(s->boUsed, N48N_MAX_BOS - 1, v.fenceHandle)) { rc = kIOReturnNotFound; break; }
            if (!cs_fence_in_bo(v.fenceOffset, s->bo[v.fenceHandle].size)) { rc = kIOReturnBadArgument; break; }
        }
        // Every IB must sit entirely in EXEC-mapped pages of this client: an unmapped fetch could halt the CP.
        uint64_t va[N48N_MAX_IBS]; uint32_t by[N48N_MAX_IBS];
        bool bad = false;
        for (uint32_t i = 0; i < v.nIbs; i++) {
            cs_ib(in, i, &va[i], &by[i]);
            const uint64_t st = va_strip(va[i]);
            if (st < kVaFirst || (st >> 47) != ((st + by[i] - 1ull) >> 47) || !va_exec_covered(s->maps, s->mapsHi, st, by[i])) { bad = true; break; }
        }
        if (bad) { rc = kIOReturnBadArgument; break; }
        uint64_t fenceAddr = 0;
        const bool onQueue = uq_try(s);   // (C5 / K2) this session's own MES queue (made at its first Submit); false = the kernel ring, as before
        // An extended slot has no VMID for the kernel ring. 0.0.949: nor does a session whose seqnos are its queue's ever go to the
        // kernel ring (a PARKED session that found no place this time: this Submit fails, its next one tries again).
        if (!onQueue && (!n48native::g2::slot_static(s->slot) || uq_queue_space(s))) { rc = kIOReturnAborted; break; }
        if (hasFence && !onQueue) {       // a queue session's user fence is not written (n48_userq_sess_pure.h): nothing to resolve
            IOLockLock(gCliLock);
            const uint32_t fr = resolve_fence(s, v.fenceHandle, v.fenceOffset, &fenceAddr);
            IOLockUnlock(gCliLock);
            if (fr != kOk) { rc = (IOReturn)fr; break; }
        }
        uint32_t er;
        if (onQueue) er = uq_submit(s, va, by, v.nIbs, seqOut);
        else if (!g5_on()) er = ring_submit(s, va, by, v.nIbs, hasFence, fenceAddr, seqOut);   // G5 OFF: exactly 0.0.642
        else if (s->ws) { __atomic_store_n(&gWsLastNs, now_ns(), __ATOMIC_RELEASE); er = ring_submit(s, va, by, v.nIbs, hasFence, fenceAddr, seqOut); }   // (G5) WindowServer is stamped, never gated
        else er = ring_submit_app_g5(s, va, by, v.nIbs, hasFence, fenceAddr, seqOut);   // (G5) every other session passes the admission
        if (er != kOk) { rc = (IOReturn)er; break; }
    } while (false);
    // Session lock still pins the identity; ring lock is no longer held.
    // These are CPU call/doorbell times, not proof of GPU execution or SMU
    // responsiveness. A rejected first submit does not consume the kick event.
    if (traceSubmit)
        N1C_LOG("ws-startup submit ordinal=%u session=%u slot=%u begin_us=%llu return_us=%llu rc=%#x seq=%llu",
            s->startupTrace.ordinal, s->id, s->slot, (unsigned long long)traceSubmitBeginUs,
            (unsigned long long)(now_ns() / 1000ull), (unsigned)rc,
            (unsigned long long)((rc == kIOReturnSuccess && seqOut) ? *seqOut : 0ull));
    if (n48native::startuptrace::report_kick(s->startupTrace))
        N1C_LOG("ws-startup kick ordinal=%u session=%u slot=%u begin_us=%llu issued_us=%llu seq=%llu",
            s->startupTrace.ordinal, s->id, s->slot, (unsigned long long)s->startupTrace.kickBeginUs,
            (unsigned long long)s->startupTrace.kickEndUs, (unsigned long long)s->startupTrace.kickSeq);
    sess_unlock(s);
    return rc;
}

IOReturn n1c_wait(const N1cRef &ref, uint64_t target, uint64_t timeoutNs, uint64_t out[3]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    Session *s = sess_peek(ref);
    if (s == nullptr) return kIOReturnNotReady;
    if (sess_poisoned(s)) return kIOReturnAborted;   // (G2) a poisoned session's fences are failed
    if (uq_queue_space(s)) return uq_wait(s, target, timeoutNs, out);   // (C5 / K2) its own queue's seqnos (949: also while its queue is parked)
    uint64_t res = 0;
    uint64_t em = emitted_now();
    const uint32_t rrc = n48native::g2::own_wait_resolve(target, em, __atomic_load_n(&s->emitted, __ATOMIC_ACQUIRE), &res);   // LAST = this session's own last seqno
    if (rrc != kOk) return (IOReturn)rrc;
    const uint64_t to = wait_timeout_ns(timeoutNs);
    const uint64_t start = now_ns();
    uint64_t re = 0;
    for (;;) {
        em = emitted_now();
        re = retired_now(em);
        if (sess_poisoned(s)) return kIOReturnAborted;
        if (res == 0ull || re >= res) { out[0] = 0; out[1] = re; out[2] = em; return kIOReturnSuccess; }
        if (hung_now()) return kIOReturnAborted;
        const uint64_t el = now_ns() - start;
        if (el >= to) break;
        wait_relax(el);   // (C3c-1) was IODelay(1) for 5 ms, then IOSleep(1)
    }
    if (hang_poll()) return kIOReturnTimeout;                // this call's wait detected the hang
    if (sess_poisoned(s)) return kIOReturnAborted;           // This call's stall named the caller guilty
    out[0] = 1; out[1] = re; out[2] = em;
    return kIOReturnSuccess;
}

// ---- ABI 1.1: native scanout --------------------------------------------------------------------------------------------
// Lock order: the session lock, gCliLock, then the scanout lock inside n48dcn::scan*. Acquire / Register / Release take gCliLock (they touch the session's
// pins, and a racing close must not leave the plane taken); Query / Present / Status take only the scanout lock (a Present in flight either
// happened before the close's restore, which covers it, or is refused after it). 0.0.627 (G2), switch ON: one session holds the plane (gScanOwner);
// another session's Acquire is ExclusiveAccess and its Register / Present / Release are NotPermitted. Query and Status stay readable by all.
static inline bool scan_foreign(const Session *s) {
    if (!multi_on()) return false;
    const uint32_t o = __atomic_load_n(&gScanOwner, __ATOMIC_ACQUIRE);
    return o != 0u && o != s->id;
}
IOReturn n1c_scan_query(const N1cRef &ref, n48n_scan_query *out) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    return (IOReturn)n48dcn::scanQuery(out);
}
IOReturn n1c_scan_acquire(const N1cRef &ref, uint64_t flags, uint64_t out[2]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    if (flags != 0ull) return kIOReturnBadArgument;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;   // closed while we waited for the lock
    IOLockLock(gCliLock);
    IOReturn rc = kIOReturnExclusiveAccess;
    if (!scan_foreign(s) && !s->dpPause.attached) {
        rc = (IOReturn)n48dcn::scanAcquire(out, s->id);   // The session id lets a row-120 hold be Acquired
        if (rc == kIOReturnSuccess && multi_on()) __atomic_store_n(&gScanOwner, s->id, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gCliLock);
    sess_unlock(s);
    return rc;
}
IOReturn n1c_scan_register(const N1cRef &ref, const n48n_scan_reg *in, uint64_t out[2]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    if (in->reserved0 != 0u) return kIOReturnBadArgument;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;   // closed while we waited for the lock
    IOLockLock(gCliLock);
    IOReturn rc = kIOReturnSuccess;
    do {
        if (scan_foreign(s)) { rc = kIOReturnNotPermitted; break; }
        if (s->dpPause.attached) { rc=kIOReturnBusy; break; } // registration frozen for protocol lifetime
        if (!id_live(s->boUsed, N48N_MAX_BOS - 1, in->handle)) { rc = kIOReturnNotFound; break; }
        Bo &b = s->bo[in->handle];
        if (b.kind == kBoHost) { rc = kIOReturnNotPermitted; break; }   // System pages of the caller are never a scanout slot (HUBP flips VRAM only)
        const uint32_t gen = n48dcn::scanGeneration();
        if (b.pinMask != 0u && b.pinGen != gen) b.pinMask = 0u;                // a pin of an acquisition that has ended is stale
        uint64_t o2[2] = { 0, 0 };
        const uint32_t r = n48dcn::scanRegister(b.kind == kBoVis, b.mc, b.size, in->offset, in->pitch_bytes, in->width, in->height, in->format, o2);
        if (r != kOk) { rc = (IOReturn)r; break; }
        b.pinMask = (uint8_t)(b.pinMask | (1u << (o2[0] & 7u))); b.pinGen = gen;   // recorded under gCliLock, released in bo_release / close / Release
        if (o2[0]<3u) { auto &slot=s->dpStaging[o2[0]];
            slot.reg=*in; slot.generation=gen; slot.mc=o2[1]; }
        out[0] = o2[0]; out[1] = o2[1];
    } while (false);
    IOLockUnlock(gCliLock);
    sess_unlock(s);
    return rc;
}
IOReturn n1c_scan_present(const N1cRef &ref, uint64_t slot, uint64_t flags, uint64_t out[3]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    Session *p = sess_peek(ref);
    if (p == nullptr) return kIOReturnNotReady;
    if (!n48native::dppath::present_needs_lock(dp_producer_enabled(), __atomic_load_n(&p->dpPause.attached, __ATOMIC_ACQUIRE))) {
        // 0.0.672's lock-free present: no session lock, no gCliLock. A BoFree waiting for the GPU under the session lock must not stall
        // the main present (Metal's one present queue carries the HDMI presents too). No pause exists before ATTACH.
        if (scan_foreign(p)) return kIOReturnNotPermitted;
        return (IOReturn)n48dcn::scanPresent(slot, flags, out);
    }
    Session *s = sess_lock(ref,true);
    if (s == nullptr) return kIOReturnNotReady;
    IOLockLock(gCliLock);
    const bool paused=s->dpPause.attached && s->dpPause.m.phase != N48DP_IDLE && s->dpPause.m.phase != N48DP_RESUMED;
    const IOReturn rc=scan_foreign(s) ? kIOReturnNotPermitted : paused ? kIOReturnBusy : (IOReturn)n48dcn::scanPresent(slot, flags, out);
    IOLockUnlock(gCliLock); sess_unlock(s); return rc;
}
// Selector 24 with instance 0 = "the main DisplayPort monitor's slot `slot` holds ARGB2101010 / ARGB8888" (flags = 0x100 | 1 for
// 10 bpc). The Vulkan library's exported calls pass selectors 22..26 through unchanged but refuse a flag on selector 12 and on the DP frame
// request, so the bundle notes the format here before the Present. Same admission as a Present; no register is touched.
IOReturn n1c_scan_slot_format(const N1cRef &ref, uint64_t slot, uint64_t flags, uint64_t out[3]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;
    Session *p = sess_peek(ref);
    if (p == nullptr) return kIOReturnNotReady;
    if (scan_foreign(p)) return kIOReturnNotPermitted;
    return (IOReturn)n48dcn::scanSlotFormat(slot, flags, out);
}
IOReturn n1c_scan_status(const N1cRef &ref, n48n_scan_status *out) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    n48disp_m6_flush();   // The DP's 1 s keep-alive also flushes a deferred table publish (instance 2 may never be acquired); inert unless both latches are ON
    return (IOReturn)n48dcn::scanStatus(out);
}
IOReturn n1c_scan_release(const N1cRef &ref, uint64_t out[2]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;   // closed while we waited for the lock
    IOLockLock(gCliLock);
    IOReturn rc = kIOReturnSuccess;
    if (scan_foreign(s)) rc = kIOReturnNotPermitted;
    else {
        uint64_t r[2] = { 1, 0 };
        scan_teardown(s, "ScanoutRelease", r);                                     // idempotent; the verdict is the restore's own
        if (multi_on() && !s->dpPause.attached) __atomic_store_n(&gScanOwner, 0u, __ATOMIC_RELEASE);
        out[0] = r[0]; out[1] = r[1];
    }
    IOLockUnlock(gCliLock);
    sess_unlock(s);
    return rc;
}

// Private producer protocol: all operations are memory-only. CAP=0 in this tree.
IOReturn n1c_dp_pause_control(const N1cRef &ref, uint64_t op, const n48dp_msg *in, n48dp_msg *out, IOService *provider) {
    if (!in || !out || in->reserved || op>N48DP_RELEASE) return kIOReturnBadArgument;
    bzero(out,sizeof *out);
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref,n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;
    if (op==N48DP_CAPS) { out->flags=dp_producer_enabled() ? N48DP_CAP_PROTOCOL : 0; return kIOReturnSuccess; }
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock); IOReturn rc=kIOReturnNotPermitted;
    if (!scan_foreign(s) && !s->dpClosing) {
        n48dp_gate_check(&s->dpPause,now_ns(),n48dcn::scanGeneration());
        if (op==N48DP_ATTACH) {
            if (provider && dp_pause_registration_known(s) && gDpProducerEpoch!=UINT64_MAX && !dp_pause_cpu_unknown(s) && n48dp_gate_attach(&s->dpPause,gDpProducerEpoch+1,s->id,n48dcn::scanGeneration())) {
                ++gDpProducerEpoch; provider->retain(); s->dpProvider=provider; rc=kIOReturnSuccess;
            }
        } else if (s->dpPause.attached && n48dp_identity(&s->dpPause.m,in)) {
            if (op==N48DP_POLL) rc=kIOReturnSuccess;
            else if (op==N48DP_ACK && n48dp_gate_ack(&s->dpPause,in)) {
                s->dpDrainRequest=s->dpPause.m.request;
                s->dpDrainSeq=emitted_now(); // session lock excludes an unfinished Submit from this producer
                s->dpDrainProven=false;      // C2c
                rc=kIOReturnSuccess;
            }
            else if ((op==N48DP_FAULT || op==N48DP_RELEASE) && n48dp_token(&s->dpPause.m,in)) {
                dp_pause_retain(s,op==N48DP_RELEASE ? N48DP_F_RELEASE : in->fault); rc=kIOReturnSuccess;
            }
        }
        if (s->dpPause.m.fault) dp_pause_retain(s,s->dpPause.m.fault);
        *out=s->dpPause.m;
    }
    IOLockUnlock(gCliLock); sess_unlock(s); return rc;
}
// Internal owner discovery: no guessing a WindowServer slot or accepting a user token.
IOReturn n1c_dp_pause_owner(uint32_t generation,N1cRef *ref,n48dp_msg *owner) {
    if(!ref||!owner)return kIOReturnBadArgument;
    *ref={};*owner={};
    if(!dp_producer_enabled())return kIOReturnUnsupported;
    unsigned found=0, wsCount=0, diagCount=0;
    struct OwnerDiag { uint32_t slot, id, mask, fault; uint64_t generation; } diag[kMaxSessions]{};
    for(uint32_t i=0;i<kMaxSessions;++i){
        Session *candidate=slot_ptr(i);if(!candidate)continue;
        N1cRef r{i,__atomic_load_n(&candidate->id,__ATOMIC_ACQUIRE)};
        Session *s=sess_lock(r,true);if(!s)continue;
        IOLockLock(gCliLock);
        if(s->ws&&!scan_foreign(s)&&!s->dpClosing&&s->dpProvider&&s->dpPause.attached&&
           !s->dpPause.m.fault&&s->dpPause.m.generation==generation&&
           dp_pause_registration_known(s)&&!dp_pause_cpu_unknown(s)){
            // Conservative even if another candidate later makes discovery
            // ambiguous: once exported, this session never uses idle detach.
            s->dpOwnerExported=true;
            ++found;*ref=r;*owner=s->dpPause.m;
        }
        if(s->ws){
            ++wsCount;
            uint32_t mask=(scan_foreign(s)?1u:0u)|(s->dpClosing?2u:0u)|(!s->dpProvider?4u:0u)|
                (!s->dpPause.attached?8u:0u)|(s->dpPause.m.fault?16u:0u)|
                (s->dpPause.m.generation!=generation?32u:0u)|
                (!dp_pause_registration_known(s)?64u:0u)|(dp_pause_cpu_unknown(s)?128u:0u);
            diag[diagCount++]={i,s->id,mask,s->dpPause.m.fault,s->dpPause.m.generation};
        }
        IOLockUnlock(gCliLock);sess_unlock(s);
    }
    if(found!=1){
        N1C_LOG("DP120 owner refused: found %u ws %u requested-generation %u",found,wsCount,generation);
        // Snapshot captured under locks; log only after releasing all session/client locks.
        // mask:1 foreign,2 closing,4 no provider,8 unattached,16 fault,
        // 32 generation,64 incomplete/stale registration,128 CPU alias.
        for(unsigned i=0;i<diagCount;++i)N1C_LOG("DP120 owner candidate: slot %u id %u mask 0x%x generation %llu fault %u",
            diag[i].slot,diag[i].id,diag[i].mask,(unsigned long long)diag[i].generation,diag[i].fault);
        *ref={};*owner={};return kIOReturnNotReady;
    }
    return kIOReturnSuccess;
}
// ACK proves tracked Metal copies completed; the native WB fence independently
// proves commands published before ACK retired. Same-session raw submissions
// stay blocked after ACK until a kernel snapshot is sealed AND measured as the
// actual held scanout. Later rendering does not move this completion watermark.
bool n1c_dp_pause_drained(const N1cRef&ref,const n48dp_msg&owner) {
    if(!dp_producer_enabled())return false;
    Session *s=sess_lock(ref,true);if(!s)return false;
    IOLockLock(gCliLock);
    bool ok=s->ws&&!scan_foreign(s)&&!s->dpClosing&&s->dpProvider&&
        s->dpPause.attached&&!s->dpPause.m.fault&&s->dpPause.m.phase==N48DP_ACKED&&
        n48dp_token(&s->dpPause.m,&owner)&&s->dpDrainRequest==owner.request&&
        owner.generation==n48dcn::scanGeneration()&&dp_pause_registration_known(s)&&
        !dp_pause_cpu_unknown(s)&&!hung_now()&&!sess_poisoned(s)&&gCtx&&gCtx->cp.wb_cpu;
    // NOT refused while an automatic recovery runs. The live DP cursor calls this on every step (dcn/navi48_dp_cursor_runtime.inc
    // step()) and treats `false` as fatal: at 15:35 / 15:43 / 15:48 on 0.0.811 the ~18 ms of the MES RESET made the cursor fault the
    // display pair and send FAULT 3 (GPU_UNKNOWN) to the producer - the recovery itself had worked. The proof below needs no such
    // guard: `retired` is read before the window, a recovery publishes its window before the RESET, and a proven drain stays proven.
    if(ok){sysmem_rmb();const uint64_t retired=*seq_slot();
        ok=retired!=UINT64_MAX&&retired>=s->dpDrainSeq&&dp_drain_ok(s,retired);}   // (C2c) was the sticky flag
    IOLockUnlock(gCliLock);sess_unlock(s);return ok;
}
bool n1c_dp_pause_diagnose(const N1cRef &ref,const n48dp_msg &owner,N1cDpPauseDiag *out) {
    if (!out) return false;
    *out={}; out->retired=UINT64_MAX;
    Session *s=sess_lock(ref,true); if (!s) return false;
    IOLockLock(gCliLock);
    N1cDpPauseDiag d{};
    d.phase=s->dpPause.m.phase; d.fault=s->dpPause.m.fault;
    d.liveGeneration=n48dcn::scanGeneration();
    d.generation=s->dpPause.m.generation; d.request=s->dpPause.m.request;
    d.drainRequest=s->dpDrainRequest; d.drainSeq=s->dpDrainSeq;
    d.emitted=emitted_now(); d.retired=UINT64_MAX;
    d.mask=kN1cDpDiagSessionValid;
    if (s->ws) d.mask|=kN1cDpDiagWindowServer;
    if (n48dp_token(&s->dpPause.m,&owner)) d.mask|=kN1cDpDiagTokenValid;
    if (owner.generation==d.liveGeneration) d.mask|=kN1cDpDiagGenerationValid;
    if (s->dpPause.attached) d.mask|=kN1cDpDiagAttached;
    if (s->dpClosing) d.mask|=kN1cDpDiagClosing;
    if (s->dpProvider) d.mask|=kN1cDpDiagProvider;
    if (dp_pause_registration_known(s)) d.mask|=kN1cDpDiagRegistrationKnown;
    if (dp_pause_cpu_unknown(s)) d.mask|=kN1cDpDiagCpuAlias;
    if (hung_now()) d.mask|=kN1cDpDiagHung;
    if (sess_poisoned(s)) d.mask|=kN1cDpDiagPoisoned;
    if (__atomic_load_n(&gRecovering,__ATOMIC_ACQUIRE)) d.mask|=kN1cDpDiagRecovering;
    if (dp_recovery_seen()) d.mask|=kN1cDpDiagRecoverySeen;   /* 0.0.810: a recovery happened this boot (no longer blocking by itself) */
    if (s->dpDrainRequest==owner.request) d.mask|=kN1cDpDiagDrainRequestValid;
    // Read the owner directly: scan_foreign()/dp_producer_enabled() can lazily
    // latch boot policy, whereas this diagnostic must have no policy side effects.
    const uint32_t scanOwner=__atomic_load_n(&gScanOwner,__ATOMIC_ACQUIRE);
    if (scanOwner && scanOwner!=s->id) d.mask|=kN1cDpDiagScanOwnerMismatch;
    if (s->dpPause.retained) d.mask|=kN1cDpDiagRetained;
    if (gCtx && gCtx->cp.wb_cpu) {
        d.mask|=kN1cDpDiagWbMapped;
        sysmem_rmb(); d.retired=*seq_slot(); // mapped writeback memory, no MMIO
        if (d.retired!=UINT64_MAX) d.mask|=kN1cDpDiagWbValid;
        // Preserve a recovery observed on either side of the WB sample.
        if (__atomic_load_n(&gRecovering,__ATOMIC_ACQUIRE)) d.mask|=kN1cDpDiagRecovering;
        if (dp_recovery_seen()) d.mask|=kN1cDpDiagRecoverySeen;   /* 0.0.810: a recovery happened this boot (no longer blocking by itself) */
    }
    IOLockUnlock(gCliLock); sess_unlock(s);
    *out=d; return true;
}
IOReturn n1c_dp_pause_request(const N1cRef &ref, const n48dp_msg *owner, uint64_t deadlineNs, n48dp_msg *out) {
    if (!owner || !out) return kIOReturnBadArgument;
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock);
    n48dp_gate_check(&s->dpPause,now_ns(),n48dcn::scanGeneration());
    const bool ok=!scan_foreign(s) && !s->dpClosing && s->dpProvider && n48dp_gate_request(&s->dpPause,owner,now_ns(),deadlineNs,dp_pause_cpu_unknown(s));
    if (s->dpPause.m.fault) dp_pause_retain(s,s->dpPause.m.fault);
    *out=s->dpPause.m; IOLockUnlock(gCliLock); sess_unlock(s); return ok ? kIOReturnSuccess : kIOReturnNotReady;
}
IOReturn n1c_dp_pause_resume(const N1cRef &ref, const n48dp_msg *owner, n48dp_msg *out) {
    if (!owner || !out) return kIOReturnBadArgument;
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock);
    n48dp_gate_check(&s->dpPause,now_ns(),n48dcn::scanGeneration());
    const bool ok=!scan_foreign(s) && !s->dpClosing && s->dpProvider && n48dp_gate_resume(&s->dpPause,owner);
    if (s->dpPause.m.fault) dp_pause_retain(s,s->dpPause.m.fault);
    *out=s->dpPause.m; IOLockUnlock(gCliLock); sess_unlock(s); return ok ? kIOReturnSuccess : kIOReturnNotReady;
}


// Read-only snapshot of whole primary allocations, never just the current half.
// The attached session freezes primary registration/free/map; these ranges remain
// retained through errors/close. This is NOT proof of raw GPU write isolation.
IOReturn n1c_dp_protected_ranges(const N1cRef &ref,const n48dp_msg &owner,
                                 N1cDpRange out[3],uint32_t *count) {
    if (!out || !count) return kIOReturnBadArgument;
    bzero(out,sizeof(N1cDpRange)*3u); *count=0;
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock); IOReturn rc=kIOReturnNotReady;
    N1cDpRange ranges[3] {}; uint32_t n=0;
    do {
        n48dp_gate_check(&s->dpPause,now_ns(),n48dcn::scanGeneration());
        if (!s->ws || scan_foreign(s) || s->dpClosing || !s->dpProvider ||
            !s->dpPause.attached || s->dpPause.retained || s->dpPause.m.fault ||
            !n48dp_token(&s->dpPause.m,&owner) ||
            owner.generation!=n48dcn::scanGeneration() ||
            !dp_pause_registration_known(s) || dp_pause_cpu_unknown(s)) break;
        bool bad=false;
        for (uint32_t h=1; h<N48N_MAX_BOS && !bad; ++h) {
            if (!s->boUsed[h] || !s->bo[h].pinMask) continue;
            const Bo &b=s->bo[h];
            // Primary/HDMI sharing is not an isolated writer surface. A single
            // primary BO may still legitimately contain all three primary slots.
            if (b.kind!=kBoVis || b.vmd || b.pinMask1 || b.pinMask2 ||
                !b.mc || !b.size || b.size>UINT64_MAX-b.mc || n>=3u) { bad=true; break; }
            for (uint32_t j=1; j<N48N_MAX_BOS; ++j) {
                if (j==h || !s->boUsed[j]) continue;
                const Bo &other=s->bo[j];
                if (other.kind!=kBoVis && other.kind!=kBoHi) continue;
                if (!other.mc || !other.size || other.size>UINT64_MAX-other.mc ||
                    (b.mc<other.mc+other.size && other.mc<b.mc+b.size)) { bad=true; break; }
            }
            if (!bad) ranges[n++]={b.mc,b.size};
        }
        if (bad || !n) break;
        for (uint32_t i=0; i<n; ++i) out[i]=ranges[i];
        *count=n; rc=kIOReturnSuccess;
    } while(false);
    if (s->dpPause.m.fault) dp_pause_retain(s,s->dpPause.m.fault);
    IOLockUnlock(gCliLock); sess_unlock(s); return rc;
}


// ---- Private frozen primary image: SOURCE ONLY, no public selector/activation. ----
static bool dp_snapshot_overlap(uint64_t a,uint64_t n,uint64_t b,uint64_t z) {
    if (!n || !z) return false;
    if (n>UINT64_MAX-a || z>UINT64_MAX-b) return true;
    return a<b+z && b<a+n;
}
static bool dp_snapshot_exact(const N1cDpSnapshot &a,const N1cDpSnapshot &b) {
    return a.range.mc==b.range.mc && a.range.bytes==b.range.bytes && a.sourceMC==b.sourceMC &&
        a.imageBytes==b.imageBytes && a.copyNonce==b.copyNonce && a.epoch==b.epoch &&
        a.session==b.session && a.request==b.request && a.generation==b.generation &&
        a.pitch==b.pitch && a.width==b.width && a.height==b.height;
}
// ACK ownership and a valid mapped WB sample, under session -> gCliLock.
// A valid sample may still precede dpDrainSeq: this permits only quiet pre-
// activation STATUS, not allocation/copy/activation or a frame submission.
// No Submit, GPU recovery or mapping is invoked here.
// (C2b/C2c) live = a call of the running 160 Hz output (frame owner, PRESENT / STATUS, cursor): it is admitted while an
// automatic recovery runs (the ring wait and the proof window keep it safe); transition steps (snapshot, prepare, activate,
// drain, abort, return) still refuse while one runs. The sticky flag is gone (dp_snapshot_owner_locked checks the drain proof).
static bool dp_pause_acked_owner_locked(Session *s,const n48dp_msg &owner,uint64_t *retired,bool live=false) {
    if (retired) *retired=UINT64_MAX;
    n48dp_gate_check(&s->dpPause,now_ns(),n48dcn::scanGeneration());
    // The pause deadline bounds preparation, copying and physical activation;
    // after successful activation ordinary rendering may continue indefinitely.
    if (s->dpPause.attached && s->dpPause.m.phase==N48DP_ACKED && s->dpSnapshot.state!=4u &&
        (s->dpAbort.state==1u ? now_ns()/1000u>=s->dpAbort.endUs :
         (!s->dpPause.m.deadline_ns || now_ns()>=s->dpPause.m.deadline_ns))) dp_pause_retain(s,N48DP_F_TIMEOUT);
    bool ok=s->ws && !scan_foreign(s) && !s->dpClosing && s->dpProvider &&
        s->dpPause.attached && !s->dpPause.retained && !s->dpPause.m.fault &&
        s->dpPause.m.phase==N48DP_ACKED && n48dp_token(&s->dpPause.m,&owner) &&
        s->dpPause.m.session==s->id && s->dpPause.m.epoch && s->dpPause.m.request &&
        s->dpDrainRequest==owner.request && owner.generation==n48dcn::scanGeneration() &&
        dp_pause_registration_known(s) && !dp_pause_cpu_unknown(s) &&
        !hung_now() && !sess_poisoned(s) &&
        (live || !__atomic_load_n(&gRecovering,__ATOMIC_ACQUIRE)) && gCtx && gCtx->dev && gCtx->cp.wb_cpu;
    if (ok) { sysmem_rmb(); const uint64_t re=*seq_slot();
        ok=re!=UINT64_MAX &&
            (live || !__atomic_load_n(&gRecovering,__ATOMIC_ACQUIRE));
        if (ok && retired) *retired=re; }
    if (s->dpPause.m.fault) dp_pause_retain(s,s->dpPause.m.fault);
    return ok;
}
// All snapshot/moving-frame operations retain the original strict ACK fence.
static bool dp_snapshot_owner_locked(Session *s,const n48dp_msg &owner,bool live=false) {
    uint64_t retired=UINT64_MAX;
    return dp_pause_acked_owner_locked(s,owner,&retired,live) && retired>=s->dpDrainSeq && dp_drain_ok(s,retired);
}
static bool dp_drain_ok(Session *s, uint64_t retired) {
    const bool ok=n48late::drain_ok(s->dpDrainProven, dp_amb_window(), retired, s->dpDrainSeq);
    if (ok) s->dpDrainProven=true;
    return ok;
}
#include "native_dp_abort.inc"
static bool dp_snapshot_active_locked(Session *s) {
    if (s->dpFrames.state==6u) return dp_frame_returned_locked(s);
    if (s->dpFrames.state==5u) return dp_frame_return_owned_locked(s);
    if (s->dpFrames.state>=3u) return dp_frame_active_locked(s);
    if (s->dpSnapshot.state!=4u) return false;
    const N1cDpSnapshot &q=s->dpSnapshot.info;
    const bool ok=dp_snapshot_owner_locked(s,s->dpPause.m) && q.epoch==s->dpPause.m.epoch &&
        q.session==s->id && q.request==s->dpPause.m.request &&
        q.generation==s->dpPause.m.generation && s->dpSnapshot.holdToken &&
        n48dcn::scanDpSnapshotCurrent(q.generation,s->dpSnapshot.holdToken,q.range.mc,q.pitch,q.width,q.height);
    if (!ok) { s->dpSnapshot.state=5u; dp_pause_retain(s,N48DP_F_GPU_UNKNOWN); }
    return ok;
}
static bool dp_snapshot_fence_refused(const Session *s,uint32_t handle,uint32_t off) {
    if (!s->dpPause.attached) return false;
    const Bo &b=s->bo[handle];
    if(gDpCursorStorage.held&&(b.kind==kBoVis||b.kind==kBoHi)&&
       (off>UINT64_MAX-b.mc||dp_snapshot_overlap(b.mc+off,8u,gDpCursorStorage.info.range.mc,gDpCursorStorage.info.range.bytes)))return true;
    if (b.pinMask) return true; // never turn a primary slot into a kernel-written user fence
    if (s->dpFrames.state && (b.kind==kBoVis || b.kind==kBoHi)) {
        for (unsigned i=0;i<3;++i) if (off>UINT64_MAX-b.mc || dp_snapshot_overlap(b.mc+off,8u,
            s->dpFrames.info.range[i].mc,s->dpFrames.info.range[i].bytes)) return true;
    }
    return s->dpSnapshot.state && (b.kind==kBoVis || b.kind==kBoHi) &&
        (off>UINT64_MAX-b.mc || dp_snapshot_overlap(b.mc+off,8u,
            s->dpSnapshot.info.range.mc,s->dpSnapshot.info.range.bytes));
}
// Allocation uses the existing globally locked pool; all its reservations remain
// exclusive. These explicit cross-checks also catch malformed/colliding metadata
// before a byte is written. PT reserve, parked root, GART/PDB and CP WB/rings are
// never valid private image memory. No client map/root/handle is created.
// roadmap-4k160 827: one retained buffer of a finished round, if any fits (gCliLock held). The entry leaves the spare list
// before the caller's disjointness check, so that check never sees the buffer overlapping itself.
// roadmap-4k160 838: THE BOOT RESERVE. The first 60 -> 160 transaction of a boot needs three private frame buffers (the snapshot
// and two more, 15360 x 2160 bytes each) from the VISIBLE pool, in which WindowServer places its own buffers first. With a larger
// drawing size selected at boot (RDNA4FB 0.0.16 + Metal 44) that allocation failed 80 s after the start (n1c_dp_frame_prepare,
// "frames state 4"), the producer was retained and the DP desktop froze. The three buffers are therefore taken at the FIRST client
// open of a boot, while the pool holds no client buffer, and handed out exactly like the buffers of a finished round. A buffer that
// was handed out never comes back here (a finished round keeps its buffers in the session's spare list, as before).
static struct { VRAMAllocation a[3]; uint32_t filled, taken; bool tried; } gDpReserve;   // gCliLock
static constexpr uint64_t kDpReserveBytes = 15360ull * 2160ull;
static void dp_pool_stats_log(const char *what) {
    if (!gCtx) return;
    const auto &v = gCtx->gmc.vram_alloc;
    N1C_LOG("dp pool (%s): visible pool %llu MiB free of %llu MiB in %u range(s), largest %llu KiB; free-list nodes %u of %u (splits refused %u, frees dropped %u); reserve filled %u taken %u",
            what, (unsigned long long)(v.bytes_free() >> 20), (unsigned long long)(v.size() >> 20), v.free_ranges(), (unsigned long long)(v.largest_free() >> 10),
            v.nodes_in_use(), v.node_capacity(), v.split_refused(), v.free_dropped(), gDpReserve.filled, gDpReserve.taken);
}
// roadmap-4k160 881: THE SECOND DISPLAY'S SLOT RESERVE (amd/n48_xreserve_pure.h). One block per instance (1 = monitor A, 2 = monitor B),
// exactly what the bundle's pool rule asks for; taken at a client open while the instance's plane is HELD and it was never tried,
// given back at that instance's SCANX_ACQUIRE before the free figure is computed. gCliLock.
static struct { VRAMAllocation a; bool tried; } gXReserve[3];
static void scanx_reserve_fill_locked() {
    if (!gCtx || !gCtx->dev || !gCtx->gmc.vram_alloc.is_inited()) return;
    for (uint32_t inst = 1u; inst <= 2u; ++inst) {
        if (gXReserve[inst].tried) continue;
        const uint64_t slot = n48dcn::scanXSlotBytes(inst);
        if (!slot) continue;                       // no held plane (yet): asked again at the next open
        gXReserve[inst].tried = true;
        const auto &v = gCtx->gmc.vram_alloc;
        const uint64_t need = n48xres::need_bytes(slot);
        if (!n48xres::affordable(need, v.size(), v.bytes_free())) {
            N1C_LOG("scanx reserve (instance %u): NOT taken: need %llu KiB for slot %llu KiB, pool %llu MiB free of %llu MiB", inst, (unsigned long long)(need >> 10), (unsigned long long)(slot >> 10),
                    (unsigned long long)(v.bytes_free() >> 20), (unsigned long long)(v.size() >> 20));
            continue;
        }
        VRAMAllocation a {};
        if (!gCtx->gmc.vram_alloc.alloc(need, 65536u, &a) || a.size < need) {
            if (a.size) gCtx->gmc.vram_alloc.free(a);
            N1C_LOG("scanx reserve (instance %u): NOT taken: the pool refused %llu KiB", inst, (unsigned long long)(need >> 10));
            continue;
        }
        gXReserve[inst].a = a;
        N1C_LOG("scanx reserve (instance %u): %llu KiB kept for the bundle's 3 slots of %llu KiB + margin (pool now %llu MiB free)", inst, (unsigned long long)(a.size >> 10),
                (unsigned long long)(slot >> 10), (unsigned long long)(gCtx->gmc.vram_alloc.bytes_free() >> 20));
    }
}
static void scanx_reserve_release_locked(uint32_t inst) {
    if (inst > 2u || !gCtx || !gXReserve[inst].a.size) return;
    const uint64_t kib = gXReserve[inst].a.size >> 10;
    gCtx->gmc.vram_alloc.free(gXReserve[inst].a);
    gXReserve[inst].a = {};
    N1C_LOG("scanx reserve (instance %u): %llu KiB given back at the acquire (pool now %llu MiB free)", inst, (unsigned long long)kib, (unsigned long long)(gCtx->gmc.vram_alloc.bytes_free() >> 20));
}
static void dp_reserve_fill_locked() {
    if (gDpReserve.tried || !gCtx || !gCtx->dev || !gCtx->gmc.vram_alloc.is_inited() || !dp_producer_enabled()) return;
    gDpReserve.tried = true;
    // A FOREIGN main display has no rate engines, so no 60 -> 160 transaction ever takes these three 4K-sized frames (95 MiB).
    // On a card whose visible pool is 224 MiB (BAR0 256 MiB: RX 9060 XT tester, 28 Nov 2026) they left 112 MiB, the second display's
    // slot reserve was "NOT taken", the bundle's acquire failed closed and WindowServer ran out: garbage on the HDMI monitor.
    if (n48dcn::dpMainForeign() && !((n48dcn::dp4kActive() || (n48dcn::dp4kLevel() >= 1u && n48dcn::dp4kOtgActive4k())) && gCtx->dev->bar0Size >= 512ull * 1024ull * 1024ull)) { dp_pool_stats_log("boot reserve skipped: foreign main display, no rate rounds"); return; }
    for (unsigned i = 0; i < 3u; ++i) {
        VRAMAllocation a {};
        if (!gCtx->gmc.vram_alloc.alloc(kDpReserveBytes, 65536u, &a)) break;
        const uint64_t off = a.gpu_va - gCtx->gmc.vram_start;
        // the same placement rules n1c_dp_frame_prepare applies: 64 KiB aligned and inside the BAR0 window
        if (a.size < kDpReserveBytes || (a.gpu_va & 65535u) || a.gpu_va < gCtx->gmc.vram_start || off > gCtx->dev->bar0Size || a.size > gCtx->dev->bar0Size - off) {
            gCtx->gmc.vram_alloc.free(a); break;
        }
        gDpReserve.a[i] = a; ++gDpReserve.filled;
    }
    dp_pool_stats_log("boot reserve");
}
static bool dp_round_take_locked(Session *s,uint64_t bytes,VRAMAllocation *out) {
    for (unsigned i=0;i<3u;++i) {
        const VRAMAllocation &c=s->dpSpare.a[i];
        if (n48rounds::spare_fits(c.gpu_va,c.size,bytes)) {
            *out=c; s->dpSpare.a[i]={}; if (s->dpSpare.count) --s->dpSpare.count; return true;
        }
    }
    for (unsigned i=0;i<3u;++i) {   // 838: then the boot reserve
        const VRAMAllocation &c=gDpReserve.a[i];
        if (n48rounds::spare_fits(c.gpu_va,c.size,bytes)) { *out=c; gDpReserve.a[i]={}; ++gDpReserve.taken; return true; }
    }
    return false;
}
static bool dp_snapshot_allocation_disjoint(const VRAMAllocation &a) {
    const uint64_t mc=a.gpu_va, bytes=a.size;
    for (unsigned i=0;i<3u;++i) if (gDpReserve.a[i].size && dp_snapshot_overlap(mc,bytes,gDpReserve.a[i].gpu_va,gDpReserve.a[i].size)) return false;   // 838
    if(gDpCursorStorage.held&&dp_snapshot_overlap(mc,bytes,gDpCursorStorage.info.range.mc,gDpCursorStorage.info.range.bytes))return false;
    if (!mc || !bytes || bytes>UINT64_MAX-mc || !gCtx || !gCtx->dev ||
        mc<gCtx->gmc.vram_start || mc-gCtx->gmc.vram_start>gCtx->dev->bar0Size ||
        bytes>gCtx->dev->bar0Size-(mc-gCtx->gmc.vram_start)) return false;
    for (uint32_t k=0; k<kMaxSessions; ++k) {
        const Session *t=slot_ptr(k); if (!t) continue;
        for (uint32_t h=1; h<N48N_MAX_BOS; ++h) if (t->boUsed[h]) {
            const Bo &b=t->bo[h];
            if ((b.kind==kBoVis || b.kind==kBoHi) && dp_snapshot_overlap(mc,bytes,b.mc,b.size)) return false;
        }
        if (t->dpSnapshot.state && dp_snapshot_overlap(mc,bytes,t->dpSnapshot.info.range.mc,t->dpSnapshot.info.range.bytes)) return false;
        if (t->dpFrames.state) for (unsigned i=0;i<3;++i)
            if (dp_snapshot_overlap(mc,bytes,t->dpFrames.info.range[i].mc,t->dpFrames.info.range[i].bytes)) return false;
        for (unsigned i=0;i<3;++i)   // 827: a retained buffer still in the spare list (the one being taken was removed first)
            if (t->dpSpare.a[i].size && dp_snapshot_overlap(mc,bytes,t->dpSpare.a[i].gpu_va,t->dpSpare.a[i].size)) return false;
    }
    for (uint32_t k=0; k<gPtN; ++k) if (dp_snapshot_overlap(mc,bytes,gPt[k].gpu_va,gPt[k].size)) return false;
    if (gPark.have && dp_snapshot_overlap(mc,bytes,gPark.a.gpu_va,gPark.a.size)) return false;
    for (unsigned i=0; i<2; ++i) if (gD2Held[i])
        for (unsigned j=0; j<2; ++j) if (dp_snapshot_overlap(mc,bytes,gD2Buf[i][j].gpu_va,gD2Buf[i][j].size)) return false;
    return !dp_snapshot_overlap(mc,bytes,gCtx->gmc.gart_pt_bus,gCtx->gmc.gart_pt_size) &&
        !dp_snapshot_overlap(mc,bytes,gCtx->gmc.pdb0_mc,gCtx->gmc.pdb0_active ? 4096u : 0u) &&
        !dp_snapshot_overlap(mc,bytes,gCtx->cp.ring_bus,gCtx->cp.ring_sys.size) &&
        !dp_snapshot_overlap(mc,bytes,gCtx->cp.mqd_bus,gCtx->cp.mqd_sys.size) &&
        !dp_snapshot_overlap(mc,bytes,gCtx->cp.wb_bus,gCtx->cp.wb_sys.size);
}
#include "native_dp_cursor.inc"
#include "native_d2_cursor.inc"   // The second display's hardware cursor storage

IOReturn n1c_dp_snapshot_prepare(const N1cRef &ref,const n48dp_msg &owner,uint64_t sourceMC,
                                 uint32_t pitch,uint32_t width,uint32_t height,N1cDpSnapshot *out) {
    if (!out) return kIOReturnBadArgument; *out={};
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    // The trusted copy helper and captured primary layout are exactly this image.
    if (width!=3840u || height!=2160u || pitch!=15360u || (sourceMC&255u)) return kIOReturnBadArgument;
    const uint64_t imageBytes=(uint64_t)pitch*height;
    if (!sourceMC || imageBytes>UINT64_MAX-sourceMC) return kIOReturnBadArgument;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock); IOReturn rc=kIOReturnNotReady;
    do {
        if (!dp_snapshot_owner_locked(s,owner) || s->dpSnapshot.state || gDpSnapshotNonce==UINT64_MAX ||
            !gCtx->gmc.vram_alloc.is_inited()) break;
        unsigned sources=0;
        for (uint32_t h=1; h<N48N_MAX_BOS; ++h) if (s->boUsed[h] && s->bo[h].pinMask) {
            const Bo &b=s->bo[h];
            if (b.kind==kBoVis && !b.vmd && !b.pinMask1 && !b.pinMask2 && b.size<=UINT64_MAX-b.mc &&
                sourceMC>=b.mc && sourceMC-b.mc<=b.size && imageBytes<=b.size-(sourceMC-b.mc)) ++sources;
        }
        if (sources!=1u) break;
        VRAMAllocation a{};
        if (!dp_round_take_locked(s,imageBytes,&a) &&   // 827: a buffer of the finished round first
            !gCtx->gmc.vram_alloc.alloc(imageBytes,65536u,&a)) { dp_pool_stats_log("snapshot allocation FAILED"); rc=kIOReturnNoMemory; break; }
        // Even a malformed allocator result is retained, never freed/reused after
        // it may have overlapped an existing owner. No copy is attempted here.
        const bool valid=a.size>=imageBytes && !(a.gpu_va&65535u) && dp_snapshot_allocation_disjoint(a);
        s->dpSnapshot.allocation=a;
        s->dpSnapshot.info={{a.gpu_va,a.size},sourceMC,imageBytes,++gDpSnapshotNonce,
            owner.epoch,owner.session,owner.request,(uint32_t)owner.generation,pitch,width,height};
        s->dpSnapshot.state=valid ? 1u : 5u;
        if (!valid) { dp_pause_retain(s,N48DP_F_PROTOCOL); break; }
        *out=s->dpSnapshot.info; rc=kIOReturnSuccess;
    } while(false);
    IOLockUnlock(gCliLock); sess_unlock(s); return rc;
}
IOReturn n1c_dp_snapshot_mark_copy(const N1cRef &ref,const n48dp_msg &owner,const N1cDpSnapshot &snapshot) {
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock);
    const bool ok=dp_snapshot_owner_locked(s,owner) && s->dpSnapshot.state==1u &&
        dp_snapshot_exact(s->dpSnapshot.info,snapshot);
    if (ok) s->dpSnapshot.state=2u; // before any helper write; no release path
    IOLockUnlock(gCliLock); sess_unlock(s); return ok ? kIOReturnSuccess : kIOReturnNotReady;
}
IOReturn n1c_dp_snapshot_seal(const N1cRef &ref,const n48dp_msg &owner,const N1cDpSnapshot &snapshot,
                            const Navi48DpSnapshotCopyReport &proof) {
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock);
    const bool identity=dp_snapshot_exact(s->dpSnapshot.info,snapshot);
    const bool ok=dp_snapshot_owner_locked(s,owner) && identity && s->dpSnapshot.state==2u &&
        proof.sourceMc==snapshot.sourceMC && proof.destMc==snapshot.range.mc &&
        proof.bytes==snapshot.imageBytes && proof.nonce==snapshot.copyNonce &&
        navi48_dp_snapshot_copy_verified(proof);
    if (ok) s->dpSnapshot.state=3u;
    else if (s->dpSnapshot.state>=2u) { s->dpSnapshot.state=5u; dp_pause_retain(s,N48DP_F_GPU_UNKNOWN); }
    IOLockUnlock(gCliLock); sess_unlock(s); return ok ? kIOReturnSuccess : kIOReturnNotReady;
}
IOReturn n1c_dp_snapshot_activate(const N1cRef &ref,const n48dp_msg &owner,const N1cDpSnapshot &snapshot,uint64_t holdToken) {
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock);
    const bool ok=dp_snapshot_owner_locked(s,owner) && s->dpSnapshot.state==3u && holdToken &&
        dp_snapshot_exact(s->dpSnapshot.info,snapshot) &&
        n48dcn::scanDpSnapshotCurrent(snapshot.generation,holdToken,snapshot.range.mc,snapshot.pitch,snapshot.width,snapshot.height);
    if (ok) { s->dpSnapshot.holdToken=holdToken; s->dpSnapshot.state=4u; }
    else if (s->dpSnapshot.state>=2u) { s->dpSnapshot.state=5u; dp_pause_retain(s,N48DP_F_GPU_UNKNOWN); }
    // Keep phase ACKED: no primary copy plan, Present or producer resume occurs.
    IOLockUnlock(gCliLock); sess_unlock(s); return ok ? kIOReturnSuccess : kIOReturnNotReady;
}
bool n1c_dp_snapshot_healthy(const N1cRef &ref,const n48dp_msg &owner,const N1cDpSnapshot &snapshot) {
    if (!dp_producer_enabled()) return false;
    Session *s=sess_lock(ref,true); if (!s) return false;
    IOLockLock(gCliLock);
    const bool ok=dp_snapshot_owner_locked(s,owner) && s->dpSnapshot.state && s->dpSnapshot.state<5u &&
        dp_snapshot_exact(s->dpSnapshot.info,snapshot) &&
        (s->dpSnapshot.state!=4u || dp_snapshot_active_locked(s));
    IOLockUnlock(gCliLock); sess_unlock(s); return ok;
}

// ---- Private moving-frame path. Dormant until the same producer qualifier. ----
static bool dp_frame_pool_exact(const N1cDpFramePool &a,const N1cDpFramePool &b) {
    if (a.epoch!=b.epoch || a.session!=b.session || a.request!=b.request ||
        a.generation!=b.generation || a.pitch!=b.pitch || a.width!=b.width ||
        a.height!=b.height || a.initialSlot!=b.initialSlot || a.reserved || b.reserved) return false;
    for (unsigned i=0;i<3;++i) if (a.range[i].mc!=b.range[i].mc ||
        a.range[i].bytes!=b.range[i].bytes || a.stagingMC[i]!=b.stagingMC[i]) return false;
    return true;
}
static bool dp_frame_staging_known(const Session *s,unsigned slot) {
    if (slot>=3u) return false;
    const auto &c=s->dpStaging[slot]; const auto &r=c.reg;
    if (c.generation!=s->dpPause.m.generation || !id_live(s->boUsed,N48N_MAX_BOS-1,r.handle) ||
        r.reserved0 || r.pitch_bytes!=15360u || r.width!=3840u || r.height!=2160u ||
        r.format!=N48N_SCAN_FMT_ARGB8888) return false;
    const Bo &b=s->bo[r.handle]; const uint64_t bytes=15360ull*2160u;
    return b.kind==kBoVis && !b.vmd && !b.pinMask1 && !b.pinMask2 &&
        b.pinGen==c.generation && (b.pinMask&(1u<<slot)) && r.offset<=b.size &&
        bytes<=b.size-r.offset && r.offset<=UINT64_MAX-b.mc && c.mc==b.mc+r.offset;
}
static bool dp_frame_owner_locked(Session *s) {
    const auto &p=s->dpFrames.info;
    return dp_snapshot_owner_locked(s,s->dpPause.m,true) &&
        p.epoch==s->dpPause.m.epoch && p.session==s->id && p.request==s->dpPause.m.request &&
        p.generation==s->dpPause.m.generation && s->dpFrames.holdToken && s->dpFrames.holdToken<=UINT32_MAX &&
        dp_frame_staging_known(s,0) && dp_frame_staging_known(s,1) && dp_frame_staging_known(s,2);
}
static uint64_t gDpFrameInactiveWhy;   // 804 (A1/K1): why the last dp_frame_active_locked failed (gCliLock): bit 32 state, 33 owner, 34 health; low 32 = health mask
static bool dp_frame_active_locked(Session *s) {
    const bool st=s->dpFrames.state==3u, own=st && dp_frame_owner_locked(s);
    const bool ok=own && n48dcn::scanDpPrivateHealthy(s->dpFrames.info.generation,(uint32_t)s->dpFrames.holdToken);
    if (!ok) {
        gDpFrameInactiveWhy = !st ? (1ull<<32) | s->dpFrames.state : !own ? (1ull<<33) :
            (1ull<<34) | n48dcn::scanDpPrivateHealthMask(s->dpFrames.info.generation,(uint32_t)s->dpFrames.holdToken);
        s->dpFrames.state=4u; dp_pause_retain(s,N48DP_F_GPU_UNKNOWN);
    }
    return ok;
}
#include "navi48_dp_frame_return.inc"
IOReturn n1c_dp_frame_prepare(const N1cRef &ref,const n48dp_msg &owner,
                             const N1cDpSnapshot &snapshot,N1cDpFramePool *out) {
    if (!out) return kIOReturnBadArgument;
    bzero(out,sizeof *out);
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock); IOReturn rc=kIOReturnNotReady;
    do {
        if (!dp_snapshot_owner_locked(s,owner) || s->dpFrames.state ||
            s->dpSnapshot.state!=1u || !dp_snapshot_exact(s->dpSnapshot.info,snapshot)) break;
        unsigned initial=3u;
        for (unsigned i=0;i<3;++i) {
            if (!dp_frame_staging_known(s,i)) { initial=4u; break; }
            if (s->dpStaging[i].mc==snapshot.sourceMC) {
                if (initial!=3u) { initial=4u; break; }
                initial=i;
            }
            for (unsigned j=0;j<i;++j) if (dp_snapshot_overlap(s->dpStaging[i].mc,snapshot.imageBytes,
                s->dpStaging[j].mc,snapshot.imageBytes)) { initial=4u; break; }
            if (initial==4u) break;
        }
        if (initial>=3u) break;
        auto &f=s->dpFrames; f.state=1u;
        auto &p=f.info;
        p.epoch=owner.epoch; p.session=owner.session; p.request=owner.request;
        p.generation=(uint32_t)owner.generation; p.pitch=snapshot.pitch;
        p.width=snapshot.width; p.height=snapshot.height; p.initialSlot=initial;
        p.range[initial]=snapshot.range; f.allocation[initial]=s->dpSnapshot.allocation;
        bool valid=true;
        for (unsigned i=0;i<3;++i) {
            p.stagingMC[i]=s->dpStaging[i].mc;
            if (i==initial) continue;
            VRAMAllocation a{};
            if (!dp_round_take_locked(s,snapshot.imageBytes,&a) &&   // 827
                !gCtx->gmc.vram_alloc.alloc(snapshot.imageBytes,65536u,&a)) { valid=false; break; }
            // Record every reservation even when its metadata is malformed: an
            // uncertain allocation is never returned to the common allocator.
            valid=a.size>=snapshot.imageBytes && !(a.gpu_va&65535u) && dp_snapshot_allocation_disjoint(a);
            f.allocation[i]=a; p.range[i]={a.gpu_va,a.size};
            if (!valid) {   // 838: say which rule failed (835-style silent refusals cost a boot each)
                N1C_LOG("dp frame pool: buffer %u refused: mc 0x%llx size %llu (asked %llu), aligned %d, disjoint %d", i, (unsigned long long)a.gpu_va, (unsigned long long)a.size,
                        (unsigned long long)snapshot.imageBytes, (int)!(a.gpu_va&65535u), (int)(a.size ? dp_snapshot_allocation_disjoint(a) : 0));
                dp_pool_stats_log("frame allocation FAILED");
                break;
            }
        }
        if (!valid) { f.state=4u; dp_pause_retain(s,N48DP_F_GPU_UNKNOWN); break; }
        f.state=2u; *out=p; rc=kIOReturnSuccess;
        dp_pool_stats_log("frame pool ready");
    } while(false);
    IOLockUnlock(gCliLock); sess_unlock(s); return rc;
}
IOReturn n1c_dp_frame_activate(const N1cRef &ref,const n48dp_msg &owner,
                              const N1cDpFramePool &pool,uint64_t holdToken) {
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    Session *s=sess_lock(ref,true); if (!s) return kIOReturnNotReady;
    IOLockLock(gCliLock); n48n_scan_status st{};
    bool ok=dp_snapshot_owner_locked(s,owner) && s->dpSnapshot.state==4u &&
        s->dpFrames.state==2u && holdToken<=UINT32_MAX && holdToken==s->dpSnapshot.holdToken &&
        dp_frame_pool_exact(s->dpFrames.info,pool) &&
        n48dcn::scanDpPrivateHealthy(pool.generation,(uint32_t)holdToken) &&
        n48dcn::scanDpPrivateStatus(pool.generation,(uint32_t)holdToken,&st)==kOk &&
        st.acquired && !st.flags && st.front_slot==pool.initialSlot && st.pending_slot==N48N_SCAN_NO_SLOT;
    for (unsigned i=0;i<3 && ok;++i) ok=st.slot[i].used && st.slot[i].mc==pool.range[i].mc;
    if (ok) { s->dpFrames.holdToken=holdToken; s->dpFrames.state=3u; }
    else if (s->dpFrames.state) { s->dpFrames.state=4u; dp_pause_retain(s,N48DP_F_GPU_UNKNOWN); }
    IOLockUnlock(gCliLock); sess_unlock(s); return ok ? kIOReturnSuccess : kIOReturnNotReady;
}
bool n1c_dp_frame_healthy(const N1cRef &ref,const n48dp_msg &owner,const N1cDpFramePool &pool) {
    if (!dp_producer_enabled()) return false;
    Session *s=sess_lock(ref,true); if (!s) return false;
    IOLockLock(gCliLock);
    const bool ok=n48dp_token(&s->dpPause.m,&owner) && dp_frame_pool_exact(s->dpFrames.info,pool) &&
        dp_frame_active_locked(s);
    IOLockUnlock(gCliLock); sess_unlock(s); return ok;
}
static bool dp_frame_token(const Session *s,const n48dpf_request &in) {
    return in.epoch==s->dpPause.m.epoch && in.session==s->dpPause.m.session &&
        in.generation==s->dpPause.m.generation && in.request==s->dpPause.m.request;
}
static void dp_frame_reply(const Session *s,n48dpf_reply *out) {
    out->caps=N48DPF_CAP_COPY; out->epoch=s->dpPause.m.epoch; out->session=s->dpPause.m.session;
    out->generation=s->dpPause.m.generation; out->request=s->dpPause.m.request;
    out->active=s->dpFrames.state==3u && !s->dpFrames.returnRequested && !s->dpPause.retained && !s->dpPause.m.fault;
    out->fault=s->dpPause.m.fault;
    // Private physical destinations are internal. Flags/IDs still provide the
    // existing front/pending/reusable semantics to the staging-buffer producer.
    out->scan.console_mc=out->scan.plane_mc=out->scan.earliest_mc=0;
    for (unsigned i=0;i<3;++i) out->scan.slot[i].mc=0;
}
static uint32_t gDpFrameBusyLogs; static uint64_t gDpFrameSlotWaits;   // 793 diagnostics, under gCliLock
IOReturn n1c_dp_frame_control(const N1cRef &ref,uint64_t op,const n48dpf_request *in,n48dpf_reply *out) {
    if (!in || !out || in->version!=N48DPF_VERSION || in->size!=sizeof *in ||
        (in->reserved0 & ~1u) || (in->reserved0 && op!=N48DPF_PRESENT) || in->reserved1 || op>N48DPF_PRESENT) return kIOReturnBadArgument;   // PRESENT reserved0 bit 0 = ARGB2101010
    bzero(out,sizeof *out); out->version=N48DPF_VERSION; out->size=sizeof *out;
    const uint64_t t0=now_ns(); uint32_t why=0; uint64_t detail=0;   // 804 (A1/K1)
    if (!sess_hello(ref)) { IOLockLock(gCliLock); dp_frame_notready_log(op,1u,in->slot,in->ticket,0,t0); IOLockUnlock(gCliLock); return kIOReturnNotReady; }
    if (op==N48DPF_CAPS) { out->caps=dp_producer_enabled() ? N48DPF_CAP_COPY : 0; return kIOReturnSuccess; }
    if (!dp_producer_enabled()) return kIOReturnUnsupported;
    if (op==N48DPF_PRESENT && (in->slot>=3u || !in->ticket)) return kIOReturnBadArgument;
    Session *s=sess_lock(ref,true);
    if (!s) { IOLockLock(gCliLock); dp_frame_notready_log(op,2u,in->slot,in->ticket,0,t0); IOLockUnlock(gCliLock); return kIOReturnNotReady; }
    IOLockLock(gCliLock);
    IOReturn rc=kIOReturnNotReady; uint64_t source=0,dest=0,target=0,nonce=0,deadline=0,lease=0,fenceDeadline=0;
    do {
        if (!dp_frame_token(s,*in)) { why=3u; break; }
        if(s->dpAbort.state){
            // Metal31 keeps polling STATUS while paused and after RESUMED.
            // Keep private frames inactive; never fall into the ACK-only path
            // after a successful cancellation. No new copy or present ticket.
            if(dp_abort_owner_locked(s,s->dpPause.m,s->dpAbort.lease,s->dpAbort.state==2u))
                rc=op==N48DPF_STATUS?kIOReturnSuccess:kIOReturnBusy;
            else { why=4u; detail=s->dpAbort.state; }
            break;
        }
        if(s->dpFrames.state==6u){
            if(dp_frame_returned_locked(s))rc=op==N48DPF_STATUS?kIOReturnSuccess:kIOReturnBusy;
            else why=5u;
            break;
        }
        if(s->dpFrames.state==5u){
            if(dp_frame_return_owned_locked(s))rc=op==N48DPF_STATUS?kIOReturnSuccess:kIOReturnBusy;
            else why=6u;
            break;
        }
        if (op==N48DPF_STATUS && s->dpFrames.state<3u) {
            // ACK freezes the watermark, but the final GPU fence can still be
            // in flight. active=0 truthfully means the coordinator has not
            // handed off the private frames; it must not fault the producer.
            // Every ownership/health guard remains, including a valid raw WB.
            if (!dp_pause_acked_owner_locked(s,s->dpPause.m,nullptr) ||
                s->dpSnapshot.state>=5u) { why=7u; detail=s->dpSnapshot.state; break; }
            // Snapshot activation alone does not finish the moving-frame
            // handoff; quiet STATUS must still honor its preparation deadline.
            if (!s->dpPause.m.deadline_ns || now_ns()>=s->dpPause.m.deadline_ns) {
                dp_pause_retain(s,N48DP_F_TIMEOUT); why=7u; detail=1ull<<40; break;
            }
            rc=kIOReturnSuccess;
            break;
        }
        if (!dp_snapshot_owner_locked(s,s->dpPause.m,true) || s->dpFrames.state!=3u) { why=8u; detail=s->dpFrames.state; break; }
        if (!dp_frame_active_locked(s)) { why=9u; detail=gDpFrameInactiveWhy; break; }
        rc=(IOReturn)n48dcn::scanDpPrivateStatus((uint32_t)in->generation,(uint32_t)s->dpFrames.holdToken,&out->scan);
        if (rc!=kIOReturnSuccess) {
            why=10u; detail=((uint64_t)(uint32_t)rc<<32)|n48dcn::scanDpPrivateHealthMask((uint32_t)in->generation,(uint32_t)s->dpFrames.holdToken);
            s->dpFrames.state=4u; dp_pause_retain(s,N48DP_F_GPU_UNKNOWN); break;
        }
        if (op==N48DPF_STATUS) break;
        auto &f=s->dpFrames;
        if(f.returnRequested){rc=kIOReturnBusy;break;}
        // roadmap-4k160 793: live 792 froze when the pointer entered the 160 Hz display. Frames then arrive back to back, the
        // previous flip has not retired yet, so the next slot is still front / pending / not reusable. The early Busy that
        // answered this made metal31 fail the DP output closed (it treats Busy from PRESENT as fatal), after which nothing in
        // the session is freed. Only a concurrent PRESENT, a stale ticket or an unknown slot are refused here; a slot that is
        // merely not free YET is taken by the bounded wait below (same 500 ms deadline, same retire/reusable conditions).
        const bool slotWait=out->scan.slot[in->slot].flags!=N48N_SCANSLOT_REUSABLE ||
            out->scan.front_slot==in->slot || out->scan.pending_slot==in->slot;
        if (f.busy || in->ticket<=f.lastTicket[in->slot] || !out->scan.slot[in->slot].used) {
            if (gDpFrameBusyLogs<16u) { ++gDpFrameBusyLogs;
                N1C_LOG("dp frame PRESENT busy: slot %u ticket %llu last %llu in-flight %u used %u flags %u front %u pending %u",
                    in->slot,(unsigned long long)in->ticket,(unsigned long long)f.lastTicket[in->slot],(unsigned)f.busy,
                    (unsigned)out->scan.slot[in->slot].used,(unsigned)out->scan.slot[in->slot].flags,
                    (unsigned)out->scan.front_slot,(unsigned)out->scan.pending_slot); }
            rc=kIOReturnBusy; break;
        }
        if (slotWait) { ++gDpFrameSlotWaits;
            if (gDpFrameSlotWaits<=8u || !(gDpFrameSlotWaits&1023u))
                N1C_LOG("dp frame PRESENT waits for slot %u (flags %u front %u pending %u); waits so far %llu",
                    in->slot,(unsigned)out->scan.slot[in->slot].flags,(unsigned)out->scan.front_slot,
                    (unsigned)out->scan.pending_slot,(unsigned long long)gDpFrameSlotWaits); }
        if (!dp_frame_staging_known(s,in->slot) || gDpSnapshotNonce==UINT64_MAX || now_ns()>UINT64_MAX-500000000ull) {
            dp_pause_retain(s,N48DP_F_PROTOCOL); f.state=4u; rc=kIOReturnNotReady; why=11u; break;
        }
        f.busy=true; f.busyTicket=in->ticket; f.lastTicket[in->slot]=in->ticket;
        source=f.info.stagingMC[in->slot]; dest=f.info.range[in->slot].mc;
        target=__atomic_load_n(&s->emitted,__ATOMIC_ACQUIRE); // immutable, never chase later HDMI work
        nonce=++gDpSnapshotNonce; deadline=now_ns()+n48late::kFrameDeadlineNs; fenceDeadline=deadline-(n48late::kFrameDeadlineNs-n48late::kFenceBudgetNs); lease=f.holdToken;
    } while(false);
    dp_frame_reply(s,out);
    if (rc==kIOReturnNotReady) dp_frame_notready_log(op,why,in->slot,in->ticket,detail,t0);
    IOLockUnlock(gCliLock); sess_unlock(s);
    if (!nonce) return rc;
    // All waits run on the producer's separate DP queue, with NO native/global
    // locks held. The persistent busy reservation and retained session survive
    // closure or device loss; no subsequent copy can reuse an uncertain slot.
    for (;;) {
        s=sess_lock(ref,true);
        if (!s) { IOLockLock(gCliLock); dp_frame_notready_log(op,12u,in->slot,in->ticket,0,t0); IOLockUnlock(gCliLock); return kIOReturnNotReady; }
        IOLockLock(gCliLock);
        // 804 (A1/K1): the first failed check is named in `detail` (bits 40..47) next to the retired / target sequences.
        // (C2b) the deadline is no longer part of `ok`; n48late::present_verdict decides wait / ready / skip / fatal.
        const uint64_t now=now_ns();
        const bool tok=dp_frame_token(s,*in), own=tok && s->dpFrames.busy && s->dpFrames.busyTicket==in->ticket && s->dpFrames.holdToken==lease;
        // `act` no longer depends on the deadline (see dp_late_pure.h); `early` only names the retain reason / step.
        const bool early=own && now<deadline, act=own && dp_frame_active_locked(s);
        bool ok=act;
        uint64_t retired=UINT64_MAX; n48n_scan_status current{}; uint32_t stc=0;
        if (ok) { sysmem_rmb(); retired=*seq_slot(); if (retired!=UINT64_MAX) stc=n48dcn::scanDpPrivateStatus((uint32_t)in->generation,(uint32_t)lease,&current);
            ok=retired!=UINT64_MAX && stc==kOk && current.acquired && !current.flags; }
        // A normal previous flip may still be pending when the next completed
        // frame arrives. Poll the real paired state until it retires; this is not
        // a failed modeset and never overwrites a front/pending allocation.
        const bool slotFree=current.pending_slot==N48N_SCAN_NO_SLOT && current.front_slot!=in->slot && current.slot[in->slot].used &&
            current.slot[in->slot].flags==N48N_SCANSLOT_REUSABLE;
        const uint32_t v=n48late::present_verdict(ok, hung_now(), dp_amb_window(), retired, target, slotFree, now, fenceDeadline);
        if (n48late::is_skip(v)) {
            // Nothing was copied into the slot: give the reservation back, keep the output. Metal 42 skips this frame.
            s->dpFrames.busy=false; s->dpFrames.busyTicket=0;
            const uint64_t n=++gDpFrameSkips;
            if (gDpFrameSkipLogs<32u || !(n&1023u)) { ++gDpFrameSkipLogs;
                N1C_LOG("dp frame PRESENT skipped (%s): slot %u ticket %llu, retired %llu target %llu, window [%llu, %llu], after %llu us; skips so far %llu",
                    v==n48late::kSkipLate ? "late: GPU work ahead of this frame" : "stale: its work retired only through a recovery probe",
                    in->slot,(unsigned long long)in->ticket,(unsigned long long)retired,(unsigned long long)target,
                    (unsigned long long)__atomic_load_n(&gDpAmbLo,__ATOMIC_SEQ_CST),(unsigned long long)__atomic_load_n(&gDpAmbHi,__ATOMIC_SEQ_CST),
                    (unsigned long long)((now-t0)/1000ull),(unsigned long long)n); }
            dp_frame_reply(s,out); IOLockUnlock(gCliLock); sess_unlock(s);
            return kIOReturnTimeout;
        }
        if (v==n48late::kFatal) {
            const uint64_t step=!tok?1u:!own?2u:!act?4u:retired==UINT64_MAX?5u:stc!=kOk?6u:!current.acquired?7u:current.flags?8u:9u;   // 9 = the flip did not free the slot in time; 0.0.811: 3 (past the deadline) is no longer a cause
            const uint64_t tgtLo=target&0xffffu, retLo=retired&0xffffu;   // low 16 bits each: enough to see how far behind the fence was
            s->dpFrames.state=4u; dp_pause_retain(s,now>=deadline ? N48DP_F_TIMEOUT : N48DP_F_GPU_UNKNOWN);
            dp_frame_notready_log(op,13u,in->slot,in->ticket,(step<<40)|(retLo<<16)|tgtLo|(!act&&early?(((gDpFrameInactiveWhy>>32)&7u)<<56)|((gDpFrameInactiveWhy&0xffu)<<48):0),t0);
            dp_frame_reply(s,out); IOLockUnlock(gCliLock); sess_unlock(s);
            return kIOReturnNotReady;
        }
        dp_frame_reply(s,out); IOLockUnlock(gCliLock); sess_unlock(s);
        if (v==n48late::kReady) break;
        IOSleep(1);
    }
    if (!n1c_ws_active() || n48dcn::dpHdrPendingSdrWhilePq(in->slot, (in->reserved0 & 1u) != 0u)) {
        s = sess_lock(ref, true);
        if (!s) return kIOReturnNotReady;
        IOLockLock(gCliLock);
        if (dp_frame_token(s, *in) && s->dpFrames.busy && s->dpFrames.busyTicket == in->ticket && s->dpFrames.holdToken == lease) {
            s->dpFrames.busy = false;
            s->dpFrames.busyTicket = 0;
        }
        dp_frame_reply(s, out);
        IOLockUnlock(gCliLock);
        sess_unlock(s);
        return kIOReturnTimeout;
    }
    Navi48DpSnapshotCopyReport proof{};
    const uint64_t copyDeadline=now_ns()+n48late::kCopyBudgetNs;   // The copy's own deadline, from now
    const bool copied=navi48_dp_frame_copy(source,dest,15360ull*2160u,nonce,copyDeadline,&proof);
    s=sess_lock(ref,true);
    if (!s) { IOLockLock(gCliLock); dp_frame_notready_log(op,14u,in->slot,in->ticket,0,t0); IOLockUnlock(gCliLock); return kIOReturnNotReady; }
    IOLockLock(gCliLock);
    // `copied` proves the copy finished within ITS deadline; re-taking the session lock may be late (WindowServer's Submit), which is no fault.
    const bool verified=copied && dp_frame_token(s,*in) &&
        s->dpFrames.busy && s->dpFrames.busyTicket==in->ticket && s->dpFrames.holdToken==lease &&
        dp_frame_active_locked(s) && proof.sourceMc==source && proof.destMc==dest &&
        proof.bytes==15360ull*2160u && proof.nonce==nonce && navi48_dp_frame_copy_verified(proof);
    uint64_t words[3]{}; rc=kIOReturnNotReady;
    if (verified) rc=(IOReturn)n48dcn::scanDpPrivatePresent((uint32_t)in->generation,(uint32_t)lease,in->slot,words,(in->reserved0&1u)?10u:0u);
    if (rc==kIOReturnSuccess) {
        s->dpFrames.busy=false; s->dpFrames.busyTicket=0;
        out->ticket=in->ticket; out->present_id=words[0]; out->target_frame=words[1];
        rc=(IOReturn)n48dcn::scanDpPrivateStatus((uint32_t)in->generation,(uint32_t)lease,&out->scan);
    }
    if (rc!=kIOReturnSuccess) {
        // 804 (A1/K1): 15 = the copy or its proof, 16 = the flip was refused, 17 = the status read after it.
        const uint32_t w=!verified?15u:out->present_id?17u:16u;
        dp_frame_notready_log(op,w,in->slot,in->ticket,((uint64_t)copied<<32)|((uint64_t)(now_ns()<deadline)<<33)|((uint64_t)(uint32_t)rc&0xffffffffu)|
            ((uint64_t)(n48dcn::scanDpPrivateHealthMask((uint32_t)in->generation,(uint32_t)lease)&0xfffffu)<<36),t0);
        s->dpFrames.state=4u; dp_pause_retain(s,N48DP_F_GPU_UNKNOWN);
    }
    dp_frame_reply(s,out); IOLockUnlock(gCliLock); sess_unlock(s); return rc;
}

// ---- ABI 1.11 (0.0.661, M6 Stage 1b) + 1.12 (0.0.662, M6 Stage 2): the HDMI instances (2 = the monitor B; 1 = the monitor A, additionally behind navi48-m6flip1). Every call: Hello, not an APP, the latches (Unsupported with navi48-m6 / navi48-m6flip OFF,
// before anything else), the instance (2, or 1 with navi48-m6flip1; anything else - and 1 with that latch OFF - is BadArgument, exactly 0.0.661's answer) and the flag words, the session must hold instance 0 (the plane Acquire of selector 10), and a foreign
// session is refused - ALL before any register read. Lock order as selectors 9..14: the session lock, gCliLock, then the instance's lock inside n48dcn::scanX*.
static inline bool scanx_on() { return n48m6_latched_on() && n48m6flip_latched_on(); }
static inline bool scanx_inst_ok(uint64_t inst) { return n48scanx::inst_admitted(inst, n48m6flip1_latched_on()); }
static inline bool scanx_owner(const Session *s) { return multi_on() ? __atomic_load_n(&gScanOwner, __ATOMIC_ACQUIRE) == s->id : n48dcn::scanActive(); }
IOReturn n1c_scanx_acquire(const N1cRef &ref, uint64_t inst, uint64_t flags, uint64_t out[5]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;
    if (!scanx_on()) return kIOReturnUnsupported;
    if (!scanx_inst_ok(inst) || flags != 0ull) return kIOReturnBadArgument;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;
    IOLockLock(gCliLock);
    IOReturn rc = kIOReturnNotPermitted;
    if (!scan_foreign(s) && scanx_owner(s)) { rc = (IOReturn)n48dcn::scanXAcquire((uint32_t)inst, out); if (rc == kIOReturnSuccess) { scanx_reserve_release_locked((uint32_t)inst); out[3] = gCtx->gmc.vram_alloc.bytes_free(); } }   // review S4: the free visible-VRAM figure (under gCliLock, the lock every user of the pool holds)
    IOLockUnlock(gCliLock);
    sess_unlock(s);
    return rc;
}
IOReturn n1c_scanx_register(const N1cRef &ref, uint64_t inst, const n48n_scan_reg *in, uint64_t out[2]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;
    if (!scanx_on()) return kIOReturnUnsupported;
    if (!scanx_inst_ok(inst) || in->reserved0 != 0u) return kIOReturnBadArgument;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;
    IOLockLock(gCliLock);
    IOReturn rc = kIOReturnSuccess;
    do {
        if (scan_foreign(s) || !scanx_owner(s)) { rc = kIOReturnNotPermitted; break; }
        if (!id_live(s->boUsed, N48N_MAX_BOS - 1, in->handle)) { rc = kIOReturnNotFound; break; }
        Bo &b = s->bo[in->handle];
        if (b.kind == kBoHost) { rc = kIOReturnNotPermitted; break; }
        const uint32_t gen = n48dcn::scanXGeneration((uint32_t)inst);       // THAT instance's generation: pinGen1 is judged against instance 1's, pinGen2 against instance 2's
        uint8_t &mask = inst == 1ull ? b.pinMask1 : b.pinMask2;
        uint32_t &pgen = inst == 1ull ? b.pinGen1 : b.pinGen2;
        mask = n48scanx::pins_live(mask, pgen, gen);                        // a pin of an acquisition that has ended is stale
        uint64_t o2[2] = { 0, 0 };
        const uint32_t r = n48dcn::scanXRegister((uint32_t)inst, b.kind == kBoVis, b.mc, b.size, in->offset, in->pitch_bytes, in->width, in->height, in->format, o2);
        if (r != kOk) { rc = (IOReturn)r; break; }
        const n48scanx::XDesc *xd = n48scanx::desc_of((uint32_t)inst);
        if (xd == nullptr || !n48scanx::id_ok(*xd, o2[0])) {               // the kernel returned an id that is not this instance's tag (cannot happen unless a descriptor table is wrong): the slot would be unpinned, so the instance is RELEASED (A back) and, if that is not verified, the BO leaked
            uint64_t rr[2] = { 1, 0 };
            (void)n48dcn::scanXRelease((uint32_t)inst, "a registered slot id of another instance", rr);
            if (rr[0] == 0ull) b.pinLeak = 1u;
            rc = kIOReturnInternalError; break;
        }
        mask = (uint8_t)(mask | (1u << (n48scanx::slot_of(*xd, o2[0]) & 7u))); pgen = gen;
        out[0] = o2[0]; out[1] = o2[1];
    } while (false);
    IOLockUnlock(gCliLock);
    sess_unlock(s);
    return rc;
}
IOReturn n1c_scanx_present(const N1cRef &ref, uint64_t inst, uint64_t slot, uint64_t flags, uint64_t out[3]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;
    if (!scanx_on()) return kIOReturnUnsupported;
    if (!scanx_inst_ok(inst)) return kIOReturnBadArgument;
    Session *s = sess_peek(ref);
    if (s == nullptr) return kIOReturnNotReady;
    if (scan_foreign(s) || !scanx_owner(s)) return kIOReturnNotPermitted;
    return (IOReturn)n48dcn::scanXPresent((uint32_t)inst, slot, flags, out);
}
IOReturn n1c_scanx_status(const N1cRef &ref, uint64_t inst, n48n_scan_status *out, uint64_t sout[4]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;
    if (!scanx_on()) return kIOReturnUnsupported;
    if (!scanx_inst_ok(inst)) return kIOReturnBadArgument;
    Session *s = sess_peek(ref);
    if (s == nullptr) return kIOReturnNotReady;
    if (scan_foreign(s)) return kIOReturnNotPermitted;
    return (IOReturn)n48dcn::scanXStatus((uint32_t)inst, out, sout);
}
IOReturn n1c_scanx_release(const N1cRef &ref, uint64_t inst, uint64_t out[2]) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;
    if (!scanx_on()) return kIOReturnUnsupported;
    if (!scanx_inst_ok(inst)) return kIOReturnBadArgument;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;
    IOLockLock(gCliLock);
    IOReturn rc = kIOReturnSuccess;
    if (scan_foreign(s)) rc = kIOReturnNotPermitted;
    else {
        uint64_t r[2] = { 1, 0 };
        (void)n48dcn::scanXRelease((uint32_t)inst, "SCANX_RELEASE", r);
        for (uint32_t h = 1; h < N48N_MAX_BOS; h++) if (s->boUsed[h]) {
            uint8_t &mask = inst == 1ull ? s->bo[h].pinMask1 : s->bo[h].pinMask2;      // only THIS instance's pins are judged and cleared
            if (r[0] == 0ull && mask != 0u) s->bo[h].pinLeak = 1u;
            mask = 0;
        }
        out[0] = r[0]; out[1] = r[1];
    }
    IOLockUnlock(gCliLock);
    sess_unlock(s);
    return rc;
}

// ---- ABI 1.2: the DAL experiment. One named step of an internal design note per call. The client lock is NOT held: a step
// sleeps for up to ~65 s (E4's dwell) and a racing close must not wait for it; smu_dal.cpp's own busy flag refuses a second concurrent step, and
// its latch, gate and allowlist do all the refusing. Nothing here touches a session field.
IOReturn n1c_dal_step(const N1cRef &ref, uint64_t step, uint64_t flags, n48n_dal_result *out) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    if (flags != 0ull || step < N48N_DAL_STEP_E1B || step > N48N_DAL_STEP_E4 || out == nullptr) return kIOReturnBadArgument;
    return dal_run_step(*gCtx->dev, (uint32_t)step, out);
}

// ---- ABI 1.3: the timed mode trial. The client lock is NOT held (the trial sleeps for up to dwell + ~12 s and a racing close must not wait for it); dcn/navi48_dcn.cpp's
// busy flag, latch, gate and deny checks do all the refusing. Nothing here touches a session field.
IOReturn n1c_mode_trial(const N1cRef &ref, uint64_t row, uint64_t dwellMs, uint64_t flags, n48n_mode_result *out) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    if ((flags & ~(uint64_t)N48N_MODE_TF_MASK) != 0ull || out == nullptr) return kIOReturnBadArgument;   // The flags word carries N48N_MODE_TF_* (0.0.605 required 0)
    return (IOReturn)n48dcn::modeTrial(row, dwellMs, flags, out);
}

// ---- ABI 1.7: the HELD mode of row 120. Like the trial: no client lock is held (the launch waits up to ~20 s, the release up to ~30 s); the session id names the owner.
IOReturn n1c_mode_hold(const N1cRef &ref, uint64_t maxMs, uint64_t flags, n48n_mode_result *out) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    if ((flags & ~(uint64_t)N48N_HOLD_F_MASK) != 0ull || out == nullptr) return kIOReturnBadArgument;
    return (IOReturn)n48dcn::modeHold(ref.id, maxMs, flags, out);   // The caller's own session id
}
IOReturn n1c_mode_release(const N1cRef &ref, uint64_t flags, n48n_mode_result *out) {
    if (!sess_hello(ref)) return kIOReturnNotReady;
    if (app_refused(ref, n48native::g4::kCallScanout)) return kIOReturnNotPrivileged;   // (G4) the display plane / mode / DAL belong to WindowServer and the administrator
    if ((flags & ~(uint64_t)N48N_REL_F_MASK) != 0ull || out == nullptr) return kIOReturnBadArgument;
    return (IOReturn)n48dcn::modeRelease(flags, out);
}

IOReturn n1c_memory_for_handle(const N1cRef &ref, uint32_t handle, IOOptionBits *options, IOMemoryDescriptor **memory) {
    if (memory == nullptr) return kIOReturnBadArgument;
    *memory = nullptr;
    if (!sess_hello(ref)) return kIOReturnNotReady;
    Session *s = sess_lock(ref, true);
    if (s == nullptr) return kIOReturnNotReady;   // closed while we waited for the lock
    IOReturn rc = kIOReturnSuccess;
    if (!id_live(s->boUsed, N48N_MAX_BOS - 1, handle)) rc = kIOReturnNotFound;
    else {
        Bo &b = s->bo[handle];
        if (b.pinMask && s->dpPause.attached) {
            IOLockLock(gCliLock); dp_pause_retain(s,N48DP_F_CPU_MAPPING); IOLockUnlock(gCliLock);
            sess_unlock(s); return kIOReturnNotPermitted;
        }
        if (b.kind == kBoHi || b.kind == kBoHost || b.shadowRid != 0u) rc = kIOReturnNotPermitted;   // A shared shadow is never CPU-mapped; 0.0.612: a host import is already in the caller's own address space
        else if (b.kind == kBoGtt) {
            b.sm.md->retain();
            *memory = b.sm.md;
        } else {
            // ONE descriptor per BO: IOConnectUnmapMemory64 finds the existing mapping by descriptor identity, so a fresh object per call
            // could never be unmapped. Created on first use, kept in the BO record, retained for each caller, released once at BoFree / close.
            if (b.vmd == nullptr) {
                const uint64_t phys = gCtx->dev->bar0Phys + (b.mc - gCtx->gmc.vram_start);
                b.vmd = IODeviceMemory::withRange((IOPhysicalAddress)phys, (IOPhysicalLength)b.size);
            }
            IODeviceMemory *md = b.vmd;
            if (md == nullptr) rc = kIOReturnNoMemory;
            else { md->retain(); *memory = md; if (options) *options |= kIOMapWriteCombineCache; }   // NOTE: XNU's mapClientMemory64 replaces the cache bits with the caller's own mapFlags, so a caller that wants write-combining passes kIOMapWriteCombineCache itself
        }
    }
    sess_unlock(s);
    return rc;
}

// ==== 0.0.627: GPU-apps stage G2, several sessions (boot-arg navi48-multisession=1; default OFF) =================================================
// The pure half is native_g2_pure.h (host-tested by tests/native_g2_test.cpp). The latch and the stat verb (accel action 103 `sessstat <0..4>`).
static volatile UInt32 gMultiLatch = n48native::g2::kLatchUnset;
static bool multi_on() {
    UInt32 l = gMultiLatch;
    if (l == n48native::g2::kLatchUnset) {
        uint32_t v = 0;
        bool present = PE_parse_boot_argn("navi48-multisession", &v, sizeof(v));
        if (amdgpu::tester_desktop()) { present = true; v = 1u; }   // (981) tester step 4
        if (OSCompareAndSwap(n48native::g2::kLatchUnset, n48native::g2::latch_value(present, v), &gMultiLatch))
            N1C_LOG("boot-arg navi48-multisession %s: native sessions are %s for this boot", present ? (v == 1u ? "=1" : "present but not 1") : "absent",
                    n48native::g2::latch_is_on(gMultiLatch) ? "MULTIPLE (up to 8: VMID 8 for the first, 9..15 for the others)" : "SINGLE (VMID 8, one open at a time)");
        l = gMultiLatch;
    }
    return n48native::g2::latch_is_on(l);
}
bool n1c_multi_latched_on() { return multi_on(); }

// ==== 0.0.640: GPU-apps stage G4, ordinary user applications (boot-arg navi48-apps=1 AND navi48-multisession=1; default OFF) ====================================
// The pure half is native_g4_pure.h (the allow-list part host-tested by tests/appallow_test.cpp). The latch, the allow-list, the role mark and the verb (accel action 104 `appallow`).
static volatile UInt32 gAppsLatch = n48native::g4::kLatchUnset;
static bool apps_on() {
    UInt32 l = gAppsLatch;
    if (l == n48native::g4::kLatchUnset) {
        uint32_t v = 0;
        bool present = PE_parse_boot_argn("navi48-apps", &v, sizeof(v));
        if (amdgpu::tester_desktop()) { present = true; v = 1u; }   // (981) tester step 4
        if (OSCompareAndSwap(n48native::g4::kLatchUnset, n48native::g4::latch_value(present, v), &gAppsLatch))
            N1C_LOG("boot-arg navi48-apps %s: user applications are %s for this boot (they also need navi48-multisession=1, which is %s)", present ? (v == 1u ? "=1" : "present but not 1") : "absent",
                    n48native::g4::latch_is_on(gAppsLatch) ? "ADMITTED when allow-listed" : "NOT admitted", multi_on() ? "ON" : "OFF");
        l = gAppsLatch;
    }
    return n48native::g4::apps_enabled(n48native::g4::latch_is_on(l), multi_on());
}
bool n1c_apps_enabled() { return apps_on(); }
// ==== 0.0.650: GPU-apps stage G5 Stage 1, the application credit (boot-arg navi48-g5=1 AND navi48-multisession=1; default OFF) ====================================
// The pure half is native_g5_pure.h (host-tested by tests/native_g5_test.cpp). The latches and the stat page (accel 103 `sessstat 5`).
static volatile UInt32 gG5Latch = n48native::g2::kLatchUnset;
static bool g5_on() {
    UInt32 l = gG5Latch;
    if (l == n48native::g2::kLatchUnset) {
        uint32_t v = 0;
        const bool present = PE_parse_boot_argn("navi48-g5", &v, sizeof(v));
        if (OSCompareAndSwap(n48native::g2::kLatchUnset, n48native::g2::latch_value(present, v), &gG5Latch))
            N1C_LOG("boot-arg navi48-g5 %s: the application credit is %s for this boot (it also needs navi48-multisession=1, which is %s)", present ? (v == 1u ? "=1" : "present but not 1") : "absent",
                    n48native::g2::latch_is_on(gG5Latch) ? "ARMED" : "OFF", multi_on() ? "ON" : "OFF");
        l = gG5Latch;
    }
    return n48native::g5::on_effective(n48native::g2::latch_is_on(l), multi_on());
}
bool n1c_g5_latched_on() { return g5_on(); }
static volatile UInt32 gG5CreditLatch;   // 0 = unread, 1 = latched
static uint32_t gG5Credit = n48native::g5::kCreditDefault;
static uint32_t g5_credit() {
    if (__atomic_load_n(&gG5CreditLatch, __ATOMIC_ACQUIRE) == 0u) {
        uint32_t v = 0;
        const bool present = PE_parse_boot_argn("navi48-g5credit", &v, sizeof(v));
        gG5Credit = n48native::g5::credit_value(present, v);   // idempotent: every racing first reader computes the same value
        __atomic_store_n(&gG5CreditLatch, 1u, __ATOMIC_RELEASE);
        N1C_LOG("boot-arg navi48-g5credit %s: at most %u application job(s) in flight ahead of WindowServer while it is active (G5 ON only)", !present ? "absent" : (v >= 1u && v <= n48native::g5::kCreditMax) ? "read" : "out of range 1..4 (default used)", gG5Credit);
    }
    return gG5Credit;
}
// accel 103 `sessstat 5`. Read-only. The caller (accelExperiment) checked n48native::g5::args_ok. o[4] and o[5] are read under ONE hold of gRingLock (never nested in gCliLock).
IOReturn n1c_g5_stat(uint64_t *o) {
    using namespace n48native::g5;
    for (uint32_t i = 0; i < n48native::g2::kOutN; i++) o[i] = 0;
    if (!g5_on()) { o[0] = n48native::g2::kStatBadArg; return kIOReturnBadArgument; }
    StatView v {};
    v.K = g5_credit();
    const uint64_t now = now_ns();
    const uint64_t last = __atomic_load_n(&gWsLastNs, __ATOMIC_ACQUIRE);
    const uint32_t wsId = __atomic_load_n(&gWsId, __ATOMIC_SEQ_CST);
    v.wsOpen = wsId != 0u;
    v.wsActive = ws_active(v.wsOpen, last, now, kWsWindowNs);
    v.sinceWsMs = (last != 0ull && now >= last) ? (now - last) / 1000000ull : kNever;
    if (gRingLock != nullptr && gCtx != nullptr) {
        IOLockLock(gRingLock);
        const uint64_t em = emitted_now(), re = retired_now(em);
        v.appInFlight = app_in_flight(gOwners, re, em, wsId, n48native::g2::kOwnerN);
        v.wsOutstanding = ws_outstanding(gOwners, re, em, wsId);
        v.st = gG5;
        IOLockUnlock(gRingLock);
    }
    stat_out(v, o);
    return kIOReturnSuccess;
}
bool n1c_ws_is_open() { return __atomic_load_n(&gSessWs, __ATOMIC_SEQ_CST) != 0u; }
bool n1c_ws_active() { return n1c_ws_is_open() && __atomic_load_n(&gWsClosing, __ATOMIC_ACQUIRE) == 0u; }
bool n1c_ws_ever_opened() { return __atomic_load_n(&gSessWsEver, __ATOMIC_SEQ_CST) != 0u; }   // roadmap-4k160: sticky   // 0.0.641: a WindowServer session is open (the open policy's alreadyOpen input with apps ON)
void n1c_note_system_shutdown() { __atomic_store_n(&gSystemShuttingDown, 1u, __ATOMIC_RELEASE); }
bool n1c_system_shutting_down() { return __atomic_load_n(&gSystemShuttingDown, __ATOMIC_ACQUIRE) != 0u; }
// The non-WindowServer visible-pool cap, boot-arg navi48-appvis=<MiB> (16..512; default 64, 256 on a visible pool of 512 MiB or more), read once the pool is known.
static volatile UInt32 gAppVisLatch;   // 0 = unread, 1 = latched
static uint64_t gAppVisCap;
static uint64_t appvis_cap() {
    if (__atomic_load_n(&gAppVisLatch, __ATOMIC_ACQUIRE) == 0u) {
        uint32_t v = 0;
        const bool present = PE_parse_boot_argn("navi48-appvis", &v, sizeof(v));
        const uint64_t visTotal = (gCtx != nullptr && gCtx->gmc.vram_alloc.is_inited()) ? gCtx->gmc.vram_alloc.size() : 0ull;   // 0.1.174: the default follows the pool
        const uint64_t cap = n48native::g4::appvis_cap_bytes(present, v, visTotal);
        if (visTotal == 0ull) return cap;   // pool not known yet: the old rule, not latched
        gAppVisCap = cap;   // idempotent: every racing first reader computes the same value
        __atomic_store_n(&gAppVisLatch, 1u, __ATOMIC_RELEASE);
        N1C_LOG("boot-arg navi48-appvis %s: non-WindowServer sessions may hold %llu MiB of the %llu MiB visible VRAM pool together (apps ON only)", !present ? "absent" : n48native::g4::appvis_arg_in_range(present, v) ? "read" : "out of range 16..512 (default used)", (unsigned long long)(gAppVisCap >> 20), (unsigned long long)(visTotal >> 20));
    }
    return gAppVisCap;
}
// Is this process name on the allow-list AND not struck out? (false at once with the role disabled.) The caller reads the name with proc_selfname. *struckOut: it IS on the list but has
// n48native::g4::kStrikeLimit strikes (automatic recoveries blamed on an APP session of that name this boot): refused at open, with kReasonAppNotAllowed, like an unlisted name.
// roadmap-4k160 895: the allow-list at the start of the boot. Only with the application role on; the same add as the verb (accel 104).
uint32_t n1c_app_allow_preload(const uint64_t *keys, uint32_t n) {
    if (!apps_on() || keys == nullptr) return 0u;
    uint32_t added = 0;
    for (uint32_t i = 0; i < n && i < n48native::g4::kMaxEntries; i++) {
        const uint32_t rc = n48native::g4::al_add(gAppAllow, keys[i]);
        if (rc == n48native::g4::kAllowOk) added++;
    }
    const uint32_t now = n48native::g4::al_count(gAppAllow);
    N1C_LOG("appallow: %u key(s) from NVRAM navi48-applist at the start of the boot, %u added -> %u entr%s on the allow-list", n, added, now, now == 1u ? "y" : "ies");
    return now;
}
bool n1c_app_allowed(const char *comm, bool *struckOut) {
    *struckOut = false;
    if (!apps_on()) return false;
    const uint64_t key = n48a_comm_key(comm);
    const bool listed = n48native::g4::al_contains(gAppAllow, key);
    *struckOut = listed && n48native::g4::strike_refused(n48native::g4::strike_count(gStrikes, key));
    return n48native::g4::app_admit(listed, n48native::g4::strike_count(gStrikes, key));
}
// Mark the session the client was just opened with as an APP. Called by create() right after n1c_open, before the client is returned (so no selector can have run). A stale reference
// or a disabled role is refused; the client then closes the session again. 0.0.641: `key` = the opener's executable-name key (for the strike count).
IOReturn n1c_mark_app(const N1cRef &ref, uint64_t key) {
    if (!apps_on()) return kIOReturnNotPermitted;
    Session *s = sess_lock(ref, false);
    if (s == nullptr) return kIOReturnNotReady;
    s->appKey = key;
    __atomic_store_n(&s->app, true, __ATOMIC_RELEASE);
    sess_unlock(s);
    return kIOReturnSuccess;
}
// (G4 review HIGH 1b) called by the client class BEFORE n1c_close, with apps ON only. For each visible-VRAM BO of the session that still has CPU mappings (descriptor references beyond the
// record's own) the mappings that IOUserClient keeps are removed (removeMappingForDescriptor returns each map retained; releasing it drops the map's reference on the descriptor and unmaps it from
// the task if that is still alive), so that n1c_close sees the record's reference alone and frees the range. No lock is held across the removal. A mapping that cannot be removed (it was handed to
// another task as a send right) keeps the count above 1 and n1c_close leaks the range, as before.
void n1c_unmap_for_close(const N1cRef &ref, IOUserClient *uc) {
    if (uc == nullptr || !apps_on()) return;
    uint32_t removed = 0;
    for (uint32_t h = 1; h < N48N_MAX_BOS; h++) {
        Session *s = sess_lock(ref, false);
        if (s == nullptr) break;
        IODeviceMemory *vmd = s->boUsed[h] ? s->bo[h].vmd : nullptr;
        const uint32_t n = n48native::g4::unmap_attempts(true, vmd != nullptr && s->bo[h].kind == kBoVis, vmd != nullptr, vmd != nullptr ? (uint32_t)vmd->getRetainCount() : 0u);
        if (n != 0u) vmd->retain();   // our own reference while the lock is dropped (a racing BoFree may release the record's)
        sess_unlock(s);
        if (n == 0u) continue;
        for (uint32_t i = 0; i < n; i++) {
            IOMemoryMap *m = uc->removeMappingForDescriptor(vmd);
            if (m == nullptr) break;
            m->release(); removed++;
        }
        vmd->release();
    }
    if (removed != 0u) N1C_LOG("close: slot %u: %u CPU mapping(s) of visible-VRAM BOs removed before the session's BOs are released", ref.slot, removed);
}
// The "open refused" log gate (n48native::g4::log_gate_step). true = log this line; *suppressed = lines dropped in the previous window (report them once). Log-only.
bool n1c_log_gate(uint32_t *suppressed) {
    bool admit = false;
    const uint64_t sec = now_ns() / 1000000000ull;
    uint64_t w = __atomic_load_n(&gLogGate, __ATOMIC_RELAXED);
    for (;;) {
        const uint64_t nw = n48native::g4::log_gate_step(w, sec, &admit, suppressed);
        if (__atomic_compare_exchange_n(&gLogGate, &w, nw, false, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) break;
    }
    return admit;
}
// accel 104 `appallow`. The caller (accelExperiment) checked the role and the argument; this runs the pure verb on the kernel's list and logs the change.
IOReturn n1c_app_verb(uint64_t arg, uint64_t *o) {
    using namespace n48native::g4;
    const uint32_t rc = verb_run(apps_on(), gAppAllow, arg, o, &gStrikes);
    if (rc == kAllowOk && o[2] != N48A_OP_LIST) N1C_LOG("appallow: %s key %#llx -> %u entr%s on the allow-list", o[2] == N48A_OP_ADD ? "ADDED" : "REMOVED", (unsigned long long)o[4], (unsigned)o[1], o[1] == 1ull ? "y" : "ies");
    return rc == kAllowOk || rc == kAllowExists || rc == kAllowNotFound ? kIOReturnSuccess : rc == kAllowFull ? kIOReturnNoSpace : rc == kAllowOff ? kIOReturnNotPermitted : kIOReturnBadArgument;
}
// accel 103 `sessstat <page>`: page 0..3 one session slot, page 4 the global page. Read-only. The caller (accelExperiment) checked the latch and the argument.
// 0.0.813 (M2) test hook: retain WindowServer's LIVE DP producer (private frames active, not yet retained) exactly as a kernel-side
// fault does (dp_pause_retain GPU_UNKNOWN). Once per boot. Returns 1 when it did. The cursor's next step then faults the display pair
// and the bundle's poll sees the fault: the same chain as 15:35 / 15:43 / 15:48 on 0.0.811, without a GPU hang.
static uint32_t gDpFaultTests;
static uint32_t dp_test_fault() {
    if (gCliLock == nullptr || __atomic_load_n(&gDpFaultTests, __ATOMIC_ACQUIRE) != 0u) return 0u;
    for (uint32_t i = 0; i < kMaxSessions; i++) {
        Session *s = slot_ptr(i);
        IOLock *l = s != nullptr ? __atomic_load_n(&s->lock, __ATOMIC_ACQUIRE) : nullptr;
        if (l == nullptr) continue;
        uint32_t did = 0u;
        IOLockLock(l);
        if (s->open && s->ws && s->hello) {
            IOLockLock(gCliLock);
            if (s->dpPause.attached && s->dpFrames.state == 3u && !s->dpPause.retained && !s->dpPause.m.fault) {
                __atomic_store_n(&gDpFaultTests, 1u, __ATOMIC_RELEASE);
                N1C_LOG("TEST (sessstat page DPFT, root): retaining WindowServer's live DP producer (session %u) to exercise 0.0.813's narrow retention", s->id);
                dp_pause_retain(s, N48DP_F_GPU_UNKNOWN);
                did = 1u;
            }
            IOLockUnlock(gCliLock);
        }
        IOLockUnlock(l);
        if (did) return 1u;
    }
    return 0u;
}
// (C3c-2) called by the interrupt handler (its work loop, never primary interrupt context) after a drain that saw an
// end-of-pipe entry: every wait napping in wait_relax wakes at once and re-reads the retired seqno. Harmless when nobody naps.
// (C3d) one UTCL2 / VMC fault entry of the interrupt ring (Navi48Bringup::handleInterrupt, its work loop). Lock-free on purpose
// (atomics only): the handler must never wait for gCliLock. Charges the fault to the session holding the VMID, counts the rest.
static uint64_t gVmFaultsAll, gVmFaultsKernel, gVmFaultsNoSession;
// (S3 resume diagnosis) what CONTEXT<vmid> holds and what the session's tree says about one address. Registers and BAR0 reads
// only, no lock (also called from the interrupt work loop for the first faults after a resume).
static volatile uint32_t gS3Probes;
static void s3_ctx_probe(const char *when, uint32_t vmid, uint64_t sessionRoot, uint64_t va, bool walk) {
    if (gCtx == nullptr || gCtx->dev == nullptr || !n48native::g2::vmid_programmable(vmid)) return;
    DeviceContext &dev = *gCtx->dev;
    const CtxRegs r = ctx_regs(vmid);
    const uint32_t cntl = RREG32(dev, r.cntl);
    const uint64_t base = ((uint64_t)RREG32(dev, r.baseHi) << 32) | RREG32(dev, r.baseLo);
    const uint64_t st = ((uint64_t)RREG32(dev, r.stHi) << 32) | RREG32(dev, r.stLo), en = ((uint64_t)RREG32(dev, r.enHi) << 32) | RREG32(dev, r.enLo);
    const uint64_t kAddr = 0x0000FFFFFFFFF000ull;
    uint64_t e[4] = { 0, 0, 0, 0 }, pa = base & kAddr;
    const uint32_t idx[4] = { (uint32_t)((va >> 39) & 0x1ffu), (uint32_t)((va >> 30) & 0x1ffu), (uint32_t)((va >> 21) & 0x1ffu), (uint32_t)((va >> 12) & 0x1ffu) };
    uint32_t levels = 0; const char *end = "leaf";
    if (walk) for (uint32_t l = 0; l < 4u; l++) {
        if (pa < gCtx->gmc.vram_base_offset) { end = "below the frame buffer"; break; }
        const uint64_t off = pa - gCtx->gmc.vram_base_offset + (uint64_t)idx[l] * 8u;
        if (off + 8u > dev.bar0Size) { end = "table not BAR0-visible"; break; }
        e[l] = ((uint64_t)RBAR0_32(dev, off + 4u) << 32) | RBAR0_32(dev, off);
        levels++;
        if (!(e[l] & 1ull)) { end = "entry NOT valid"; break; }
        if (l < 3u && (e[l] & (1ull << 54))) { end = "block entry (PDE as PTE)"; break; }
        pa = e[l] & kAddr;
    }
    N1C_LOG("s3resume: probe [%s]: CONTEXT%u CNTL %#010x BASE %#llx START %#llx END %#llx; session root %#llx (%s)", when, vmid, cntl, (unsigned long long)base,
            (unsigned long long)st, (unsigned long long)en, (unsigned long long)sessionRoot, (base & kAddr) == (sessionRoot & kAddr) ? "the same" : "DIFFERENT");
    if (walk) N1C_LOG("s3resume: probe [%s]: walk of %#llx (indices %u %u %u %u): %u level(s) read: %#llx %#llx %#llx %#llx -> %s", when, (unsigned long long)va,
                      idx[0], idx[1], idx[2], idx[3], levels, (unsigned long long)e[0], (unsigned long long)e[1], (unsigned long long)e[2], (unsigned long long)e[3], end);
    if (walk && va != 0ull) {      // The same address taken as 256-byte units (a surface base register): << 8, and << 8 from the reported page number
        const uint64_t alt[2] = { (va << 8) & 0x0000FFFFFFFFFFFFull, ((va >> 12) << 20) & 0x0000FFFFFFFFFFFFull };
        for (uint32_t k = 0; k < 2u; k++) {
            uint64_t f[4] = { 0, 0, 0, 0 }, q = base & kAddr; uint32_t lv = 0; const char *fin = "leaf valid";
            const uint32_t ix[4] = { (uint32_t)((alt[k] >> 39) & 0x1ffu), (uint32_t)((alt[k] >> 30) & 0x1ffu), (uint32_t)((alt[k] >> 21) & 0x1ffu), (uint32_t)((alt[k] >> 12) & 0x1ffu) };
            for (uint32_t l = 0; l < 4u; l++) {
                const uint64_t off = q - gCtx->gmc.vram_base_offset + (uint64_t)ix[l] * 8u;
                if (off + 8u > dev.bar0Size) { fin = "table not BAR0-visible"; break; }
                f[l] = ((uint64_t)RBAR0_32(dev, off + 4u) << 32) | RBAR0_32(dev, off);
                lv++;
                if (!(f[l] & 1ull)) { fin = "entry NOT valid"; break; }
                q = f[l] & kAddr;
            }
            N1C_LOG("s3resume: probe [%s]: the same as %s: %#llx: %u level(s): %#llx %#llx %#llx %#llx -> %s", when, k == 0u ? "256-byte units" : "1 MiB units of the page number",
                    (unsigned long long)alt[k], lv, (unsigned long long)f[0], (unsigned long long)f[1], (unsigned long long)f[2], (unsigned long long)f[3], fin);
        }
    }
}
// What a session address maps to (a software walk through BAR0) and the first `ndw` dwords there, page by page: video memory
// through BAR0 or MM_INDEX, system memory through a physical-address descriptor (0.1.37: the command buffers are system pages).
static void s3_va_dump(const char *what, uint64_t rootPa, uint64_t vaCanonical, uint32_t ndw) {
    DeviceContext &dev = *gCtx->dev;
    const uint64_t kAddr = 0x0000FFFFFFFFF000ull;
    static uint32_t d[96];
    if (ndw > 96u) ndw = 96u;
    uint32_t got = 0; const char *how = "not read"; uint64_t firstTarget = 0, firstLeaf = 0;
    while (got < ndw) {
        const uint64_t va = (vaCanonical + (uint64_t)got * 4u) & 0x0000FFFFFFFFFFFFull;
        const uint32_t idx[4] = { (uint32_t)((va >> 39) & 0x1ffu), (uint32_t)((va >> 30) & 0x1ffu), (uint32_t)((va >> 21) & 0x1ffu), (uint32_t)((va >> 12) & 0x1ffu) };
        uint64_t pa = rootPa & kAddr, e = 0, target = 0; bool ok = false;
        for (uint32_t l = 0; l < 4u; l++) {
            const uint64_t off = pa - gCtx->gmc.vram_base_offset + (uint64_t)idx[l] * 8u;
            if (off + 8u > dev.bar0Size) break;
            e = ((uint64_t)RBAR0_32(dev, off + 4u) << 32) | RBAR0_32(dev, off);
            if (!(e & 1ull)) break;
            if (l == 3u) { target = (e & kAddr) + (va & 0xfffull); ok = true; break; }
            pa = e & kAddr;
        }
        if (!ok) { how = got ? how : "walk failed"; break; }
        if (!got) { firstTarget = target; firstLeaf = e; }
        const uint32_t inPage = (uint32_t)((4096u - (target & 0xfffu)) / 4u), n = (ndw - got) < inPage ? (ndw - got) : inPage;
        if ((e & kPteSystem) && amdgpu::iommu_active()) {   // the leaf holds an IOVA, not a CPU physical address: no reverse lookup
            static bool said; if (!said) { said = true; N1C_LOG("s3resume: probe: system-memory leaves skipped: VT-d on, leaf targets are IOVAs"); }
            how = "system memory (skipped: VT-d)"; break;
        } else if (e & kPteSystem) {
            IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)target, n * 4u, kIODirectionOut);
            if (md == nullptr) { how = "system memory (no descriptor)"; break; }
            const IOByteCount rd = md->readBytes(0, d + got, n * 4u);
            md->release();
            if (rd != n * 4u) { how = "system memory (short read)"; break; }
            how = "system memory";
        } else {
            const uint64_t off = target - gCtx->gmc.vram_base_offset;
            const bool vis = off + n * 4u <= dev.bar0Size;
            for (uint32_t i = 0; i < n; i++) d[got + i] = vis ? RBAR0_32(dev, off + 4u * i) : RVRAM32_via_mm(dev, off + 4u * i);
            how = vis ? "video memory (BAR0)" : "video memory (device-only)";
        }
        got += n;
    }
    N1C_LOG("s3resume: probe: %s at %#llx: leaf %#llx target %#llx, %s, %u dword(s):", what, (unsigned long long)vaCanonical, (unsigned long long)firstLeaf, (unsigned long long)firstTarget, how, got);
    for (uint32_t i = 0; i + 12u <= ((got + 11u) / 12u) * 12u && i < got; i += 12u)
        N1C_LOG("s3resume: probe: %s +%3u: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", what, i, d[i], d[i + 1u], d[i + 2u], d[i + 3u], d[i + 4u], d[i + 5u],
                d[i + 6u], d[i + 7u], d[i + 8u], d[i + 9u], d[i + 10u], d[i + 11u]);
}
// the three root entries a session normally uses (low half 0 and 1, high half 256) of every open static slot, with its context registers
void n1c_s3_probe_all(const char *when) {
    if (gCtx == nullptr || gCtx->dev == nullptr) return;
    for (uint32_t k = 0u; k < kMaxSessions; k++) {
        Session *v = slot_ptr(k);
        if (v == nullptr || !n48native::g2::slot_static(k) || !__atomic_load_n(&v->open, __ATOMIC_ACQUIRE) || v->rootPa == 0ull) continue;
        s3_ctx_probe(when, v->vmid, v->rootPa, 0ull, false);
        uint64_t e[3] = { 0, 0, 0 }; const uint32_t at[3] = { 0u, 1u, 256u };
        const uint64_t off = v->rootPa - gCtx->gmc.vram_base_offset;
        if (off + 4096u <= gCtx->dev->bar0Size) for (uint32_t i = 0; i < 3u; i++) e[i] = ((uint64_t)RBAR0_32(*gCtx->dev, off + at[i] * 8u + 4u) << 32) | RBAR0_32(*gCtx->dev, off + at[i] * 8u);
        N1C_LOG("s3resume: probe [%s]: slot %u VMID %u root %#llx entries [0] %#llx [1] %#llx [256] %#llx", when, k, v->vmid, (unsigned long long)v->rootPa,
                (unsigned long long)e[0], (unsigned long long)e[1], (unsigned long long)e[2]);
    }
}
void n1c_vm_fault(uint8_t client, uint8_t vmid, uint8_t vmidSrc, uint32_t d0, uint32_t d1) {
    const uint64_t nth = __atomic_add_fetch(&gVmFaultsAll, 1ull, __ATOMIC_RELAXED);
    const int slot = n48vmf::slot_of_vmid(vmid, n48native::g2::kStaticSlots);   // Only the static slots own a VMID
    Session *s = slot >= 0 ? slot_ptr((uint32_t)slot) : nullptr;
    const bool open = s != nullptr && __atomic_load_n(&s->open, __ATOMIC_ACQUIRE);
    uint32_t id = 0; bool ws = false, app = false; uint64_t n = 0;
    if (open) {
        id = __atomic_load_n(&s->id, __ATOMIC_ACQUIRE); ws = __atomic_load_n(&s->ws, __ATOMIC_ACQUIRE); app = __atomic_load_n(&s->app, __ATOMIC_ACQUIRE);
        n = __atomic_add_fetch(&s->vmFaults, 1ull, __ATOMIC_RELAXED);
    } else if (slot < 0) __atomic_add_fetch(&gVmFaultsKernel, 1ull, __ATOMIC_RELAXED);
    else __atomic_add_fetch(&gVmFaultsNoSession, 1ull, __ATOMIC_RELAXED);
    const char *who = open ? (ws ? "WindowServer" : app ? "application" : "root tool") : slot >= 0 ? "no open session" : "kernel / MES (not a session VMID)";
    if (open && __atomic_load_n(&gS3Probes, __ATOMIC_ACQUIRE) != 0u) {
        const uint32_t left = __atomic_sub_fetch(&gS3Probes, 1u, __ATOMIC_RELAXED);
        s3_ctx_probe("at the fault", vmid, s->rootPa, n48vmf::page_addr(d0, d1), true);
        if (left == 5u && gCtx != nullptr && gCtx->cp.ring_cpu != nullptr) {      // the first fault after a resume only      // the ring frame the CP is in: CONTEXT_CONTROL (3), then each IB (header, VA lo, VA hi, dwords | vmid << 24)
            const uint32_t mask = gCtx->cp.ring_ptr_mask; const auto *ring = static_cast<const volatile uint32_t *>(gCtx->cp.ring_cpu);
            const uint32_t rp = *gCtx->cp.rptr_cpu & mask;
            N1C_LOG("s3resume: probe [at the fault]: kernel ring rptr %u wptr %u: %08x %08x %08x | %08x %08x %08x %08x | %08x %08x %08x %08x | %08x", rp, gCtx->cp.wptr,
                    ring[rp & mask], ring[(rp + 1u) & mask], ring[(rp + 2u) & mask], ring[(rp + 3u) & mask], ring[(rp + 4u) & mask], ring[(rp + 5u) & mask], ring[(rp + 6u) & mask],
                    ring[(rp + 7u) & mask], ring[(rp + 8u) & mask], ring[(rp + 9u) & mask], ring[(rp + 10u) & mask], ring[(rp + 11u) & mask]);
            // The command buffers of that frame (what they map to, their first dwords) and the command processor's own buffer registers
            if (ring[(rp + 3u) & mask] == 0xc0023f00u) s3_va_dump("buffer 1", s->rootPa, ((uint64_t)ring[(rp + 5u) & mask] << 32) | ring[(rp + 4u) & mask], 64u);
            if (ring[(rp + 7u) & mask] == 0xc0023f00u) s3_va_dump("buffer 2", s->rootPa, ((uint64_t)ring[(rp + 9u) & mask] << 32) | ring[(rp + 8u) & mask], 96u);
            DeviceContext &dv = *gCtx->dev;
            auto gc1 = [&](uint32_t off) { return RREG32(dv, SOC15_REG_OFFSET_BIDX(dv, IPBlock::GC, 1, off)); };
            N1C_LOG("s3resume: probe: GC base-1 registers 0x2090..0x2095: %08x %08x %08x %08x %08x %08x; 0x20c0..0x20c3: %08x %08x %08x %08x; 0x20cc..0x20d3: %08x %08x %08x %08x %08x %08x %08x %08x",
                    gc1(0x2090u), gc1(0x2091u), gc1(0x2092u), gc1(0x2093u), gc1(0x2094u), gc1(0x2095u), gc1(0x20c0u), gc1(0x20c1u), gc1(0x20c2u), gc1(0x20c3u),
                    gc1(0x20ccu), gc1(0x20cdu), gc1(0x20ceu), gc1(0x20cfu), gc1(0x20d0u), gc1(0x20d1u), gc1(0x20d2u), gc1(0x20d3u));
            // The nested buffer the processor's registers name (base at 0x20cf / 0x20d0, size at 0x20c1), 0.1.36: 0x800100015000, 0x148 dwords
            {
                const uint64_t ib2 = ((uint64_t)(gc1(0x20d0u) & 0xffffu) << 32) | gc1(0x20cfu);
                if (ib2 != 0ull) s3_va_dump("nested buffer", s->rootPa, ib2 | ((ib2 & (1ull << 47)) ? 0xFFFF000000000000ull : 0ull), 96u);
            }
            N1C_LOG("s3resume: probe: GC base-1 0x2080..0x208f: %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", gc1(0x2080u), gc1(0x2081u), gc1(0x2082u),
                    gc1(0x2083u), gc1(0x2084u), gc1(0x2085u), gc1(0x2086u), gc1(0x2087u), gc1(0x2088u), gc1(0x2089u), gc1(0x208au), gc1(0x208bu), gc1(0x208cu), gc1(0x208du), gc1(0x208eu), gc1(0x208fu));
        }
    }
    if (n48vmf::log_now(nth))
        N1C_LOG("VM fault #%llu: client %u vmid %u (hub %u) page %#llx %s%s -> %s (slot %d, session %u, its fault %llu)",
                (unsigned long long)nth, client, vmid, vmidSrc, (unsigned long long)n48vmf::page_addr(d0, d1),
                n48vmf::is_write(d1) ? "write" : "read", n48vmf::is_retry(d1) ? " retry" : "", who, slot, id, (unsigned long long)n);
}
void n1c_fence_wake() {
    IOLock *const l = __atomic_load_n(&gNapLock, __ATOMIC_ACQUIRE);
    if (l == nullptr) return;
    IOLockLock(l);
    IOLockWakeup(l, &gNapEvent, false);
    IOLockUnlock(l);
    __atomic_fetch_add(&gFenceWakes, 1ull, __ATOMIC_RELAXED);
}
// (C5 / K1) the pure header's MQD indices are the CP module's.
static_assert(n48userq::mqd::cp_gfx_hqd_vmid == GfxMqd::cp_gfx_hqd_vmid && n48userq::mqd::cp_gfx_hqd_active == GfxMqd::cp_gfx_hqd_active &&
              n48userq::mqd::cp_gfx_hqd_rptr == GfxMqd::cp_gfx_hqd_rptr && n48userq::mqd::cp_gfx_hqd_wptr == GfxMqd::cp_gfx_hqd_wptr &&
              n48userq::mqd::fence_address_lo == GfxMqd::fence_address_lo && n48userq::mqd::shadow_base_lo == GfxMqd::shadow_base_lo &&
              n48userq::mqd::fw_work_area_base_lo == GfxMqd::fw_work_area_base_lo && n48userq::mqd::cp_gfx_hqd_cntl == GfxMqd::cp_gfx_hqd_cntl &&
              n48userq::mqd::cp_gfx_hqd_base == GfxMqd::cp_gfx_hqd_base && n48userq::mqd::cp_rb_doorbell_control == GfxMqd::cp_rb_doorbell_control &&
              n48userq::mqd::cp_rb_wptr_poll_addr_lo == GfxMqd::cp_rb_wptr_poll_addr_lo && n48userq::mqd::cp_gfx_hqd_rptr_addr == GfxMqd::cp_gfx_hqd_rptr_addr &&
              n48userq::mqd::cp_mqd_base_addr == GfxMqd::cp_mqd_base_addr && n48userq::mqd::cp_gfx_mqd_control == GfxMqd::cp_gfx_mqd_control &&
              n48userq::mqd::kDwords == GfxMqd::kDwords && n48userq::kHqdCntlRbNonPriv == 0x00008000u, "n48_userq_pure.h MQD layout");
#include "native_userq_probe.inc"
IOReturn n1c_g2_stat(uint64_t page, uint64_t *o) {
    using namespace n48native::g2;
    for (uint32_t i = 0; i < kOutN; i++) o[i] = 0;
    if (!multi_on()) { o[0] = kStatOff; return kIOReturnSuccess; }
    if (page == n48retain::kStatDpFaultTest) { o[0] = kStatOk; o[1] = page; o[2] = dp_test_fault(); return kIOReturnSuccess; }   // The test hook
    if (page == n48userq::kStatProbe) { o[0] = kStatOk; o[1] = page; return n1c_userq_probe(o); }   // (C5 / K1) the MES user-queue experiment (boot-arg navi48-userq=1)
    if (page != (uint64_t)kStatGlobal && !stat_page_is_slot(page)) { o[0] = kStatBadArg; return kIOReturnBadArgument; }   // Slots 4..7 are pages 6..9
    if (gCliLock == nullptr || gCtx == nullptr) { o[0] = kStatOk; o[1] = page; return kIOReturnSuccess; }   // nothing ever opened this boot
    if (page == (uint64_t)kStatGlobal) {
        GlobalView g {};
        n48native::g4::WsMidHiTelemetry wsMidStatSnap{};
        IOLockLock(gCliLock);
        g.open = __atomic_load_n(&gOpenFlag, __ATOMIC_SEQ_CST);
        for (uint32_t i = 0; i < kMaxSessions; i++) if (gSlotState[i] == kSlotDead) g.dead++;
        g.othersVram = gVramOthers; g.othersCap = others_vram_cap(vram_total(), appvram_pct());
        if (apps_on()) { g.appVisBytes = gVisOthers; g.appVisCapMiB = (uint32_t)(appvis_cap() >> 20); }   // The visible-pool use of non-WindowServer sessions and its cap
        ws_mid_hi_snapshot_pools_locked(&wsMidStatSnap);
        IOLockUnlock(gCliLock);
        ws_mid_hi_publish_unlocked(wsMidStatSnap, false);
        g.hung = hung_now(); g.emitted = emitted_now(); g.retired = retired_now(g.emitted);
        g.mappedLeakBos = gMappedLeakBos;   // (G4) BOs leaked at close because a CPU mapping outlived the session (read without gCliLock: a diagnostic)
        g.recoveries = gG2.recoveries; g.lastGuiltySlot = gG2.lastGuiltySlot; g.lastGuiltySeq = gG2.lastGuiltySeq; g.collateralTotal = gG2.collateralTotal;
        g.faultNow = fault_snap("sessstat", kStatGlobal);   // R5: read only
        IOLockLock(gCliLock);
        g.faultPrev = gFaultPrev; gFaultPrev = g.faultNow;  // the previous call's word, then this call's is kept for the next
        quar_drain();                                       // 889: buffers whose hold is over leave here even when no application frees anything
        IOLockUnlock(gCliLock);
        if (fault_changed(g.faultPrev, g.faultNow)) N1C_LOG("sessstat: the gcvm fault word CHANGED since the previous sessstat 4: %#llx -> %#llx", (unsigned long long)g.faultPrev, (unsigned long long)g.faultNow);
        global_out(g, o);
        return kIOReturnSuccess;
    }
    const uint32_t slot = stat_slot_of_page(page);
    SessView v {};
    v.vmid = vmid_of_slot(slot);
    IOLockLock(gCliLock);
    v.state = gSlotState[slot];
    Session *s = slot_ptr(slot);
    if (s != nullptr && __atomic_load_n(&s->open, __ATOMIC_ACQUIRE)) {   // the counters are read under gCliLock (a racing selector may be mid-update: a diagnostic)
        v.ws = s->ws; v.app = s->app; v.hello = s->hello; v.poisoned = sess_poisoned(s); v.id = s->id;   // (G4) app
        v.vram = s->vramBytes; v.gtt = s->gttUsed; v.imported = s->importedBytes; v.ptBytes = (uint64_t)s->nblk * kArenaBlockBytes;
        v.lastSeq = __atomic_load_n(&s->emitted, __ATOMIC_ACQUIRE); v.nBos = s->nBos;
        v.uq = uq_state(s); if (n48uqs::had_queue(v.uq)) v.lastSeq = uq_emitted(s);   // C5 / K2
        v.faultAtOpen = s->faultAtOpen;   // R5
        v.vmFaults = __atomic_load_n(&s->vmFaults, __ATOMIC_RELAXED);   // C3d
    }
    IOLockUnlock(gCliLock);
    sess_out(slot, v, o);
    return kIOReturnSuccess;
}

#include "native_s1c_hangrecover.inc"


// ---- 0.1.32 (S3 resume): the sessions across a system sleep ---------------------------------------------------------------------------
// The card loses everything in the sleep and the resume runs the start ladder again on the kernel rings the sessions share. Three parts:
//  (1) n1c_s3_enter / n1c_s3_leave around every session call (the user client's externalMethod) and n1c_s3_hold: while the hold is on
//      new calls wait at the door; the hold waits (bounded) for the calls already inside to leave.
//  (2) n1c_s3_pre_ladder, after the resume zeroed the kernel rings' write-back page: the native retired-seqno slot gets "everything emitted
//      has retired" back (the work in flight at the sleep is lost, nobody may wait for it), the stall clock restarts, and every session queue
//      the old scheduler firmware knew becomes "parked" WITHOUT a firmware call: its next Submit makes it again (the ordinary park path).
//  (3) n1c_s3_post_ladder, after the ladder and the S1b self-test: CONTEXT8..15 of every session slot that exists get the native geometry
//      and their root again (S1b leaves CONTEXT8 on its own test tree; the ladder puts 9..15 back to the boot geometry), and the native
//      write counter restarts where the ladder left the kernel ring.
// The callers are the sleep notice and the resume thread; the sessions are behind the door meanwhile, so no session lock is taken.
// Hold 2 = only the sessions that were open at the sleep wait (ids up to gS3OldMax), until gS3OldUntilNs: a program started after
// the resume gets a new session and runs alone meanwhile (the experiment "does a FRESH context draw after a resume?").
static volatile uint32_t gS3Hold, gS3InCall, gS3OldMax;
static volatile uint64_t gS3OldUntilNs;
static inline bool s3_door_shut(uint32_t sessId) {
    const uint32_t h = __atomic_load_n(&gS3Hold, __ATOMIC_SEQ_CST);
    if (h == 0u) return false;
    if (h == 1u) return true;
    if (now_ns() >= __atomic_load_n(&gS3OldUntilNs, __ATOMIC_ACQUIRE)) { __atomic_store_n(&gS3Hold, 0u, __ATOMIC_SEQ_CST); N1C_LOG("s3resume: session door fully open (the sessions from before the sleep run again)"); return false; }
    return sessId <= __atomic_load_n(&gS3OldMax, __ATOMIC_ACQUIRE);
}
void n1c_s3_hold_old(uint32_t seconds) {
    __atomic_store_n(&gS3OldMax, gSessSeqCounter, __ATOMIC_RELEASE);
    __atomic_store_n(&gS3OldUntilNs, now_ns() + (uint64_t)seconds * 1000000000ull, __ATOMIC_RELEASE);
    __atomic_store_n(&gS3Hold, 2u, __ATOMIC_SEQ_CST);
    N1C_LOG("s3resume: session door open for NEW sessions only (ids above %u) for %u s; the sessions from before the sleep wait", gSessSeqCounter, seconds);
}
bool n1c_s3_enter(uint32_t sessId) {
    for (uint32_t waited = 0u;;) {
        (void)__atomic_add_fetch(&gS3InCall, 1u, __ATOMIC_SEQ_CST);
        if (!s3_door_shut(sessId)) return true;
        (void)__atomic_sub_fetch(&gS3InCall, 1u, __ATOMIC_SEQ_CST);
        if (waited >= 120000u) return false;      // two minutes: the resume never takes that long; the call fails NotReady
        IOSleep(5); waited += 5u;
    }
}
void n1c_s3_leave() { (void)__atomic_sub_fetch(&gS3InCall, 1u, __ATOMIC_SEQ_CST); }
uint32_t n1c_s3_hold(bool on, uint32_t waitMs) {
    __atomic_store_n(&gS3Hold, on ? 1u : 0u, __ATOMIC_SEQ_CST);
    uint32_t inside = __atomic_load_n(&gS3InCall, __ATOMIC_SEQ_CST), waited = 0u;
    if (on) for (; inside != 0u && waited < waitMs; waited++) { IOSleep(1); inside = __atomic_load_n(&gS3InCall, __ATOMIC_SEQ_CST); }
    N1C_LOG("s3resume: session door %s; %u call(s) still inside after %u ms", on ? "CLOSED" : "open again", inside, waited);
    return inside;
}
// Applications write into their BAR0-mapped video memory buffers (upload buffers, descriptor sets, uniforms) WITHOUT a driver call,
// so the session door does not stop them. Whatever they wrote after the save, or between the wake and the write-back, was replaced by the
// saved copy: the first frame after a resume then ran on stale data (0.1.33..39: its shaders loaded pointers from descriptors that were not
// the frame's -> reads at 0 and at descriptor words -> the processor stopped). IOKit's own tool for this (what IOGraphics does with a
// frame buffer's memory across a mode change): redirect the mapping. While redirected, a task that touches the mapping waits in its page
// fault; nothing is lost and nothing stale is read. `on` = before the copy is taken; off = after the memory is back.
uint32_t n1c_s3_redirect(bool on) {
    uint32_t n = 0u, bad = 0u;
    for (uint32_t k = 0u; k < kMaxSessions; k++) {
        Session *v = slot_ptr(k);
        if (v == nullptr) continue;
        for (uint32_t h = 0u; h < v->bosHi && h < N48N_MAX_BOS; h++) {
            if (!v->boUsed[h] || v->bo[h].kind != kBoVis) continue;
            IODeviceMemory *md = v->bo[h].vmd;
            if (md == nullptr) continue;
            md->retain();
            if (md->redirect(kernel_task, on) == kIOReturnSuccess) n++; else bad++;
            md->release();
        }
    }
    N1C_LOG("s3resume: %u application mapping(s) of visible video memory %s (%u refused)", n, on ? "REDIRECTED: a task that touches one waits" : "released", bad);
    return n;
}
// The work already on the queues finishes before the copy is taken (bounded): the kernel ring's retired seqno and every active session queue.
uint32_t n1c_s3_wait_idle(uint32_t waitMs) {
    if (gCtx == nullptr || gCtx->cp.wb_cpu == nullptr) return 0u;
    uint32_t waited = 0u, busy = 0u;
    for (;; waited++) {
        const uint64_t em = emitted_now();
        busy = retired_now(em) < em ? 1u : 0u;
        for (uint32_t k = 0u; k < kMaxSessions; k++) { Session *v = slot_ptr(k); if (v != nullptr && uq_active(v) && uq_retired(v) < uq_emitted(v)) busy++; }
        if (busy == 0u || waited >= waitMs) break;
        IOSleep(1);
    }
    N1C_LOG("s3resume: queues before the copy: %s after %u ms (%u still busy)", busy ? "NOT idle" : "idle", waited, busy);
    return busy;
}
void n1c_s3_pre_ladder() {
    if (gCtx == nullptr || gCtx->cp.wb_cpu == nullptr) { N1C_LOG("s3resume: sessions: no native context yet, nothing to carry over"); return; }
    const uint64_t em = __atomic_load_n(&gEmitted, __ATOMIC_ACQUIRE);
    *seq_slot() = em;
    sysmem_wmb();
    if (gHangLock != nullptr) IOLockLock(gHangLock);
    gHang.lastRetired = em; gHang.tProgress = now_ns();
    if (gHangLock != nullptr) IOLockUnlock(gHangLock);
    uint32_t parked = 0u;
    for (uint32_t k = 0u; k < kMaxSessions; k++) {
        Session *v = slot_ptr(k);
        if (v == nullptr || !uq_active(v)) continue;
        __atomic_store_n(&v->uqState, (uint32_t)n48uqs::kParked, __ATOMIC_RELEASE);
        __atomic_store_n(&v->uqBase, n48uqs::base_after_park(uq_base(v), v->uqWc), __ATOMIC_RELEASE);
        v->uqWc = 0ull;
        if (v->uqBudget) { v->uqBudget = false; uq_budget_give(); }
        parked++;
    }
    N1C_LOG("s3resume: sessions before the ladder: retired = emitted = %llu on the kernel ring; %u session queue(s) marked parked (made again at their next Submit); hung %u",
            (unsigned long long)em, parked, gHang.hung ? 1u : 0u);
}
// Every piece of BAR0-visible video memory the sessions own: the page-table arena blocks (open and closed sessions) and the
// visible-pool buffers. The resume writes them again from its saved copy AFTER the ladder (0.1.33: the write before the ladder did not
// hold: WindowServer's first Submit after the wake faulted reading its own command buffer).
void n1c_s3_owned_ranges(void (*fn)(void *, uint64_t mc, uint64_t bytes, uint32_t kind), void *ctx) {
    if (gCtx == nullptr || fn == nullptr) return;
    for (uint32_t k = 0u; k < gPtN; k++) if (gPt[k].gpu_va != 0ull) fn(ctx, gPt[k].gpu_va, kArenaBlockBytes, 0u);
    for (uint32_t k = 0u; k < kMaxSessions; k++) {
        Session *v = slot_ptr(k);
        if (v == nullptr) continue;
        for (uint32_t h = 0u; h < v->bosHi && h < N48N_MAX_BOS; h++) {
            if (!v->boUsed[h] || v->bo[h].kind != kBoVis || v->bo[h].mc == 0ull) continue;
            fn(ctx, v->bo[h].mc, v->bo[h].a.size ? v->bo[h].a.size : v->bo[h].size, 1u);
        }
    }
}
void n1c_s3_post_ladder() {
    if (gCtx == nullptr || gCtx->dev == nullptr) return;
    DeviceContext &dev = *gCtx->dev;
    CPContext &cp = gCtx->cp;
    uint32_t roots = 0u, parks = 0u, bad = 0u;
    for (uint32_t k = 0u; k < kMaxSessions; k++) {
        Session *v = slot_ptr(k);
        if (v == nullptr || !n48native::g2::slot_static(k) || !n48native::g2::vmid_programmable(v->vmid)) continue;
        const CtxRegs r = ctx_regs(v->vmid);
        const uint32_t before = RREG32(dev, r.cntl);
        if (!ctx_geometry_ok(before)) WREG32(dev, r.cntl, cntl_native(before));
        const uint32_t cntl = RREG32(dev, r.cntl);
        const bool open = __atomic_load_n(&v->open, __ATOMIC_ACQUIRE) && v->rootPa != 0ull;
        const uint64_t root = open ? v->rootPa : gPark.pa;
        uint32_t rc = kOk;
        if (root != 0ull) rc = program_root(v->vmid, root);
        if (open) roots++; else if (root != 0ull) parks++;
        if (rc != kOk || !ctx_geometry_ok(cntl)) bad++;
        N1C_LOG("s3resume: CONTEXT%u (slot %u, %s): CNTL %#010x -> %#010x, root %#llx, rc %u", v->vmid, k, open ? "open" : "closed", before, cntl, (unsigned long long)root, rc);
    }
    const uint64_t em = __atomic_load_n(&gEmitted, __ATOMIC_ACQUIRE);
    const uint64_t old = gWc;
    gWc = cp.wptr; gG1.liveStart = gWc;
    *seq_slot() = em;
    sysmem_wmb();
    if (gHangLock != nullptr) IOLockLock(gHangLock);
    gHang.lastRetired = em; gHang.tProgress = now_ns();
    if (gHangLock != nullptr) IOLockUnlock(gHangLock);
    __atomic_store_n(&gS3Probes, 6u, __ATOMIC_RELEASE);
    N1C_LOG("s3resume: sessions after the ladder: %u root(s) and %u park root(s) programmed (%u not right); native write counter %llu -> %llu (kernel ring wptr %u, rptr %u); retired = emitted = %llu",
            roots, parks, bad, (unsigned long long)old, (unsigned long long)gWc, cp.wptr, cp.rptr_cpu ? *cp.rptr_cpu : 0u, (unsigned long long)em);
}
} // namespace amdgpu
// VCN45-BEGIN
#include "vcn_runtime_alloc.inc"
// VCN45-END
// VCN48-BEGIN
#include "vcn_service_native.inc"
// VCN48-END
