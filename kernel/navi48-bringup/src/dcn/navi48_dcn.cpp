// DP51-BEGIN
#include "dp51_policy.h"
// DP51-END
// VCN50-BEGIN
#include "../amd/vcn50.h"
// VCN50-END
// VCN45-BEGIN
#include "amd/psp_owner.h"
// VCN45-END
//
//  navi48_dcn.cpp — the kext side of Track D stage 1: our own DCN 4.1 display control.
//
//  Three jobs, and nothing else:
//    1. arm the DCN 4.1 layer (src/dcn41) against the DMU segment bases THIS card's IP
//       discovery table reports, with the write allowlist armed against the same bases;
//    2. classify, acknowledge and count DCE interrupts out of our IH ring (T2-VBL);
//    3. answer the two read-mostly verbs `dcnstate` and `dcnvbl`.
//
//  SAFETY. The only path from this file to a register write is dcn_wreg(), and dcn_wreg()
//  calls dcn41_allow_write() first and returns without touching hardware on false. There
//  is no second path: the dcn41 layer holds no pointer to the card, only this callback.
//  The allowlist refuses everything outside the explicit DCN 4.1 display ranges, and
//  refuses the SMN indirect windows and the named SMU/PSP/SMUIO blocks before it even
//  consults those ranges (src/dcn41/dcn41_allow.h). Nothing in this file reaches power,
//  voltage, clock-limit or firmware-ROM state, and T2 writes exactly one field:
//  OTG_GLOBAL_SYNC_STATUS's interrupt enable/ack bits on the lit OTG.
//
// VCN43-BEGIN
#include "../amd/vcn_runtime.h"
#include "../amd/card_profile.h"   // Amdgpu::tester_desktop()
// VCN43-END
// HDMI47-BEGIN
#include "navi48_hdmiretime.h"
// HDMI47-END
#include "navi48_dcn.hpp"
#include "../Navi48MainRates.h"
// HDMI40-BEGIN
#include "navi48_hdmiedid.hpp"
#include "navi48_hdmiedid_flow.h"
// HDMI40-END
#include "navi48_first_fault.h"
#include "navi48_topology_gate.h"
void n48disp_arrival(uint32_t inst, const char *why);   // local patch (m6-routing E), amd/native_disp.cpp (global scope)
bool n48fb_nub_exists_idx(uint32_t index);              // Navi48DisplayNub.cpp (global scope)
#include "navi48_display_ownership.h"
#include "../amd/display_memory_observer.h"
#include "navi48_hdmi_fw_stage.h"
#include "navi48_rx4_executor.hpp"
#include "navi48_hdmi_trial_gate.h"
#include "navi48_hdmi_rate_gate.h"
#include "navi48_scdc_transport.h"
#include "Navi48Bringup.hpp"
#include "Navi48DpSnapshotCopy.h"
#include "ipdiscovery.hpp"
#include "amd/amdgpu_regs.h"
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceTreeSupport.h>   // gIODTPlane: the NVRAM switch of a main move (navi48_mainmove.inc)
#include <sys/vnode.h>                   // the main move's trace file (navi48_mainmove.inc)
#include <sys/fcntl.h>
#include <sys/mount.h>
#include <kern/clock.h>
#include <IOKit/graphics/IOFramebuffer.h> // read-only same-PCI boot cursor prerequisite
#include <kern/clock.h>
#include <kern/thread.h>            // kernel_thread_start, the scanout watchdog (the kext's established out-of-lock deferral)
#include <libkern/OSAtomic.h>
#include <pexpert/pexpert.h>         // PE_parse_boot_argn (navi48-row120)
#include "amd/navi48_dp_shared_clock_binding.h"
#include "amd/navi48_dp_dto_io.hpp"
#include "navi48_dp_abort.h"
#include "amd/smu_dp_thermal_api.h"
#include "navi48_dp160_coordinator.h"
#include "amd/smu_dal.h"            // Amdgpu::dal_busy() - the mode trial and the DAL step refuse each other
#include "amd/native_s1b.h"         // native_s1b_state() - the scanout path exists on native boots only
#include "amd/native_s1c.h"         // (M4c) amdgpu::n1c_d2_alloc / n1c_d2_free - the two monitor B scanout buffers, allocated and freed under the native client lock
#include "Navi48NativeABI.h"        // N48n_scan_query / n48n_scan_status (filled here)
#include "navi48_dp_scan_hold.h"
#include "navi48_dp160_rounds.h"   // (D1b-2) the round re-arm rules (pure)
#include "navi48_engine_view_pure.h"   // option 4: the engine view (connector + pipe exchange)
#include "navi48_dp2_engine_rows_pure.h"   // option 4 (4b): the 4K's high rates as rows of the second display
#include "navi48_dp2_engine_producer_pure.h"   // option 4 (4c): instance 1 as the engine's producer
#include "navi48_dp_pair_runtime.h"
#include "navi48_dp_scan_return.h"
#include "../Navi48FbWriters.h"
#include "../Navi48DpCursor.h"
#include "navi48_dp_cursor_poll_pure.h"
#include "../Navi48DpMode.h"
#include "../Navi48DpMode2.h"
#include "../Navi48DpWant.h"         // (A1b) the mode macOS selected -> return / round
#include <kern/thread_call.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSSymbol.h>
extern bool navi48_legacy_scanout_mapping_issued();
#include "navi48_hdmi_vbl_clock.h"       // roadmap-4k160 794
#include "../Navi48DpTimingKeys.h"         // roadmap-4k160 795
#include "navi48_dp_linktest_pure.h"     // The DP 4K120 link test (navi48_dp_linktest.inc)
#include "navi48_dp120_coordinator.h"
#include "navi48_dp_clock_probe.h" // 699: isolated pre-pause clock-only diagnostic
#include "navi48_dp_dsc_preflight.h"
#include "dcn41_dp_profile60.h"
#include "dcn41_dp_dyn_profile.h"
#include "navi48_dp4k_pure.h"
#include "dcn41_dp_hdr.h"          // HDR static metadata SDP
#include "Navi48DpHdr.h"           // RDNA4FB's HDR answer
#include "Navi48DpVrr.h"           // RDNA4FB's Variable-mode answer
#include "../Navi48UserClientABI.h"
#include "../Navi48DmubPsp.h"    // 851 (N3): the boot transition calls D2 / D3 itself
#include "../Navi48DmubBoot.h"
extern "C" {
#include "dcn41_dp_secondary.h"   // 852 (H2): the mode-switch profiles' second-display rows
}
// 869: the headers below are C++ (namespaces, templates); 853 .. 868 had them inside the block above by accident (harmless then: inline functions only)
#include "navi48_dp2_pure.h"   // (C3, M-A) the pure half of the second DisplayPort link (+ ../Navi48Dp2ABI.h)
#include "navi48_dp2_rate_pure.h"   // (C3 S2b) the step list of a refresh-rate change of the second DisplayPort display
#include "navi48_main_depth_pure.h"   // What the main display's link carries at the stream's real depth
#include "navi48_dp2_hotplug_pure.h"   // The hot-plug watcher's decisions
#include "navi48_dp2_modes_pure.h"   // (S3b) the second display's mode table from its EDID
#include "navi48_mainmove_pure.h"   // H-B
#include "navi48_dp2_live_pure.h"   // live swap, stage L2
#include "navi48_dp2_idle_pure.h"      // hp1: the second display's slot without a display at boot
#include "navi48_dp2_hdmi_pure.h"     // hp2: the slot's HDMI row
#include "navi48_dp2_hdmi_rate_pure.h" // hp3: its rate change
#include "navi48_dp2_hdmic_pure.h"     // The HdmiC adoption
#include "navi48_hpd_observe_pure.h"   // hp1: the hot-plug lines of all four connectors, observed (ring log + Navi48,HotplugSeen)
#include "n48dml.h"   // (S3a) the display model (../dml), plain C behind extern "C"
#include "../Navi48AuxOwner.h"
#include "edidaux.hpp"          // (C3 S2) RDNA4FB's E-DDC session over DP AUX (pure), used for the second link's EDID
#include "navi48_coldplan_table.h"   // The recorded cold plan (navi48_coldlight.inc)
#include "navi48_bootcap.h"          // The boot capture the cold light reads
#include "navi48_roleswap_pure.h"     // The role swap: the DIG2 cold plan and its decision (navi48_coldlight.inc)
#include "navi48_scanout_pure.h"    // The decisions (host-tested)
#include "amd/native_disp_pure.h"     // (V1) vbl_period_ns / vbl_delay_ns (the vblank timing sample)
#include "amd/native_disp.h"          // N48m6_latched_on (the scan_query flag)
#include "navi48_modetrial_pure.h"   // (native S2d) the timed mode trial - decisions AND sequences, host-tested through a Hw interface
#include "Navi48DisplayOps.h"          // The monitor B's mode constants (fbEdid reads blocks 0 and 1 over DDC line 3)

extern "C" {
#include "dcn41.h"
#include "dcn41_allow.h"
#include "dcn41_otg_timing.h"
#include "dcn41_modes.h"      // build 0.0.514 B2: the sink's EDID timings (pixel clock, porches) for liveRaster
}
#include "navi48_liveraster.h"   // The read-only raster device (no bind dependency)
#include "navi48_dispread_flow.h"   // The sequences of ddcread / dmubring / dispcensus (host-tested over fake engines)
#include "navi48_dmubcmd_flow.h"     // (M2/M3) the sequences of dmubsend / dmubmode / dmubctx (host-tested over a fake DMUB)
#include "navi48_scanx_flow.h"       // (M6 Stage 1b) the sequences of instance 2's scanout (host-tested over a fake HUBP2)
#include "navi48_hdmi_lease.h"
#include "navi48_hdmi_dmub.h"
#include "navi48_hdmi_measure.h"
#include "navi48_hdmi_buffers.h"
#include "navi48_hdmi_fifo.h"
#include "navi48_hdmi_packet_state.h"
#include "navi48_hdmi_route.h"
#include "navi48_hdmi_registers.h"
#include "navi48_hdmi_boot_latch.h"   // login-window HDMI trial: known HUBP0 boot latch policy
#include "navi48_prehold_owner.h"      // roadmap-4k160 Option A: single HDMI/DAL owner
#include "navi48_dp160_prehold.h"       // roadmap-4k160: pre-desktop hold sequencer + receipt
#include "../amd/n48_foreign_clock_pure.h"   // roadmap-4k160 880
#include "../Navi48ThermalABI.h"   // roadmap-4k160 885: the temperature / fan reading (selector 35)
#include "navi48_pstate_watch.h"        // roadmap-4k160 E5: read-only p-state/DMUB/mailbox watch
#include "navi48_dp_dto_io.hpp"         // roadmap-4k160: n48shared::Registers readback
#include "navi48_ufclear_pure.h"      // Verb 109 `ufclear` (the OPTC underflow clear strobe, ODM0 / ODM2 only)
#include "navi48_disp2_flow.h"       // (M4d) the sequence of `disp2 timing|connect|off|status` (host-tested over a register-file model with the real allowlist)
extern "C" {
#include "dcn41_dmub.h"             // Dcn41_dmub_probe (reads only)
}

IOService *navi48_bringup_service(void);   // Navi48Bringup.cpp (cursorCmRoundBegin publishes Navi48,CursorCmHold)
namespace {
// Admission only: no engine lock is held by this barrier. Never exposed to user selectors.
n48hdmilease::Gate gHdmiLease;
// VCN55-BEGIN
// Pipe-1 structural operations drain before VCN; presents stay open.
// This is a real independent mutation lease, bound to native owner + scan gen.
n48hdmilease::Gate gV55Pipe1Mutators;
static uint32_t gV55SecondaryToken=0;
// VCN55-END
n48topology::Gate gDisplayTopology;

// How many DCE IH entries we log verbatim per enable. Counting is not witnessing, so the
// first few are kept in full; after that only the counters move (a 60 Hz source would
// otherwise write 60 lines a second into a 2 MiB ring).
constexpr uint32_t kDceLogBudget = 12;

// Storm guard. A source we enabled must never be able to spin the work loop indefinitely:
// past this many entries since the enable, the handler disables it itself and says so. At
// the expected 60 Hz this is 55 minutes; at any storm rate it trips in well under a second.
constexpr uint64_t kDceStormCap = 200000;

// The first REAL timing change: how many lines to add to OTG_V_TOTAL. Compiled in, not caller-chosen.
// 1481 -> 1501 lines takes the lit output from 59.951 Hz to 59.152 Hz. Chosen because:
//   * only v_total moves, so h_total and the pixel clock are untouched and the HORIZONTAL line rate
//     stays 88.79 kHz - the DP link, its symbol clock and the PHY see no change whatsoever;
//   * the active area is untouched (the guard in dcn41_otg_timing_adjust_v_total refuses anything
//     that would collide with the vertical blank start);
//   * 59.152 Hz is well inside the SINK-A's OWN advertised vertical range of 48..180 Hz, read
//     from its EDID range descriptor (edid-capture.txt, descriptor 0xfd:
//     0x30 = 48, 0xb4 = 180);
//   * it is 8 frames in 10 seconds away from the old rate, so the frame counter can prove it.
constexpr int32_t kVTotalDeltaLines = 20;

struct DcnState {
	Navi48Bringup       *owner      { nullptr };
	amdgpu::DeviceContext *dev      { nullptr };
	bool                 armed      { false };
	uint32_t             initStatus { 0xFFFFFFFFu };
	uint32_t             seg[DCN41_NUM_SEGS] { 0, 0, 0, 0, 0 };
	struct dcn41_dev     d          {};
	struct dcn41_allow_state allow  {};
	const char          *tag        { "?" };

	// what we enabled, so `dcnvbl 0` and the storm guard can undo exactly that
	bool     srcEnabled { false };
	uint8_t  srcKind    { 0 };            // enum dcn41_irq_kind
	uint8_t  srcInst    { 0 };
	uint64_t enabledAtNs { 0 };
	uint64_t entriesAtEnable { 0 };
	bool     stormTripped { false };

	// IH counters
	uint64_t dceEntries { 0 };
	uint64_t dceByKind[DCN41_IRQ_KIND_COUNT] { };
	uint64_t dceVupdate[DCN41_NUM_PIPES] { };
	uint64_t dceVstartup[DCN41_NUM_PIPES] { };
	uint64_t dceUnclassified { 0 };
	uint64_t ackFailures { 0 };
	uint64_t firstEntryNs { 0 }, lastEntryNs { 0 };
	uint32_t logBudget { 0 };

	// ---- T3-FLIP state ----
	bool     flipPrepared { false };
	uint64_t origMc       { 0 };      // the console plane address, saved before the first flip
	uint64_t testMc       { 0 };      // our test buffer, MC space
	uint64_t testVramOff  { 0 };      // the same buffer as a VRAM byte offset (for the BAR0 fill)
	uint64_t testBytes    { 0 };
	uint32_t fbWidth      { 0 };      // ALL FOUR read from the HUBP's own registers, never assumed
	uint32_t fbHeight     { 0 };
	uint32_t fbPitchPx    { 0 };
	uint32_t fbPixFmt     { 0 };
	uint32_t fbSwMode     { 0xFFFFFFFFu };
	uint32_t flipHubp     { 0 };
	uint32_t flipOtg      { 0 };
	bool     flipHeld     { false };  // our buffer is on screen RIGHT NOW
	uint32_t heldFrames   { 0 };
	uint32_t heldFrameCap { 0 };
	uint64_t flipsIn      { 0 }, flipsOut { 0 }, watchdogRestores { 0 };

	// ---- the same-mode re-timing ----
	bool     goldenValid  { false };    // the timing as it was BEFORE we ever wrote it, this boot
	struct dcn41_otg_timing golden {};
	uint64_t retimings    { 0 }, retimingStalls { 0 }, goldenRestores { 0 };
};

DcnState gDcn;

// ---- build 0.0.603 (native S2a): the native scanout state. Everything below is inert unless a native N48N client Acquires. ----
// LOCK ORDER (kext-wide, pinned by tests/native_s2a_test.cpp): the native client's lock (amd/native_s1c.cpp) -> gScan.lock, never the other way. The
// interrupt handler takes ONLY gScan.lock; nothing sleeps while holding it (the restore drops it around every wait), so ihEntry can
// never wait on a sleeper. One field is read WITHOUT the lock: `active` (ihEntry's cheap test).
struct ScanState {
    n48dm::Scope observationScope{}; // lifecycle captured by the acquisition
	IOLock  *lock        { nullptr };
	volatile uint32_t active { 0 };     // 1 from Acquire until the restore completes
	bool     acquired    { false };
	bool     restoring   { false };
	bool     haveConsole { false };     // the console MC was learned at a first Acquire this boot (kept across releases for `dcnflip 0`)
	bool     geomWarned  { false };
	bool     wantRestore { false };     // set by the IRQ handler (which may not sleep): the watchdog thread does the restore
	const char *wantWhy  { nullptr };
	uint64_t consoleMc   { 0 };
	uint64_t consoleBytes { 0 };
	uint32_t width { 0 }, height { 0 }, pitchPx { 0 };
	uint32_t gen         { 0 };         // bumped at every Acquire; a pin recorded under an older one is stale
	n48scan::Table tbl   {};
	bool dpPrivateTable=false;
	n48dpscanreturn::Original dpOriginal{};
	n48dppair::Runtime dpPair {}; // populated only by the private, qualified DP LIVE handoff
	n48dpscan::Hold dpHold {}; // dormant: only the private DP transaction APIs can claim this
	uint32_t dpLeaseToken { 0 }; // existing shared admission gate; retained across faults
	uint32_t dpClosing { 0 }; // atomic, sticky once service termination is requested
	n48scan::FcExt fc    {};
	n48scan::Storm storm {};
	uint64_t presentSeq { 0 }, vupdates { 0 }, latchIrq { 0 }, latchPoll { 0 }, refused { 0 }, geomRefused { 0 };
	uint64_t wdRestores { 0 }, stormTrips { 0 }, acquires { 0 }, restores { 0 }, restoreFailures { 0 };
	bool     restoreFailed { false };   // the last restore was NOT verified: the plane may still be scanning a client buffer, so pinned BOs must be LEAKED, never freed
	volatile uint32_t watchdogAlive { 0 };   // watchdog threads not yet finished (Navi48Bringup::stop waits for 0 before it unmaps the registers)
	uint64_t firstLatchNs { 0 }, lastLatchNs { 0 }, lastActivityNs { 0 };
};
ScanState gScan;
// 0.0.996 (HDR stage 3, 10-bit desktop). The rate engines require the DP plane(s) at format 8 (their pre-checks read
// DCSURF_SURFACE_CONFIG == 8 and their profiles write 8). While gScanFmtHold > 0 (a counted hold: a running dp160TrialRate operation, after
// its own quick refusals) or gScanFmtBootHold (the boot's first transition may start) every Present is ACCEPTED but scanned as format 8; a
// 10-bit frame then shows wrong colours for that time, nothing is refused (a refusal after the copy fails the producer closed). When the
// holds end, the plane(s) take the format of the last Present again (gScanFmtLast), so a static desktop is right again without a new frame.
uint32_t gScanFmtHold = 0, gScanFmtBootHold = 1, gScanFmtLast = 8;   // The boot hold starts ON (see scanFmtBootHold)
// (10-bit desktop in SDR) gScanFmtPreHold = a rate operation is about to take the format hold while a 10-bit frame is on the screen; the
// bundle asks before every 10-bit DP copy (scanSlotFormat word 0x200) and copies ARGB8888 while any hold or the pre-hold is up, so
// the plane goes to 8 under an 8-bit frame (no wrong colours). gScanFmtBootQueryNs = the first such question of the boot (the boot hold's limit).
uint32_t gScanFmtPreHold = 0;
// HDR vividness level (percent, 100 = identity) the bundle sent with selector 24 word 0x10000 | level; 0 = none (built-in default)
uint32_t gHdrVividWant = 0;
// HDR brightness gain (percent of the PQ code value, 100 = none) from selector 24 word 0x20000 | gain; 0 = none (100)
uint32_t gHdrVividGain = 0;
uint64_t gScanFmtBootQueryNs = 0;
// The format the bundle NOTED for each DP slot (scanSlotFormat: the Vulkan library's present calls cannot carry a flag, so the
// bundle says it in a call of its own before the Present; scan lock). gScanFmtDead: a plane did not take ARGB2101010 - 8 for the boot.
uint8_t gScanSlotFmt[3] = { 8, 8, 8 };
uint32_t gScanFmtDead = 0, gScanFmtMiss = 0, gScanFmtEver10 = 0;   // Ever10: a 10-bit Present was asked for in this boot (before it, 0.0.996's compare-only writes)
uint64_t gScanFmtNotes = 0;
uint64_t gHdrHoldUntil = 0;
uint64_t gScanFmtSwitches = 0;

// ---- build 0.0.605 (native S2d): the timed mode trial. State only; the Hw callbacks and the selector are at the end of this file. ----
// LOCK RANK: gMtLock is a LEAF (nothing that takes another lock is called under it: only register I/O, the clock, the log, IOSleep / IODelay). 0.0.606: the trial's hardware sequences (the DP1 resync,
// the OTG update lock, the restore) HOLD it across their bounded waits (IODelay of a few microseconds, IOSleep(60) in the blank), so the watchdog's restore and the trial thread can never interleave; the
// longest hold is one resync with its retry (~1 s). Everything that can contend for it (the watchdog, `dcnmode 0`, request_abort, the kext stop) only ever blocks briefly on it, in a context that may sleep.
// The scanout lock is taken WITHOUT it (mt_plane_acquired);
// scanAcquire reads gMt.busy with a plain atomic load under the scanout lock, so it never waits on gMtLock. The interrupt handler never touches either.
// (HELD mode, row 120) LOCK ORDER, all four of them (pinned by tests/native_s2d_test.cpp): the native client lock -> scan lock -> [nothing]; gMtLock is a LEAF and is never held together with the scan lock
// (in either order) nor with the client lock; SmuSeq (the PMFW mailbox, taken by the clock hold's raise / release inside the amd layer) is never held with any of them, and the hold's raise / release run with NO lock held.
// The hold runs on ONE kernel thread that is the trial thread (mt_hold_runner); its end goes through THE restore (restore_run), whose FIRST step (hold_begin_end -> mt_scan_release -> scan_restore) takes the scan
// lock with no other lock held; only THEN does it take gMtLock for the timing restore. scanAcquire (scan lock held) reads the hold's atomic words only. The client's close takes the client lock -> scan lock (its own
// plane restore), drops the scan lock, and then only stores atomic words (modeHoldSessionClosed): no DAL call, no sleep and no gMtLock anywhere under the client lock. No DAL / PMFW call is made under any of the locks.
n48mt::State gMt;
IOLock *gMtLock = nullptr;
volatile uint32_t gMtHoldAlive = 0;   // Hold runner threads not yet finished (scanShutdown waits for 0 before the registers are unmapped)
volatile uint32_t gMtWdAlive = 0;   // watchdog threads not yet finished (scanShutdown waits for 0 before the registers are unmapped)

// The read-only raster device (navi48_liveraster.h), built by attach() at start().
n48lr_ro gLr {};
// Its read callback: a plain BAR5 read through the device context, no allowlist bookkeeping (it is not the armed layer).
uint32_t lr_rreg(void *cookie, uint32_t abs_dword) {
	return amdgpu::RREG32(*static_cast<amdgpu::DeviceContext *>(cookie), abs_dword);
}

uint64_t now_ns() {
	uint64_t abs = mach_absolute_time();
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(abs, &ns);
	return ns;
}

// Boot-arg navi48-dmubcmd=1 (default OFF) latches the three DMUB command verbs (95 / 96 / 97). Read and latched ONCE (attach() at start() reads it; the first verb call reads it if attach did not); first writer wins.
volatile uint32_t gDmLatch = N48DM_LATCH_UNSET;
bool dm_latched_on() {
	uint32_t l = __atomic_load_n(&gDmLatch, __ATOMIC_ACQUIRE);
	if (l == N48DM_LATCH_UNSET) {
		uint32_t v = 0;
		bool present = PE_parse_boot_argn("navi48-dmubcmd", &v, sizeof(v));
		if (amdgpu::tester_desktop()) { present = true; v = 1u; }   // The RX 9060 XT desktop step (its HDMI second display needs the firmware commands)
		uint32_t unset = N48DM_LATCH_UNSET;
		__atomic_compare_exchange_n(&gDmLatch, &unset, n48dm_latch_value(present ? 1 : 0, v), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
		l = __atomic_load_n(&gDmLatch, __ATOMIC_ACQUIRE);
		N48LOG("dmubcmd: boot-arg navi48-dmubcmd %s: the DMUB command verbs (95 dmubsend, 96 dmubmode, 97 dmubctx) are %s for this boot", present ? (v == 1u ? "=1" : "present but not 1") : "absent", n48dm_latch_is_on(l) ? "ENABLED" : "OFF");
	}
	return n48dm_latch_is_on(l);
}

// Boot-arg navi48-disp2=1 (default OFF) latches verb 98 `disp2` (the second-display test pattern, stage M4d). Same shape as the dmubcmd latch: read once, first writer wins.
volatile uint32_t gD2Latch = N48D2_LATCH_UNSET;
bool d2_latched_on() {
	uint32_t l = __atomic_load_n(&gD2Latch, __ATOMIC_ACQUIRE);
	if (l == N48D2_LATCH_UNSET) {
		uint32_t v = 0;
		bool present = PE_parse_boot_argn("navi48-disp2", &v, sizeof(v));
		if (amdgpu::tester_desktop()) { present = true; v = 1u; }   // The RX 9060 XT desktop step (verb 98 brings its HDMI second display up)
		uint32_t unset = N48D2_LATCH_UNSET;
		__atomic_compare_exchange_n(&gD2Latch, &unset, n48d2_latch_value(present ? 1 : 0, v), false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
		l = __atomic_load_n(&gD2Latch, __ATOMIC_ACQUIRE);
		N48LOG("disp2: boot-arg navi48-disp2 %s: verb 98 (disp2 timing|connect|off|status: OTG1 -> DIG2 test pattern) is %s for this boot", present ? (v == 1u ? "=1" : "present but not 1") : "absent", n48d2_latch_is_on(l) ? "ENABLED" : "OFF");
	}
	return n48d2_latch_is_on(l);
}

// ---- the dcn41 device callbacks -------------------------------------------------------
// rreg is ungated (a read cannot change the card) but counted; wreg is the allowlist gate.

uint32_t dcn_rreg(void *cookie, uint32_t abs_dword) {
	auto *s = static_cast<DcnState *>(cookie);
	if (!s || !s->dev || !s->dev->rmmio) return 0xFFFFFFFFu;   // The display layer is not bound (bind() never ran): no register, never a fault
	dcn41_allow_note_read(&s->allow);
	return amdgpu::RREG32(*s->dev, abs_dword);
}

// roadmap-4k160 E5: READ-ONLY snapshot of the dwords in n48psw::kRegs. Logs only what
// changed since the previous snapshot. No write, no SMU message, no lock besides a
// try-flag (a concurrent caller simply skips its snapshot).
static n48psw::State gPsw;
static uint32_t gPswBusy;
void pstateWatch(const char *tag, uint64_t arg) {
	if (!gDcn.dev || !gDcn.dev->rmmio) return;
	if (__atomic_exchange_n(&gPswBusy, 1u, __ATOMIC_ACQ_REL)) return;
	static uint32_t now[n48psw::N], prev[n48psw::N];
	const bool first = !gPsw.have;
	const uint64_t mask = n48psw::take(gPsw, gDcn.seg[2], gDcn.dev->rmmioSize / 4,
		[](uint32_t a, uint32_t &v) { v = dcn_rreg(&gDcn, a); return true; }, now, prev);
	const unsigned long long t = (unsigned long long)(::now_ns() / 1000ull);
	if (!mask) {
		N48LOG("pswatch #%u %s %#llx t=%llu: no change", gPsw.seq, tag, (unsigned long long)arg, t);
	} else {
		char line[400]; unsigned len = 0, part = 0;
		for (unsigned i = 0; i <= n48psw::N; ++i) {
			const bool flush = i == n48psw::N || len > 300;
			if (flush && len) {
				line[len] = 0;
				N48LOG("pswatch #%u %s %#llx t=%llu%s.%u: %s", gPsw.seq, tag, (unsigned long long)arg, t, first ? " FULL" : "", part++, line);
				len = 0;
			}
			if (i == n48psw::N) break;
			if (!(mask & (1ull << i))) continue;
			const int n = first ? snprintf(line + len, sizeof(line) - len, "%s=%#x; ", n48psw::kRegs[i].name, now[i])
			                    : snprintf(line + len, sizeof(line) - len, "%s %#x->%#x; ", n48psw::kRegs[i].name, prev[i], now[i]);
			if (n > 0 && unsigned(n) < sizeof(line) - len) len += unsigned(n);
		}
	}
	__atomic_store_n(&gPswBusy, 0u, __ATOMIC_RELEASE);
}

void dcn_wreg(void *cookie, uint32_t abs_dword, uint32_t value) {
	auto *s = static_cast<DcnState *>(cookie);
	if (!s || !s->dev || !s->dev->rmmio) return;   // Not bound: nothing is written
	if (!dcn41_allow_write(&s->allow, abs_dword, value, s->tag)) {
		const char *why = nullptr;
		const int reason = dcn41_allow_classify(abs_dword, s->allow.mmio_dwords, nullptr, &why);
		N48LOG("dcn: REFUSED write %#010x = %#010x (tag %s) — allowlist says %s: %s",
		       abs_dword, value, s->tag, dcn41_allow_reason_name(reason), why ? why : "(no text)");
		return;
	}
	amdgpu::WREG32(*s->dev, abs_dword, value);
}

void dcn_udelay(void *cookie, uint32_t us) {
	(void)cookie;
	IODelay(us);
}

// ---- which OTG is lit -----------------------------------------------------------------
// Read, never assumed: T1 found OTG0, but the census is a measurement of one
// boot and the GOP is free to pick another pipe. -1 when none is master-enabled.
int lit_otg() {
	if (!gDcn.armed) return -1;
	for (uint32_t i = 0; i < DCN41_NUM_PIPES; i++) {
		bool enabled = false;
		uint32_t w = 0, h = 0;
		if (dcn41_otg_get_active_size(&gDcn.d, i, &enabled, &w, &h) == DCN41_OK && enabled)
			return (int)i;
	}
	return -1;
}

}  // namespace

namespace n48dcn {
// local patch (m6-routing A): read-only, the same call lit_otg() makes
bool otgRaster(uint32_t otg, uint32_t *w, uint32_t *h) {
	*w = *h = 0;
	if (!gDcn.armed || otg >= DCN41_NUM_PIPES) return false;
	bool enabled = false;
	return dcn41_otg_get_active_size(&gDcn.d, otg, &enabled, w, h) == DCN41_OK && enabled && *w && *h;
}
#include "navi48_vrr.inc"   // Selector 37, variable refresh experiment on OTG0
#include "navi48_first_fault.inc"

// NO bind dependency. 0.0.514 went through lit_otg(), which answers -1 unless
// gDcn.armed (set only by bind, i.e. only after a DCN verb 74-77 ran), so a native-1440p boot's first LINKCFG reply used the CEA
// fallback. The raster now comes from the READ-ONLY device attach() built at start() (navi48_liveraster.h: its write callback
// writes nothing; the two readers read OTG_CONTROL, OTG_H/V_BLANK_START_END and OTG_H/V_TOTAL only). Same reads, same answers.
uint32_t liveRaster(uint32_t *hAct, uint32_t *vAct, uint32_t *hTot, uint32_t *vTot, uint32_t *hFront, uint32_t *hSync,
                    uint32_t *vFront, uint32_t *vSync, uint64_t *pixelClockHz) {
	return n48lr_live(&gLr, hAct, vAct, hTot, vTot, hFront, hSync, vFront, vSync, pixelClockHz);
}

// `accel scanout full`'s display read - the read-only device only (never gDcn, never a write).
uint32_t roScanSurface(n48_sf_dcn *s) { return n48lr_scan_surface(&gLr, s); }

// The read-only raster device, built ONCE at start() - no register I/O (dcn41_dev_init only checks its
// arguments) - from the same device context and IP-discovery DMU bases bind() uses. Nothing here arms the display layer.
void attach(Navi48Bringup *owner) {
	(void)dm_latched_on();                                   // Latch navi48-dmubcmd at start (no register, no memory touched)
	(void)d2_latched_on();                                   // Latch navi48-disp2 at start (no register, no memory touched)
	if (!owner || gLr.state != N48LR_NONE) return;
	amdgpu::DeviceContext *dev = owner->deviceContext();
	if (!dev || !dev->rmmio || dev->rmmioSize == 0) {
		N48LOG("dcn: read-only raster path NOT BUILT - no mapped BAR5 in the device context (the LINKCFG reply keeps the CEA fallback)");
		return;
	}
	const IpDiscovery &disc = owner->ipDisc();
	IpDiscovery::IpEntry e {};
	if (!disc.isValid() || !disc.findIp(IpDiscovery::HwDmu, 0, e) || e.numBases < DCN41_NUM_SEGS) {
		N48LOG("dcn: read-only raster path NOT BUILT - no DMU (hwId 271) entry with %u segments in discovery", DCN41_NUM_SEGS);
		return;
	}
	uint32_t seg[DCN41_NUM_SEGS];
	for (uint32_t i = 0; i < DCN41_NUM_SEGS; i++) seg[i] = e.bases[i];
	const uint32_t ok = n48lr_ro_build(&gLr, dev, lr_rreg, seg, (uint32_t)(dev->rmmioSize / 4));
	N48LOG("dcn: read-only raster path %s (dcn41_dev_init %d; segs %08x %08x %08x %08x %08x; no register read or written here)",
	       ok ? "BUILT" : "NOT BUILT", gLr.init_rc, seg[0], seg[1], seg[2], seg[3], seg[4]);
}

static uint32_t bind_locked(Navi48Bringup *owner);
static void mt_golden_at_bind();                       // Defined with the mode-trial glue at the end of this file
static bool mt_emergency_restore(const char *why);     // ditto: `dcnmode 0` on a native boot restores the FULL golden set
// bind() is serialised - the N48N selectors and the legacy accel verbs can both reach it concurrently on a native boot.
uint32_t bind(Navi48Bringup *owner) {
	if (__atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE)) return 0;
	static IOLock *bindLock = nullptr;
	if (bindLock == nullptr) {
		IOLock *nl = IOLockAlloc();
		if (nl != nullptr && !OSCompareAndSwapPtr(nullptr, nl, (void *volatile *)&bindLock)) IOLockFree(nl);
	}
	if (bindLock == nullptr) return 1;
	IOLockLock(bindLock);
	const uint32_t r = bind_locked(owner);
	IOLockUnlock(bindLock);
	return r;
}
static uint32_t bind_locked(Navi48Bringup *owner) {
	if (gDcn.armed) return 0;
	if (!owner) return 1;

	gDcn.owner = owner;
	gDcn.dev = owner->deviceContext();
	if (!gDcn.dev || !gDcn.dev->rmmio || gDcn.dev->rmmioSize == 0) {
		N48LOG("dcn: no mapped BAR5 — display layer stays INERT");
		return 2;
	}

	// The segment bases come from the card, not from a constant: IP discovery hwId 271
	// (DMU) instance 0, the same entry Navi48Ttl::dumpIpTable prints.
	const IpDiscovery &disc = owner->ipDisc();
	if (!disc.isValid()) {
		N48LOG("dcn: IP discovery is not valid — display layer stays INERT (no segment bases)");
		return 3;
	}
	IpDiscovery::IpEntry e {};
	if (!disc.findIp(IpDiscovery::HwDmu, 0, e) || e.numBases < DCN41_NUM_SEGS) {
		N48LOG("dcn: no DMU (hwId 271) entry with %u segments in discovery — display layer stays INERT",
		       DCN41_NUM_SEGS);
		return 4;
	}
	for (uint32_t i = 0; i < DCN41_NUM_SEGS; i++) gDcn.seg[i] = e.bases[i];

	const uint32_t mmioDwords = (uint32_t)(gDcn.dev->rmmioSize / 4);

	// Arm the allowlist FIRST. If it refuses the bases, nothing else is armed and every
	// write stays refused — deny by default, all the way up.
	const int ar = dcn41_allow_init(&gDcn.allow, gDcn.seg, mmioDwords);
	if (ar != DCN41_ALLOW_OK) {
		N48LOG("dcn: the write allowlist REFUSED to arm (%s) for segs %08x %08x %08x %08x %08x, "
		       "BAR5 %u dwords — display layer stays INERT",
		       dcn41_allow_reason_name(ar), gDcn.seg[0], gDcn.seg[1], gDcn.seg[2], gDcn.seg[3],
		       gDcn.seg[4], mmioDwords);
		gDcn.initStatus = 5;
		return 5;
	}

	const int dr = dcn41_dev_init(&gDcn.d, &gDcn, dcn_rreg, dcn_wreg, dcn_udelay, gDcn.seg,
	                              mmioDwords, 0);
	if (dr != DCN41_OK) {
		N48LOG("dcn: dcn41_dev_init failed %d — display layer stays INERT", dr);
		gDcn.initStatus = 6;
		return 6;
	}
	// Flip addresses are confined to the display's own frame-buffer window as the hardware
	// reports it (T1: BASE 0x8000, TOP 0x83fb -> MC 0x80_0000_0000..0x83_ffff_ffff).
	{
		const uint32_t fbBase = amdgpu::RREG32(*gDcn.dev, gDcn.seg[2] + 0x475u);
		const uint32_t fbTop  = amdgpu::RREG32(*gDcn.dev, gDcn.seg[2] + 0x476u);
		if (fbTop > fbBase)
			(void)dcn41_dev_set_scanout_window(&gDcn.d, (uint64_t)fbBase << 24,
			                                   ((uint64_t)fbTop + 1u) << 24);
	}

	gDcn.armed = true;
	gDcn.initStatus = 0;
	N48LOG("dcn: display layer ARMED — segs %08x %08x %08x %08x %08x, BAR5 %u dwords, "
	       "allowlist %u ranges / %u writable dwords (deny by default)",
	       gDcn.seg[0], gDcn.seg[1], gDcn.seg[2], gDcn.seg[3], gDcn.seg[4], mmioDwords,
	       dcn41_allow_range_count(), dcn41_allow_total_dwords());
	// (S2a review MUST-FIX) on a NATIVE boot the golden timing copy is taken HERE, at bind - before any native
	// call can write a display register - so `dcnmode 0` (exempt from the native refusal) always restores the boot capture, not whatever
	// the first dcnmode call happened to find. Reads only; a non-native boot takes it lazily in mode(), exactly as before.
	if (!gDcn.goldenValid && amdgpu::native_s1b_state().gate == n48native::kGateOn) {
		const int gOtg = lit_otg();
		if (gOtg >= 0 && dcn41_otg_read_timing(&gDcn.d, (uint32_t)gOtg, &gDcn.golden) == DCN41_OK) {
			gDcn.goldenValid = true;
			N48LOG("dcn: GOLDEN timing capture taken at bind on a native boot (OTG %d)", gOtg);
		}
	}
	// (S2d review MUST-FIX) the FULL golden copy - every register a mode trial can write - is taken here on a native boot, read-only, before any native
	// call can write a display register. `dcnmode 0` and the trial's restore both put THIS copy back.
	mt_golden_at_bind();
	return 0;
}

// ---- T3-FLIP ---------------------------------------------------------------------------
//
// GEOMETRY IS READ, NOT ASSUMED. This matters more here than anywhere else: the lit RASTER is
// 2560x1440 (T1) but the PLANE the HUBP fetches is 1920x1080 at pitch 1920, ARGB8888,
// SW_MODE 0 (linear), and the DPP scaler (DSCL_MODE 1) upscales it. A buffer shaped like the raster
// would be read as 1920x1080 at pitch 1920 anyway, because those registers are the HUBP's and we do
// not touch them. So the buffer is sized and strided from HUBP0's OWN viewport, pitch and format
// registers, every one of them re-read on each prepare.
//
// THE RESTORE IS GUARANTEED ON EVERY PATH:
//   1. one exit path - every failure inside flip() goes to the same restore;
//   2. `flipHeld` persists in module state, and dcnstate, dcnvbl AND dcnflip all restore first if it
//      is set, so the very next call of any of the three puts the console back;
//   3. the hold is IOSleep in <= 250 ms slices under a hard cap, so no argument can hold longer;
//   4. an INDEPENDENT INTERRUPT WATCHDOG: the flip enables VUPDATE_NO_LOCK (proven on hardware in
//     ) and counts frames while held; past heldFrameCap the IH handler itself reprograms the
//      console address and says so. That is a real watchdog on the work loop, not a promise;
//   5. `dcnflip 0` restores unconditionally and is idempotent, callable at any time.
// A panic is the one thing none of these survive, and a panic reboots, after which the GOP relights.

/* Absolute address of an OTG-instanced register from its instance-0 offset. OTG stride is 0x80
 * (regOTG0_OTG_CRC_CNTL 0x1b65, regOTG1_OTG_CRC_CNTL 0x1be5, dcn_4_1_0_offset.h). */
uint32_t otg_reg(uint32_t off0, uint32_t otg) { return gDcn.seg[2] + off0 + 0x80u * otg; }
/* HUBP/HUBPREQ stride is 0xdc (regHUBP0_DCSURF_SURFACE_CONFIG 0x5e5, HUBP1 0x6c1). */
uint32_t hubp_reg(uint32_t off0, uint32_t hubp) { return gDcn.seg[2] + off0 + 0xdcu * hubp; }

/* dcn_4_1_0_offset.h, instance 0, BASE_IDX 2 (absolutes for OTG0/HUBP0 in the comments). */
enum : uint32_t {
    kOffCrcCntl      = 0x1b65,   /* 0x5025 */
    kOffCrcWinAX     = 0x1b66,   /* 0x5026 */
    kOffCrcWinAY     = 0x1b67,   /* 0x5027 */
    kOffCrcWinBX     = 0x1b68,   /* 0x5028 */
    kOffCrcWinBY     = 0x1b69,   /* 0x5029 */
    kOffCrcDataRG    = 0x1b6a,   /* 0x502a */
    kOffCrcDataB     = 0x1b6b,   /* 0x502b */
    kOffSurfConfig   = 0x05e5,   /* HUBP0_DCSURF_SURFACE_CONFIG        0x3aa5 */
    kOffTilingConfig = 0x05e7,   /* HUBP0_DCSURF_TILING_CONFIG         0x3aa7 */
    kOffViewportDim  = 0x05eb,   /* HUBP0_DCSURF_PRI_VIEWPORT_DIMENSION 0x3aab */
    kOffSurfPitch    = 0x0607,   /* HUBPREQ0_DCSURF_SURFACE_PITCH      0x3ac7 */
    kOffVmidSettings = 0x0609,   /* HUBPREQ0_VMID_SETTINGS_0 (VMID bits 3:0) - build 0.0.603 */
    kOffViewportStart = 0x05e9,  /* HUBP0_DCSURF_PRI_VIEWPORT_START - build 0.0.603 */
    kOffFlipControl  = 0x0613,   /* HUBPREQ0_DCSURF_FLIP_CONTROL       (SURFACE_FLIP_PENDING bit 8) - build 0.0.603 */
    kOffSurfControl  = 0x0612,   /* HUBPREQ0_DCSURF_SURFACE_CONTROL    (PRIMARY_SURFACE_DCC_EN bit 1) - build 0.0.603 */
};

void crc_enable(uint32_t otg, uint32_t w, uint32_t h) {
    gDcn.tag = "crcset";
    /* optc1_configure_crc order: the four windows, then CONT_EN + SELECT + EN in one update. */
    dcn_wreg(&gDcn, otg_reg(kOffCrcWinAX, otg), (0u & 0x7FFFu) | ((w & 0x7FFFu) << 16));
    dcn_wreg(&gDcn, otg_reg(kOffCrcWinAY, otg), (0u & 0x7FFFu) | ((h & 0x7FFFu) << 16));
    dcn_wreg(&gDcn, otg_reg(kOffCrcWinBX, otg), (0u & 0x7FFFu) | ((w & 0x7FFFu) << 16));
    dcn_wreg(&gDcn, otg_reg(kOffCrcWinBY, otg), (0u & 0x7FFFu) | ((h & 0x7FFFu) << 16));
    uint32_t v = dcn_rreg(&gDcn, otg_reg(kOffCrcCntl, otg));
    v &= ~(0x00000001u | 0x00000010u | 0x00700000u);
    v |= 0x00000010u;                   /* OTG_CRC_CONT_EN  (mask 0x10,  shift 4)  */
    v |= (0u << 20) & 0x00700000u;      /* OTG_CRC0_SELECT = 0                      */
    v |= 0x00000001u;                   /* OTG_CRC_EN       (mask 0x1,   shift 0)  */
    dcn_wreg(&gDcn, otg_reg(kOffCrcCntl, otg), v);
}

void crc_disable(uint32_t otg) {
    gDcn.tag = "crcoff";
    uint32_t v = dcn_rreg(&gDcn, otg_reg(kOffCrcCntl, otg));
    v &= ~(0x00000001u | 0x00000010u);
    dcn_wreg(&gDcn, otg_reg(kOffCrcCntl, otg), v);
}

void crc_read(uint32_t otg, uint32_t *rg, uint32_t *b) {
    if (rg) *rg = dcn_rreg(&gDcn, otg_reg(kOffCrcDataRG, otg));
    if (b)  *b  = dcn_rreg(&gDcn, otg_reg(kOffCrcDataB, otg));
}

/* Wait n frames on the lit OTG by watching its own frame counter; bounded, never an open loop. */
void wait_frames(uint32_t otg, uint32_t n) {
    uint32_t start = 0, cur = 0;
    if (dcn41_otg_get_frame_count(&gDcn.d, otg, &start) != DCN41_OK) { IOSleep(20 * n); return; }
    for (uint32_t i = 0; i < 40u * n; i++) {          /* 40 x 1 ms per frame is ~2.4x a 60 Hz frame */
        IOSleep(1);
        if (dcn41_otg_get_frame_count(&gDcn.d, otg, &cur) != DCN41_OK) return;
        if (dcn41_frame_delta(start, cur) >= n) return;
    }
}

/* Measure the refresh over `ms` by the OTG's own frame counter and a monotonic clock. Returns
 * millihertz; 0 if anything went wrong. This is the witness that a timing change is REAL. */
uint64_t measure_refresh_mhz(uint32_t otg, uint32_t ms, uint32_t *frames_out) {
    uint32_t f0 = 0, f1 = 0;
    if (frames_out) *frames_out = 0;
    if (dcn41_otg_get_frame_count(&gDcn.d, otg, &f0) != DCN41_OK) return 0;
    const uint64_t t0 = now_ns();
    IOSleep(ms);
    if (dcn41_otg_get_frame_count(&gDcn.d, otg, &f1) != DCN41_OK) return 0;
    const uint64_t t1 = now_ns();
    const uint32_t frames = dcn41_frame_delta(f0, f1);
    if (frames_out) *frames_out = frames;
    if (t1 <= t0) return 0;
    return dcn41_refresh_mhz(f0, f1, t1 - t0);
}

/* Program the plane address. Returns the dcn41 status. */
int flip_program(uint64_t mc, const char *tag) {
    gDcn.tag = tag;
    return dcn41_hubp_program_flip(&gDcn.d, gDcn.flipHubp, mc, 0u, false, false);
}

/* THE restore. Unconditional, idempotent, and the only way the console address is put back. */
void flip_restore(const char *why) {
    if (!gDcn.flipPrepared || gDcn.origMc == 0) return;
    const int r = flip_program(gDcn.origMc, "flipback");
    gDcn.flipHeld = false;
    gDcn.heldFrames = 0;
    gDcn.flipsOut++;
    N48LOG("dcn-flip: RESTORE (%s) -> console plane %#llx, status %d",
           why, (unsigned long long)gDcn.origMc, r);
}

void flip_restore_if_held(const char *why) {
    if (gDcn.flipHeld) {
        gDcn.watchdogRestores++;
        flip_restore(why);
    }
}

/* Read the plane geometry off the hardware and build the test buffer. Idempotent. */
uint32_t flip_prepare() {
    if (gDcn.flipPrepared) return 0;
    if (!gDcn.armed) return 1;

    const int otg = lit_otg();
    if (otg < 0) { N48LOG("dcn-flip: no OTG is master-enabled — REFUSING"); return 2; }
    gDcn.flipOtg = (uint32_t)otg;
    gDcn.flipHubp = (uint32_t)otg;      /* T1: OTG0 + HUBP0; HUBP_VTG_SEL ties HUBPn to OTGn */

    uint64_t cur = 0;
    if (dcn41_hubp_read_primary_addr(&gDcn.d, gDcn.flipHubp, &cur) != DCN41_OK || cur == 0) {
        N48LOG("dcn-flip: could not read HUBP%u's primary address (got %#llx) — REFUSING",
               gDcn.flipHubp, (unsigned long long)cur);
        return 3;
    }
    gDcn.origMc = cur;

    const uint32_t dim   = dcn_rreg(&gDcn, hubp_reg(kOffViewportDim,  gDcn.flipHubp));
    const uint32_t pitch = dcn_rreg(&gDcn, hubp_reg(kOffSurfPitch,    gDcn.flipHubp));
    const uint32_t cfg   = dcn_rreg(&gDcn, hubp_reg(kOffSurfConfig,   gDcn.flipHubp));
    const uint32_t tile  = dcn_rreg(&gDcn, hubp_reg(kOffTilingConfig, gDcn.flipHubp));
    gDcn.fbWidth   = dim & 0xFFFFu;             /* PRI_VIEWPORT_WIDTH  */
    gDcn.fbHeight  = (dim >> 16) & 0xFFFFu;     /* PRI_VIEWPORT_HEIGHT */
    gDcn.fbPitchPx = (pitch & 0xFFFFu) + 1u;    /* hubp401 writes surface_pitch - 1 */
    gDcn.fbPixFmt  = cfg & 0x7Fu;               /* SURFACE_PIXEL_FORMAT */
    gDcn.fbSwMode  = (tile >> 0) & 0x1Fu;       /* SW_MODE */

    if (gDcn.fbWidth == 0 || gDcn.fbHeight == 0 || gDcn.fbPitchPx < gDcn.fbWidth ||
        gDcn.fbWidth > 8192u || gDcn.fbHeight > 8192u || gDcn.fbPitchPx > 16384u) {
        N48LOG("dcn-flip: implausible geometry %ux%u pitch %u — REFUSING",
               gDcn.fbWidth, gDcn.fbHeight, gDcn.fbPitchPx);
        return 4;
    }
    if (gDcn.fbPixFmt != 8u && gDcn.fbPixFmt != 10u) {
        N48LOG("dcn-flip: SURFACE_PIXEL_FORMAT %u is not a 32-bit ARGB/ABGR format — REFUSING "
               "(the pattern writer only knows 8888)", gDcn.fbPixFmt);
        return 5;
    }

    amdgpu::BringupContext *bc = gDcn.owner ? gDcn.owner->bringupContext() : nullptr;
    if (!bc || !bc->gmc.vram_alloc.is_inited()) { N48LOG("dcn-flip: no VRAM allocator"); return 6; }
    const uint64_t bytes = (uint64_t)gDcn.fbPitchPx * gDcn.fbHeight * 4ull;
    amdgpu::VRAMAllocation a {};
    if (!bc->gmc.vram_alloc.alloc(bytes, 65536, &a)) {
        N48LOG("dcn-flip: could not allocate %llu bytes for the test plane", (unsigned long long)bytes);
        return 7;
    }
    gDcn.testMc = a.gpu_va;
    gDcn.testBytes = bytes;
    // gmc_vram_alloc_init: alloc_base_mc = gmc.vram_start + vram byte offset, and
    // "gpu_va - vram_start = BAR0 offset". Use the allocator's OWN base, and refuse if the two
    // records of where VRAM starts disagree rather than filling the wrong memory.
    if (bc->gmc.vram_start != gDcn.dev->vramMcBase || a.gpu_va < bc->gmc.vram_start) {
        N48LOG("dcn-flip: gmc.vram_start %#llx vs dev.vramMcBase %#llx vs gpu_va %#llx disagree — REFUSING",
               (unsigned long long)bc->gmc.vram_start, (unsigned long long)gDcn.dev->vramMcBase,
               (unsigned long long)a.gpu_va);
        bc->gmc.vram_alloc.free(a);
        return 10;
    }
    gDcn.testVramOff = a.gpu_va - bc->gmc.vram_start;

    /* The buffer must be inside the frame-buffer window the hardware reports, and inside the BAR0
     * aperture we are about to write it through. Both checked before a single byte is written. */
    if (gDcn.testVramOff + bytes > gDcn.dev->bar0Size || !gDcn.dev->bar0) {
        N48LOG("dcn-flip: the allocation (vram+%#llx, %llu bytes) is outside the %zu-byte BAR0 "
               "aperture — REFUSING", (unsigned long long)gDcn.testVramOff,
               (unsigned long long)bytes, gDcn.dev->bar0Size);
        return 8;
    }
    if (gDcn.testMc == gDcn.origMc) { N48LOG("dcn-flip: allocation aliases the console — REFUSING"); return 9; }

    /* The pattern. Linear ARGB8888 (SW_MODE 0 confirmed above), so a row is fbPitchPx dwords and
     * memory order is the screen order: four full-width horizontal bands, top to bottom
     * RED, GREEN, BLUE, WHITE, each a quarter of the plane's height. The scaler stretches the
     * 1920x1080 plane over the 2560x1440 raster, so the user sees four bands filling the screen. */
    static const uint32_t kBand[4] = { 0xFFFF0000u, 0xFF00FF00u, 0xFF0000FFu, 0xFFFFFFFFu };
    volatile uint32_t *px = (volatile uint32_t *)(gDcn.dev->bar0 + gDcn.testVramOff);
    for (uint32_t y = 0; y < gDcn.fbHeight; y++) {
        const uint32_t c = kBand[(y * 4u) / gDcn.fbHeight > 3u ? 3u : (y * 4u) / gDcn.fbHeight];
        volatile uint32_t *row = px + (uint64_t)y * gDcn.fbPitchPx;
        for (uint32_t x = 0; x < gDcn.fbPitchPx; x++) row[x] = c;
    }
    amdgpu::storeFence();

    gDcn.flipPrepared = true;
    N48LOG("dcn-flip: PREPARED — plane read from HUBP%u: %ux%u pitch %u px, SURFACE_PIXEL_FORMAT %u, "
           "SW_MODE %u; console plane %#llx; test plane %#llx (vram+%#llx, %llu bytes) filled with "
       "4 bands R/G/B/W; OTG %u",
       gDcn.flipHubp, gDcn.fbWidth, gDcn.fbHeight, gDcn.fbPitchPx, gDcn.fbPixFmt, gDcn.fbSwMode,
       (unsigned long long)gDcn.origMc, (unsigned long long)gDcn.testMc,
       (unsigned long long)gDcn.testVramOff, (unsigned long long)bytes, gDcn.flipOtg);
    return 0;
}

// ---- the IH path ----------------------------------------------------------------------

// Defined with the rest of the scanout code at the end of this file. Called with scan.active set; takes the scanout
// lock, acknowledges the interrupt inside it, does the latch / storm bookkeeping. Returns true when it acknowledged (*ar = the status).
static bool scanIrq(const struct dcn41_irq &irq, uint64_t nowNs, int *ar);
void scanEscape(const char *why);     // the public functions below are declared in navi48_dcn.hpp; repeated here because ihEntry precedes them
void scanLogState();

bool ihEntry(uint32_t clientId, uint32_t srcId, uint32_t srcData0) {
	if (clientId != DCN41_IH_CLIENT_DCE) return false;
	if (!gDcn.armed) {
		// Still ours: report it as handled so the caller does not double-count, but we
		// cannot acknowledge it without the register layer.
		gDcn.dceEntries++;
		gDcn.dceUnclassified++;
		return true;
	}

	const struct dcn41_irq irq = dcn41_ih_to_irq(clientId, srcId, srcData0);
	if(irq.kind==DCN41_IRQ_HPD||irq.kind==DCN41_IRQ_HPD_RX)gDisplayTopology.invalidate();
	const uint64_t t = now_ns();
	gDcn.dceEntries++;
	if (gDcn.firstEntryNs == 0) gDcn.firstEntryNs = t;
	gDcn.lastEntryNs = t;

	if (irq.kind == DCN41_IRQ_NONE) {
		gDcn.dceUnclassified++;
		if (gDcn.logBudget > 0) {
			gDcn.logBudget--;
			N48LOG("dcn-irq: DCE entry src %u data %08x did not classify", srcId, srcData0);
		}
		return true;
	}

	if (irq.kind < DCN41_IRQ_KIND_COUNT) gDcn.dceByKind[irq.kind]++;
	if (irq.kind == DCN41_IRQ_VUPDATE_NO_LOCK && irq.inst < DCN41_NUM_PIPES)
		gDcn.dceVupdate[irq.inst]++;
	if (irq.kind == DCN41_IRQ_VSTARTUP && irq.inst < DCN41_NUM_PIPES)
		gDcn.dceVstartup[irq.inst]++;

	// T3-FLIP's INDEPENDENT WATCHDOG. While our test plane is on screen the flip enables
	// VUPDATE_NO_LOCK, so this runs once per frame on the work loop: past the cap the handler
	// reprograms the console address itself, without any userspace call. This is the answer to
	// "a wedged step still restores the original plane address".
	if (gDcn.flipHeld && irq.kind == DCN41_IRQ_VUPDATE_NO_LOCK) {
		gDcn.heldFrames++;
		if (gDcn.heldFrames > gDcn.heldFrameCap) {
			gDcn.watchdogRestores++;
			N48LOG("dcn-flip: WATCHDOG — held %u frames, cap %u; restoring the console plane from "
			       "the interrupt handler", gDcn.heldFrames, gDcn.heldFrameCap);
			flip_restore("interrupt watchdog");
		}
	}

	// Acknowledge BEFORE anything else, as amdgpu_dm_irq_handler does (it calls
	// dc_interrupt_ack first for every DCN source). The ack is a register write and goes
	// through the allowlist like every other.
	// While a native client holds the plane, the ack AND the scanout bookkeeping run under the scanout lock (the
	// ack is a read-modify-write of OTG_GLOBAL_SYNC_STATUS, which Acquire / restore also modify); otherwise exactly the old two lines.
	int ar = 0;
	if (__atomic_load_n(&gScan.active, __ATOMIC_ACQUIRE) == 0u || !scanIrq(irq, t, &ar)) {
		gDcn.tag = "irqack";
		ar = dcn41_irq_ack(&gDcn.d, irq);
	}
	if (ar != DCN41_OK) gDcn.ackFailures++;

	if (gDcn.logBudget > 0) {
		gDcn.logBudget--;
		N48LOG("dcn-irq: kind %u inst %u (src %u data %08x) ack %d — entry %llu at %llu ns",
		       irq.kind, irq.inst, srcId, srcData0, ar,
		       (unsigned long long)gDcn.dceEntries, (unsigned long long)t);
	}

	// Storm guard: disable what we enabled rather than let it spin the work loop.
	// Not while a native client holds the plane - that path has the RATE guard (scanIrq), because the cumulative
	// cap trips after ~28 minutes at 120 Hz.
	if (gDcn.srcEnabled && !gDcn.stormTripped && __atomic_load_n(&gScan.active, __ATOMIC_ACQUIRE) == 0u &&
	    gDcn.dceEntries - gDcn.entriesAtEnable > kDceStormCap) {
		struct dcn41_irq off { gDcn.srcKind, gDcn.srcInst };
		gDcn.tag = "stormoff";
		(void)dcn41_irq_set(&gDcn.d, off, false);
		gDcn.srcEnabled = false;
		gDcn.stormTripped = true;
		N48LOG("dcn-irq: STORM GUARD — %llu entries since the enable exceeded the cap %llu; "
		       "kind %u inst %u DISABLED by the handler",
		       (unsigned long long)(gDcn.dceEntries - gDcn.entriesAtEnable),
		       (unsigned long long)kDceStormCap, off.kind, off.inst);
	}
	return true;
}

// ---- the verbs ------------------------------------------------------------------------

// `accel dcnstate` — read-only.
//
// arg 1 additionally runs the allowlist's ON-HARDWARE self-test. It uses a SEPARATE
// allowlist state so the live counters stay clean, and it is genuinely harmless: a refused
// write touches nothing, and the one legal address it exercises is classified, not written.
uint32_t state(uint64_t arg, uint64_t *out, unsigned outCount) {
	n48hdmilease::Admission admission(gHdmiLease);
	if (!admission) { if(out){for(unsigned i=0;i<outCount;++i)out[i]=0;if(outCount)out[0]=n48scan::kBusy;} return n48scan::kBusy; }
	if (gDcn.initStatus == 0xFFFFFFFFu && gDcn.owner) (void)bind(gDcn.owner);
	flip_restore_if_held("entry to dcnstate");

	const int otg = lit_otg();
	uint32_t frameCount = 0, gss = 0, pos = 0;
	if (otg >= 0) {
		(void)dcn41_otg_get_frame_count(&gDcn.d, (uint32_t)otg, &frameCount);
		struct dcn41_otg_irq_status st {};
		if (dcn41_otg_irq_status(&gDcn.d, (uint32_t)otg, &st) == DCN41_OK) gss = st.raw;
		struct dcn41_otg_position p {};
		if (dcn41_otg_get_position(&gDcn.d, (uint32_t)otg, &p) == DCN41_OK)
			pos = (p.vertical_count << 16) | (p.horizontal_count & 0xFFFFu);
	}

	N48LOG("dcn-state: armed %d (init status %u) lit OTG %d, frame count %u, "
	       "GLOBAL_SYNC_STATUS %#010x, position %#010x",
	       gDcn.armed ? 1 : 0, gDcn.initStatus, otg, frameCount, gss, pos);
	N48LOG("dcn-state: allowlist %u ranges, writes %llu (allowed %llu refused %llu), reads %llu; "
	       "refusal reasons unarmed %llu window %llu indirect %llu block %llu range %llu; "
	       "last refused %#010x (%s)",
	       dcn41_allow_range_count(), (unsigned long long)gDcn.allow.writes_seen,
	       (unsigned long long)gDcn.allow.allowed, (unsigned long long)gDcn.allow.refused,
	       (unsigned long long)gDcn.allow.reads_seen,
	       (unsigned long long)gDcn.allow.by_reason[DCN41_ALLOW_UNARMED],
	       (unsigned long long)gDcn.allow.by_reason[DCN41_ALLOW_WINDOW],
	       (unsigned long long)gDcn.allow.by_reason[DCN41_ALLOW_INDIRECT],
	       (unsigned long long)gDcn.allow.by_reason[DCN41_ALLOW_BLOCK],
	       (unsigned long long)gDcn.allow.by_reason[DCN41_ALLOW_RANGE],
	       gDcn.allow.last_refused_abs,
	       dcn41_allow_reason_name((int)gDcn.allow.last_refused_reason));
	for (uint32_t i = 0; i < gDcn.allow.n_allow_samples; i++)
		N48LOG("dcn-state:   allowed sample %u: seq %u %#010x = %#010x tag %s",
		       i, gDcn.allow.allow[i].seq, gDcn.allow.allow[i].abs_dword,
		       gDcn.allow.allow[i].value, gDcn.allow.allow[i].tag);
	for (uint32_t i = 0; i < gDcn.allow.n_refuse_samples; i++)
		N48LOG("dcn-state:   REFUSED sample %u: seq %u %#010x = %#010x tag %s reason %s",
		       i, gDcn.allow.refuse[i].seq, gDcn.allow.refuse[i].abs_dword,
		       gDcn.allow.refuse[i].value, gDcn.allow.refuse[i].tag,
		       dcn41_allow_reason_name((int)gDcn.allow.refuse[i].reason));

	const uint64_t spanNs = (gDcn.lastEntryNs > gDcn.firstEntryNs)
	                      ? gDcn.lastEntryNs - gDcn.firstEntryNs : 0;
	N48LOG("dcn-state: DCE IH entries %llu (unclassified %llu, ack failures %llu) over %llu ns; "
	       "VSTARTUP %llu VUPDATE_NO_LOCK %llu PFLIP %llu HPD %llu HPD_RX %llu VLINE0 %llu OUTBOX %llu",
	       (unsigned long long)gDcn.dceEntries, (unsigned long long)gDcn.dceUnclassified,
	       (unsigned long long)gDcn.ackFailures, (unsigned long long)spanNs,
	       (unsigned long long)gDcn.dceByKind[DCN41_IRQ_VSTARTUP],
	       (unsigned long long)gDcn.dceByKind[DCN41_IRQ_VUPDATE_NO_LOCK],
	       (unsigned long long)gDcn.dceByKind[DCN41_IRQ_PFLIP],
	       (unsigned long long)gDcn.dceByKind[DCN41_IRQ_HPD],
	       (unsigned long long)gDcn.dceByKind[DCN41_IRQ_HPD_RX],
	       (unsigned long long)gDcn.dceByKind[DCN41_IRQ_VLINE0],
	       (unsigned long long)gDcn.dceByKind[DCN41_IRQ_DMCUB_OUTBOX]);
	N48LOG("dcn-state: per-OTG VUPDATE %llu %llu %llu %llu; VSTARTUP %llu %llu %llu %llu; "
	       "source %s (kind %u inst %u), storm guard %s",
	       (unsigned long long)gDcn.dceVupdate[0], (unsigned long long)gDcn.dceVupdate[1],
	       (unsigned long long)gDcn.dceVupdate[2], (unsigned long long)gDcn.dceVupdate[3],
	       (unsigned long long)gDcn.dceVstartup[0], (unsigned long long)gDcn.dceVstartup[1],
	       (unsigned long long)gDcn.dceVstartup[2], (unsigned long long)gDcn.dceVstartup[3],
	       gDcn.srcEnabled ? "ENABLED" : "off", gDcn.srcKind, gDcn.srcInst,
	       gDcn.stormTripped ? "TRIPPED" : "clear");

	scanLogState();   // One line, and only when a native client has ever taken the plane

	if (arg == 1) {
		// The allowlist, exercised against this card's own addresses, in the kernel.
		struct dcn41_allow_state probe {};
		const int pr = dcn41_allow_init(&probe, gDcn.seg, (uint32_t)(gDcn.dev ? gDcn.dev->rmmioSize / 4 : 0));
		const uint32_t legal   = gDcn.seg[2] + 0x1b88u;   // OTG0_OTG_GLOBAL_SYNC_STATUS
		const uint32_t smu     = 0x00016282u;             // regMP1_SMN_C2PMSG_66, the SMU mailbox
		const uint32_t indirect = 0x0000000eu;            // BIF_BX1_PCIE_INDEX2
		const uint32_t stray   = 0x0000a000u;             // GC BASE_IDX 1, one past the top range
		const bool okLegal = dcn41_allow_write(&probe, legal, 0u, "selftest");
		const bool okSmu   = dcn41_allow_write(&probe, smu, 0u, "selftest");
		const bool okInd   = dcn41_allow_write(&probe, indirect, 0u, "selftest");
		const bool okStray = dcn41_allow_write(&probe, stray, 0u, "selftest");
		N48LOG("dcn-selftest: init %s; legal %#010x -> %s; SMU %#010x -> %s; indirect %#010x -> %s; "
		       "stray %#010x -> %s; allowed %llu refused %llu (indirect %llu block %llu range %llu)",
		       dcn41_allow_reason_name(pr), legal, okLegal ? "ALLOWED" : "refused",
		       smu, okSmu ? "*** ALLOWED — BUG ***" : "refused",
		       indirect, okInd ? "*** ALLOWED — BUG ***" : "refused",
		       stray, okStray ? "*** ALLOWED — BUG ***" : "refused",
		       (unsigned long long)probe.allowed, (unsigned long long)probe.refused,
		       (unsigned long long)probe.by_reason[DCN41_ALLOW_INDIRECT],
		       (unsigned long long)probe.by_reason[DCN41_ALLOW_BLOCK],
		       (unsigned long long)probe.by_reason[DCN41_ALLOW_RANGE]);
		// NOTE: the legal address was classified, not written — dcn41_allow_write only decides.
		if (out && outCount > 12)
			out[12] = (uint64_t)((okLegal ? 1u : 0u) | (okSmu ? 2u : 0u) | (okInd ? 4u : 0u) |
			                     (okStray ? 8u : 0u));
	}

	if (out) {
		if (outCount > 0)  out[0]  = gDcn.armed ? 1u : 0u;
		if (outCount > 1)  out[1]  = gDcn.initStatus;
		if (outCount > 2)  out[2]  = (uint64_t)(int64_t)otg;
		if (outCount > 3)  out[3]  = frameCount;
		if (outCount > 4)  out[4]  = gss;
		if (outCount > 5)  out[5]  = gDcn.dceEntries;
		if (outCount > 6)  out[6]  = gDcn.dceByKind[DCN41_IRQ_VSTARTUP];
		if (outCount > 7)  out[7]  = gDcn.dceByKind[DCN41_IRQ_VUPDATE_NO_LOCK];
		if (outCount > 8)  out[8]  = spanNs;
		if (outCount > 9)  out[9]  = gDcn.allow.allowed;
		if (outCount > 10) out[10] = gDcn.allow.refused;
		if (outCount > 11) out[11] = (uint64_t)gDcn.srcEnabled << 8 |
		                             (uint64_t)gDcn.srcKind << 4 | (uint64_t)gDcn.srcInst;
	}
	return gDcn.armed ? 0u : (gDcn.initStatus == 0xFFFFFFFFu ? 1u : gDcn.initStatus);
}

// `accel dcnvbl <n>` — T2-VBL.
//   0  disable whatever we enabled (idempotent, safe to call when nothing is enabled)
//   1  enable VUPDATE_NO_LOCK on the lit OTG
//   2  enable VSTARTUP on the lit OTG
// One source at a time, by construction: an enable disables the previous one first.
uint32_t vbl(uint64_t arg, uint64_t *out, unsigned outCount) {
	n48hdmilease::Admission admission(gHdmiLease);
	if (!admission) { if(out){for(unsigned i=0;i<outCount;++i)out[i]=0;if(outCount)out[0]=n48scan::kBusy;} return n48scan::kBusy; }
	if (gDcn.initStatus == 0xFFFFFFFFu && gDcn.owner) (void)bind(gDcn.owner);
	flip_restore_if_held("entry to dcnvbl");
	if (!gDcn.armed) {
		N48LOG("dcn-vbl: display layer is not armed (status %u) — REFUSING", gDcn.initStatus);
		if (out && outCount > 0) out[0] = 0;
		return gDcn.initStatus;
	}
	if (arg > 2) {
		N48LOG("dcn-vbl: unknown argument %llu (0 off, 1 VUPDATE_NO_LOCK, 2 VSTARTUP) — REFUSING",
		       (unsigned long long)arg);
		return 2;
	}

	// Always disable what is currently on first: one source at a time is the whole point of
	// T2, and it also makes `dcnvbl 0` the unconditional escape hatch.
	if (gDcn.srcEnabled) {
		struct dcn41_irq off { gDcn.srcKind, gDcn.srcInst };
		gDcn.tag = "irqoff";
		const int r = dcn41_irq_set(&gDcn.d, off, false);
		N48LOG("dcn-vbl: disabled kind %u inst %u -> %d", off.kind, off.inst, r);
		gDcn.srcEnabled = false;
	}

	const int otg = lit_otg();
	uint32_t gssBefore = 0, gssAfter = 0, frameCount = 0;
	int rc = 0;
	if (otg >= 0) {
		struct dcn41_otg_irq_status st {};
		if (dcn41_otg_irq_status(&gDcn.d, (uint32_t)otg, &st) == DCN41_OK) gssBefore = st.raw;
		(void)dcn41_otg_get_frame_count(&gDcn.d, (uint32_t)otg, &frameCount);
	}

	if (arg == 0) {
		gDcn.stormTripped = false;
		N48LOG("dcn-vbl: all DCN interrupt sources are off (lit OTG %d, GLOBAL_SYNC_STATUS %#010x, "
		       "frame count %u); DCE entries so far %llu",
		       otg, gssBefore, frameCount, (unsigned long long)gDcn.dceEntries);
	} else {
		if (otg < 0) {
			N48LOG("dcn-vbl: no OTG is master-enabled — REFUSING to enable a source with no lit pipe");
			return 3;
		}
		struct dcn41_irq on {
			(uint8_t)(arg == 1 ? DCN41_IRQ_VUPDATE_NO_LOCK : DCN41_IRQ_VSTARTUP),
			(uint8_t)otg
		};
		// Reset the measurement window so a rate can be computed from this enable alone.
		gDcn.firstEntryNs = 0;
		gDcn.lastEntryNs = 0;
		gDcn.entriesAtEnable = gDcn.dceEntries;
		gDcn.logBudget = kDceLogBudget;
		gDcn.tag = "irqset";
		rc = dcn41_irq_set(&gDcn.d, on, true);
		struct dcn41_otg_irq_status st {};
		if (dcn41_otg_irq_status(&gDcn.d, (uint32_t)otg, &st) == DCN41_OK) gssAfter = st.raw;
		if (rc == DCN41_OK) {
			gDcn.srcEnabled = true;
			gDcn.srcKind = on.kind;
			gDcn.srcInst = on.inst;
			gDcn.enabledAtNs = now_ns();
			gDcn.stormTripped = false;
		}
		N48LOG("dcn-vbl: ENABLE kind %u (%s) on OTG %d -> %d; GLOBAL_SYNC_STATUS %#010x -> %#010x "
		       "(VSTARTUP_INT_EN %u, VUPDATE_NO_LOCK_INT_EN %u); frame count %u; "
		       "entries at enable %llu",
		       on.kind, arg == 1 ? "VUPDATE_NO_LOCK" : "VSTARTUP", otg, rc, gssBefore, gssAfter,
		       st.vstartup_int_en, st.vupdate_no_lock_int_en, frameCount,
		       (unsigned long long)gDcn.entriesAtEnable);
		// The enable is a read-modify-write of ONE register; if the allowlist refused it, the
		// read-back above shows the enable bit still clear and the refusal is already logged
		// and counted. That distinction is exactly what T2's falsifier needs.
	}

	if (out) {
		if (outCount > 0)  out[0]  = gDcn.armed ? 1u : 0u;
		if (outCount > 1)  out[1]  = (uint64_t)(int64_t)rc;
		if (outCount > 2)  out[2]  = (uint64_t)(int64_t)otg;
		if (outCount > 3)  out[3]  = frameCount;
		if (outCount > 4)  out[4]  = gssBefore;
		if (outCount > 5)  out[5]  = gssAfter;
		if (outCount > 6)  out[6]  = gDcn.dceEntries;
		if (outCount > 7)  out[7]  = gDcn.entriesAtEnable;
		if (outCount > 8)  out[8]  = gDcn.allow.allowed;
		if (outCount > 9)  out[9]  = gDcn.allow.refused;
		if (outCount > 10) out[10] = gDcn.allow.last_refused_abs;
		if (outCount > 11) out[11] = (uint64_t)gDcn.srcEnabled << 8 |
		                             (uint64_t)gDcn.srcKind << 4 | (uint64_t)gDcn.srcInst;
		if (outCount > 12) out[12] = gDcn.srcEnabled ? gDcn.enabledAtNs : 0;
	}
	return (rc == DCN41_OK) ? 0u : (uint32_t)(0x80u | ((uint32_t)-rc & 0x7fu));
}


// `accel dcnflip <n>` — T3-FLIP.
//   0        restore the console plane unconditionally and report. Idempotent, allocates nothing,
//            safe to run at any time from any state. THE EMERGENCY COMMAND.
//   1        phase (a): flip in, one frame, machine witnesses, flip back immediately.
//   2..30     phase (b): the same, holding the test pattern for that many SECONDS so a person can
//            see it, then the same unconditional restore.
//
// Everything between the flip in and the restore runs INSIDE THIS KERNEL CALL, so a dropped ssh
// session cannot strand the display: the caller dying does not stop a kernel call that has already
// begun. On top of that the interrupt watchdog (see ihEntry) restores from the work loop if the hold
// overruns its frame cap, and `flipHeld` makes the next dcnstate/dcnvbl/dcnflip restore as well.
uint32_t flip(uint64_t arg, uint64_t *out, unsigned outCount) {
	n48hdmilease::Admission admission(gHdmiLease);
	if (!admission) { if(out){for(unsigned i=0;i<outCount;++i)out[i]=0;if(outCount)out[0]=n48scan::kBusy;} return n48scan::kBusy; }
	if (gDcn.initStatus == 0xFFFFFFFFu && gDcn.owner) (void)bind(gDcn.owner);
	flip_restore_if_held("entry to dcnflip");

	uint64_t addrBack = 0;
	uint32_t st = 0;
	uint32_t c0rg = 0, c0b = 0, c1rg = 0, c1b = 0, t0rg = 0, t0b = 0, t1rg = 0, t1b = 0;
	uint32_t r0rg = 0, r0b = 0;
	uint32_t aw = 0, ah = 0, witness = 0, holdMs = 0, framesHeld = 0;
	bool pendNow = false, pendAfter = false, otgEnabled = false;
	uint64_t earliest = 0;
	clock_sec_t s0 = 0, s1 = 0; clock_nsec_t n0 = 0, n1 = 0;

	if (!gDcn.armed) {
		N48LOG("dcn-flip: display layer is not armed (status %u) — REFUSING", gDcn.initStatus);
		st = gDcn.initStatus ? gDcn.initStatus : 1u;
		goto report;
	}

	if (arg == 0) {
		// Restore only. If we never prepared, there is nothing of ours on screen; still read the
		// plane back so the caller can verify it.
		if (gDcn.flipPrepared) flip_restore("explicit dcnflip 0");
		// On a native boot the plane may belong to the N48N scanout path (which never sets flipPrepared): the same
		// shared restore the client's Release / close / death and the watchdog run. A no-op unless a native client took the plane.
		scanEscape("explicit dcnflip 0");
		(void)dcn41_hubp_read_primary_addr(&gDcn.d, gDcn.flipHubp, &addrBack);
		N48LOG("dcn-flip: dcnflip 0 — plane address now %#llx (console was %#llx); held %d, "
		       "flips in %llu out %llu, watchdog restores %llu",
		       (unsigned long long)addrBack, (unsigned long long)gDcn.origMc,
		       gDcn.flipHeld ? 1 : 0, (unsigned long long)gDcn.flipsIn,
		       (unsigned long long)gDcn.flipsOut, (unsigned long long)gDcn.watchdogRestores);
		goto report;
	}
	if (arg > 30u) {
		N48LOG("dcn-flip: hold %llu is above the 30 s cap — REFUSING", (unsigned long long)arg);
		st = 0x20u;
		goto report;
	}
	holdMs = (arg == 1u) ? 0u : (uint32_t)arg * 1000u;

	st = flip_prepare();
	if (st) goto report;

	// The CRC window is the OTG's own active raster (2560x1440 on this machine) — the CRC is taken
	// at the timing generator, AFTER the DPP scaler, so it is in raster space, not plane space.
	(void)dcn41_otg_get_active_size(&gDcn.d, gDcn.flipOtg, &otgEnabled, &aw, &ah);
	if (!otgEnabled || aw == 0 || ah == 0) {
		N48LOG("dcn-flip: OTG %u reports no active size — REFUSING", gDcn.flipOtg);
		st = 0x21u;
		goto report;
	}
	crc_enable(gDcn.flipOtg, aw, ah);
	wait_frames(gDcn.flipOtg, 3);
	crc_read(gDcn.flipOtg, &c0rg, &c0b);
	wait_frames(gDcn.flipOtg, 2);
	crc_read(gDcn.flipOtg, &c1rg, &c1b);

	// The completion witness AND the watchdog: VUPDATE_NO_LOCK, proven on hardware in.
	gDcn.heldFrames = 0;
	gDcn.heldFrameCap = (holdMs + 4000u) / 16u;
	{
		struct dcn41_irq on { (uint8_t)DCN41_IRQ_VUPDATE_NO_LOCK, (uint8_t)gDcn.flipOtg };
		gDcn.tag = "irqset";
		(void)dcn41_irq_set(&gDcn.d, on, true);
		gDcn.srcEnabled = true; gDcn.srcKind = on.kind; gDcn.srcInst = on.inst;
	}

	// ---- THE FLIP. flipHeld is set BEFORE the write, so every restore path already knows. ----
	gDcn.flipHeld = true;
	clock_get_calendar_nanotime(&s0, &n0);
	st = (uint32_t)(int32_t)(-flip_program(gDcn.testMc, "flipin"));
	gDcn.flipsIn++;
	(void)dcn41_hubp_is_flip_pending(&gDcn.d, gDcn.flipHubp, &pendNow, &earliest);
	N48LOG("dcn-flip: FLIP IN to %#llx at wall %llu.%09u — status %u, flip pending now %d, "
	       "hold %u ms, watchdog cap %u frames",
	       (unsigned long long)gDcn.testMc, (unsigned long long)s0, (unsigned)n0, st,
	       pendNow ? 1 : 0, holdMs, gDcn.heldFrameCap);

	wait_frames(gDcn.flipOtg, 2);
	(void)dcn41_hubp_is_flip_pending(&gDcn.d, gDcn.flipHubp, &pendAfter, &earliest);
	crc_read(gDcn.flipOtg, &t0rg, &t0b);
	wait_frames(gDcn.flipOtg, 2);
	crc_read(gDcn.flipOtg, &t1rg, &t1b);

	// ---- the hold, in slices, abortable by the watchdog ----
	for (uint32_t done = 0; done < holdMs && gDcn.flipHeld; done += 250u) IOSleep(250);

	// ---- THE RESTORE. Unconditional. ----
	//: read the watchdog counter BEFORE the restore zeroes it, or the log reports 0 frames
	// after a fifteen-second hold and reads as if the watchdog never counted.
	framesHeld = gDcn.heldFrames;
	flip_restore(arg == 1u ? "phase (a), one frame" : "end of the visible hold");
	clock_get_calendar_nanotime(&s1, &n1);
	wait_frames(gDcn.flipOtg, 3);
	crc_read(gDcn.flipOtg, &r0rg, &r0b);
	(void)dcn41_hubp_read_primary_addr(&gDcn.d, gDcn.flipHubp, &addrBack);

	{
		struct dcn41_irq off { gDcn.srcKind, gDcn.srcInst };
		gDcn.tag = "irqoff";
		(void)dcn41_irq_set(&gDcn.d, off, false);
		gDcn.srcEnabled = false;
	}
	crc_disable(gDcn.flipOtg);

	witness = (pendNow ? 1u : 0u) | (pendAfter ? 0u : 2u)
	        | ((earliest == gDcn.testMc) ? 4u : 0u)
	        | ((addrBack == gDcn.origMc) ? 8u : 0u)
	        | (((c0rg != t0rg) || (c0b != t0b)) ? 16u : 0u)
	        | (((r0rg == c0rg) && (r0b == c0b)) ? 32u : 0u)
	        | ((c0rg == c1rg && c0b == c1b) ? 64u : 0u);
	N48LOG("dcn-flip: VISIBLE WINDOW wall %llu.%09u -> %llu.%09u (%u ms requested); held frames %u",
	       (unsigned long long)s0, (unsigned)n0, (unsigned long long)s1, (unsigned)n1, holdMs,
	       framesHeld);
	N48LOG("dcn-flip: CRC console %08x/%08x and %08x/%08x; test %08x/%08x and %08x/%08x; "
	       "restored %08x/%08x", c0rg, c0b, c1rg, c1b, t0rg, t0b, t1rg, t1b, r0rg, r0b);
	N48LOG("dcn-flip: WITNESS %#x — pending-now %d, pending-cleared %d, earliest-inuse==test %d, "
	       "address-restored %d, CRC-changed %d, CRC-returned %d, console-CRC-stable %d; "
	       "plane now %#llx (console %#llx); allowlist allowed %llu refused %llu",
	       witness, (witness & 1) ? 1 : 0, (witness & 2) ? 1 : 0, (witness & 4) ? 1 : 0,
	       (witness & 8) ? 1 : 0, (witness & 16) ? 1 : 0, (witness & 32) ? 1 : 0,
	       (witness & 64) ? 1 : 0, (unsigned long long)addrBack, (unsigned long long)gDcn.origMc,
	       (unsigned long long)gDcn.allow.allowed, (unsigned long long)gDcn.allow.refused);
	if (addrBack != gDcn.origMc) {
		N48LOG("dcn-flip: *** THE PLANE DID NOT RESTORE *** reprogramming once more");
		flip_restore("restore verification failed");
		(void)dcn41_hubp_read_primary_addr(&gDcn.d, gDcn.flipHubp, &addrBack);
		N48LOG("dcn-flip: after the second restore the plane reads %#llx", (unsigned long long)addrBack);
	}

report:
	if (out) {
		if (outCount > 0)  out[0]  = gDcn.armed ? 1u : 0u;
		if (outCount > 1)  out[1]  = st;
		if (outCount > 2)  out[2]  = (uint64_t)gDcn.flipOtg | ((uint64_t)gDcn.flipHubp << 8);
		if (outCount > 3)  out[3]  = gDcn.origMc;
		if (outCount > 4)  out[4]  = gDcn.testMc;
		if (outCount > 5)  out[5]  = witness;
		if (outCount > 6)  out[6]  = (uint64_t)c0rg | ((uint64_t)c0b << 32);
		if (outCount > 7)  out[7]  = (uint64_t)t0rg | ((uint64_t)t0b << 32);
		if (outCount > 8)  out[8]  = (uint64_t)r0rg | ((uint64_t)r0b << 32);
		if (outCount > 9)  out[9]  = gDcn.allow.allowed;
		if (outCount > 10) out[10] = gDcn.allow.refused;
		if (outCount > 11) out[11] = (uint64_t)gDcn.fbWidth | ((uint64_t)gDcn.fbHeight << 16)
		                           | ((uint64_t)gDcn.fbPitchPx << 32) | ((uint64_t)gDcn.fbPixFmt << 48);
		if (outCount > 12) out[12] = addrBack;
	}
	return st;
}


// ---- the same-mode re-timing: the first mode-set -----------------------------------------------
//
// `accel dcnmode <n>`:
//   0       READ-ONLY report, plus the emergency: if the live timing has drifted from the capture
//           taken before we ever wrote anything this boot, write that capture back and say so.
//   1       capture, write the identical values back, re-capture, require every dword to match.
//   2..30   the same with that many seconds of dwell between the write and the verification, so a
//           person can watch for a flicker and so the frame counter can be sampled across a window.
//
// WHY THIS IS THE SAFEST POSSIBLE FIRST MODE-SET. Nothing is computed. The values written are the
// values read one instruction earlier, so the raster cannot change: the failure mode "we computed a
// timing the monitor cannot show" does not exist here. What it does exercise is everything else a
// real mode-set needs - the register set, Linux's write order, the double buffering and the latch -
// on a live, lit, already-link-trained DisplayPort output. src/dcn41/dcn41_otg_timing.c holds the
// register table; its host tests prove that writing a capture back leaves a register model
// byte-identical, that each write carries the value read from that address, that the order is
// Linux's optc1_program_timing order, and that the write set never touches OTG_CONTROL, the update
// lock, the interrupt enables, the CRC or the flip registers.
//
// NOT DONE HERE, deliberately: the OTG update lock is NOT taken. Linux takes it when values change,
// to make them latch together; identical values have nothing to tear, and a lock left set would
// freeze the pipe. Taking it is a separate, later, opt-in step.
uint32_t mode(uint64_t arg, uint64_t *out, unsigned outCount) {
	n48hdmilease::Admission hdmiAdmission(gHdmiLease);
	if (!hdmiAdmission) {
		if(out){for(unsigned i=0;i<outCount;++i)out[i]=0;if(outCount)out[0]=n48scan::kBusy;}
		return n48scan::kBusy;
	}
	if (gDcn.initStatus == 0xFFFFFFFFu && gDcn.owner) (void)bind(gDcn.owner);
	flip_restore_if_held("entry to dcnmode");

	struct dcn41_otg_timing before {}, after {};
	struct dcn41_timing_decoded db {}, da {};
	struct dcn41_otg_timing toWrite {};
	uint32_t st = 0, diffs = 0xFFFFFFFFu, fw = 0, fr = 0, dwellMs = 0;
	uint32_t f0 = 0, f1 = 0, stalls = 0, frames0 = 0, frames1 = 0, frames2 = 0;
	uint64_t rate0 = 0, rate1 = 0, rate2 = 0;
	bool realChange = false;
	int otg = -1, rcW = 0;

	if (!gDcn.armed) {
		N48LOG("dcn-mode: display layer is not armed (status %u) — REFUSING", gDcn.initStatus);
		st = gDcn.initStatus ? gDcn.initStatus : 1u;
		goto report;
	}
	// 0 read-only; 1..30 the same-mode re-timing with (arg) seconds of dwell; 101..130 the REAL
	// change (v_total + kVTotalDeltaLines) with (arg - 100) seconds of dwell. Anything else refused.
	realChange = (arg >= 101u && arg <= 130u);
	if (arg > 30u && !realChange) {
		N48LOG("dcn-mode: argument %llu is not 0, 1..30 or 101..130 — REFUSING",
		       (unsigned long long)arg);
		st = 0x20u;
		goto report;
	}
	otg = lit_otg();
	if (otg < 0) {
		N48LOG("dcn-mode: no OTG is master-enabled — REFUSING");
		st = 2u;
		goto report;
	}
	dwellMs = realChange ? (uint32_t)(arg - 100u) * 1000u
	                     : ((arg <= 1u) ? 0u : (uint32_t)arg * 1000u);

	if (dcn41_otg_read_timing(&gDcn.d, (uint32_t)otg, &before) != DCN41_OK) {
		N48LOG("dcn-mode: could not read OTG %d's timing — REFUSING", otg);
		st = 3u;
		goto report;
	}
	dcn41_otg_timing_decode(&before, &db);

	// The golden capture: the timing as it was BEFORE this kext ever wrote a timing register this
	// boot. Taken once, on the first dcnmode call of any kind, and never overwritten.
	if (!gDcn.goldenValid) {
		gDcn.golden = before;
		gDcn.goldenValid = true;
		N48LOG("dcn-mode: GOLDEN capture taken (OTG %d, before any timing write this boot)", otg);
	}

	N48LOG("dcn-mode: OTG %d timing — %ux%u active, h_total %u v_total %u, h sync %u v sync %u, "
	       "blank h %u..%u v %u..%u, vstartup %u vupdate %u/%u vready %u, master_en %u, lock held %u, "
	       "frame count %u",
	       otg, db.h_active, db.v_active, db.h_total, db.v_total, db.h_sync_width, db.v_sync_width,
	       db.h_blank_start, db.h_blank_end, db.v_blank_start, db.v_blank_end, db.vstartup,
	       db.vupdate_offset, db.vupdate_width, db.vready_offset, db.master_en, db.update_lock_held,
	       before.frame_count);
	for (uint32_t i = 0; i < DCN41_TIMING_W_COUNT; i++)
		N48LOG("dcn-mode:   W %-24s %#010x = %#010x", dcn41_timing_w_name(i),
		       gDcn.seg[2] + dcn41_timing_w_offset(i) + 0x80u * (uint32_t)otg, before.w[i]);
	for (uint32_t i = 0; i < DCN41_TIMING_R_COUNT; i++)
		N48LOG("dcn-mode:   R %-24s %#010x = %#010x", dcn41_timing_r_name(i),
		       gDcn.seg[2] + dcn41_timing_r_offset(i) + 0x80u * (uint32_t)otg, before.r[i]);

	if (arg == 0u) {
		// On a native boot the FULL golden set (every register a mode trial writes, taken at bind) is restored first - it also ends a running trial, which
		// restores and answers ABORT. Then the timing capture is re-read, so the drift check below judges the machine as it is now. A non-native boot skips all of this.
		if (mt_emergency_restore("dcnmode 0")) {
			(void)dcn41_otg_read_timing(&gDcn.d, (uint32_t)otg, &before);
			dcn41_otg_timing_decode(&before, &db);
		}
		// Read-only, plus the emergency restore if the live timing has drifted from the golden one.
		uint32_t gw = 0, gr = 0;
		const uint32_t drift = dcn41_otg_timing_diff(&gDcn.golden, &before, &gw, &gr);
		if (drift != 0 && gDcn.goldenValid && gDcn.golden.otg == (uint32_t)otg) {
			N48LOG("dcn-mode: *** the live timing differs from the golden capture in %u dword(s) "
			       "(first writable %s, first read-only %s) — RESTORING the golden capture ***",
			       drift, dcn41_timing_w_name(gw), dcn41_timing_r_name(gr));
			gDcn.tag = "modegold";
			rcW = dcn41_otg_write_timing(&gDcn.d, (uint32_t)otg, &gDcn.golden);
			gDcn.goldenRestores++;
			N48LOG("dcn-mode: golden restore status %d", rcW);
		} else {
			N48LOG("dcn-mode: dcnmode 0 — read-only; the live timing matches the golden capture "
			       "(%u dwords differ)", drift);
		}
		diffs = drift;
		goto report;
	}

	// ---- THE WRITE ----
	// Either the identical set (the proven same-mode re-timing) or, for arg 101..130, the same set
	// with ONE field changed: OTG_V_TOTAL, plus kVTotalDeltaLines lines. See the header comment.
	f0 = before.frame_count;
	toWrite = before;
	if (realChange) {
		const int adj = dcn41_otg_timing_adjust_v_total(&toWrite, kVTotalDeltaLines);
		if (adj != DCN41_OK) {
			N48LOG("dcn-mode: the v_total adjustment (%d lines) was REFUSED by the guard (%d) — "
			       "nothing written", kVTotalDeltaLines, adj);
			st = 0x50u;
			goto report;
		}
		// Measure the refresh we are about to change, so the claim is a comparison and not an assertion.
		rate0 = measure_refresh_mhz((uint32_t)otg, 2000, &frames0);
		N48LOG("dcn-mode: BEFORE the change — measured %llu mHz over %u frames in 2 s; "
		       "OTG_V_TOTAL %#010x -> %#010x (v_total %u -> %u)",
		       (unsigned long long)rate0, frames0, before.w[DCN41_TW_V_TOTAL],
		       toWrite.w[DCN41_TW_V_TOTAL], (before.w[DCN41_TW_V_TOTAL] & 0x7FFFu) + 1u,
		       (toWrite.w[DCN41_TW_V_TOTAL] & 0x7FFFu) + 1u);
	}
	gDcn.tag = realChange ? "modereal" : "modeset";
	rcW = dcn41_otg_write_timing(&gDcn.d, (uint32_t)otg, &toWrite);
	gDcn.retimings++;
	N48LOG("dcn-mode: WROTE %s timing set to OTG %d (%u registers) -> status %d; dwell %u ms",
	       realChange ? "a CHANGED" : "the identical", otg, DCN41_TIMING_W_COUNT, rcW, dwellMs);
	if (rcW != DCN41_OK) {
		st = 0x30u;
		// fall through to the unconditional restore below
	}

	wait_frames((uint32_t)otg, 2);

	// With the change in, measure again: this is the whole proof that the hardware really changed.
	if (realChange) {
		rate1 = measure_refresh_mhz((uint32_t)otg, 2000, &frames1);
		N48LOG("dcn-mode: WITH the change — measured %llu mHz over %u frames in 2 s (was %llu mHz)",
		       (unsigned long long)rate1, frames1, (unsigned long long)rate0);
	}

	// ---- the dwell, with a frame-counter STALL WATCHDOG ----
	// The values are identical, so there is no bad state to restore from; the real hazard is the OTG
	// stopping. That is what this watches for, and its answer is to write the capture back at once
	// and say so, rather than sit through the rest of the dwell.
	if (dwellMs) {
		uint32_t last = 0;
		(void)dcn41_otg_get_frame_count(&gDcn.d, (uint32_t)otg, &last);
		for (uint32_t done = 0; done < dwellMs; done += 250u) {
			IOSleep(250);
			uint32_t now = 0;
			if (dcn41_otg_get_frame_count(&gDcn.d, (uint32_t)otg, &now) != DCN41_OK) break;
			if (dcn41_frame_delta(last, now) == 0) {
				stalls++;
				gDcn.retimingStalls++;
				N48LOG("dcn-mode: *** STALL WATCHDOG — the frame counter did not advance in 250 ms "
				       "(stuck at %u) — writing the capture back NOW ***", now);
				gDcn.tag = "modestall";
				(void)dcn41_otg_write_timing(&gDcn.d, (uint32_t)otg, &before);   /* the ORIGINAL */
				break;
			}
			last = now;
		}
	}

	// ---- THE UNCONDITIONAL RESTORE: write the saved capture back on every path ----
	gDcn.tag = "moderestore";
	(void)dcn41_otg_write_timing(&gDcn.d, (uint32_t)otg, &before);
	wait_frames((uint32_t)otg, 2);

	if (dcn41_otg_read_timing(&gDcn.d, (uint32_t)otg, &after) != DCN41_OK) {
		N48LOG("dcn-mode: could not re-read OTG %d's timing", otg);
		st = st ? st : 4u;
		goto report;
	}
	dcn41_otg_timing_decode(&after, &da);
	diffs = dcn41_otg_timing_diff(&before, &after, &fw, &fr);
	f1 = after.frame_count;
	N48LOG("dcn-mode: VERIFY — %u dword(s) differ after the write-back (first writable %s, first "
	       "read-only %s); active %ux%u -> %ux%u; frame count %u -> %u (delta %u); stalls %u; "
	       "allowlist allowed %llu refused %llu",
	       diffs, diffs ? dcn41_timing_w_name(fw) : "none", diffs ? dcn41_timing_r_name(fr) : "none",
	       db.h_active, db.v_active, da.h_active, da.v_active, f0, f1,
	       dcn41_frame_delta(f0, f1), stalls,
	       (unsigned long long)gDcn.allow.allowed, (unsigned long long)gDcn.allow.refused);
	if (diffs != 0) {
		for (uint32_t i = 0; i < DCN41_TIMING_W_COUNT; i++)
			if (before.w[i] != after.w[i])
				N48LOG("dcn-mode:   DIFFERS %-24s %#010x -> %#010x", dcn41_timing_w_name(i),
				       before.w[i], after.w[i]);
		for (uint32_t i = 0; i < DCN41_TIMING_R_COUNT; i++)
			if (before.r[i] != after.r[i])
				N48LOG("dcn-mode:   DIFFERS(ro) %-24s %#010x -> %#010x", dcn41_timing_r_name(i),
				       before.r[i], after.r[i]);
		if (st == 0) st = 0x40u;
	}
	if (realChange) {
		rate2 = measure_refresh_mhz((uint32_t)otg, 2000, &frames2);
		N48LOG("dcn-mode: AFTER the restore — measured %llu mHz over %u frames in 2 s "
		       "(before %llu, with the change %llu)", (unsigned long long)rate2, frames2,
		       (unsigned long long)rate0, (unsigned long long)rate1);
	}
	if (dcn41_frame_delta(f0, f1) == 0) {
		N48LOG("dcn-mode: *** the frame counter did not advance across the whole operation — the OTG "
		       "may have stopped ***");
		if (st == 0) st = 0x41u;
	}

report:
	if (out) {
		if (outCount > 0)  out[0]  = gDcn.armed ? 1u : 0u;
		if (outCount > 1)  out[1]  = st;
		if (outCount > 2)  out[2]  = (uint64_t)(int64_t)otg;
		if (outCount > 3)  out[3]  = diffs;
		if (outCount > 4)  out[4]  = (uint64_t)db.h_active | ((uint64_t)db.v_active << 16)
		                           | ((uint64_t)db.h_total << 32) | ((uint64_t)db.v_total << 48);
		if (outCount > 5)  out[5]  = (uint64_t)da.h_active | ((uint64_t)da.v_active << 16)
		                           | ((uint64_t)da.h_total << 32) | ((uint64_t)da.v_total << 48);
		if (outCount > 6)  out[6]  = f0;
		if (outCount > 7)  out[7]  = f1;
		if (outCount > 8)  out[8]  = dcn41_frame_delta(f0, f1);
		if (outCount > 9)  out[9]  = gDcn.allow.allowed;
		if (outCount > 10) out[10] = gDcn.allow.refused;
		if (outCount > 11) out[11] = (uint64_t)stalls | ((uint64_t)gDcn.retimings << 16)
		                           | ((uint64_t)gDcn.goldenRestores << 32);
		if (outCount > 12) out[12] = (uint64_t)(rate0 & 0xFFFFFu) | ((uint64_t)(rate1 & 0xFFFFFu) << 20)
		                           | ((uint64_t)(rate2 & 0xFFFFFu) << 40)
		                           | ((uint64_t)(db.update_lock_held ? 1u : 0u) << 60)
		                           | ((uint64_t)(da.master_en ? 1u : 0u) << 61)
		                           | ((uint64_t)(realChange ? 1u : 0u) << 62);
	}
	return st;
}

// ---- build 0.0.518: flip mode (switch 74) and its unarmed A/B test ------------------------------
//
// Every access below goes through gDcn.d, the BOUND device (bind() above: allowlist armed first, then dcn41_dev_init with
// dcn_wreg as the only writer). The 0.0.515 read-only raster device (gLr) is never used here. HUBP0 only (T1: OTG0 + HUBP0);
// fmHubpGeom refuses unless OTG0 is the lit one. The one register-writing call is fmFlip ->
// dcn41_hubp_program_flip(HUBP0, mc, vmid 0, tmz 0, immediate false), whose writes are the ones dcnflip's 975 allowlisted
// writes already exercised, and which dcn41 refuses for any address outside the exact set {A, B} while flip mode holds it.

uint32_t fmArmed() { return gDcn.armed ? 1u : 0u; }

uint32_t fmTestFlipHeld() { return gDcn.flipHeld ? 1u : 0u; }

FmAdmission::FmAdmission() : admitted_(false) {
    if(gDisplayTopology.enter()){
        admitted_=gHdmiLease.enter();
        if(!admitted_)gDisplayTopology.leave();
    }
}
FmAdmission::~FmAdmission() {
    if(admitted_){gHdmiLease.leave();gDisplayTopology.leave();}
}

int fmHubpGeom(uint32_t *vpW, uint32_t *vpH, uint32_t *pitchPx, uint32_t *fmt, uint32_t *swMode) {
	if (!gDcn.armed) return DCN41_E_UNINIT;
	if (lit_otg() != 0) return DCN41_E_INST;
	const uint32_t dim   = dcn_rreg(&gDcn, hubp_reg(kOffViewportDim,  0u));
	const uint32_t pitch = dcn_rreg(&gDcn, hubp_reg(kOffSurfPitch,    0u));
	const uint32_t cfg   = dcn_rreg(&gDcn, hubp_reg(kOffSurfConfig,   0u));
	const uint32_t tile  = dcn_rreg(&gDcn, hubp_reg(kOffTilingConfig, 0u));
	*vpW = dim & 0xFFFFu; *vpH = (dim >> 16) & 0xFFFFu;
	*pitchPx = (pitch & 0xFFFFu) + 1u;          /* hubp401 writes surface_pitch - 1 */
	*fmt = cfg & 0x7Fu; *swMode = tile & 0x1Fu;
	return DCN41_OK;
}

int fmReadFront(uint32_t *pending, uint64_t *earliest) {
	if (!gDcn.armed) return DCN41_E_UNINIT;
	bool p = true;
	const int rc = dcn41_hubp_is_flip_pending(&gDcn.d, 0u, &p, earliest);
	*pending = p ? 1u : 0u;
	return rc;
}

int fmReadPrimary(uint64_t *mc) {
	if (!gDcn.armed) return DCN41_E_UNINIT;
	return dcn41_hubp_read_primary_addr(&gDcn.d, 0u, mc);
}

int fmFlip(const FmAdmission &admission, uint64_t mc, const char *tag) {
	if (!admission) return DCN41_E_UNINIT;
	if (!gDcn.armed) return DCN41_E_UNINIT;
	gDcn.tag = tag;
	return dcn41_hubp_program_flip(&gDcn.d, 0u, mc, 0u, false, false);
}

// The exact flip set {A, B} (n 2) or none (n 0). Also seeds the device's request record from the programmed address when no
// flip was ever requested this boot (a software field only: Linux's hubp->request_address), so the pending test compares
// EARLIEST_INUSE against what the hardware was last told, not against 0.
int fmSetExact(const FmAdmission &admission, uint64_t a, uint64_t b, uint32_t n) {
	if (!admission) return DCN41_E_UNINIT;
	if (!gDcn.armed) return DCN41_E_UNINIT;
	if (n != 0u && !gDcn.d.hubp_request_valid[0]) {
		uint64_t cur = 0;
		const int r = dcn41_hubp_read_primary_addr(&gDcn.d, 0u, &cur);
		if (r != DCN41_OK || cur == 0) return r != DCN41_OK ? r : DCN41_E_ADDR;
		gDcn.d.hubp_request_addr[0] = cur;
		gDcn.d.hubp_request_valid[0] = 1;
	}
	const uint64_t ab[2] = { a, b };
	return dcn41_dev_set_flip_exact(&gDcn.d, n ? ab : nullptr, n);
}

int fmFrameCount(uint32_t *fc) {
	if (!gDcn.armed) return DCN41_E_UNINIT;
	return dcn41_otg_get_frame_count(&gDcn.d, 0u, fc);
}

uint64_t fmAllowCounts(uint64_t *refused) {
	if (refused) *refused = gDcn.allow.refused;
	return gDcn.allow.allowed;
}

// The A/B test's CRC witness. OTG0 only (fmFlip and fmFrameCount are HUBP0/OTG0), the
// same crc_enable/crc_read/crc_disable dcnflip uses (: the CRC is taken at the timing generator over the active raster).
int fmCrcBegin(const FmAdmission &admission) {
	if (!admission) return DCN41_E_UNINIT;
	if (!gDcn.armed) return DCN41_E_UNINIT;
	if (lit_otg() != 0) return DCN41_E_INST;
	bool en = false;
	uint32_t aw = 0, ah = 0;
	if (dcn41_otg_get_active_size(&gDcn.d, 0u, &en, &aw, &ah) != DCN41_OK || !en || aw == 0 || ah == 0) return DCN41_E_INST;
	crc_enable(0u, aw, ah);
	wait_frames(0u, 3u);
	return DCN41_OK;
}

int fmCrcRead(uint32_t frames, uint32_t *rg, uint32_t *b) {
	if (!gDcn.armed) return DCN41_E_UNINIT;
	if (frames) wait_frames(0u, frames);
	crc_read(0u, rg, b);
	return DCN41_OK;
}

void fmCrcEnd(const FmAdmission &admission) {
	if (!admission) return;
	if (!gDcn.armed) return;
	crc_disable(0u);
}

#include "navi48_dp4k_state.inc"
#include "navi48_dcn_scan.inc"

}  // namespace n48dcn

// =====================================================================================================================================================================================================
// (multi-monitor track, stage M1) THE THREE READ-ONLY INSTRUMENTS. Decisions: navi48_dispread.h; sequences: navi48_dispread_flow.h; host test:
// tests/native_dispread_test.cpp (with planted breaks in tests/native_dispread_plant.sh).
//   ddcread   <line> <block>  the ONLY one of the three that writes registers: the DC_I2C engine's own (BASE_IDX 2, absolute 0x5358..0x539e, allowlist range "DC..DIG6" 0x5358..0x53d3), each write through
//             dcn41_allow_write, and only after the arbitration read says the engine is free. Needs bind() (the allowlist), like the DCN verbs 74-77.
//   dmubring  [page]          register READS through the read-only device attach() built; ring memory only through amdgpu::RBAR0_32 (the BAR0 aperture) - NEVER MM_INDEX. This card's ring sits at VRAM offset
//             ~15.7 GiB (REGION4, an earlier analysis), outside the 256 MiB aperture, so the verb reports RING_UNREACHABLE and the decode half is exercised by the host test only.
//   dispcensus [page]         register READS through the same read-only device.
// =====================================================================================================================================================================================================
namespace {
struct DdcStore {
	bool     valid { false };
	uint32_t line { 0 }, block { 0 }, status { 0 }, arb { 0 }, arbAfter { 0 }, sw { 0 }, seq { 0 };
	bool     released { false };
	uint8_t  data[N48DR_EDID_BLOCK] { };
};
DdcStore gDdc;
volatile uint32_t gDdcBusy = 0;
uint32_t gDdcSeq = 0;

// The environment navi48_dispread_flow.h's ddc_read runs over: reads through the bound device (counted), writes ONLY through the allowlist.
struct DdcKextEnv {
	bool refusedFlag { false };
	uint32_t rd(uint32_t baseIdx, uint32_t off) {
		const uint32_t a = dcn41_abs_rd(&gDcn.d, off, baseIdx);   // The READ-ONLY twin (BASE_IDX 1 = the prescale register); wr2 below keeps dcn41_abs
		return a == DCN41_BAD_OFFSET ? 0xFFFFFFFFu : dcn_rreg(&gDcn, a);
	}
	void wr2(uint32_t off, uint32_t v) {
		const uint32_t a = dcn41_abs(&gDcn.d, off, 2u);
		if (a == DCN41_BAD_OFFSET || !dcn41_allow_write(&gDcn.allow, a, v, "ddcread")) {
			refusedFlag = true;
			N48LOG("ddcread: REFUSED write offset %#x = %#010x (abs %#010x) by the allowlist", off, v, a);
			return;
		}
		amdgpu::WREG32(*gDcn.dev, a, v);
	}
	bool refused() const { return refusedFlag; }
	void delay_us(uint32_t us) { dcn_udelay(nullptr, us); }   // the file's ONE delay glue (IODelay); tests/native_s2d_test.cpp pins that there is exactly one
};
// Reads only, through the read-only device (no bind needed).
struct RoKextEnv {
	uint32_t rd(uint32_t baseIdx, uint32_t off) {
		const uint32_t a = dcn41_abs_rd(&gLr.d, off, baseIdx);   // (M4a) BASE_IDX 1 / 3 resolve for READS; this environment has no write member
		return a == DCN41_BAD_OFFSET ? 0xFFFFFFFFu : gLr.d.rreg(gLr.d.cookie, a);
	}
};
// The ring memory reader: the BAR0 aperture and nothing else.
struct Bar0Mem {
	amdgpu::DeviceContext *dev;
	uint32_t rd32(uint64_t off) { return amdgpu::RBAR0_32(*dev, off); }
};
}  // namespace

// (stage M1.5) the kext's existing serialised MM_INDEX READER (Navi48Bringup.cpp; gVramMmLock and the MM-priority scope inside it). Declared here, defined there; region4read's ONLY VRAM access.
bool navi48_vram_read_mm(uint64_t vramOffset, uint32_t *dst, uint32_t dwords);

namespace {
// region4read's memory: the sequence (n48dr::region4_read) can only call rd(), which is the read-only reader above. There is no write member to call.
struct R4Mem {
	bool rd(uint64_t vramOff, uint32_t *dst, uint32_t n) { return navi48_vram_read_mm(vramOff, dst, n); }
};
struct R4Store {
	bool     valid { false };
	uint32_t status { 0 }, seq { 0 }, off { 0 }, dwords { 0 };
	uint64_t base { 0 };
	uint32_t d[N48DR_R4_MAX_DWORDS] { };
};
R4Store gR4;
volatile uint32_t gR4Busy = 0;
uint32_t gR4Seq = 0;
}  // namespace

namespace n48dcn {

// HDMI40-BEGIN
#include "navi48_hdmiedid.inc"

// HDMI40-END
uint32_t ddcRead(uint64_t arg, uint64_t *out, unsigned outCount) {
	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	n48hdmilease::Admission hdmiAdmission(gHdmiLease);
	if (!hdmiAdmission) { for (unsigned i=0;i<13u;++i) out[i]=0; out[0]=N48DR_BUSY; return N48DR_BUSY; }

	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	for (unsigned i = 0; i < 13u; i++) out[i] = 0u;
	if (!n48dr_ddc_arg_ok(arg)) { n48dr_ddc_fill(out, N48DR_BAD_ARG, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, nullptr); return N48DR_BAD_ARG; }
	const uint32_t block = (uint32_t)(arg & 0xFFu), line = (uint32_t)((arg >> 8) & 0xFFu), page = (uint32_t)((arg >> 16) & 0xFFu);
	if (!__atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE) || !gDcn.dev) { n48dr_ddc_fill(out, N48DR_NO_DEVICE, page, 0u, 0u, 0u, 0u, 0u, 0u, 0u, nullptr); return N48DR_NO_DEVICE; }
	if (__atomic_exchange_n(&gDdcBusy, 1u, __ATOMIC_ACQ_REL) != 0u) { n48dr_ddc_fill(out, N48DR_BUSY, page, 0u, 0u, 0u, 0u, 0u, 0u, 0u, nullptr); return N48DR_BUSY; }
	uint32_t status;
	if (page == 1u) {                                              // the stored bytes 88..127 of the last page-0 read of THIS (line, block): no bus access at all
		if (!gDdc.valid || gDdc.line != line || gDdc.block != block) {
			status = N48DR_NO_DATA;
			n48dr_ddc_fill(out, status, page, 0u, 0u, 0u, 0u, 0u, 0u, 0u, nullptr);
		} else {
			status = gDdc.status;
			n48dr_ddc_fill(out, status, page, n48dr_edid_sum(gDdc.data) == 0u && status == N48DR_OK, block == 0u && n48dr_edid_header_ok(gDdc.data), gDdc.released, gDdc.seq, gDdc.arbAfter, gDdc.arb, gDdc.sw, gDdc.data);
		}
	} else {
		DdcKextEnv env;
		const n48dr::DdcResult r = n48dr::ddc_read(env, line, block);
		gDdc.valid = true; gDdc.line = line; gDdc.block = block; gDdc.status = r.status; gDdc.arb = r.arb; gDdc.arbAfter = r.arbAfter; gDdc.sw = r.swStatus;
		gDdc.released = r.released; gDdc.seq = ++gDdcSeq;
		for (unsigned i = 0; i < N48DR_EDID_BLOCK; i++) gDdc.data[i] = r.status == N48DR_OK ? r.data[i] : 0u;
		status = r.status;
		const bool csum = status == N48DR_OK && n48dr_edid_sum(gDdc.data) == 0u;
		n48dr_ddc_fill(out, status, 0u, csum, block == 0u && status == N48DR_OK && n48dr_edid_header_ok(gDdc.data), r.released, gDdc.seq, r.arbAfter, r.arb, r.swStatus, status == N48DR_OK ? gDdc.data : nullptr);
		N48LOG("ddcread: line %u block %u -> status %u (%s); arb %#010x after release %#010x, sw_status %#010x, polls %u, released %u, checksum %s",
		       line, block, status, n48dr_status_name(status), r.arb, r.arbAfter, r.swStatus, r.polls, r.released ? 1u : 0u, status != N48DR_OK ? "n/a" : csum ? "OK" : "BAD");
		if (status == N48DR_OK)
			for (unsigned row = 0; row < 8u; row++) {
				const uint8_t *d = gDdc.data + row * 16u;
				N48LOG("ddcread: %03x: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x", row * 16u,
				       d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8], d[9], d[10], d[11], d[12], d[13], d[14], d[15]);
			}
	}
	__atomic_store_n(&gDdcBusy, 0u, __ATOMIC_RELEASE);
	return status;
}

// Verb 99 `scdcread <line> <off> [len]` - a READ-ONLY SCDC read from the HDMI sink (slave 0x54) over the SAME DC_I2C engine sequence as ddcread (n48dr::i2c_xfer: arbitration verdict first,
// bounded poll, always released) and the same busy flag (one engine, one transaction at a time). The only bus write is the 1-byte register offset (n48dr_plan_scdc). Needs bind() like ddcread (the engine's registers are
// written through the DCN allowlist). The three-line answer is also in the driver log so an unattended run is readable without the CLI.
uint32_t scdcRead(uint64_t arg, uint64_t *out, unsigned outCount) {
	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	n48hdmilease::Admission hdmiAdmission(gHdmiLease);
	if (!hdmiAdmission) { for (unsigned i=0;i<13u;++i) out[i]=0; out[0]=N48DR_BUSY; return N48DR_BUSY; }

	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	for (unsigned i = 0; i < 13u; i++) out[i] = 0u;
	if (!n48dr_scdc_arg_ok(arg)) { n48dr_scdc_fill(out, N48DR_BAD_ARG, 0u, 0u, 0u, 0u, 0u, 0u, nullptr); return N48DR_BAD_ARG; }
	const uint32_t line = (uint32_t)(arg & 0xFFu), off = (uint32_t)((arg >> 8) & 0xFFu), len = (uint32_t)((arg >> 16) & 0xFFu);
	if (!__atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE) || !gDcn.dev) { n48dr_scdc_fill(out, N48DR_NO_DEVICE, len, 0u, 0u, 0u, 0u, 0u, nullptr); return N48DR_NO_DEVICE; }
	if (__atomic_exchange_n(&gDdcBusy, 1u, __ATOMIC_ACQ_REL) != 0u) { n48dr_scdc_fill(out, N48DR_BUSY, len, 0u, 0u, 0u, 0u, 0u, nullptr); return N48DR_BUSY; }
	DdcKextEnv env;
	const n48dr::DdcResult r = n48dr::scdc_read(env, line, off, len);
	const uint32_t seq = ++gDdcSeq;
	n48dr_scdc_fill(out, r.status, len, r.released, seq, r.arbAfter, r.arb, r.swStatus, r.status == N48DR_OK ? r.data : nullptr);
	N48LOG("scdcread: line %u offset %#04x len %u -> status %u (%s); arb %#010x after release %#010x, sw_status %#010x, polls %u, released %u",
	       line, off, len, r.status, n48dr_status_name(r.status), r.arb, r.arbAfter, r.swStatus, r.polls, r.released ? 1u : 0u);
	if (r.status == N48DR_OK) {
		N48LOG("scdcread: %#04x: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x", off,
		       r.data[0], len > 1u ? r.data[1] : 0u, len > 2u ? r.data[2] : 0u, len > 3u ? r.data[3] : 0u, len > 4u ? r.data[4] : 0u, len > 5u ? r.data[5] : 0u, len > 6u ? r.data[6] : 0u, len > 7u ? r.data[7] : 0u,
		       len > 8u ? r.data[8] : 0u, len > 9u ? r.data[9] : 0u, len > 10u ? r.data[10] : 0u, len > 11u ? r.data[11] : 0u, len > 12u ? r.data[12] : 0u, len > 13u ? r.data[13] : 0u, len > 14u ? r.data[14] : 0u, len > 15u ? r.data[15] : 0u);
	}
	__atomic_store_n(&gDdcBusy, 0u, __ATOMIC_RELEASE);
	return r.status;
}

uint32_t dmubRing(uint64_t arg, uint64_t *out, unsigned outCount) {
	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	for (unsigned i = 0; i < 13u; i++) out[i] = 0u;
	if (!n48dr_dmub_arg_ok(arg)) { out[0] = N48DR_BAD_ARG; return N48DR_BAD_ARG; }
	if (gLr.state != N48LR_READY) { out[0] = N48DR_NO_DEVICE; return N48DR_NO_DEVICE; }
	RoKextEnv ro;
	if (arg == N48DR_DMUB_PAGE_SCRATCH) {                           // the SCRATCH bank, registers only
		uint32_t vals[N48DR_DMUB_SCRATCH_COUNT];
		for (unsigned i = 0; i < N48DR_DMUB_SCRATCH_COUNT; i++) vals[i] = ro.rd(2u, N48DR_DMUB_SCRATCH_FIRST + i);
		out[0] = (uint64_t)N48DR_OK | ((uint64_t)N48DR_DMUB_SCRATCH_COUNT << 8);
		n48dr_pack_regs(out, 1u, vals, N48DR_DMUB_SCRATCH_COUNT);
		return N48DR_OK;
	}
	struct dcn41_dmub_state st;
	if (dcn41_dmub_probe(&gLr.d, &st) != DCN41_OK) { out[0] = N48DR_NO_DEVICE; return N48DR_NO_DEVICE; }
	amdgpu::DeviceContext *dev = static_cast<amdgpu::DeviceContext *>(gLr.d.cookie);
	const uint64_t bar0Size = dev ? (uint64_t)dev->bar0Size : 0ull;
	const bool known = st.ring_map != DCN41_DMUB_MAP_UNKNOWN && st.ring_addr != 0ull;
	const uint64_t ringOff = (known && st.ring_addr >= st.fb_base_mc) ? st.ring_addr - st.fb_base_mc : ~0ull;
	uint32_t sane = 0u;
	const uint32_t ncmd = n48dr_ring_count(st.inbox1_size, st.inbox1_wptr, &sane);
	if (arg == 0u) {
		struct n48dr_dmub_summary s;
		for (unsigned i = 0; i < sizeof(s); i++) ((uint8_t *)&s)[i] = 0;
		const uint32_t pv = n48dr::ring_page_verdict(1u, known && ringOff != ~0ull, st.inbox1_size, st.inbox1_wptr, ringOff, bar0Size);
		s.status = pv == N48DR_PAGE_RANGE ? (uint32_t)N48DR_OK : pv;
		s.verdict = st.verdict; s.ring_map = st.ring_map; s.enabled = st.enabled; s.soft_reset = st.soft_reset; s.dal_fw = st.dal_fw; s.mailbox_rdy = st.mailbox_rdy;
		s.reachable = (known && ringOff != ~0ull && n48dr_ring_in_bar0(ringOff, ncmd ? (uint64_t)ncmd * N48DR_DMUB_CMD_SIZE : (uint64_t)N48DR_DMUB_CMD_SIZE, bar0Size)) ? 1u : 0u;
		s.ring_sane = sane; s.ncmd = ncmd;
		s.cntl = st.cntl; s.cntl2 = st.cntl2; s.sec_cntl = st.sec_cntl; s.scratch0 = st.scratch0; s.scratch7 = st.scratch7; s.scratch14 = st.scratch14; s.scratch15 = st.scratch15;
		s.fault_addr = st.fault_addr; s.inbox_base = st.inbox1_base; s.inbox_size = st.inbox1_size; s.inbox_wptr = st.inbox1_wptr; s.inbox_rptr = st.inbox1_rptr;
		s.region4_off = st.region4_offset; s.region4_off_hi = st.region4_offset_high; s.ring_addr = st.ring_addr; s.fb_base_mc = st.fb_base_mc; s.ring_vram_off = ringOff; s.bar0_size = bar0Size;
		n48dr_dmub_summary_pack(&s, out);
		N48LOG("dmubring: summary status %u (%s); verdict %u map %u enabled %u reset %u dal_fw %u mailbox_rdy %u; SCRATCH0 %#010x CNTL %#010x; inbox base %#010x size %#x wptr %#x rptr %#x; "
		       "ring GPU %#llx = VRAM offset %#llx, BAR0 aperture %#llx, %u command(s), reachable %u",
		       s.status, n48dr_status_name(s.status), s.verdict, s.ring_map, s.enabled, s.soft_reset, s.dal_fw, s.mailbox_rdy, s.scratch0, s.cntl, s.inbox_base, s.inbox_size, s.inbox_wptr, s.inbox_rptr,
		       (unsigned long long)s.ring_addr, (unsigned long long)s.ring_vram_off, (unsigned long long)s.bar0_size, s.ncmd, s.reachable);
		return s.status;
	}
	// a command page: header + the first 32 payload bytes of command (page - 1), read through the BAR0 aperture ONLY
	const uint32_t page = (uint32_t)arg;
	const uint32_t pv = n48dr::ring_page_verdict(page, known && ringOff != ~0ull, st.inbox1_size, st.inbox1_wptr, ringOff, bar0Size);
	if (pv != N48DR_OK) {
		n48dr_dmub_cmd_pack(out, pv, page - 1u, 0u, ncmd, nullptr);
		return pv;
	}
	Bar0Mem mem { dev };
	uint32_t header = 0u, payload[8] = { 0 };
	n48dr::ring_read_cmd(mem, ringOff, page - 1u, &header, payload);
	n48dr_dmub_cmd_pack(out, N48DR_OK, page - 1u, header, ncmd, payload);
	const struct n48dr_dmub_hdr h = n48dr_dmub_decode(header);
	N48LOG("dmubring: command %u: header %#010x type %u (%s) sub %u (%s) payload_bytes %u ret_status %u multi %u reg_based %u; payload %08x %08x %08x %08x %08x %08x %08x %08x", page - 1u, header,
	       h.type, n48dr_dmub_type_name(h.type), h.sub_type, n48dr_dmub_subtype_name(h.type, h.sub_type), h.payload_bytes, h.ret_status, h.multi_cmd_pending, h.is_reg_based,
	       payload[0], payload[1], payload[2], payload[3], payload[4], payload[5], payload[6], payload[7]);
	return N48DR_OK;
}

// (stage M1.5) verb 94 `region4read <offset> [dwords]`. READ-ONLY. Page 0 probes the DMCUB registers (dcn41_dmub_probe: register READS), computes the REGION4 window base live
// (n48dr_region4_base) and reads the dwords with navi48_vram_read_mm; pages 1 and 2 return the stored rest with no hardware access at all. No register is written, no MM_INDEX path is written here.
uint32_t region4Read(uint64_t arg, uint64_t *out, unsigned outCount) {
	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	for (unsigned i = 0; i < 13u; i++) out[i] = 0u;
	if (!n48dr_r4_arg_ok(arg)) { out[0] = N48DR_BAD_ARG; return N48DR_BAD_ARG; }
	const uint32_t off = (uint32_t)(arg & 0xFFFFFFFFull), dwords = (uint32_t)((arg >> 32) & 0xFFu), page = (uint32_t)((arg >> 40) & 0xFFu);
	if (gLr.state != N48LR_READY) { out[0] = N48DR_NO_DEVICE; return N48DR_NO_DEVICE; }
	if (__atomic_exchange_n(&gR4Busy, 1u, __ATOMIC_ACQ_REL) != 0u) { n48dr_r4_fill(out, N48DR_BUSY, page, 0u, off, dwords, ~0ull, nullptr); return N48DR_BUSY; }
	uint32_t status;
	if (page != 0u) {                                              // the stored dwords of the last page-0 read of THIS (offset, dwords): no hardware access
		if (!gR4.valid || gR4.off != off || gR4.dwords != dwords) {
			status = N48DR_NO_DATA;
			n48dr_r4_fill(out, status, page, 0u, off, dwords, ~0ull, nullptr);
		} else {
			status = gR4.status;
			n48dr_r4_fill(out, status, page, gR4.seq, off, dwords, gR4.base, status == N48DR_OK ? gR4.d : nullptr);
		}
	} else {
		struct dcn41_dmub_state st;
		if (dcn41_dmub_probe(&gLr.d, &st) != DCN41_OK) {
			status = N48DR_NO_DEVICE;
			n48dr_r4_fill(out, status, 0u, 0u, off, dwords, ~0ull, nullptr);
		} else {
			amdgpu::DeviceContext *dev = static_cast<amdgpu::DeviceContext *>(gLr.d.cookie);
			const uint64_t vramSize = dev ? dev->vramSizeBytes : 0ull;
			const uint32_t enabled = (st.region4_top & DCN41_DMCUB_REGION4_TOP_ADDRESS__DMCUB_REGION4_ENABLE_MASK) != 0u ? 1u : 0u;
			R4Mem mem;
			uint64_t base = ~0ull;
			uint32_t d[N48DR_R4_MAX_DWORDS] = { 0 };
			status = n48dr::region4_read(mem, st.region4_offset, st.region4_offset_high, enabled, st.fb_base_mc, vramSize, off, dwords, &base, d);
			gR4.valid = true; gR4.status = status; gR4.seq = ++gR4Seq; gR4.off = off; gR4.dwords = dwords; gR4.base = base;
			for (unsigned i = 0; i < N48DR_R4_MAX_DWORDS; i++) gR4.d[i] = (status == N48DR_OK && i < dwords) ? d[i] : 0u;
			n48dr_r4_fill(out, status, 0u, gR4.seq, off, dwords, status == N48DR_REGION4_BAD ? (((uint64_t)st.region4_offset_high << 32) | st.region4_offset) : base, status == N48DR_OK ? gR4.d : nullptr);
			if (status == N48DR_REGION4_BAD) { out[2] = st.fb_base_mc; out[3] = vramSize; out[4] = enabled; }
			N48LOG("region4read: +%#x x%u -> status %u (%s); REGION4 OFFSET %#010x HIGH %#010x enabled %u, FB base %#llx, window base (VRAM offset) %#llx, VRAM %#llx", off, dwords, status, n48dr_status_name(status),
			       st.region4_offset, st.region4_offset_high, enabled, (unsigned long long)st.fb_base_mc, (unsigned long long)base, (unsigned long long)vramSize);
			if (status == N48DR_OK)
				for (uint32_t r = 0; r < dwords; r += 8u) {
					char row[96];
					unsigned len = 0;
					row[0] = 0;
					for (uint32_t k = 0; k < 8u && r + k < dwords && len + 10u < sizeof(row); k++) len += (unsigned)snprintf(row + len, sizeof(row) - len, " %08x", d[r + k]);
					N48LOG("region4read: %05x:%s", off + r * 4u, row);
				}
		}
	}
	__atomic_store_n(&gR4Busy, 0u, __ATOMIC_RELEASE);
	return status;
}

uint32_t dispCensus(uint64_t arg, uint64_t *out, unsigned outCount) {
	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	for (unsigned i = 0; i < 13u; i++) out[i] = 0u;
	if (!n48dr_census_arg_ok(arg)) { out[0] = N48DR_BAD_ARG; return N48DR_BAD_ARG; }
	if (gLr.state != N48LR_READY) { out[0] = N48DR_NO_DEVICE; return N48DR_NO_DEVICE; }
	RoKextEnv ro;
	const uint32_t st = n48dr::census_page(ro, (uint32_t)arg, out);
	if (st == N48DR_OK) {
		const uint32_t n = n48dr_census_in_page((uint32_t)arg);
		for (uint32_t i = 0; i < n; i++) {
			const uint64_t w = out[1u + i / 2u];
			const struct n48dr_reg *r = n48dr_census_reg((uint32_t)arg, i);
			N48LOG("dispcensus: %-38s abs %#07x = %#010x", r->name, dcn41_abs_rd(&gLr.d, r->off, r->base_idx), (uint32_t)((i & 1u) ? (w >> 32) : (w & 0xFFFFFFFFull)));   // The absolute BAR5 dword too (0xffffffff = unresolved)
		}
	}
	return st;
}

}  // namespace n48dcn

// =====================================================================================================================================================================================================
// (stages M2 / M3; .5 result" section 4) verbs 95 `dmubsend`, 96 `dmubmode`, 97 `dmubctx` - the FIRST code that sends to the display firmware. All behind boot-arg
// navi48-dmubcmd=1 (OFF: N48DR_CMD_OFF, nothing touched, not even a register read). Decisions: dcn/navi48_dmubcmd.h; sequences: dcn/navi48_dmubcmd_flow.h (host test tests/native_dmubcmd_test.cpp + native_dmubcmd_plant.sh).
// The writes: VRAM only through navi48_vram_write_mm (the existing locked MM_INDEX writer); ONE register, DMCUB_INBOX1_WPTR, through dcn41_allow_write (needs bind(), like ddcread). One verb at a time (gDmBusy).
// =====================================================================================================================================================================================================
bool navi48_vram_write_mm(uint64_t vramOffset, const uint32_t *src, uint32_t dwords);

namespace {
volatile uint32_t gDmBusy = 0;
n48hdmidm::State gHdmiDmState; // boot-lifetime poison, shared with legacy send entry
n48dm_mode_state gDmMode;           // the `dmubmode save` copy, this boot only
struct DmKextEnv {
	bool probe(n48dm::Probe *p) {
		struct dcn41_dmub_state st;
		if (gLr.state != N48LR_READY || dcn41_dmub_probe(&gLr.d, &st) != DCN41_OK) return false;
		amdgpu::DeviceContext *dev = static_cast<amdgpu::DeviceContext *>(gLr.d.cookie);
		p->vramSize = dev ? dev->vramSizeBytes : 0ull;
		p->r4Enabled = (st.region4_top & DCN41_DMCUB_REGION4_TOP_ADDRESS__DMCUB_REGION4_ENABLE_MASK) != 0u ? 1u : 0u;   // the same expression region4Read uses
		p->r4Lo = st.region4_offset; p->r4Hi = st.region4_offset_high; p->fbBaseMc = st.fb_base_mc;
		p->pre.enabled = st.enabled; p->pre.soft_reset = st.soft_reset;
		p->pre.ring_region4 = st.ring_map == DCN41_DMUB_MAP_REGION4 ? 1u : 0u;
		p->pre.ring_at_base = (st.ring_addr != 0ull && st.ring_addr == (((uint64_t)st.region4_offset_high << 32) | st.region4_offset)) ? 1u : 0u;   // ring byte 0 IS the REGION4 window base
		p->pre.size = st.inbox1_size; p->pre.wptr = st.inbox1_wptr; p->pre.rptr = st.inbox1_rptr;
		return true;
	}
	bool rd(uint64_t off, uint32_t *dst, uint32_t n) { return navi48_vram_read_mm(off, dst, n); }
	bool wr(uint64_t off, const uint32_t *src, uint32_t n) { return navi48_vram_write_mm(off, src, n); }
	uint32_t reg(uint32_t off) {
		const uint32_t a = dcn41_abs(&gLr.d, off, N48DM_REG_BASE_IDX);
		return a == DCN41_BAD_OFFSET ? 0xFFFFFFFFu : gLr.d.rreg(gLr.d.cookie, a);
	}
	uint32_t rptr() { return reg(N48DM_REG_INBOX1_RPTR); }
	uint32_t wptr() { return reg(N48DM_REG_INBOX1_WPTR); }
	uint32_t frames() { return reg(N48DM_REG_OTG0_FRAMECOUNT); }
	bool wrWptr(uint32_t v) {      // THE register write of these verbs, through the DCN write allowlist
		const uint32_t a = dcn41_abs(&gDcn.d, N48DM_REG_INBOX1_WPTR, N48DM_REG_BASE_IDX);
		if (a == DCN41_BAD_OFFSET || !dcn41_allow_write(&gDcn.allow, a, v, "dmubsend")) {
			N48LOG("dmubsend: REFUSED write offset %#x = %#010x (abs %#010x) by the allowlist", N48DM_REG_INBOX1_WPTR, v, a);
			return false;
		}
		amdgpu::WREG32(*gDcn.dev, a, v);
		return true;
	}
	void delay_us(uint32_t us) { dcn_udelay(nullptr, us); }
	uint64_t now_us() { return now_ns() / 1000ull; }
};
// Internal mode-worker transport. The complete lifecycle owner is NOT yet
// connected; callers must also exclude main clock/mode writers for the lease.
n48hdmiroute::State gHdmiRoute;
struct HdmiDmKextEnv : DmKextEnv {
 uint32_t token;
 explicit HdmiDmKextEnv(uint32_t t):token(t){}
 bool base_guard() {
  if(!n48dcn::hdmiLeaseReady(token) || !gDcn.dev || !gDcn.armed ||
     __atomic_load_n(&gMt.busy,__ATOMIC_ACQUIRE) ||
     __atomic_load_n(&gMtHoldAlive,__ATOMIC_ACQUIRE) ||
     __atomic_load_n(&gMtWdAlive,__ATOMIC_ACQUIRE) || amdgpu::dal_busy())return false;
  const uint32_t ctl=dcn_rreg(&gDcn,N48D2_OTG2_CONTROL);
  const uint32_t hubp=dcn_rreg(&gDcn,N48D2_HUBP2_DCHUBP_CNTL);
  const uint32_t fe=dcn_rreg(&gDcn,N48D2_DIG3_FE_CNTL);
  const uint32_t map=dcn_rreg(&gDcn,N48D2_DIG3_STREAM_MAPPER);
  const uint32_t pll=dcn_rreg(&gDcn,N48D2_OTG2_PHYPLL_PIXEL_RATE_CNTL);
  return ctl!=0xffffffffu && hubp!=0xffffffffu && fe!=0xffffffffu &&
   map!=0xffffffffu && pll!=0xffffffffu &&
   !(ctl&(N48D2_OTG_MASTER_EN_MASK|N48D2_OTG_CUR_MASTER_EN_MASK)) &&
   (hubp&N48D2_HUBP_BLANK_EN_MASK) &&
   (fe&N48D2_DIG_SOURCE_SELECT_MASK)==2u &&
   (pll&N48D2_PHYPLL_SOURCE_MASK)==3u &&
   dcn_rreg(&gDcn,N48D2_OTG0_H_TOTAL)==3999u &&
   dcn_rreg(&gDcn,N48D2_OTG0_V_TOTAL)==2221u;
 }
 bool read(uint32_t reg,uint32_t&v){
  if(!base_guard())return false;
  v=dcn_rreg(&gDcn,reg);return v!=0xffffffffu;
 }
 bool guard(){
  if(!base_guard())return false;
  if(gHdmiRoute.token!=token)
   return (dcn_rreg(&gDcn,N48D2_DIG3_STREAM_MAPPER)&N48D2_MAPPER_LINK_MASK)==3u;
  // Avoid recursion: route matching uses only the invariant base guard.
  struct View {HdmiDmKextEnv&e;bool guard(){return e.base_guard();}
   bool read(uint32_t r,uint32_t&v){return e.read(r,v);}} view{*this};
  return n48hdmiroute::stable(view,gHdmiRoute,token);
 }
};
// the common entry: zero out[], the latch, a bound display layer, single flight. Returns 0 = proceed (busy flag held), else the status (out[0] already filled).
uint32_t dm_enter(uint64_t *out, unsigned outCount, bool needBound) {
	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	for (unsigned i = 0; i < 13u; i++) out[i] = 0u;
	if (!dm_latched_on()) { out[0] = N48DR_CMD_OFF; return N48DR_CMD_OFF; }
	if (gLr.state != N48LR_READY || (needBound && (!__atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE) || !gDcn.dev))) { out[0] = N48DR_NO_DEVICE; return N48DR_NO_DEVICE; }
	if (__atomic_exchange_n(&gDmBusy, 1u, __ATOMIC_ACQ_REL) != 0u) { out[0] = N48DR_BUSY; return N48DR_BUSY; }
	if (gHdmiDmState.poisoned) { __atomic_store_n(&gDmBusy,0u,__ATOMIC_RELEASE); out[0]=N48DR_DMUB_NOT_READY; return N48DR_DMUB_NOT_READY; }
	// roadmap-4k160 D4: these verbs speak the pre-OS ring protocol only.
	if (n48dcn::dmubMode() != 0u) { __atomic_store_n(&gDmBusy,0u,__ATOMIC_RELEASE); out[0]=N48DR_DMUB_NOT_READY; return N48DR_DMUB_NOT_READY; }
	return 0u;
}
}  // namespace

namespace n48dcn {

// No selector/exported display hook calls this API. It is the actual bounded
// MMIO/VRAM transport for the future lifecycle owner, not a complete modeset.
uint32_t hdmiFirmwareSend(uint32_t token,const uint32_t *words,unsigned count,uint64_t deadline_us) {
 using R=n48hdmiclock::Result;
 if(!words || count!=16u || !dm_latched_on() || !gHdmiLease.ready(token) || n48dcn::dmubMode()!=0u)return (uint32_t)R::Refused;   // D4: pre-OS protocol only
 n48hdmiclock::Packet packet{};
 for(unsigned i=0;i<16;++i)packet.dw[i]=words[i];
 if(!n48hdmidm::allowed(packet))return (uint32_t)R::Refused;
 if(__atomic_exchange_n(&gDmBusy,1u,__ATOMIC_ACQ_REL))return (uint32_t)R::Refused;
 HdmiDmKextEnv env(token);
 R result=R::Refused;
 if(gHdmiRoute.token==token && gHdmiRoute.phase==n48hdmiroute::Phase::Detached &&
    env.guard() && !gHdmiDmState.poisoned && hdmiLeaseMutating(token))
  result=n48hdmidm::send(env,gHdmiDmState,packet,deadline_us);
 __atomic_store_n(&gDmBusy,0u,__ATOMIC_RELEASE);
 return (uint32_t)result;
}

// Staged private transport for the RX4 sequence. Legacy callers keep the
// stopped-only API above. No display hook/worker calls this entry yet.
uint32_t hdmiFirmwareSendStaged(uint32_t token,const uint32_t *words,unsigned count,uint64_t deadline,bool trial144,bool trial165,uint32_t fromMode,uint32_t targetMode) {
 using R=n48hdmiclock::Result;
 if(!words||count!=16||!dm_latched_on()||n48dcn::dmubMode()!=0u)return (uint32_t)R::Refused;   // D4: pre-OS protocol only
 n48hdmiclock::Packet packet{};for(unsigned i=0;i<16;++i)packet.dw[i]=words[i];
 const bool rates=fromMode||targetMode;
 if(rates&&(trial144||trial165))return (uint32_t)R::Refused;
 const bool permit=rates?(hdmiTrialMode()==5&&n48hdmidm::allowedRates(packet,fromMode,targetMode)):
  (!(trial144&&trial165)&&(trial165?(hdmiTrialMode()==4&&n48hdmidm::allowed165(packet)):trial144?(hdmiTrialMode()==3&&n48hdmidm::allowed144(packet)):n48hdmidm::allowed(packet)));
 if(!permit||n48hdmifwstage::classify(packet)==n48hdmifwstage::Stage::Invalid)return (uint32_t)R::Refused;
 if(__atomic_exchange_n(&gDmBusy,1u,__ATOMIC_ACQ_REL))return (uint32_t)R::Refused;
 struct Env: DmKextEnv {
  uint32_t token;const n48hdmiclock::Packet&packet;
  Env(uint32_t t,const n48hdmiclock::Packet&p):token(t),packet(p){}
  bool base(){return gDcn.dev&&gDcn.armed&&hdmiLeaseReady(token)&&hdmiBuffersValidate(token);}
  bool guard(){
   struct View {Env&e;bool guard(){return e.base();}
    bool read(uint32_t r,uint32_t&v){if(!e.base())return false;v=dcn_rreg(&gDcn,r);return v!=0xffffffffu;}
   } view{*this};
   return n48hdmifwstage::check(view,packet);
  }
 } env(token,packet);
 R result=R::Refused;
 if(!gHdmiDmState.poisoned&&env.guard()&&hdmiLeaseMutating(token))
  result=n48hdmidm::send(env,gHdmiDmState,packet,deadline,trial144,trial165,fromMode,targetMode);
 __atomic_store_n(&gDmBusy,0u,__ATOMIC_RELEASE);
 return (uint32_t)result;
}

namespace {
struct HdmiRouteIO : HdmiDmKextEnv {
 explicit HdmiRouteIO(uint32_t t):HdmiDmKextEnv(t){}
 bool guard(){return base_guard()&&hdmiBuffersValidate(token);}
 bool stopped(){return guard()&&
  !(dcn_rreg(&gDcn,n48hdmififo::kFifo)&1u)&&
  !(dcn_rreg(&gDcn,n48hdmififo::kEnable)&1u)&&
  !(dcn_rreg(&gDcn,n48hdmififo::kClock)&0x10u);}
 bool owns(uint32_t r){for(const auto&f:n48hdmiroute::fields)if(f.reg==r)return true;return false;}
 bool read(uint32_t r,uint32_t&v){return owns(r)&&guard()&&HdmiDmKextEnv::read(r,v);}
 bool write(uint32_t r,uint32_t v){
  if(!owns(r)||!stopped()||!hdmiLeaseMutating(token)||
     !dcn41_allow_write(&gDcn.allow,r,v,"hdmi-route"))return false;
  amdgpu::WREG32(*gDcn.dev,r,v);return true;
 }
};
}
// Dormant: the owner must stop/blank OTG2 and exclude all shared writers first.
bool hdmiRouteCapture(uint32_t token){HdmiRouteIO io(token);return n48hdmiroute::capture(io,gHdmiRoute,token);}
bool hdmiRouteDetach(uint32_t token,uint64_t deadline){HdmiRouteIO io(token);return n48hdmiroute::transition(io,gHdmiRoute,token,false,deadline);}
bool hdmiRouteRestore(uint32_t token,uint64_t deadline){HdmiRouteIO io(token);return n48hdmiroute::transition(io,gHdmiRoute,token,true,deadline);}

namespace {
n48hdmififo::Image gHdmiFifoImage;
uint32_t gHdmiFifoToken=0;
struct HdmiFifoIO : HdmiDmKextEnv {
 bool captureOnly;
 HdmiFifoIO(uint32_t t,bool c):HdmiDmKextEnv(t),captureOnly(c){}
 bool guard(){
  if(!gDcn.dev||!gDcn.armed||!gHdmiLease.ready(token)||!hdmiBuffersValidate(token))return false;
  return captureOnly ? dcn_rreg(&gDcn,N48D2_OTG0_H_TOTAL)==3999u&&dcn_rreg(&gDcn,N48D2_OTG0_V_TOTAL)==2221u : HdmiDmKextEnv::guard();
 }
 bool stopped(){return !captureOnly&&HdmiDmKextEnv::guard();}
 bool read(uint32_t reg,uint32_t&value){
  if((reg!=n48hdmififo::kClock&&reg!=n48hdmififo::kEnable&&reg!=n48hdmififo::kFifo)||!guard())return false;
  value=dcn_rreg(&gDcn,reg);return value!=0xffffffffu;
 }
 bool write(uint32_t reg,uint32_t value){
  if(captureOnly||!guard()||!stopped()||
     (reg!=n48hdmififo::kClock&&reg!=n48hdmififo::kEnable&&reg!=n48hdmififo::kFifo)||
     !dcn41_allow_write(&gDcn.allow,reg,value,"hdmi-fifo")||!hdmiLeaseMutating(token))return false;
  amdgpu::WREG32(*gDcn.dev,reg,value);return true;
 }
};
}
// INTERNAL, dormant. Captured state spans stop/restart under one serialized
// token. No caller enables these before all shared writers are excluded.
bool hdmiFifoCapture(uint32_t token){
 if(gHdmiFifoToken==token&&gHdmiFifoImage.valid)return false; // never overwrite saved state
 HdmiFifoIO io(token,true);if(!io.guard())return false;
 gHdmiFifoToken=token;return n48hdmififo::capture(io,gHdmiFifoImage);
}
bool hdmiFifoStop(uint32_t token,uint64_t deadline){
 if(gHdmiFifoToken!=token||!gHdmiFifoImage.valid)return false;
 HdmiFifoIO io(token,false);return n48hdmififo::disable(io,deadline);
}
bool hdmiFifoRestart(uint32_t token,uint64_t deadline){
 if(gHdmiRoute.token!=token||gHdmiRoute.phase!=n48hdmiroute::Phase::Connected)return false;
 if(gHdmiFifoToken!=token||!gHdmiFifoImage.valid)return false;
 HdmiFifoIO io(token,false);return n48hdmififo::enable(io,gHdmiFifoImage,deadline);
}

namespace {
n48hdmipacket::Image gHdmiPacketImage;
uint32_t gHdmiPacketToken=0;
struct HdmiPacketIO : HdmiDmKextEnv {
 bool captureOnly;
 HdmiPacketIO(uint32_t t,bool c):HdmiDmKextEnv(t),captureOnly(c){}
 bool guard(){return gDcn.dev&&gDcn.armed&&gHdmiLease.ready(token)&&hdmiBuffersValidate(token);}
 bool stopped(){return !captureOnly&&HdmiDmKextEnv::guard()&&!(dcn_rreg(&gDcn,n48hdmififo::kFifo)&1u);}
 bool owns(uint32_t reg){for(const auto&f:n48hdmipacket::fields)if(f.reg==reg)return true;return false;}
 bool read(uint32_t reg,uint32_t&value){if(!owns(reg)||!guard())return false;value=dcn_rreg(&gDcn,reg);return value!=0xffffffffu;}
 bool write(uint32_t reg,uint32_t value){
  if(captureOnly||!owns(reg)||!guard()||!stopped()||!hdmiLeaseMutating(token)||!dcn41_allow_write(&gDcn.allow,reg,value,"hdmi-packet-restore"))return false;
  amdgpu::WREG32(*gDcn.dev,reg,value);return true;
 }
};
}
bool hdmiPacketCapture(uint32_t token){
 if(gHdmiPacketToken==token&&gHdmiPacketImage.valid)return false;
 HdmiPacketIO io(token,true);if(!io.guard())return false;
 gHdmiPacketToken=token;return n48hdmipacket::capture(io,gHdmiPacketImage);
}
bool hdmiPacketRestore(uint32_t token){
 if(gHdmiPacketToken!=token||!gHdmiPacketImage.valid)return false;
 HdmiPacketIO io(token,false);return n48hdmipacket::restore(io,gHdmiPacketImage);
}

namespace {
// Timing-only adapter. Saved images belong to the lifecycle owner and survive
// lease generations; capture does not assert that the image represents60Hz.
struct HdmiTimingIO : HdmiDmKextEnv {
 uint64_t start,deadline;bool captureOnly;
 HdmiTimingIO(uint32_t t,uint64_t d,bool c):HdmiDmKextEnv(t),start(now_us()),deadline(d),captureOnly(c){}
 bool guard(){
  const auto now=now_us();
  return deadline>start&&deadline-start<=200000&&now>=start&&now<deadline&&
   gDcn.dev&&gDcn.armed&&hdmiLeaseReady(token)&&hdmiBuffersValidate(token)&&
   dcn_rreg(&gDcn,N48D2_OTG0_H_TOTAL)==3999u&&dcn_rreg(&gDcn,N48D2_OTG0_V_TOTAL)==2221u;
 }
 bool secondary_stopped(){return !captureOnly&&guard()&&HdmiDmKextEnv::guard();}
 bool owns(uint32_t r){for(const auto&f:n48hdmiregs::kFields)if(f.reg==r)return true;return false;}
 bool read(uint32_t r,uint32_t&v){
  if(!owns(r)||!guard())return false;
  v=dcn_rreg(&gDcn,r);return v!=0xffffffffu&&guard();
 }
 bool write(uint32_t r,uint32_t v){
  if(captureOnly||!owns(r)||!secondary_stopped()||!hdmiLeaseMutating(token)||
     !dcn41_allow_write(&gDcn.allow,r,v,"hdmi-timing"))return false;
  amdgpu::WREG32(*gDcn.dev,r,v);return guard();
 }
};
}
bool hdmiTimingCapture(uint32_t token,n48hdmiregs::Image *image,uint64_t deadline){
 if(!image)return false;
 HdmiTimingIO io(token,deadline,true);return n48hdmiregs::snapshot(io,*image);
}
bool hdmiTimingRestore(uint32_t token,const n48hdmiregs::Image *image,uint64_t deadline){
 if(!image)return false;
 HdmiTimingIO io(token,deadline,false);return n48hdmiregs::restore(io,*image);
}
bool hdmiTimingApply(uint32_t token,uint32_t mode,uint64_t deadline){
 // No standalone programming experiment: whole PHY sequence still unqualified.
 if(!n48hdmiclock::k165ProtocolQualified)return false;
 const auto*p=n48modeplans::find(mode);if(!p)return false;
 HdmiTimingIO io(token,deadline,false);return n48hdmiregs::apply(io,*p);
}

// Read-only measured verification for the future worker backend. Requires its
// already-drained lease; never obtains ownership or clears sticky status itself.
// No live caller yet. Deadline and context lifetime belong to the worker owner.
uint32_t hdmiMeasure(uint32_t token,uint32_t clock,uint32_t ht,uint32_t vt,
                     uint64_t deadline,const uint32_t *abort) {
 struct Reader {
  uint32_t token;const uint32_t *abort;
  bool guard(){return gDcn.dev && __atomic_load_n(&gDcn.armed,__ATOMIC_ACQUIRE) && gHdmiLease.ready(token);}
  bool aborted(){return !abort || __atomic_load_n(abort,__ATOMIC_ACQUIRE)!=0;}
  uint64_t now_us(){return now_ns()/1000ull;}
  bool read(uint32_t reg,uint32_t &value){if(!guard())return false;value=dcn_rreg(&gDcn,reg);return value!=0xffffffffu;}
  void sleep_ms(unsigned ms){IOSleep(ms);}
 } reader{token,abort};
 const auto result=n48hdmimeasure::collect(reader,clock,ht,vt,deadline);
 if(result!=n48hdmimeasure::Result::Verified && reader.guard()) {
  // Failure-only diagnostic reads. Never acknowledge/clear sticky status.
  N48LOG("HDMI measure refused: result %u clock %u totals %u/%u main %u/%u secondary %u/%u",
   (unsigned)result,clock,ht,vt,dcn_rreg(&gDcn,0x4fea),dcn_rreg(&gDcn,0x4fef),dcn_rreg(&gDcn,0x50ea),dcn_rreg(&gDcn,0x50ef));
  N48LOG("HDMI measure health: ODM0 %#x ODM2 %#x HUBP0 %#x HUBP2 %#x VM %#x",
   dcn_rreg(&gDcn,0x4f8a),dcn_rreg(&gDcn,0x4faa),dcn_rreg(&gDcn,0x3ab4),dcn_rreg(&gDcn,0x3c6c),dcn_rreg(&gDcn,0x3a8c));
 }
 return static_cast<uint32_t>(result);
}

#include "navi48_hdmi_trial144.inc"
#include "navi48_dp_pair_rate.inc"   // A3
// Option 4, stage 2: the 4K engine's own view (navi48_engine_view_pure.h). OFF (the identity) until a later stage turns it on for a boot
// with the 4K as the second display; DpTransport::readAbs / writeAbs pass every engine access through it.
n48view::View gDpView{};
// Option 4, stage 4b: the engine serves the SECOND display (navi48_dp2_engine_rows_pure.h). Only with NVRAM / boot-arg navi48-4k2=1 AND the
// engine view on with the firmware's commands on the view's connector (a later stage sets both up). Then the want tick reads macOS's
// selection of the second display (recorded by the nub's set_mode, gDp2EngSel) instead of RDNA4FB's, and the "foreign main" gate of
// the engine does not apply (the main display is not the engine's).
static uint32_t gDp2EngRoute=0;   // stage 5: set once by the native boot (dp2EngineViewBoot) when its layout decision says On
static uint32_t gDp2EngMaxHz=0;   // the 4K's own top rate (n48e2r::max_hz of its EDID), set by the native boot before the view
void dp2EngineSetMaxHz(uint32_t hz){__atomic_store_n(&gDp2EngMaxHz,hz,__ATOMIC_RELEASE);}
static bool dp2EngineRoute(){return __atomic_load_n(&gDp2EngRoute,__ATOMIC_ACQUIRE)!=0u;}
bool dp2EngineTarget(){return dp2EngineRoute()&&gDpView.on&&!amdgpu::gPortSwap.on&&dcn41_dmub_port()==gDpView.port;}
static n48e2r::Selection gDp2EngSel;
static bool gDp2EngLock=false;   // a leaf spin lock over gDp2EngSel (held for a copy)
static n48e2r::Selection dp2EngSelGet(){
 while(__atomic_test_and_set(&gDp2EngLock,__ATOMIC_ACQUIRE)){}
 const n48e2r::Selection s=gDp2EngSel;__atomic_clear(&gDp2EngLock,__ATOMIC_RELEASE);return s;
}
static bool dp2EngSelect(uint32_t id,uint32_t base60Id){
 while(__atomic_test_and_set(&gDp2EngLock,__ATOMIC_ACQUIRE)){}
 const bool ok=n48e2r::select(gDp2EngSel,id,base60Id,::now_ns());__atomic_clear(&gDp2EngLock,__ATOMIC_RELEASE);return ok;
}
#include "navi48_dp_prod_shim.inc"   // option 4 (4c): the engine's producer / scan / owner boundaries (main = forwarded unchanged)
#include "navi48_dp_transport.inc"
#include "navi48_dp_fb_owner.inc"
#include "navi48_dp_cursor_runtime.inc"
#include "navi48_dp_commit.inc"
#include "navi48_dp_clock_connection.inc"
#include "navi48_dp_return_hardware.inc"
#include "navi48_dp_linktest.inc"
#include "navi48_dp_hdr.inc"   // HDR stage 2
#include "navi48_dp160_trial.inc"
#include "navi48_dp_want_runtime.inc"   // A1b
// Stage 5: the 4K engine owns the second link (n48e2r::link_owned): its own operations and its hot-plug watcher stand back.
static bool dp2EngineOwnsLink(){return n48e2r::link_owned(dp2EngineTarget(),dpWantLink());}
// (HDR stage 3) RDNA4FB's switch for the 10-bit desktop (Navi48DpHdr.h Flag10Bit). Asked when IOPresentment gathers the DP's
// pipeline capabilities (DisplayPipeGuard 0x711): with it ARGB2101010 is listed next to ARGB8888 and CoreDisplay may pick 'l10r'.
bool hdrDeepAdvertise() { n48dphdr::State s{}; return !__atomic_load_n(&gScanFmtDead, __ATOMIC_ACQUIRE) && dpHdrQuery(&s) && (s.flags & n48dphdr::Flag10Bit) != 0u; }   // Not after the latch-off

// (F4) the dispatcher asks this BEFORE bind(): with navi48-dmubcmd absent (the default) verb 95 must not even bind the display layer (bind() allocates a lock, reads registers and arms gDcn).
bool dmubCmdLatchedOn() { return dm_latched_on(); }

uint32_t dmubSend(uint64_t arg, uint64_t *out, unsigned outCount) {
	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	n48hdmilease::Admission hdmiAdmission(gHdmiLease);
	if (!hdmiAdmission) { for (unsigned i=0;i<13u;++i) out[i]=0; out[0]=N48DR_BUSY; return N48DR_BUSY; }

	const uint32_t early = dm_enter(out, outCount, true);
	if (early != 0u) return early;
	uint32_t h = 0, d1 = 0, d2 = 0, replaySrc = N48DM_NO_REPLAY;
	n48dm_send_out o;
	DmKextEnv env;
	pstateWatch("dmub-pre", arg);        // roadmap-4k160 E5 (read-only)
	if (n48dm_is_replay_arg(arg)) {       // (F8) `dmubsend replay <slot_off>`
		if (disp2Held() || disp2HeldInst(N48D2_INST_MONA)) {                // A HELD monitor B plane (0.0.655: or a HELD monitor A plane): a replay could resend a teardown slot sent earlier in the boot
			for (unsigned i = 0; i < sizeof(o); i++) ((uint8_t *)&o)[i] = 0;
			o.status = N48DR_HELD_REFUSED; o.base = ~0ull;
		} else if (n48dm_replay_unarg(arg, &replaySrc) != 0u) {
			for (unsigned i = 0; i < sizeof(o); i++) ((uint8_t *)&o)[i] = 0;
			o.status = N48DR_REPLAY_REFUSED; o.base = ~0ull;
		} else o = n48dm::send(env, 0u, 0u, 0u, replaySrc);
	} else if (n48dm_is_tpl_arg(arg)) {   // (M4c) `dmubsend pclk|phyc ...` - a mainline VBIOS template NAMED BY ID (never raw dwords from userland)
		uint32_t tplId = N48DM_TPL_NONE;
		if (n48dm_tpl_unarg(arg, &tplId) != 0u) {
			for (unsigned i = 0; i < sizeof(o); i++) ((uint8_t *)&o)[i] = 0;
			o.status = N48DR_PAYLOAD_REFUSED; o.base = ~0ull;
		} else if (n48dm_tpl_held_refuses(tplId) && disp2Held()) {      // EVERY monitor B template (ids 8..15) is REFUSED while the plane is HELD
			for (unsigned i = 0; i < sizeof(o); i++) ((uint8_t *)&o)[i] = 0;
			o.status = N48DR_HELD_REFUSED; o.base = ~0ull;
		} else if (n48dm_tpl_mona_held_refuses(tplId) && disp2HeldInst(N48D2_INST_MONA)) {      // EVERY monitor A template (ids 3..7: otg1 / phyc / digc - the teardowns pclk-otg1-off and phyc-disable above all) is REFUSED while the MONA's plane is HELD
			for (unsigned i = 0; i < sizeof(o); i++) ((uint8_t *)&o)[i] = 0;
			o.status = N48DR_HELD_REFUSED; o.base = ~0ull;
		} else o = n48dm::send(env, 0u, 0u, 0u, N48DM_NO_REPLAY, tplId);
		if (n48dm_tpl_get(tplId)) N48LOG("dmubsend template %s: slot %08x %08x %08x %08x %08x (11 zero dwords)", n48dm_tpl_get(tplId)->name, n48dm_tpl_get(tplId)->dw[0], n48dm_tpl_get(tplId)->dw[1], n48dm_tpl_get(tplId)->dw[2], n48dm_tpl_get(tplId)->dw[3], n48dm_tpl_get(tplId)->dw[4]);
	} else {
		n48dm_send_unarg(arg, &h, &d1, &d2);
		if (n48dm_slot_held_refuses(h, d1, d2) && disp2Held()) {        // A raw slot aimed at the monitor B's context 0x7800 (detect / setmode / enable / disable): REFUSED while the plane is HELD
			for (unsigned i = 0; i < sizeof(o); i++) ((uint8_t *)&o)[i] = 0;
			o.status = N48DR_HELD_REFUSED; o.base = ~0ull;
		} else if (n48dm_slot_mona_held_refuses(h, d1, d2) && disp2HeldInst(N48D2_INST_MONA)) {        // ... and one aimed at the monitor A's context 0x7000 (DFP3, HDMI SINK-B) while the MONA's plane is HELD
			for (unsigned i = 0; i < sizeof(o); i++) ((uint8_t *)&o)[i] = 0;
			o.status = N48DR_HELD_REFUSED; o.base = ~0ull;
		} else o = n48dm::send(env, h, d1, d2);
	}
	n48dm_send_pack(out, &o);
	pstateWatch("dmub-post", arg);       // roadmap-4k160 E5 (read-only)
	N48LOG("dmubsend%s: header %#010x d1 %#x d2 %#x -> status %u (%s); sent %u; WPTR %#x -> %#x, RPTR %#x -> %#x after %u polls (%u us); OTG0 frames %u -> %u; VBIOS vars %u; window base %#llx; replay source %#x",
	       replaySrc != N48DM_NO_REPLAY ? " replay" : "", o.hdr, o.d1, o.d2, o.status, n48dr_status_name(o.status), o.sent, o.old_wptr, o.new_wptr, o.rptr_start, o.rptr_end, o.polls, o.elapsed_us, o.frames0, o.frames1, o.vars, (unsigned long long)o.base, replaySrc);
	__atomic_store_n(&gDmBusy, 0u, __ATOMIC_RELEASE);
	return o.status;
}

uint32_t dmubMode(uint64_t arg, uint64_t *out, unsigned outCount) {
	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	n48hdmilease::Admission hdmiAdmission(gHdmiLease);
	if (!hdmiAdmission) { for (unsigned i=0;i<13u;++i) out[i]=0; out[0]=N48DR_BUSY; return N48DR_BUSY; }

	const uint32_t early = dm_enter(out, outCount, false);
	if (early != 0u) return early;
	DmKextEnv env;
	const n48dm::ModeResult r = n48dm::mode(env, arg, gDmMode);
	out[0] = (uint64_t)(r.status & 0xFFu) | ((arg & 0xFFFu) << 8) | ((uint64_t)(r.saved & 1u) << 24) | ((uint64_t)(r.dirty & 1u) << 25);
	out[1] = r.base;
	n48dm_dwords_pack(out, 2u, r.block, N48DM_MODE_DWORDS);
	n48dm_dwords_pack(out, 6u, r.before, N48DM_MODE_DWORDS);
	N48LOG("dmubmode: op %#llx -> status %u (%s); saved %u dirty %u; window base %#llx; block %08x %08x %08x %08x %08x %08x %08x %08x", (unsigned long long)arg, r.status, n48dr_status_name(r.status), r.saved, r.dirty,
	       (unsigned long long)r.base, r.block[0], r.block[1], r.block[2], r.block[3], r.block[4], r.block[5], r.block[6], r.block[7]);
	__atomic_store_n(&gDmBusy, 0u, __ATOMIC_RELEASE);
	return r.status;
}

uint32_t dmubCtx(uint64_t arg, uint64_t *out, unsigned outCount) {
	if (!out || outCount < 13u) return N48DR_BAD_ARG;
	n48hdmilease::Admission hdmiAdmission(gHdmiLease);
	if (!hdmiAdmission) { for (unsigned i=0;i<13u;++i) out[i]=0; out[0]=N48DR_BUSY; return N48DR_BUSY; }

	const uint32_t early = dm_enter(out, outCount, false);
	if (early != 0u) return early;
	DmKextEnv env;
	const n48dm::CtxResult r = n48dm::ctx(env, arg);
	out[0] = r.status & 0xFFu;
	out[1] = r.base;
	out[2] = (uint64_t)r.ctx | ((uint64_t)r.value << 32);
	out[3] = (uint64_t)r.before | ((uint64_t)r.after << 32);
	N48LOG("dmubctx: ctx %#x status dword (+0x1a0) <- %#010x -> status %u (%s); before %#010x, read back %#010x; window base %#llx", r.ctx, r.value, r.status, n48dr_status_name(r.status), r.before, r.after, (unsigned long long)r.base);
	__atomic_store_n(&gDmBusy, 0u, __ATOMIC_RELEASE);
	return r.status;
}

}  // namespace n48dcn

// =====================================================================================================================================================================================================
// (multi-monitor stage M4d) verb 98 `disp2 timing|connect|off|status` - OTG1 -> ODM1 -> OPP1 (DPG1 pattern) -> DIG2 -> the
// DMUB-enabled PHY C. Behind boot-arg navi48-disp2=1 (OFF: N48D2_OFF, nothing touched, not even a register read). Decisions, step lists and the instance guard: dcn/navi48_disp2.h; the sequence: dcn/navi48_disp2_flow.h
// (host test tests/native_disp2_test.cpp + native_disp2_plant.sh). Every write: the instance guard (n48d2_guard_write, address AND value) and then the DCN write allowlist, then ONE WREG32. One call at a time (gD2Busy).
// =====================================================================================================================================================================================================
namespace {
volatile uint32_t gD2Busy = 0;
uint32_t gD2Dpx[2][N48D2_DPX_BUF];          // The DP-plane reads before / after the op (single flight under gD2Busy); 0.0.635: 16 dwords (15 watch rows + the HUBP0 primary HIGH)
n48d2_plane gD2Pl[2];                       // (M4c) the plane's state across ops (single flight under gD2Busy, except the glue's stage resets after it released gD2Busy); 0.0.655: PER INSTANCE - [0] the monitor A's (instance 1), [1] the monitor B's (instance 2): d2i()
// roadmap-4k160 871 (S3c step 1): THE geometry of instance 1 (pipe 1: the second DisplayPort display, or the monitor A over HDMI) and the run-time copy of its scanout descriptor.
// Both are constant-initialised to the 1920x1080@60 values the tables carried; d1GeomSet is the ONE writer. Every list, guard verdict, buffer size and scanout check of instance 1 reads these.
n48d1_geom gD1Geom = N48D1_GEOM_1080P60_INIT;
n48scanx::XDesc gSXDescA = n48scanx::kDescMonA;
static inline const n48scanx::XDesc *sx_desc(uint32_t inst) { return inst == 1u ? &gSXDescA : n48scanx::desc_of(inst); }
n48scanx::ScanX gSX[3];                   // 0.0.661 (M6 Stage 1b) + 0.0.662 (Stage 2): the HDMI displays' scanout state, INDEXED BY INSTANCE NUMBER ([1] the monitor A's HUBP1 / OTG1, [2] the monitor B's HUBP2 / OTG2, [0] never used: the DP is instance-0 code); everything in it is inert unless the latches are ON and a native N48N client Acquires; the lock of [i] is gSXLock[i] (dcn/navi48_scanx_flow.h). Never hold two of them.
IOLock *volatile gSXLock[3] = { nullptr, nullptr, nullptr };
uint32_t gD2Gate[N48D2_GATES];              // The op's final gate reads
uint32_t gD2Rec[2][N48D2_REC_N];            // The record page (op 8's recorded reads, the timed-out WAITs' register + last value); single flight under gD2Busy; 0.0.655: one per instance
uint32_t gD2W2[2][N48D2_W2_BUF];            // The monitor B watch of an MONA op (before / after); single flight under gD2Busy
uint64_t gD2Off[2][2];                      // The VRAM (BAR0) byte offsets of A and B; 0.0.655: per instance
static inline uint32_t d2i(uint32_t inst) { return inst == N48D2_INST_MONA ? 0u : 1u; }      // The index of an instance's plane state / record page / offsets
n48d2_step gD2Steps[2][N48D2_MAX_STEPS];    // the op's list and the rollback's: file-scope, single flight under gD2Busy (never on the kernel stack)
const char *d2_note_name(uint32_t w) { return w == n48d2::N48D2_N_WRITE ? "wrote" : w == n48d2::N48D2_N_REFUSED ? "REFUSED" : w == n48d2::N48D2_N_WAIT_OK ? "wait ok" : w == n48d2::N48D2_N_WAIT_TIMEOUT ? "WAIT TIMED OUT" : w == n48d2::N48D2_N_REC ? "recorded (no gate)" : "delay (no symclk)"; }
struct D2KextEnv {
	uint32_t inst { N48D2_INST_MONA };       // Which instance this call is for (its OWN guard judges every write)
	bool dpLink { false };                   // The second DisplayPort link's ops: the 4K's own primary-address flips are not judged (the overlap rule stays)
	const n48d1_geom *geom1() { return &gD1Geom; }      // 871: instance 1's geometry, for the flow's lists and guards (n48d2::geom_of)
	uint32_t rd(uint32_t abs) { return (abs >= gDcn.d.mmio_dwords) ? 0xFFFFFFFFu : gDcn.d.rreg(gDcn.d.cookie, abs); }
	bool wr(uint32_t abs, uint32_t v) {      // THE register write of this verb: the instance guard again, then the DCN write allowlist
		const char *why = nullptr;
		const uint32_t g = n48d2_guard_write_g(geom1(), inst, abs, v, &why);
		if (g != N48D2_G_OK) {
			N48LOG("disp2 (instance %u): instance guard REFUSED write %#010x = %#010x (%s%s)", inst, abs, v, g == N48D2_G_FORBIDDEN ? "forbidden: " : g == N48D2_G_OTHER ? "the other instance: " : g == N48D2_G_VALUE ? "a value this verb never writes there" : "not one of the verb's registers", why ? why : "");
			return false;
		}
		if (!dcn41_allow_write(&gDcn.allow, abs, v, "disp2")) {
			N48LOG("disp2: the DCN allowlist REFUSED write %#010x = %#010x", abs, v);
			return false;
		}
		amdgpu::WREG32(*gDcn.dev, abs, v);
		return true;
	}
	void delay_us(uint32_t us) { dcn_udelay(nullptr, us); }
	void sleep_ms(uint32_t ms) { /*nolock*/ IOSleep(ms); }   // no lock is held anywhere in disp2 (single flight is the atomic gD2Busy)
	void note(uint32_t i, const n48d2_step &s, uint32_t old, uint32_t v, uint32_t what) {
		if (s.kind == N48D2_K_SET || s.kind == N48D2_K_UPD || s.kind == N48D2_K_COPY0)
			N48LOG("disp2 step %u: %s %s %#06x %#010x -> %#010x (mask %#010x) %s", i, d2_note_name(what), s.reg, s.abs, old, v, s.mask, s.fn);
		else
			N48LOG("disp2 step %u: %s %s %#06x (mask %#010x want %#010x) read %#010x after %u polls %s", i, d2_note_name(what), s.reg, s.abs, s.mask, s.val, old, v, s.fn);
	}
	n48d2_step *buf(unsigned k) { return gD2Steps[k & 1u]; }
	uint32_t *dpx_buf(unsigned k) { return gD2Dpx[k & 1u]; }
	// ---- 0.0.635 (M4c / M4d): the plane ops
	n48d2_plane *pl_of(uint32_t i) { return &gD2Pl[d2i(i)]; }      // The plane state of an INSTANCE
	uint32_t *w2_buf(unsigned k) { return gD2W2[k & 1u]; }      // The monitor B watch's two buffers
	bool pin() { return amdgpu::n1c_d2_pin(inst, gD2Pl[d2i(inst)].mc); }      // (M5, op 14) the allocator pins exactly the pair the plane reports (the helper takes the native client lock itself; no display lock is held here: gD2Busy is an atomic flag); 0.0.655: of THIS instance
	uint32_t *gate_buf() { return gD2Gate; }
	uint32_t *rec_buf() { return gD2Rec[d2i(inst)]; }
	// Both as before 856 (856 answered `no window` for the second DisplayPort link and so refused its own buffers in plane_admit);
	// the link's exemption from the 4K's primary-address rule is n48d2::dp_link() in dpx_diff.
	bool window(uint64_t *lo, uint64_t *hi) { *lo = gDcn.d.scanout_lo; *hi = gDcn.d.scanout_hi; return gDcn.d.scanout_hi != 0u; }
	bool desktop_acquired() { return __atomic_load_n(&gScan.active, __ATOMIC_ACQUIRE) != 0u; }
	bool vfill(unsigned k, uint32_t byteOff, uint32_t pattern, uint32_t bytes) {      // bounds-checked HERE (bar0_memset_vram silently returns on an out-of-range request)
		const uint64_t off = k > 1u ? 0u : gD2Off[d2i(inst)][k];
		if (k > 1u || off == 0u || !gDcn.dev || (uint64_t)byteOff + bytes > n48d2_surf_g(&gD1Geom, inst)->buf_bytes || off + byteOff + bytes > gDcn.dev->bar0Size) return false;
		amdgpu::bar0_memset_vram(*gDcn.dev, off + byteOff, pattern, bytes);
		return true;
	}
	void vflush() { amdgpu::amdgpu_hdp_flush(*gDcn.dev); }
	// Boot-arg navi48-d2bars=1 keeps the colour bars in the buffers (the picture that shows link, DSC and ODM are right while a plane is stuck on A).
	bool keep_bars() { static int k = -1; if (k < 0) { uint32_t v = 0; k = PE_parse_boot_argn("navi48-d2bars", &v, sizeof(v)) && v == 1u ? 1 : 0; } return k == 1; }
	bool vread(unsigned k, uint32_t byteOff, uint32_t *dw) { return k <= 1u && gD2Off[d2i(inst)][k] != 0u && navi48_vram_read_mm(gD2Off[d2i(inst)][k] + byteOff, dw, 1u); }
};
}  // namespace

namespace n48dcn {
void scanS3Hold(bool on) {
	if (on) {
		__atomic_store_n(&gScanS3Hold, 1u, __ATOMIC_RELEASE);
		if (IOLock *l = scan_lock()) { IOLockLock(l); IOLockUnlock(l); }      // a poll in flight has left
		for (unsigned i = 1; i <= 2u; i++) if (gSXLock[i]) { IOLockLock(gSXLock[i]); IOLockUnlock(gSXLock[i]); }
	} else {
		const uint64_t now = ::now_ns();
		if (IOLock *l = scan_lock()) { IOLockLock(l); gScan.lastActivityNs = now; IOLockUnlock(l); }
		for (unsigned i = 1; i <= 2u; i++) if (gSXLock[i]) { IOLockLock(gSXLock[i]); gSX[i].lastActivityNs = now; IOLockUnlock(gSXLock[i]); }
		__atomic_store_n(&gScanS3Hold, 0u, __ATOMIC_RELEASE);
	}
	N48LOG("s3resume: scan watchdogs %s", on ? "HELD" : "released (activity clocks stamped)");
}

// =====================================================================================================================================================================================================
// (multi-monitor stage M5; : Navi48Framebuffer for the monitor B") what `fbpublish 2` (Navi48DisplayNub.cpp) needs from the display layer.
// disp2Held: the HELD plane (stage HELD, or the pair pinned): ONE atomic load of each word; no lock, no register. fbView: the software facts (no register read). fbLive: the plane's live gates (READS ONLY), re-judged by
// n48d2_hold_verdict. fbEdid: the monitor B's EDID blocks 0 and 1 over DDC line 3 through the SAME engine sequence as `accel ddcread` (n48dr::ddc_read: arbitration verdict first, bounded poll, always released; its only register
// writes are the DC_I2C engine's, through the DCN allowlist, exactly as ddcread). None of them writes a plane or pipe register.
// =====================================================================================================================================================================================================
// (S3 resume) while the second display is lit again after a system sleep, the HELD monitor-A plane lets the boot's own ops
// through (timing, the link's firmware templates, plane on its SAME pinned pair, show); s3SecondRelight sets it around them only.
volatile uint32_t gD2S3Relight = 0;
bool disp2HeldInst(uint32_t inst) {      // HELD is per instance
	if (inst == N48D2_INST_MONA && __atomic_load_n(&gD2S3Relight, __ATOMIC_ACQUIRE)) return false;
	return __atomic_load_n(&gD2Pl[d2i(inst)].stage, __ATOMIC_ACQUIRE) == N48D2_PL_HELD || amdgpu::n1c_d2_pinned(inst);
}
bool disp2Held() {      // the MONB's (the M5 framebuffer and the monitor B's DMUB templates): unchanged
	return disp2HeldInst(N48D2_INST_MONB);
}
void fbView(n48dcn::FbView *v, uint32_t inst) {      // Of an INSTANCE (2 = the monitor B: exactly the 0.0.657 values; 1 = the monitor A)
	const uint32_t pi = d2i(inst);
	v->held = __atomic_load_n(&gD2Pl[pi].stage, __ATOMIC_ACQUIRE) == N48D2_PL_HELD;
	v->pinned = amdgpu::n1c_d2_pinned(inst);
	v->devOk = gDcn.dev != nullptr && __atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE) != 0u;
	v->mc[0] = gD2Pl[pi].mc[0]; v->mc[1] = gD2Pl[pi].mc[1]; v->offA = gD2Off[pi][0];
	v->bar0Phys = gDcn.dev ? gDcn.dev->bar0Phys : 0u; v->bar0Size = gDcn.dev ? gDcn.dev->bar0Size : 0u;
	v->cur = gD2Pl[pi].cur;
	v->bufBytes = n48d2_surf_g(&gD1Geom, inst)->buf_bytes;
}
uint32_t fbLive(uint32_t inst, uint32_t *holdBad, uint32_t *gates) {
	if (!holdBad || !gates) return N48D2_BAD_ARG;
	*holdBad = 0xFFFFFFFFu;
	for (unsigned i=0; i<N48D2_GATES; ++i) gates[i]=0;
	n48hdmilease::Admission hdmiAdmission(gHdmiLease);
	if (!hdmiAdmission) return N48D2_BUSY;

	*holdBad = 0xFFFFFFFFu;
	if (inst != N48D2_INST_MONB && inst != N48D2_INST_MONA) return N48D2_BAD_ARG;      // The two instances only (the caller maps the verb's argument through n48fb::inst_of_arg)
	if (!gDcn.dev || !__atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE)) return N48D2_NO_DEVICE;
	if (__atomic_exchange_n(&gD2Busy, 1u, __ATOMIC_ACQ_REL) != 0u) return N48D2_BUSY;
	D2KextEnv env;
	env.inst = inst;
	n48d2_out o;
	for (unsigned i = 0; i < sizeof(o); i++) ((uint8_t *)&o)[i] = 0;
	uint32_t *const g = gD2Gate;
	n48d2_plane *const pl = &gD2Pl[d2i(inst)];
	n48d2::plane_gates(env, inst, pl, g, o);                   // READS ONLY
	*holdBad = n48scanx::hold_verdict_gpu(n48d2_hold_verdict(g, pl->cur, pl->mc[0]), scanXGpuHeld(inst));      // (M6 Stage 1b) while instance 2 is acquired the plane is GPU-held: EARLIEST != A is not a latch failure; 0.0.662: the same for instance 1 (scanXGpuHeld answers 0 for any other instance and for a latch OFF)
	for (uint32_t i = 0; i < N48D2_GATES; i++) gates[i] = g[i];
	__atomic_store_n(&gD2Busy, 0u, __ATOMIC_RELEASE);
	return N48D2_OK;
}
uint32_t fbEdid(uint32_t ddcLine, uint8_t out[256]) {
// HDMI40-BEGIN
	if (hdmiEdidOn() && ddcLine == 3u) return hdmiEdidSnapshot(out);
// HDMI40-END
	n48hdmilease::Admission hdmiAdmission(gHdmiLease);
	if (!hdmiAdmission) { for(unsigned i=0;i<256u;++i) out[i]=0; return N48DR_BUSY; }

	for (unsigned i = 0; i < 256u; i++) out[i] = 0u;
	if (ddcLine != N48_DISP_DDC_LINE && ddcLine != N48_DISPA_DDC_LINE) return N48DR_NO_DEVICE;      // The monitor B's line 3 or the monitor A's line 2 (the table, Navi48DisplayOps.h)
	if (!__atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE) || !gDcn.dev) return N48DR_NO_DEVICE;
	if (__atomic_exchange_n(&gDdcBusy, 1u, __ATOMIC_ACQ_REL) != 0u) return N48DR_BUSY;
	uint32_t status = N48DR_OK;
	DdcKextEnv env;
	for (uint32_t block = 0; block < N48_DISP_EDID_BLOCKS && status == N48DR_OK; block++) {
		const n48dr::DdcResult r = n48dr::ddc_read(env, ddcLine, block);
		status = r.status;
		N48LOG("fbpublish: DDC line %u block %u -> status %u (%s); released %u", ddcLine, block, r.status, n48dr_status_name(r.status), r.released ? 1u : 0u);
		if (r.status == N48DR_OK) for (unsigned i = 0; i < N48DR_EDID_BLOCK; i++) out[block * N48DR_EDID_BLOCK + i] = r.data[i];
	}
	++gDdcSeq;
	__atomic_store_n(&gDdcBusy, 0u, __ATOMIC_RELEASE);
	return status;
}

// The dispatcher asks this BEFORE bind(): with navi48-disp2 absent (the default) verb 98 must not even bind the display layer.
bool disp2LatchedOn() { return d2_latched_on(); }

static uint32_t disp2Body(uint64_t arg, uint64_t *out, unsigned outCount, amdgpu::BringupContext *ctx, bool dpLink);
uint32_t disp2(uint64_t arg, uint64_t *out, unsigned outCount, amdgpu::BringupContext *ctx) {
	if (!out || outCount < 13u) return N48D2_BAD_ARG;
	n48hdmilease::Admission hdmiAdmission(gHdmiLease);
	if (!hdmiAdmission) { for(unsigned i=0;i<13u;++i) out[i]=0; out[0]=N48D2_BUSY; return N48D2_BUSY; }
	return disp2Body(arg, out, outCount, ctx, false);
}
// Verb 98's body. dpLink = called for the second DisplayPort link (navi48_dp2.inc) WITHOUT the HDMI lease admission (after the first high-rate
// transition the DisplayPort owner keeps that lease for the whole boot); that caller holds the transitions' single-flight flag instead.
static uint32_t disp2Body(uint64_t arg, uint64_t *out, unsigned outCount, amdgpu::BringupContext *ctx, bool dpLink) {

	if (!out || outCount < 13u) return N48D2_BAD_ARG;
	for (unsigned i = 0; i < 13u; i++) out[i] = 0u;
	if (!d2_latched_on()) { out[0] = N48D2_OFF; return N48D2_OFF; }                                 // OFF: nothing touched, not even a read
	if (!n48d2_arg_ok(arg)) { out[0] = N48D2_BAD_ARG; return N48D2_BAD_ARG; }
	if (!gDcn.dev || !__atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE)) { out[0] = N48D2_NO_DEVICE; return N48D2_NO_DEVICE; }
	if (gDcn.seg[1] != N48D2_SEG1 || gDcn.seg[2] != N48D2_SEG2 || gDcn.seg[3] != N48D2_SEG3) { out[0] = N48D2_BASES; return N48D2_BASES; }   // BASE_IDX 3 too (the DP-plane reads MPC_OUT0 / MPCC0 are absolute 0x9000 + offset)
	pstateWatch("disp2-pre", arg);                                       // roadmap-4k160 E5 (read-only)
	struct PswPost { uint64_t a; ~PswPost() { pstateWatch("disp2-post", a); } } pswPost{arg};
	const uint32_t op = n48d2_arg_op(arg), inst = n48d2_arg_inst(arg);   // Bits 8..15 name the instance (0 / 1 = the monitor A as before, 2 = the monitor B); n48d2_arg_ok already refused anything else (0.0.655: ops 8..13 for either instance, op 14 for the monitor B alone)
	const uint32_t pi = d2i(inst);       // The instance's plane state / record page / buffer offsets
	// (M4c) the plane's two buffers are ALLOCATED BEFORE gD2Busy (lock order: the native client lock, which the helper takes, then the display lock) and FREED only after gD2Busy is released again. Nothing is written yet.
	// A HELD plane (disp2 fbhold 2 ran: stage HELD, the pair pinned) refuses every op that could move, free or re-time it (n48d2_held_refuses; the monitor A's ops, the read-only status pages, crc and planerec are not affected) - BEFORE
	// anything is allocated, read or written: op 8 must not even reach the allocator.
	if (n48d2_held_refuses(op, inst) && disp2HeldInst(inst)) {      // Per instance - the monitor B's HELD plane never refuses the monitor A's ops and the reverse
		out[0] = N48D2_HELD;
		N48LOG("disp2 %s (instance %u): REFUSED, the plane is HELD for this boot (disp2 fbhold): %s", n48d2_op_name(op), inst, n48d2_status_name(N48D2_HELD));
		return N48D2_HELD;
	}
	uint64_t pmc[2] = { 0u, 0u }, poff[2] = { 0u, 0u };
	bool allocated = false, freeNow = false;
	// After a system sleep the monitor-A plane goes onto the pair it already holds (pinned for the boot): no allocation
	const uint32_t s3Stage = __atomic_load_n(&gD2Pl[pi].stage, __ATOMIC_ACQUIRE);
	const bool s3Reuse = op == N48D2_OP_PLANE && inst == N48D2_INST_MONA && __atomic_load_n(&gD2S3Relight, __ATOMIC_ACQUIRE) &&
	                     (s3Stage == N48D2_PL_HELD || s3Stage == N48D2_PL_NONE) && gD2Pl[pi].mc[0] != 0u && gD2Pl[pi].mc[1] != 0u;
	if (op == N48D2_OP_PLANE && !s3Reuse) {
		if (ctx == nullptr || amdgpu::n1c_d2_alloc(*ctx, inst, n48d2_surf_g(&gD1Geom, inst)->buf_bytes, pmc, poff) != kIOReturnSuccess) { out[0] = N48D2_NO_BUFFER; return N48D2_NO_BUFFER; }
		allocated = true;
	}
	if (__atomic_exchange_n(&gD2Busy, 1u, __ATOMIC_ACQ_REL) != 0u) { if (allocated) amdgpu::n1c_d2_free(inst); out[0] = N48D2_BUSY; return N48D2_BUSY; }
	if (s3Reuse) { gD2Pl[pi].stage = N48D2_PL_ALLOC; gD2Pl[pi].cur = 0u; gD2Pl[pi].odm_sticky = 0u; gD2Pl[pi].dp_bytes = 0u;
		N48LOG("disp2 plane (instance %u): S3 resume: the held pair A %#llx B %#llx is used again (no allocation)", inst, (unsigned long long)gD2Pl[pi].mc[0], (unsigned long long)gD2Pl[pi].mc[1]); }
	if (allocated) {
		if (gD2Pl[pi].stage != N48D2_PL_NONE) { __atomic_store_n(&gD2Busy, 0u, __ATOMIC_RELEASE); amdgpu::n1c_d2_free(inst); out[0] = N48D2_PLANE_STATE; return N48D2_PLANE_STATE; }
		gD2Pl[pi].stage = N48D2_PL_ALLOC; gD2Pl[pi].cur = 0u; gD2Pl[pi].odm_sticky = 0u; gD2Pl[pi].dp_bytes = 0u; gD2Pl[pi].mc[0] = pmc[0]; gD2Pl[pi].mc[1] = pmc[1]; gD2Off[pi][0] = poff[0]; gD2Off[pi][1] = poff[1];
	}
	D2KextEnv env;
	env.inst = inst;
	env.dpLink = dpLink;
	uint32_t st;
	if (op == N48D2_OP_STATUS3) {         // The third status page (reads only): the DIG's TMDS / FIFO / CRC registers, DIG1's two, SYMCLKB and the instance's SYMCLK
		st = n48d2::status3(env, out, inst);
		N48LOG("disp2 status3 (instance %u): CLOCK_PATTERN %#010x TEST_PATTERN %#010x FIFO_CTRL1 %#010x HDMI_STATUS %#010x TMDS_CNTL %#010x TMDS_CONTROL_CHAR %#010x TMDS_CTL_BITS %#010x DCBALANCER %#010x",
		       inst, (uint32_t)out[1], (uint32_t)(out[1] >> 32), (uint32_t)out[2], (uint32_t)(out[2] >> 32), (uint32_t)out[3], (uint32_t)(out[3] >> 32), (uint32_t)out[4], (uint32_t)(out[4] >> 32));
		N48LOG("disp2 status3 (instance %u): OUTPUT_CRC_CNTL %#010x OUTPUT_CRC_RESULT %#010x ; DIG1 FIFO_CTRL0 %#010x TMDS_CTL_BITS %#010x ; SYMCLKB %#010x SYMCLK<inst> %#010x",
		       inst, (uint32_t)out[5], (uint32_t)(out[5] >> 32), (uint32_t)out[6], (uint32_t)(out[6] >> 32), (uint32_t)out[7], (uint32_t)(out[7] >> 32));
	} else if (op == N48D2_OP_STATUS2) {         // The second status page (reads only)
		st = n48d2::status2(env, out, inst);
		N48LOG("disp2 status2 (instance %u): SYMCLK<inst>_CLOCK_ENABLE %#010x ; OTG<inst>_PIXEL_RATE_CNTL %#010x ; OTG<inst>_V_TOTAL_CONTROL %#010x ; FMT CONTROL %#010x BIT_DEPTH %#010x DYN_EXP %#010x CLAMP_CNTL %#010x CLAMP R/G/B %#010x %#010x %#010x ; HUBP DCHUBP_CNTL %#010x HUBP_CLK_CNTL %#010x",
		       inst, (uint32_t)out[1], (uint32_t)(out[1] >> 32), (uint32_t)out[2], (uint32_t)(out[2] >> 32), (uint32_t)out[3], (uint32_t)(out[3] >> 32), (uint32_t)out[4], (uint32_t)(out[4] >> 32),
		       (uint32_t)out[5], (uint32_t)(out[5] >> 32), (uint32_t)out[6], (uint32_t)(out[6] >> 32));
	} else if (op == N48D2_OP_STATUS) {
		st = n48d2::status(env, out, inst);
		if (st == N48D2_OK && (gD2Pl[pi].stage == N48D2_PL_HELD || amdgpu::n1c_d2_pinned(inst))) out[0] |= 1ull << N48D2_STAT_HELD_BIT;      // `disp2 status 2` reports the HELD plane (bit 52 of out[0]); 0.0.655: of either instance
		N48LOG("disp2 status (instance %u): OTG<inst>_CONTROL %#010x frames %u -> %u ; DPG_CONTROL %#010x ; DIG FE_CNTL %#010x FE_CLK %#010x FE_EN %#x FIFO %#010x ; BE_CNTL %#010x BE_CLK %#010x BE_EN %#x ; mapper %#x ; PHYPLL<inst> %#x ; OTG0 frames %u -> %u",
		       inst, (uint32_t)out[1], (uint32_t)out[2], (uint32_t)(out[2] >> 32), (uint32_t)(out[5] >> 32), (uint32_t)(out[6] >> 32), (uint32_t)out[7], (uint32_t)(out[7] >> 32), (uint32_t)out[8], (uint32_t)(out[8] >> 32),
		       (uint32_t)out[9], (uint32_t)(out[9] >> 32), (uint32_t)out[10], (uint32_t)out[11], (uint32_t)(out[11] >> 32), (uint32_t)out[12]);
	} else if (op == N48D2_OP_PLANEREC) {         // The record page of the last plane op (reads NO register); 0.0.655: of the instance
		st = n48d2::planerec(env, out);
		N48LOG("disp2 planerec (instance %u): valid %#x ; sample A (~1 ms after the HUBP clock enable) HUBP<inst>_HUBP_CLK_CNTL %#010x DCCG_GATE_DISABLE_CNTL6 %#010x DCCG_GATE_DISABLE_CNTL %#010x DOMAIN<inst>_PG_STATUS %#010x ; sample B (after the 2-frame wait) %#010x %#010x %#010x %#010x",
		       inst, gD2Rec[pi][N48D2_RC_VALID], gD2Rec[pi][0], gD2Rec[pi][1], gD2Rec[pi][2], gD2Rec[pi][3], gD2Rec[pi][4], gD2Rec[pi][5], gD2Rec[pi][6], gD2Rec[pi][7]);
	} else if ((op >= N48D2_OP_PLANE && op <= N48D2_OP_PLANEOFF) || op == N48D2_OP_FBHOLD) {         // 0.0.635 (M4c / M4d); 0.0.652: op 14 `fbhold` (the monitor B's alone, n48d2_arg_ok); 0.0.655: ops 8..12 for either instance
		const n48d2_out o = n48d2::run_plane(env, op, n48d2_arg_buf(arg), inst);
		n48d2_pack_plane(out, &o, gD2Gate);
		st = o.status;
		freeNow = o.free_bufs != 0u;
		N48LOG("disp2 %s (instance %u): status %u (%s); steps written %u, failing step %u, wait timeouts %u, rolled back %u, buffers %s; plane stage %u (cur %u); DP changed %#x, DP-plane mask %#x%s; precheck %#x = %#010x; OTG0 frames %u -> %u, OTG2 frames %u -> %u",
		       n48d2_op_name(op), inst, st, n48d2_status_name(st), o.done, o.fail, o.timeouts, o.auto_off, o.free_bufs ? "RELEASED to the allocator" : (gD2Pl[pi].stage == N48D2_PL_LEAKED ? "LEAKED (HUBP<inst> may still read them)" : "kept"),
		       gD2Pl[pi].stage, gD2Pl[pi].cur, o.dp_changed, o.dpx_changed, o.dpx_changed != 0u ? " *** DP DISTURBED ***" : "", o.pre_abs, o.pre_val, o.f0a, o.f0b, o.f1a, o.f1b);
		N48LOG("disp2 %s gates: HUBP<inst>_DCHUBP_CNTL %#010x (underflow %#x SEG_ALLOC_ERR %u TIMEOUT %#x) HUBP<inst>_HUBP_CLK_CNTL %#010x ODM<inst>_OPTC_INPUT_GLOBAL_CONTROL %#010x (bits 10/13 %#x, stale before %#x) DCN_VM_FAULT_STATUS %#010x DET<inst>_CTRL %#010x (current %u)",
		       n48d2_op_name(op), gD2Gate[N48D2_GT_HUBP_CNTL], (gD2Gate[N48D2_GT_HUBP_CNTL] & N48D2_HUBP_UNDERFLOW_MASK) >> 28, (gD2Gate[N48D2_GT_HUBP_CNTL] & N48D2_HUBP_SEG_ALLOC_ERR_MASK) ? 1u : 0u, (gD2Gate[N48D2_GT_HUBP_CNTL] & N48D2_HUBP_TIMEOUT_MASK) >> 20,
		       gD2Gate[N48D2_GT_HUBP_CLK], gD2Gate[N48D2_GT_ODM2], gD2Gate[N48D2_GT_ODM2] & N48D2_ODM_UNDERFLOW_MASK, gD2Pl[pi].odm_sticky, gD2Gate[N48D2_GT_VMFAULT], gD2Gate[N48D2_GT_DET2], (gD2Gate[N48D2_GT_DET2] & N48D2_DET_CUR_MASK) >> 8);
		N48LOG("disp2 %s gates: EARLIEST_INUSE %#x:%#010x (A %#llx, B %#llx) FLIP_CONTROL %#010x (pending %u) MPCC<inst>_STATUS %#x MPC_OUT<inst>_MUX %#010x DIG<inst+1>_FIFO_CTRL0 %#010x ; CRC RG %#010x B %#010x ; dp_surface_bytes %llu",
		       n48d2_op_name(op), gD2Gate[N48D2_GT_EARLY_HI] & 0xFFFFu, gD2Gate[N48D2_GT_EARLY_LO], (unsigned long long)gD2Pl[pi].mc[0], (unsigned long long)gD2Pl[pi].mc[1], gD2Gate[N48D2_GT_FLIP_CTL], (gD2Gate[N48D2_GT_FLIP_CTL] & N48D2_FLIP_PENDING_MASK) ? 1u : 0u,
		       gD2Gate[N48D2_GT_MPCC_STATUS], gD2Gate[N48D2_GT_MPC_MUX], gD2Gate[N48D2_GT_FIFO], gD2Gate[N48D2_GT_CRC_RG], gD2Gate[N48D2_GT_CRC_B], (unsigned long long)gD2Pl[pi].dp_bytes);
		N48LOG("disp2 %s recorded reads (no gate; valid %#x): after the HUBP clock enable HUBP<inst>_HUBP_CLK_CNTL %#010x DCCG_GATE_DISABLE_CNTL6 %#010x DCCG_GATE_DISABLE_CNTL %#010x DOMAIN<inst>_PG_STATUS %#010x ; after the 2-frame wait %#010x %#010x %#010x %#010x",
		       n48d2_op_name(op), gD2Rec[pi][N48D2_RC_VALID], gD2Rec[pi][0], gD2Rec[pi][1], gD2Rec[pi][2], gD2Rec[pi][3], gD2Rec[pi][4], gD2Rec[pi][5], gD2Rec[pi][6], gD2Rec[pi][7]);
		N48LOG("disp2 %s first timed-out WAIT %s %#06x last value %#010x ; rollback's first timed-out WAIT %s %#06x last value %#010x",
		       n48d2_op_name(op), n48d2_wait_reg_name(gD2Rec[pi][N48D2_RC_WAIT_ABS]), gD2Rec[pi][N48D2_RC_WAIT_ABS], gD2Rec[pi][N48D2_RC_WAIT_VAL], n48d2_wait_reg_name(gD2Rec[pi][N48D2_RC_RB_ABS]), gD2Rec[pi][N48D2_RC_RB_ABS], gD2Rec[pi][N48D2_RC_RB_VAL]);
		N48LOG("disp2 %s DP plane watch%s (mask %#x): MPC_OUT0_MUX %#010x -> %#010x ; HUBP0_DCHUBP_CNTL %#010x -> %#010x ; HUBP0 primary %#x:%#010x -> %#x:%#010x ; ODM0 %#x -> %#x ; DPP_TOP0 %#010x -> %#010x ; MPCC0_LOCK_SEL %#x -> %#x ; OTG2_GLOBAL_CONTROL2 %#010x -> %#010x",
		       n48d2_op_name(op), o.dpx_changed != 0u ? " *** DP DISTURBED ***" : "", o.dpx_changed, gD2Dpx[0][0], gD2Dpx[1][0], gD2Dpx[0][4], gD2Dpx[1][4], gD2Dpx[0][15], gD2Dpx[0][14], gD2Dpx[1][15], gD2Dpx[1][14],
		       gD2Dpx[0][10], gD2Dpx[1][10], gD2Dpx[0][11], gD2Dpx[1][11], gD2Dpx[0][12], gD2Dpx[1][12], gD2Dpx[0][13], gD2Dpx[1][13]);
		if (inst == N48D2_INST_MONA) N48LOG(N48D2_W2_LINE1_FMT, N48D2_W2_LINE1_ARGS(n48d2_op_name(op), o.w2_changed != 0u ? " *** MONB DISTURBED ***" : "", o.w2_changed, gD2W2[0], gD2W2[1]));
		if (inst == N48D2_INST_MONA) N48LOG(N48D2_W2_LINE2_FMT, N48D2_W2_LINE2_ARGS(n48d2_op_name(op), gD2W2[0], gD2W2[1]));
	} else {
		const n48d2_out o = n48d2::run(env, op, inst, dpLink);
		n48d2_pack(out, &o);
		st = o.status;
		N48LOG("disp2 %s (instance %u): status %u (%s); steps %u/%u, failing step %u, wait timeouts %u, auto-off %u, DP changed %#x; FIFO reset: %s; OTG0 frames %u -> %u, OTG<inst> frames %u -> %u",
		       n48d2_op_name(op), inst, o.status, n48d2_status_name(o.status), o.done, o.total, o.fail, o.timeouts, o.auto_off, o.dp_changed, n48d2_symclk_report(&o), o.f0a, o.f0b, o.f1a, o.f1b);
		N48LOG("disp2 %s (instance %u) after: SYMCLKB %#010x -> %#010x; precheck %#x = %#010x; OTG<inst>_CONTROL %#010x DIG FE_EN %#x BE_CNTL %#010x",
		       n48d2_op_name(op), inst, o.symclkb_a, o.symclkb_b, o.pre_abs, o.pre_val, o.otg1_ctl, o.fe_en, o.be_cntl);
		N48LOG("disp2 %s (instance %u) DP plane watch%s (changed mask %#x): MPC_OUT0_MUX %#010x -> %#010x ; MPCC0 TOP %#x -> %#x BOT %#x -> %#x OPP %#x -> %#x ; HUBP0_DCHUBP_CNTL %#010x -> %#010x (underflow %#x -> %#x)",
		       n48d2_op_name(op), inst, o.dpx_changed != 0u ? " *** DP DISTURBED ***" : "", o.dpx_changed, gD2Dpx[0][0], gD2Dpx[1][0], gD2Dpx[0][1], gD2Dpx[1][1], gD2Dpx[0][2], gD2Dpx[1][2],
		       gD2Dpx[0][3], gD2Dpx[1][3], gD2Dpx[0][4], gD2Dpx[1][4], (gD2Dpx[0][4] & N48D2_HUBP_UNDERFLOW_MASK) >> 28, (gD2Dpx[1][4] & N48D2_HUBP_UNDERFLOW_MASK) >> 28);
		N48LOG("disp2 %s (instance %u) DP plane watch: DPPCLK0_DTO_PARAM %#010x -> %#010x ; DPPCLK_CTRL bit0 %#x -> %#x ; DET0_CTRL %#010x -> %#010x ; COMPBUF_CTRL %#010x -> %#010x",
		       n48d2_op_name(op), inst, gD2Dpx[0][5], gD2Dpx[1][5], gD2Dpx[0][6], gD2Dpx[1][6], gD2Dpx[0][7], gD2Dpx[1][7], gD2Dpx[0][8], gD2Dpx[1][8]);
		N48LOG("disp2 %s (instance %u) DP plane watch (15 rows): HUBP0_DCHUBP_CNTL strict %#010x -> %#010x ; ODM0 underflow %#x -> %#x ; DPP_TOP0 %#010x -> %#010x ; MPCC0_LOCK_SEL %#x -> %#x ; OTG2_GLOBAL_CONTROL2 %#010x -> %#010x ; HUBP0 primary %#x:%#010x -> %#x:%#010x",
		       n48d2_op_name(op), inst, gD2Dpx[0][9], gD2Dpx[1][9], gD2Dpx[0][10], gD2Dpx[1][10], gD2Dpx[0][11], gD2Dpx[1][11], gD2Dpx[0][12], gD2Dpx[1][12], gD2Dpx[0][13], gD2Dpx[1][13], gD2Dpx[0][15], gD2Dpx[0][14], gD2Dpx[1][15], gD2Dpx[1][14]);
		if (inst == N48D2_INST_MONA) N48LOG(N48D2_W2_LINE1_FMT, N48D2_W2_LINE1_ARGS(n48d2_op_name(op), o.w2_changed != 0u ? " *** MONB DISTURBED ***" : "", o.w2_changed, gD2W2[0], gD2W2[1]));
		if (inst == N48D2_INST_MONA) N48LOG(N48D2_W2_LINE2_FMT, N48D2_W2_LINE2_ARGS(n48d2_op_name(op), gD2W2[0], gD2W2[1]));
	}
	if ((op == N48D2_OP_STATUS || op == N48D2_OP_CRC) && (inst == N48D2_INST_MONB || inst == N48D2_INST_MONA)) {      // 0.0.661 (M6 Stage 1b, contract item 11) + 0.0.662 (Stage 2, item 7): GPU-held is reported as such, never as a latch failure
		const uint32_t gh = scanXGpuHeld(inst);
		if (gh != 0u) N48LOG("disp2 %s (instance %u): GPU-HELD (this instance's scanout is acquired): %s - EARLIEST_INUSE differing from A is NOT a latch failure", n48d2_op_name(op), inst, gh <= 3u ? "the hardware fetches a client slot" : "EARLIEST_INUSE is not a registered slot (A, B or unknown)");
	}
	__atomic_store_n(&gD2Busy, 0u, __ATOMIC_RELEASE);
	if (freeNow && amdgpu::n1c_d2_pinned(inst)) {      // Defensive - a pinned pair is never freed and its stage never reset (no op that frees can run on a HELD plane: the refusal above)
		N48LOG("disp2: free requested while instance %u's pair is pinned: IGNORED (stage %u kept)", inst, gD2Pl[pi].stage);
	} else if (freeNow) {      // AFTER gD2Busy is released: the stage first (so no plane op can start on buffers about to be freed), then the allocator, under the native client lock
		gD2Pl[pi].stage = N48D2_PL_NONE; gD2Pl[pi].mc[0] = 0u; gD2Pl[pi].mc[1] = 0u; gD2Off[pi][0] = 0u; gD2Off[pi][1] = 0u;
		amdgpu::n1c_d2_free(inst);
	}
	return st;
}

// roadmap-4k160 853 (C3, M-A): `timing` / `off` of the monitor-A pipe (OTG1 / ODM1 / OPP1 / DPG1) for the SECOND DisplayPort link (navi48_dp2.inc).
// The same list, guard, allow-list and watches as verb 98's ops 1 / 3 for instance 1; two differences, both named in n48d2::run (dpLink):
// the pixel clock is a DisplayPort DTO the caller already started, and the 4K's own primary-address flips are not judged.
// No HDMI lease admission here: after the first high-rate transition the DisplayPort owner keeps that lease for the whole boot, which would refuse
// every call; the caller holds the transition single-flight flag (gDpLtBusy) instead, so no 4K transition or HDMI trial runs beside this.
// roadmap-4k160 871 (S3c step 1): THE writer of instance 1's geometry. Legal only while instance 1 has no plane (stage NONE / FREE), is not pinned by a framebuffer and no disp2 op
// runs (gD2Busy is taken for the two stores); a call that names the geometry already in force is always a success. The scanout descriptor follows in the same step.
static bool d1GeomSet(const n48d1_geom &g) {
	if (memcmp(&gD1Geom, &g, sizeof g) == 0) return true;
	if (__atomic_exchange_n(&gD2Busy, 1u, __ATOMIC_ACQ_REL) != 0u) return false;
	const uint32_t stg = __atomic_load_n(&gD2Pl[d2i(N48D2_INST_MONA)].stage, __ATOMIC_ACQUIRE);
	const bool ok = (stg == N48D2_PL_NONE || stg == N48D2_PL_FREE) && !amdgpu::n1c_d2_pinned(N48D2_INST_MONA);
	if (ok) { gD1Geom = g; n48scanx::desc_apply(gSXDescA, g); }
	__atomic_store_n(&gD2Busy, 0u, __ATOMIC_RELEASE);
	if (ok) n48disp_xgeom_publish();      // 872: the Metal bundle's copy follows (a registry write: no lock or flag of this file is held here)
	N48LOG("disp2 geometry (instance 1): %ux%u, pitch %u bytes, frame %u bytes in %u, totals %ux%u at %u0 kHz, %u model fields: %s", g.surf.w, g.surf.h, g.surf.pitch_bytes, g.frame_bytes, g.surf.buf_bytes,
	       g.t.h_total, g.t.v_total, g.t.pix_clk_10khz, g.n_ovr, ok ? "set" : "REFUSED (the plane exists)");
	return ok;
}
// roadmap-4k160 919 (resolution change): the geometry of instance 1 while its plane is HELD for macOS. The buffers stay (they were allocated for the boot
// geometry): the new frame must fit them, and the geometry keeps their size (surf.buf_bytes) so every check of the pair and the slots stays what it was.
// Called by the rate engine after the plane was reprogrammed and measured. The scanout descriptor and the Metal bundle's copy follow.
n48d1_geom gD1Resize = N48D1_GEOM_1080P60_INIT;      // the caller's work area (single flight under the second link's flags)
bool d1GeomResize(const n48d1_geom &g) {
	if (g.frame_bytes > gD1Geom.surf.buf_bytes || g.frame_bytes == 0u) { N48LOG("disp2 geometry (instance 1): %ux%u REFUSED: %u bytes do not fit the plane's buffers (%u)", g.surf.w, g.surf.h, g.frame_bytes, gD1Geom.surf.buf_bytes); return false; }
	if (__atomic_exchange_n(&gD2Busy, 1u, __ATOMIC_ACQ_REL) != 0u) return false;
	const uint32_t buf = gD1Geom.surf.buf_bytes;
	gD1Geom = g; gD1Geom.surf.buf_bytes = buf;
	n48scanx::desc_apply(gSXDescA, gD1Geom);
	__atomic_store_n(&gD2Busy, 0u, __ATOMIC_RELEASE);
	n48disp_xgeom_publish();
	N48LOG("disp2 geometry (instance 1) changed on the held plane: %ux%u, pitch %u bytes, frame %u bytes in %u, totals %ux%u at %u0 kHz", gD1Geom.surf.w, gD1Geom.surf.h, gD1Geom.surf.pitch_bytes,
	       gD1Geom.frame_bytes, gD1Geom.surf.buf_bytes, gD1Geom.t.h_total, gD1Geom.t.v_total, gD1Geom.t.pix_clk_10khz);
	return true;
}
// 0.1.123 (RX 9060 XT report of 5 Dec 2026 on rc7a-test: "a garbled picture right after switching to some resolutions"). A change of size takes
// the bundle's scan-out back, so the plane shows the console buffer (A) until WindowServer acquires again on the new geometry (25 .. 130 frames
// in that report). A still holds the picture of the moment of the first acquire, laid out for the size of THAT moment: read with another pitch
// it is sheared garbage. So A is cleared to black (the first `bytes` of it, through the write-combined BAR0 map) before the plane goes back
// to it: the display is black for that moment instead. Nothing reads A's content. false = not cleared (A is not inside the mapped BAR0).
uint32_t gD1Clears = 0, gD1ClearMiss = 0;
bool d1ClearConsole(uint32_t bytes) {
	const uint64_t off = gD2Off[0][0];
	const uint64_t lim = gDcn.dev ? (uint64_t)gDcn.dev->bar0Size : 0ull;
	if (bytes > gD1Geom.surf.buf_bytes) bytes = gD1Geom.surf.buf_bytes;
	bytes &= ~7u;
	if (!gDcn.dev || !gDcn.dev->bar0 || off == 0u || bytes == 0u || off > lim || lim - off < bytes ||
	    __atomic_load_n(&gD2Pl[0].stage, __ATOMIC_ACQUIRE) != N48D2_PL_HELD) {
		if (++gD1ClearMiss <= 4u) N48LOG("disp2 console clear (instance 1): NOT done (offset 0x%llx, %u bytes, BAR0 map %llu bytes): the plane shows what the buffer held", off, bytes, lim);
		return false;
	}
	volatile uint64_t *p = (volatile uint64_t *)(gDcn.dev->bar0 + off);
	for (uint32_t i = 0; i < bytes / 8u; ++i) p[i] = 0ull;
	if (++gD1Clears <= 4u || (gD1Clears & 63u) == 0u) N48LOG("disp2 console clear (instance 1): %u bytes at VRAM offset 0x%llx are black before the size change (#%u)", bytes, off, gD1Clears);
	return true;
}
// 873: the raster macOS is told for instance 1 (AGDC link configuration / pipeline capabilities) when it is NOT the table's 1920x1080@60: w, h, h blank, v blank, h front, h sync, v front, v sync, kHz.
bool dp2BaseRaster(uint32_t v[9]) {
	const n48d2_timing &t = gD1Geom.t;
	if (n48d1_timing_same(&t, &n48d1_geom_1080p60.t)) return false;
	v[0] = t.h_active; v[1] = t.v_active; v[2] = t.h_blank; v[3] = t.v_blank; v[4] = t.h_fp; v[5] = t.h_sync; v[6] = t.v_fp; v[7] = t.v_sync; v[8] = t.pix_clk_10khz * 10u;
	return true;
}
// what the display nub and the tools read (a copy is not needed: the geometry only changes while instance 1 has no plane)
const n48d1_geom *dp2Geom() { return &gD1Geom; }
// 872 (S3c step 2): the bytes of the Metal nub's "Navi48,XGeom" (instance 1 from the run-time descriptor, instance 2 from its constant one). Returns the length, 0 = the buffer is too small.
uint32_t xgeomBlob(uint8_t *out, uint32_t cap) { return n48scanx::geom_blob(gSXDescA, n48scanx::kDescMonB, out, cap); }
static uint32_t disp2Dp(uint32_t op, uint64_t *out, unsigned outCount) {
	if (!out || outCount < 13u || (op != N48D2_OP_TIMING && op != N48D2_OP_OFF)) return N48D2_BAD_ARG;
	for (unsigned i = 0; i < 13u; i++) out[i] = 0u;
	const uint32_t inst = N48D2_INST_MONA;
	if (!d2_latched_on()) { out[0] = N48D2_OFF; return N48D2_OFF; }
	if (!gDcn.dev || !__atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE)) { out[0] = N48D2_NO_DEVICE; return N48D2_NO_DEVICE; }
	if (gDcn.seg[1] != N48D2_SEG1 || gDcn.seg[2] != N48D2_SEG2 || gDcn.seg[3] != N48D2_SEG3) { out[0] = N48D2_BASES; return N48D2_BASES; }
	if (disp2HeldInst(inst)) { out[0] = N48D2_HELD; return N48D2_HELD; }
	if (__atomic_exchange_n(&gD2Busy, 1u, __ATOMIC_ACQ_REL) != 0u) { out[0] = N48D2_BUSY; return N48D2_BUSY; }
	D2KextEnv env;
	env.inst = inst;
	const n48d2_out o = n48d2::run(env, op, inst, true);
	n48d2_pack(out, &o);
	N48LOG("disp2 %s (instance %u, DisplayPort link): status %u (%s); steps %u/%u, failing step %u, wait timeouts %u, auto-off %u, DP changed %#x, DP-plane mask %#x, MONB watch %#x; precheck %#x = %#010x; OTG0 frames %u -> %u, OTG1 frames %u -> %u; OTG1_CONTROL %#010x",
	       n48d2_op_name(op), inst, o.status, n48d2_status_name(o.status), o.done, o.total, o.fail, o.timeouts, o.auto_off, o.dp_changed, o.dpx_changed, o.w2_changed, o.pre_abs, o.pre_val, o.f0a, o.f0b, o.f1a, o.f1b, o.otg1_ctl);
	__atomic_store_n(&gD2Busy, 0u, __ATOMIC_RELEASE);
	return o.status;
}

// (M-B1) the plane ops of instance 1 for the second DisplayPort link (plane 8, show 9, planeoff 12): verb 98's own flow, lease-free.
static uint32_t disp2DpPlane(uint32_t op, uint64_t *out, amdgpu::BringupContext *ctx) {
	if (op != N48D2_OP_PLANE && op != N48D2_OP_SHOW && op != N48D2_OP_PLANEOFF) return N48D2_BAD_ARG;
	return disp2Body(n48d2_arg_i(op, N48D2_INST_MONA), out, 13u, ctx, true);
}
bool dp2PlaneActive() { const uint32_t s = gD2Pl[d2i(N48D2_INST_MONA)].stage; return s != N48D2_PL_NONE && s != N48D2_PL_FREE; }
bool vcnHoldsDisplay(); void vcnDisplayYield(bool on);   // hp5: the VCN side (vcnyield: vcn50_dcn.inc / vcn_runtime.cpp)
bool vcnDisplayYieldWanted(); void hpYieldSet(bool on);   // hp5: navi48_vcn_yield.inc (the watcher's record)
#include "navi48_dp2.inc"   // C3, M-A
#include "navi48_dp2_rate.inc"   // C3 S2b
#include "navi48_dp2_engine_rows.inc"   // option 4 (4b): the 4K's high rates as rows of the second display
#include "navi48_dp2_hdmi.inc"   // hp2: the slot's HDMI row (hp3: after the rate engine, whose RateRun / rate_capture60 it uses)
#include "navi48_dp2_live.inc"   // live swap, stage L2
#include "navi48_dp2_hotplug.inc"
// The engine's own connector (the view's when the 4K is the second display, else the main display's) reads "no sink". Only a readable
// register answers yes: an unreadable one never holds a rate operation back. One read; a monitor's millisecond attention pulse delays one tick.
namespace {
bool dpEngineSinkAbsent(){
 if(!gDcn.dev||!__atomic_load_n(&gDcn.armed,__ATOMIC_ACQUIRE))return false;
 const uint32_t real=dp2EngineTarget()?gDpView.port:dp2e::main_real(amdgpu::gPortSwap.on!=0u,amdgpu::gPortSwap.port);
 if(real>=n48port::kDpConnectors)return false;
 const uint32_t v=dp2e::rd(dp2e::abs2(dp2e::regs(dp2e::conn_virt(real)).kHpdStatus));
 return v!=0xffffffffu&&(v&2u)==0u;
}
}
bool mainS3BootTiming(Edid::DetailedTiming &t, uint32_t &linkKhz, uint32_t &lanes);   // Navi48_main_rate.inc (the cold light of a foreign main display)
#include "navi48_coldlight.inc"   // (S3 step 2) pipe 0 + the main link lit from nothing, late start with the cold light only
#include "navi48_mainmove.inc"   // (H-B) the main display's move to another connector
#include "navi48_aux_owner.inc"
#include "navi48_dp2_model.inc"   // S3a
#include "navi48_main_rate.inc"   // The main display's rates beside a foreign monitor (behind navi48-mainrates=1)
#include "navi48_dp4k_init.inc"
#include "navi48_dp2_hdmic.inc"   // The HdmiC display (RX 9060 XT) adopted by the HDMI row (NVRAM navi48-n44hdmirates=1)
#include "navi48_dp2_cursor.inc"   // The second display's hardware cursor (the nub's cursor hook)
#include "navi48_dp2_hdr.inc"   // HDR on the second DisplayPort display (looked at by the VRR tick)
#include "navi48_vrr_tick.inc"   // The VRR decision for every DisplayPort monitor (own tick)

// (S3 resume) the second DisplayPort display lit again after the wake, by the boot's own steps: `up` (pipe 1's timing, the link
// on its connector, training, stream) and then the plane on buffer A (`plane`, `show`). The plane record stays HELD for the boot and
// its two buffers stay pinned (n1c_d2_pin); the held state refuses exactly these ops, so it is lifted to ALLOC for them and set back to
// HELD afterwards whatever they answered (the scan owner of instance 1 then flips WindowServer's slots on HUBP1 again).
// Runs inside the resume, while the scan watchdogs are held and before the session door opens.
void s3RoundCapture() { s3RoundCaptureImpl(); }      // Public names of the trial file's (anonymous namespace) helpers
uint32_t s3RoundPrep(char *note, size_t cap) { return s3RoundPrepImpl(note, cap); }
uint32_t s3PolicyReacquire(char *note, size_t cap, bool restFloorsDone) { return s3PolicyReacquireImpl(note, cap, restFloorsDone); }
uint32_t s3SecondRelight(amdgpu::BringupContext *ctx, char *note, size_t cap) {
	using namespace dp2e;
	if (note && cap) note[0] = 0;
	if (!gUp) { if (note) snprintf(note, cap, "no second display at boot"); return 1u; }
	if (!gLinkLive) { if (note) snprintf(note, cap, "the second display had no DisplayPort link before the sleep"); return 2u; }
	n48d2_plane &pl = gD2Pl[d2i(N48D2_INST_MONA)];
	const uint32_t stage0 = __atomic_load_n(&pl.stage, __ATOMIC_ACQUIRE);
	if (stage0 != N48D2_PL_HELD) { if (note) snprintf(note, cap, "the plane is not held (stage %u)", stage0); return 3u; }
	const uint64_t a0 = pl.mc[0], b0 = pl.mc[1];
	const uint32_t modeBefore = gRateMode;
	Navi48Dp2Report *r = IONew(Navi48Dp2Report, 1);
	if (!r) { if (note) snprintf(note, cap, "no memory"); return 4u; }
	const uint64_t t0 = ::now_ns();
	__atomic_store_n(&gD2S3Relight, 1u, __ATOMIC_RELEASE);
	// The disp2 flow itself refuses timing on a HELD record (0.1.49: status 21 again): the record goes to the boot's state
	// (stage NONE, the pinned pair kept in mc[]) for `up`; the plane op then takes that same pair again (s3Reuse).
	__atomic_store_n(&pl.stage, (uint32_t)N48D2_PL_NONE, __ATOMIC_RELEASE);
	uint32_t upBad = 0, upRc = 99, upStage = 0, upReason = 0, plSt = 99, shSt = 99, rateRc = 99;
	for (unsigned t = 0; t < 10u; t++) {      // "busy" (an op or the display lock) is asked again for a second
		upBad = dp2(N48DP2_OP_UP, N48DP2_MAGIC, r, ctx);
		upRc = upBad ? 99u : r->rc; upStage = r->stage; upReason = r->reason;
		if (upBad || upRc != N48DP2_BUSY) break;
		IOSleep(100);
	}
	if (!upBad && upRc == N48DP2_OK) {
		uint64_t d2[13] = {};
		plSt = disp2DpPlane(N48D2_OP_PLANE, d2, ctx);
		if (plSt == N48D2_OK) { IOSleep(50); shSt = disp2DpPlane(N48D2_OP_SHOW, d2, ctx); }
	}
	const bool same = pl.mc[0] == a0 && pl.mc[1] == b0;
	pl.mc[0] = a0; pl.mc[1] = b0; pl.cur = 0u;
	__atomic_store_n(&pl.stage, (uint32_t)N48D2_PL_HELD, __ATOMIC_RELEASE);
	__atomic_store_n(&gD2S3Relight, 0u, __ATOMIC_RELEASE);
	if (plSt == N48D2_OK && shSt == N48D2_OK && modeBefore > 1u) {      // the rate the display had before the sleep (the boot's own rate step)
		memset(r, 0, sizeof(*r)); r->version = 1; r->connector = gConnReal;
		dp2RateSet(modeBefore, 3000u, r);
		rateRc = r->rc;
	}
	IODelete(r, Navi48Dp2Report, 1);
	const bool ok = !upBad && upRc == N48DP2_OK && plSt == N48D2_OK && shSt == N48D2_OK;
	if (note) snprintf(note, cap, "%s: up rc %u stage %u reason %u, plane %u (%s), show %u (%s), rate mode %u rc %u, buffers %s, %llu ms", ok ? "LIT" : "NOT lit",
	                   upRc, upStage, upReason, plSt, n48d2_status_name(plSt), shSt, n48d2_status_name(shSt), modeBefore, rateRc, same ? "kept" : "CHANGED (put back)",
	                   (unsigned long long)((::now_ns() - t0) / 1000000ull));
	N48LOG("s3resume: second display: %s", note ? note : "");
	return ok ? 0u : 5u;
}

}  // namespace n48dcn

// =====================================================================================================================================================================================================
// build 0.0.661 (M6 Stage 1b, ABI 1.11) + 0.0.662 (M6 Stage 2, ABI 1.12; "Stage 2 build contract (monitor A, instance 1)"): the HDMI displays' scanout - INSTANCE 2 = the
// monitor B (HUBP2 / OTG2) and INSTANCE 1 = the monitor A (HUBP1 / OTG1), poll-only. THE SEQUENCES ARE dcn/navi48_scanx_flow.h (one XDesc per instance); this block is the environment (register read / write, clock, lock, thread) and the entry points.
// Each instance writes exactly two registers, ITS OWN HUBPREQn_DCSURF_PRIMARY_SURFACE_ADDRESS_HIGH then ..._ADDRESS (instance 2: 0x3c83 / 0x3c82; instance 1: 0x3ba7 / 0x3ba6), and only through n48scanx::write_addr (which judges the whole
// 64-bit address); the DCN write allowlist is asked again here. Behind navi48-m6=1 AND navi48-m6flip=1 (instance 2) and additionally navi48-m6flip1=1 (instance 1), all read ONCE: with a latch OFF nothing here touches a register,
// a lock or memory for that instance (the wrappers return before the environment is built).
// LOCK ORDER: the native client lock -> gScan.lock -> gSXLock[i]; each gSXLock[i] is a LEAF (nothing else is locked under it; no sleep under it) and NO CODE EVER HOLDS TWO OF THEM: the other display's ranges are snapshotted before this one's lock
// is taken (sx_excl_snapshot). Instance 0's Register may ask scanXClash under gScan.lock; no flow of an HDMI instance ever takes gScan.lock.
// =====================================================================================================================================================================================================
namespace n48dcn {

#include "navi48_dcn_scanx.inc"

// VCN43-BEGIN
#include "../amd/vcn_runtime_dcn.inc"
// VCN50-BEGIN
#include "../amd/vcn50_dcn.inc"
#include "navi48_vcn_yield.inc"   // hp5: the hot-plug watcher asks a VCN bracket for the display lock
// VCN50-END
// VCN43-END
// HDMI47-BEGIN
#include "navi48_hdmiretime.inc"
// HDMI47-END
}  // namespace n48dcn

#include "navi48_display_ownership.inc"

#include "navi48_ownership_diag.inc"

#include "navi48_owned_clock_diag.inc"
extern "C" { uint32_t n48d2_monb_on_c = 0; }      // local 3display: see navi48_disp2.h (instance 2 on PHY C)
