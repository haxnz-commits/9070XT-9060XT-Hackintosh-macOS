//
//  navi48_dcn.hpp — the kext's seam onto the DCN 4.1 display layer (src/dcn41).
//
//  Everything here is display-only and read-mostly. The ONE thing that can write a
//  register is dcn41's own wreg callback, which this file implements, and that callback
//  refuses anything the write allowlist (src/dcn41/dcn41_allow.h) does not permit.
//
#ifndef Navi48Dcn_hpp
#define Navi48Dcn_hpp

#include <stdint.h>
class IOService;
struct Navi48Dp160TrialReport;
struct Navi48DpReadinessReport;
struct Navi48ThermalReading;   // roadmap-4k160 885 (Navi48ThermalABI.h)
struct Navi48DpTimingKeysReport;   // roadmap-4k160 795
struct Navi48Dp2Report;   // roadmap-4k160 853 (Navi48Dp2ABI.h)
struct N48DispSnap; struct N48DispMode4; struct N48DispCursor;   // Navi48DisplayOps.h (869; 0.1.133 the cursor request)
struct Navi48Dp120Report;   // Navi48UserClientABI.h

class Navi48Bringup;
namespace amdgpu { struct BringupContext; }   // Disp2's plane op
struct n48_sf_dcn;   // Apple/scanout_full.h
struct n48n_scan_query;    // Navi48NativeABI.h
struct n48n_scan_status;
struct n48n_mode_result;   // Navi48NativeABI.h

namespace n48hdmiregs { struct Image; }

struct n48d1_geom;   // 871: dcn/navi48_disp2.h
namespace n48dcn {
// Raw DMU debug writes share the topology barrier; no SMU or engine lock.
bool displayTopologyWriterEnter();
void displayTopologyWriterLeave();

// Bind to the bring-up service and arm the display layer: reads the DMU segment bases
// out of the card's own IP discovery table, arms the write allowlist against them, and
// initialises the dcn41 device. Idempotent; returns 0 on success, non-zero status
// otherwise. No register is written.
uint32_t bind(Navi48Bringup *owner);

// `accel dcnstate` — read-only. Reports the allowlist counters, the allowlist's own
// on-hardware self-test, which OTG is lit, and the DCN interrupt counters.
uint32_t state(uint64_t arg, uint64_t *out, unsigned outCount);

// `accel dcnvbl <n>` — T2-VBL. 0 disable everything we enabled, 1 enable
// VUPDATE_NO_LOCK on the lit OTG, 2 enable VSTARTUP on the lit OTG. The only writes are
// the source's own enable/ack bits, and both are inside the allowlist.
uint32_t vbl(uint64_t arg, uint64_t *out, unsigned outCount);

// `accel dcnflip <n>` — T3-FLIP. 0 restore the console plane unconditionally (the escape hatch,
// idempotent, safe at any time), 1 the minimal machine-verified flip (one frame, CRC witness,
// immediate flip back), 2 the same but holding the test pattern ~5 s for the user to see. The
// geometry comes from the HUBP's own viewport/pitch/format registers, never from a constant; the
// buffer is inside the frame-buffer window the hardware reports; and the restore runs on EVERY
// path, including the interrupt watchdog described in the .cpp.
uint32_t flip(uint64_t arg, uint64_t *out, unsigned outCount);

// `accel dcnmode <n>` — the first mode-set: a SAME-MODE RE-TIMING of the lit output.
//   0        read-only: capture and decode the OTG timing set, and restore the boot-time capture if
//            the live registers have drifted from it. THE EMERGENCY COMMAND.
//   1        capture, write the identical values back, re-capture, require every dword to match.
//   2..30    the same with that many seconds of dwell, with a frame-counter stall watchdog.
// Nothing is computed, so nothing can be computed wrongly: the values written are the values read.
uint32_t mode(uint64_t arg, uint64_t *out, unsigned outCount);

// Called from Navi48Bringup::handleInterrupt for EVERY drained IH entry. Returns true if
// the entry was a DCE (display) one and has been classified, acknowledged and counted, in
// which case the caller must not also count it as irqOther.
bool ihEntry(uint32_t clientId, uint32_t srcId, uint32_t srcData0);

// build 0.0.514 B2: the LIT OTG's raster, READ-ONLY (0.0.515: through attach()'s read-only device, never bind's) (OTG_CONTROL master enable, OTG_H/V_BLANK_START_END,
// OTG_H/V_TOTAL - no register written), with its pixel clock and porches taken from the sink's EDID row that has the SAME active
// size and totals (src/dcn41/dcn41_modes.h). 1 = a lit OTG was read AND an EDID row matched; 0 = unknown (the caller falls back).
uint32_t liveRaster(uint32_t *hAct, uint32_t *vAct, uint32_t *hTot, uint32_t *vTot, uint32_t *hFront, uint32_t *hSync,
                    uint32_t *vFront, uint32_t *vSync, uint64_t *pixelClockHz);

// Build the READ-ONLY raster device liveRaster reads through (navi48_liveraster.h),
// once, from the device context and the IP-discovery DMU bases. No register is read or written here, and nothing is armed:
// liveRaster no longer depends on bind() (DCN verbs 74-77). Called from Navi48Bringup::start, before any hook can call
// liveRaster. Idempotent.
void attach(Navi48Bringup *owner);

// Flip mode's HUBP0 access, all through the BOUND device (bind() must have
// succeeded; every function answers DCN41_E_UNINIT otherwise). fmHubpGeom reads HUBP0's viewport, pitch, format and SW_MODE
// (refuses unless OTG0 is the lit OTG); fmReadFront = dcn41_hubp_is_flip_pending(0); fmReadPrimary = the programmed address;
// fmFlip = dcn41_hubp_program_flip(0, mc, vmid 0, tmz 0, immediate false) under `tag`; fmSetExact restricts flips to {a, b}
// (n 2) or lifts the restriction (n 0); fmFrameCount = OTG0's frame counter; fmTestFlipHeld = dcnflip's pattern is on screen.
uint32_t fmArmed();
uint32_t fmTestFlipHeld();
// Entire legacy flip-mode operations retain this shared admission, including
// their SDMA copies and sleeps. Mutating leaf APIs require the same proof;
// nested admission would incorrectly fail a draining operation mid-sequence.
class FmAdmission {
    bool admitted_;
public:
    FmAdmission();
    ~FmAdmission();
    explicit operator bool() const { return admitted_; }
    FmAdmission(const FmAdmission &) = delete;
    FmAdmission &operator=(const FmAdmission &) = delete;
};
int fmHubpGeom(uint32_t *vpW, uint32_t *vpH, uint32_t *pitchPx, uint32_t *fmt, uint32_t *swMode);
int fmReadFront(uint32_t *pending, uint64_t *earliest);
int fmReadPrimary(uint64_t *mc);
int fmFlip(const FmAdmission &, uint64_t mc, const char *tag);
int fmSetExact(const FmAdmission &, uint64_t a, uint64_t b, uint32_t n);
int fmFrameCount(uint32_t *fc);
uint64_t fmAllowCounts(uint64_t *refused);
// The A/B test's witness, dcnflip's own OTG CRC on OTG0 (refused unless
// OTG0 is the lit OTG): fmCrcBegin enables it over the active raster (crc_enable, the same writes dcnflip makes) and waits 3
// frames; fmCrcRead waits `frames` frames (bounded, wait_frames) then reads CRC0 R/G and B; fmCrcEnd disables it (crc_disable).
int fmCrcBegin(const FmAdmission &);
int fmCrcRead(uint32_t frames, uint32_t *rg, uint32_t *b);
void fmCrcEnd(const FmAdmission &);

// (apple/scanout_full.h, `accel scanout full`) what HUBP0 is scanning out, through the READ-ONLY device attach()
// built at start() (navi48_liveraster.h n48lr_scan_surface; no register is written, no bind() needed). 1 = every read made.
uint32_t roScanSurface(n48_sf_dcn *s);

// build 0.0.603 (native S2a; contract: the "ABI 1.1 addendum" of an internal design note, design an internal design note + Review).
// The native scanout path behind the N48N selectors 9..14. All of it needs bind() to have succeeded and a NATIVE boot (Acquire checks the
// S1b gate), and none of it runs unless a native client calls it. Return values are IOReturn codes (n48scan::k*); 0 = success.
//   LOCK ORDER: the native client's lock (gCliLock) is taken BEFORE the scanout lock, never after; the interrupt handler takes only the
//   scanout lock; nothing sleeps under it.
uint32_t scanQuery(struct n48n_scan_query *o);                       // read-only, valid before Acquire
uint32_t scanAcquire(uint64_t out[2], uint32_t sess);                // out: [0] console MC, [1] extended OTG frame count. sess = the native session (n1c_session_seq; 0 = none): only a row-120 HOLD (ABI 1.7) lets a session Acquire while the mode trial is busy
uint32_t scanRegister(bool boVis, uint64_t boMc, uint64_t boSize, uint64_t offset, uint32_t pitchBytes, uint32_t width, uint32_t height,
                      uint32_t format, uint64_t out[2]);            // out: [0] slot id, [1] slot MC; every bound is checked before any state changes
uint32_t scanPresent(uint64_t slot, uint64_t flags, uint64_t out[3]); // out: [0] present id, [1] target frame, [2] VUPDATE count at program
uint32_t scanStatus(struct n48n_scan_status *o);
// Private main-DP transaction barrier. No user-client selector. These reserve
// existing scanout allocations; they DO NOT enable paired presentation. Must be
// claimed before any DP mutation; touched/faulted reservations persist for boot.
// Caller first closes/drains hdmiLeaseBegin/Ready. Token is retained on fault;
// mark_mutation also marks that shared gate, preventing cancellation afterward.
// Reserve teardown before requesting the producer pause, while its existing
// single-pipe completions/Status may still drain. No automatic cancellation.
bool scanDpPauseReserve(uint32_t generation, uint32_t leaseToken);
// pendingOnly permits the caller's bounded wait after ACK, never a hard-refusal retry.
bool scanDpHoldBegin(uint32_t generation, uint32_t leaseToken, bool *pendingOnly = nullptr, bool round = false);   // 827: round = take the hold again after a completed return
bool scanDpHoldMarkMutation(uint32_t generation);
bool scanDpHoldHealthy(uint32_t generation);
uint32_t coldLightRun(uint32_t level, char *note, size_t cap);   // Navi48_coldlight.inc (levels 3..5 of the cold light)
uint32_t roleSwapClocks(char *note, size_t cap);
void roleSwapRoundPrep();
uint32_t roleSwapLight(uint32_t from, uint32_t to, char *note, size_t cap);   // navi48_coldlight.inc: role swap stage 1 (NVRAM navi48-roleswap=1)
uint32_t coldLightGoldenRetake();   // Golden copies again after the cold light (navi48_dcn.cpp); bit 0 timing, bit 1 mode trial
// Kernel-only proof that both frozen ODM halves fetch the private snapshot.
// pitch is bytes; this does not resume the main producer or perform a flip.
bool scanDpSnapshotCurrent(uint32_t generation,uint64_t leaseToken,uint64_t mc,
                           uint32_t pitch,uint32_t width,uint32_t height);
// Source-only qualified LIVE handoff: no public caller. Prepare checks both full
// allocation views; Activate needs a later frame with both current/EARLIEST
// matching, then opens presentation-only admission while retaining DAL/BOs.
// groupQualified must come from actual route/group-latch verification, not UI.
// Private kernel-only scanout table. Source BO slots stay pinned in native_s1c.
bool scanDpPrivatePrepare(uint32_t generation,uint32_t lease,const uint64_t mc[3],uint32_t initialSlot);
bool scanDpPrivateActivate(uint32_t generation,uint32_t lease);
bool scanDpPrivateHealthy(uint32_t generation,uint32_t lease);
uint32_t scanDpPrivateHealthMask(uint32_t generation,uint32_t lease);   // 804 (A1/K1): read-only reason bits after a failure
uint32_t scanDpPrivatePresent(uint32_t generation,uint32_t lease,uint32_t slot,uint64_t out[3],uint32_t fmt=0u);   // Fmt 10; 0.0.997: 0 / 8 = the slot's noted format
uint32_t scanSlotFormat(uint64_t slot, uint64_t word, uint64_t out[3]);   // The bundle's note of a DP slot's format (word 0x100 | 1 = ARGB2101010)
void scanFmtHoldBegin(const char *why);   // The rate-engine format hold (counted)
void scanFmtHoldEnd(const char *why);
void scanFmtPreHold(const char *why);   // Ask the bundle for an 8-bit frame before the hold (waits up to 300 ms)
void scanFmtBootHold(bool on, const char *why);
bool hdrDeepAdvertise();               // Advertise ARGB2101010 to IOPresentment (RDNA4FB switch)
uint32_t scanDpPrivateStatus(uint32_t generation,uint32_t lease,struct n48n_scan_status *out);
// Internal manual-return adapters; native copy admission must be closed first.
bool scanDpPrivateReturnEnd(uint32_t generation,uint32_t lease,bool *pending);
bool scanDpPrivateReturnOwned(uint32_t generation,uint32_t lease);
bool scanDpPrivateResumeSingle(uint32_t generation,uint32_t lease,uint64_t mc,uint32_t pitchBytes);
bool scanDpReturnAdmission(uint32_t generation,uint32_t lease);
bool scanDpReturnedHealthy(uint32_t generation,uint32_t lease);
bool scanDpPairPrepare(uint32_t generation,uint32_t leaseToken,uint64_t mc,bool groupQualified);
bool scanDpPairActivate(uint32_t generation,uint32_t leaseToken);
bool scanDpPairHealthy(uint32_t generation,uint32_t leaseToken);
// No IO: 0 unavailable/stale,1 held,2 prepared,3 LIVE,4 retained fault.
uint32_t scanDpPairState(uint32_t generation,uint32_t leaseToken);
void scanDpPairDiag(uint32_t generation,uint32_t lease,uint32_t out[5]); // 787, read-only
bool scanDpHoldCancelUnwritten(uint32_t generation);
bool scanDpAbortObserve(uint32_t generation,uint32_t lease,uint64_t sourceMC);
bool scanDpAbortAdmission(uint32_t generation,uint32_t lease,uint64_t sourceMC);
bool scanDpAbortedHealthy(uint32_t generation,uint32_t lease);
void scanDpHoldFault(uint32_t generation);
// Stop closes new claims before testing whether retained DP state prevents
// teardown. Close is sticky for the service lifetime; the query does no IO.
void scanDpHoldClose();
bool scanDpHoldBlocksStop();
bool scanDpHoldReturnedOnly();   // 0.1.129

// THE console restore (one function): programs the console, waits for the latch by polling, verifies, tears the state down. Idempotent.
// out (may be null): [0] verified 1/0, [1] HUBP0's programmed address after.
uint32_t scanRelease(const char *why, uint64_t out[2]);
// A BO hosting scanout slots is going away (BoFree, the HUNG leak, the close of the session): n48scan::unpin_plan decides; alwaysFull (leak /
// close) or any slot that is shown or pending restores the console FIRST. Returns 0 = nothing to do or slots just dropped; 1 = the console was
// restored and VERIFIED; 2 = the restore did NOT verify (now or earlier this acquisition): the caller must LEAK the BO, never free it.
// pinGen: the scanGeneration() the pins were recorded under; a stale pin is a no-op. out (may be null) receives [verified, plane] when a restore ran.
uint32_t scanBoGone(uint32_t pinMask, uint32_t pinGen, bool alwaysFull, uint64_t *out);
// Kext stop: the restore, then a bounded wait for the watchdog threads to finish (call BEFORE the registers are unmapped).
void scanShutdown();
// (native S2d, ABI 1.3; 0.0.606 ABI 1.4: rows 1 / 2 and the flags word) the timed mode trial behind N48N selector 16. Runs one trial (row 1, 2, 50 or 120, dwell ms, N48N_MODE_TF_* flags), blocking, and always fills *o (the verdict word is inside);
// returns 0 or an IOReturn only for a null out / no lock. Needs bind() and a native boot (else DENIED). Everything it writes is inside the DCN allowlist; nothing it writes stays: see
// dcn/navi48_modetrial_pure.h. `dcnmode 0` and the kext stop restore the same golden copy.
uint32_t modeTrial(uint64_t row, uint64_t dwellMs, uint64_t flags, struct n48n_mode_result *o);
// True while a mode trial runs (the DAL step refuses to start then).
bool modeTrialBusy();
// (ABI 1.7) the HELD mode of row 120 (selectors 17 / 18) and the session hook. modeHold runs the row-120 trial on a kernel thread and returns with the mode UP (*o = the entry snapshot, verdict HELD) or, when the trial
// was denied or failed, with its ordinary result; modeRelease ends the hold and returns the final result. Both return 0 or an IOReturn-like n48scan code only for a null out / no lock / a timeout; the verdict is inside *o.
// modeHoldSessionClosed(seq): a native session closed (called by n1c_close after its console restore); atomic words only.
uint32_t modeHold(uint32_t sess, uint64_t maxMs, uint64_t flags, struct n48n_mode_result *o);
uint32_t modeRelease(uint64_t flags, struct n48n_mode_result *o);
void modeHoldSessionClosed(uint32_t sess);
// (native AGDC, amd/native_agdc_pure.h) true while a row-120 hold is launching or up (the claim to the runner's end). ONE atomic load of each word: no lock, no register, callable from anywhere.
bool modeHoldActive();
uint32_t scanGeneration();
// (multi-monitor track, stage M1; dcn/navi48_dispread.h) the three instruments behind accel verbs 91 / 92 / 93. Each fills out[0..12] (13 scalars) and returns the
// N48DR_ status (out[0]'s low byte). ddcRead needs bind() (its writes go through the DCN allowlist); dmubRing and dispCensus read through the read-only device attach() built and need nothing else.
uint32_t ddcRead(uint64_t arg, uint64_t *out, unsigned outCount);
uint32_t scdcRead(uint64_t arg, uint64_t *out, unsigned outCount);
uint32_t ufClear(uint64_t arg, uint64_t *out, unsigned outCount);   // Verb 109, the ODM0 / ODM2 OPTC underflow clear strobe (dcn/navi48_ufclear_pure.h); needs bind()   // 0.0.633: verb 99, READ-ONLY SCDC read over the same DC_I2C engine as ddcRead (same busy flag)
uint32_t dmubRing(uint64_t arg, uint64_t *out, unsigned outCount);
uint32_t dispCensus(uint64_t arg, uint64_t *out, unsigned outCount);
// (stage M1.5; dcn/navi48_dispread.h) verb 94 `region4read`. READ-ONLY: DMCUB register reads (dcn41_dmub_probe) for the window base, then navi48_vram_read_mm. Same 13-scalar contract.
uint32_t region4Read(uint64_t arg, uint64_t *out, unsigned outCount);
// (stages M2 / M3; dcn/navi48_dmubcmd.h) verbs 95 `dmubsend`, 96 `dmubmode`, 97 `dmubctx`. The FIRST code that sends to the display firmware; ALL behind boot-arg navi48-dmubcmd=1 (default OFF: N48DR_CMD_OFF,
// nothing touched). Same 13-scalar contract. dmubSend needs bind() (its one register write, DMCUB_INBOX1_WPTR, goes through the DCN write allowlist); VRAM only through navi48_vram_write_mm.
bool dmubCmdLatchedOn();   // (F4) the navi48-dmubcmd latch; the dispatcher asks it before bind()
uint32_t dmubSend(uint64_t arg, uint64_t *out, unsigned outCount);
uint32_t dmubMode(uint64_t arg, uint64_t *out, unsigned outCount);
uint32_t dmubCtx(uint64_t arg, uint64_t *out, unsigned outCount);
// (stage M4d; dcn/navi48_disp2.h) verb 98 `disp2 timing|connect|off|status` - the OTG1 -> DIG2 test pattern. Behind boot-arg navi48-disp2=1 (default OFF: N48D2_OFF, nothing touched).
// Same 13-scalar contract. Needs bind() (every write: the instance guard, then the DCN write allowlist).
bool disp2LatchedOn();     // the navi48-disp2 latch; the dispatcher asks it before bind()
uint32_t disp2(uint64_t arg, uint64_t *out, unsigned outCount, amdgpu::BringupContext *ctx = nullptr);   // Ctx = the bring-up context (the plane op's buffers come from its VRAM allocator, through amdgpu::n1c_d2_alloc / n1c_d2_free)
// What `fbpublish 2` (Navi48DisplayNub.cpp) reads from the display layer. disp2Held: the plane is HELD (stage HELD or the pair pinned): atomic loads only. fbView: the software facts (NO register is read).
// fbLive: the plane's live gates, READS ONLY (the busy flag of disp2): returns N48D2_OK / N48D2_BUSY / N48D2_NO_DEVICE; *holdBad = n48d2_hold_verdict over them (0 = buffer A is the front buffer and the plane is healthy), gates = the N48D2_GATES dwords.
// fbEdid: a display's EDID blocks 0 and 1 (256 bytes) over its DDC line (the monitor B: 3; 0.0.658: the monitor A: 2) through the same engine sequence as `accel ddcread` (the DC_I2C engine's registers only, via the DCN allowlist); returns an N48DR_ status.
// fbView / fbLive take the disp2 INSTANCE (2 = the monitor B, 1 = the monitor A): the software facts and the live gates of THAT instance's plane; fbEdid takes the DDC line (the caller got it from n48disp_geom_for_index).
struct FbView { bool held, pinned, devOk; uint64_t mc[2]; uint64_t offA, bar0Phys, bar0Size; uint32_t cur; uint64_t bufBytes; };      // bufBytes: the plane buffer's allocation size of the instance (the aperture must lie inside it)
bool disp2Held();
bool disp2HeldInst(uint32_t inst);      // HELD is per instance (disp2Held() = the monitor B's)
void fbView(FbView *v, uint32_t inst);
uint32_t fbLive(uint32_t inst, uint32_t *holdBad, uint32_t *gates);
uint32_t fbEdid(uint32_t ddcLine, uint8_t out[256]);
// (K6) true from a native client's scanout Acquire until the console restore completed (release, watchdog, IRQ storm guard, N48N close). ONE atomic load: no lock, no register, callable from the display
// pipe's hooks (the transaction path); it never waits on the scanout lock.
bool scanActive();
// local patch (m6-routing A): the active raster of OTG `otg` (read-only register reads; false = not armed / not lit / unreadable).
bool otgRaster(uint32_t otg, uint32_t *w, uint32_t *h);
// (V1) ONE read-only timing sample of the lit OTG for the display pipe's vblank timestamps. No register is written; nothing is armed (it reads through the read-only device attach() built, like liveRaster).
// *periodNs = the refresh period (hTotal * vTotal / pixel clock), *delayNs = nanoseconds from the sample to the next start of vertical blank, *nowAbs = mach_absolute_time at the position read.
// The totals, blank start and pixel clock are re-read at most every 250 ms (cached); the position is read on every call. false = no coherent sample (no device, no lit OTG, a mode trial running, a
// position outside the raster, a period outside 1 ms .. 100 ms): the caller writes nothing.
bool vblSample(uint64_t *periodNs, uint64_t *delayNs, uint64_t *nowAbs);
// (M6 Stage 1a) the same sample for the monitor A (inst 1, OTG1) / the monitor B (inst 2, OTG2) from THAT display's own OTG; w, h, pixHz are the geometry table's (the raster must be lit with exactly that active size). Reads only.
bool vblSampleInst(uint32_t inst, uint32_t w, uint32_t h, uint64_t pixHz, uint64_t *periodNs, uint64_t *delayNs, uint64_t *nowAbs);
// ---- 0.0.661 (M6 Stage 1b, ABI 1.11, behind the latches navi48-m6=1 AND navi48-m6flip=1) + 0.0.662 (M6 Stage 2, ABI 1.12, instance 1 also behind navi48-m6flip1=1): the HDMI displays' scanout - INSTANCE 2 = the monitor B (HUBP2 / OTG2) and
// INSTANCE 1 = the monitor A (HUBP1 / OTG1), poll-only. The sequences are dcn/navi48_scanx_flow.h (host-tested over a fake HUBPn, one XDesc per instance). Every function takes the INSTANCE (1 or 2; anything else is BadArgument).
// With a latch OFF every function below touches NOTHING (no register, no lock) and the selectors answer Unsupported (instance 1 without navi48-m6flip1: BadArgument at the client, exactly 0.0.661's answer). Slot ids are TAGGED (instance 1: 0x10 | k, instance 2: 0x20 | k).
uint64_t scanXSlotBytes(uint32_t inst);                                 // 881: the instance's slot size while its plane is HELD for macOS, else 0
uint32_t scanXAcquire(uint32_t inst, uint64_t out[5]);                  // out: [0] A (the instance's console MC), [1] extended OTG frame count, [2] the M6 table generation, [3] 0 (the native client fills the free visible-VRAM figure), [4] geometry: w | h << 16 | pitchPx << 32
uint32_t scanXRegister(uint32_t inst, bool boVis, uint64_t boMc, uint64_t boSize, uint64_t offset, uint32_t pitchBytes, uint32_t width, uint32_t height, uint32_t format, uint64_t out[2]);   // out: [0] tagged slot id, [1] slot MC
uint32_t scanXPresent(uint32_t inst, uint64_t slotId, uint64_t flags, uint64_t out[3]);   // out: [0] present id, [1] target frame, [2] 0
uint32_t scanXStatus(uint32_t inst, struct n48n_scan_status *o, uint64_t out[4]);      // out: [0] table generation, [1] reuse_inuse_refused, [2] restores | restoreFailures << 32, [3] write refusals | write failures << 32
uint32_t scanXRevoke(uint32_t inst);   // 919: the release before a size change; later Presents answer kRevoked until the next Acquire
uint32_t scanXRelease(uint32_t inst, const char *why, uint64_t out[2]);                // THE restore of A (Restore); idempotent; out: [0] verified 1/0, [1] plane MC after
uint32_t scanXBoGone(uint32_t inst, uint32_t pinMask, uint32_t pinGen, bool alwaysFull, uint64_t *out);   // 0 nothing / dropped, 1 restored and verified, 2 NOT verified: LEAK the BO
uint32_t scanXGeneration(uint32_t inst);                                 // the acquisition generation of that instance (0 for any other number)
uint32_t scanXGpuHeld(uint32_t inst);                                    // 0 = not GPU-held (or not instance 1 / 2, or a latch OFF: nothing read); 1..3 = the instance is acquired and slot k+1 is what its HUBP fetches; 4 = acquired, EARLIEST is not a slot (n48scanx::gpu_held_code). disp2's status / crc / fbLive report it instead of a latch failure
bool scanXClash(uint64_t mc, uint64_t bytes);                           // true when [mc, mc + bytes) overlaps an HDMI display's A, B or a registered slot (instance 0's Register asks it with the latches ON; the monitor A's only with navi48-m6flip1)
uint32_t scanXReport(uint64_t arg, uint64_t *v, unsigned n);            // accel `m6xstat [page]` (action 107): READ-ONLY report of an HDMI instance's scanout state; arg = page | instance << 8 (instance 0 = the monitor B)
void scanXShutdown();                                                   // kext stop: the restores, then a bounded wait for the watchdog threads
// `dcnflip 0` on a native boot: the same restore, and it also acts when nothing is acquired but HUBP0 is off the console learned earlier.
void scanEscape(const char *why);
void scanLogState();

// Internal secondary transition admission. No hardware access; not a live mode API.
// Entire-call admission for other writers/diagnostics; never hold while waiting
// for the owner lease to drain. Existing user mappings need separate exclusion.
bool hdmiWriterEnter();
void hdmiWriterLeave();
// NOT ready for activation: owner serialization, buffer lifetime, shutdown drain
// and verified hardware recovery must be connected before any caller begins.
// Never wait for Ready while holding a client/engine lock. Failed recovery
// retains admission; timer teardown alone must never call Finish(true).
// INTERNAL ONLY; no selector. Result is n48hdmiclock::Result. Requires full
// lifecycle/other-writer exclusion in addition to a drained token. Not enabled.
// Returns n48hdmimeasure::Result; read-only, no selector or live caller.
uint32_t hdmiMeasure(uint32_t token, uint32_t clock_khz, uint32_t htotal, uint32_t vtotal,
                     uint64_t deadline_us, const uint32_t *abort);
uint32_t hdmiFirmwareSend(uint32_t token, const uint32_t *words, unsigned count, uint64_t deadline_us);
// Internal timing-only saved image IO; neither restore nor capture verifies Hz.
// Separate staged RX4 API; packet allowlist unchanged, no live caller.
uint32_t hdmiFirmwareSendStaged(uint32_t token, const uint32_t *words, unsigned count, uint64_t deadline_us, bool trial144=false, bool trial165=false, uint32_t fromMode=0, uint32_t targetMode=0);
uint32_t hdmiTrialMode();
bool hdmiTrial144Enabled();
int hdmiTrial144Set(uint32_t mode, uint32_t *now);
int hdmiTrial144State(uint32_t *now, uint32_t *flags);
bool hdmiTrialBlocksStop();
void hdmiTrialClose();
bool hdmiTimingCapture(uint32_t token, n48hdmiregs::Image *image, uint64_t deadline_us);
bool hdmiTimingRestore(uint32_t token, const n48hdmiregs::Image *image, uint64_t deadline_us);
bool hdmiTimingApply(uint32_t token, uint32_t mode, uint64_t deadline_us);
bool hdmiRouteCapture(uint32_t token);
bool hdmiRouteDetach(uint32_t token, uint64_t deadline_us);
bool hdmiRouteRestore(uint32_t token, uint64_t deadline_us);
bool hdmiPacketCapture(uint32_t token);
bool hdmiPacketRestore(uint32_t token);
bool hdmiFifoCapture(uint32_t token);
bool hdmiFifoStop(uint32_t token, uint64_t deadline_us);
bool hdmiFifoRestart(uint32_t token, uint64_t deadline_us);
bool hdmiBuffersCapture(uint32_t token, uint64_t deadline_us);
bool hdmiBuffersValidate(uint32_t token);
bool hdmiBuffersPinnedOpen(uint32_t token);                       // roadmap-4k160 800: open presentation, pins / metadata only
bool hdmiBuffersRecapture(uint32_t token, uint64_t deadline_us);  // roadmap-4k160 800: fresh snapshot after the return's pause
uint32_t hdmiBuffersPinnedOpenBits(uint32_t token);   // roadmap-4k160 828 (log only)
void hdmiBuffersForget(uint32_t token);   // roadmap-4k160 Option A
uint32_t hdmiLeaseReserve(); // DP firmware qualification: admission stays open
bool hdmiLeaseClose(uint32_t token); // same reservation, after query success
bool hdmiLeaseKeepOpen(uint32_t token); // no mutation/pause; retain mailbox owner
uint32_t hdmiLeaseBegin();
// Selector 21, the one-shot DP 4K120 link test (navi48_dp_linktest.inc). Always fills *out; returns 0 unless out is null.
uint32_t dp160Trial(uint32_t op, uint64_t magic, struct ::Navi48Dp160TrialReport *out);
// (A3) the same entry with the pair rate of an op 6 round (160 or 120); everything else requires 160.
uint32_t dp160TrialRate(uint32_t op, uint64_t magic, uint32_t hz, struct ::Navi48Dp160TrialReport *out);
// 853 (C3, M-A): the second DisplayPort link (connector 2, pipe 1): navi48_dp2.inc. Non-zero only for a malformed call; the rest is in the report.
uint32_t dp2(uint32_t op, uint64_t magic, struct ::Navi48Dp2Report *out, amdgpu::BringupContext *ctx);   // 856: ctx = the allocator of the plane's two buffers (plane ops only)
// 856 (M-B1): a plane of the second DisplayPort link is programmed (pipe 1 holds detile buffer): the 4K's high-rate transitions refuse while it is.
bool dp2PlaneActive();
void dpSetSecondPipe1(bool on); bool dpSecondPipe1();   // 859 (C3 M-D)
uint32_t dpClockPlanOwners(); bool dpClockOwnersOk(uint32_t *enabledOut);   // 861
bool dp2Edid256(uint8_t out[256]);
void dp2CacheEdid(const uint8_t *e, uint32_t n);   // local patch v17: NVRAM navi48-dp2edid, the last EDID DP2 showed awake
void dp2SeedEdid(const uint8_t *e, uint32_t n);   // local patch v13: the framebuffer driver's EDID of the second sink   // 863 (S2): the EDID read over AUX2 (first two blocks)
bool dp2LinkUp();   // 858: `up` completed this boot (and no `down` since)
bool dp2SlotNub();  // The slot's table answers the nub: `up` completed, or the HdmiC display was adopted by the HDMI row
int dp2Cursor(const struct N48DispCursor *c);   // The second display's hardware cursor (Navi48DisplayOps.h); 0 = done
void dp2CursorSetOff(bool off);                 // NVRAM navi48-nod2cur=1
void dp2CursorTrace(const char *when);
void cursorTest(uint32_t op, uint32_t seconds, uint64_t out[2]);
uint32_t vrrExperiment(uint32_t op, uint32_t a, uint32_t b, uint32_t c, uint64_t out[8]);   // Selector 37
void cursorCmFixMain();                    // CM_BYPASS off on the 4K pipes 0/3 (caller holds no gScan.lock)
void cursorCmRoundBegin();                 // A rate operation starts: CM_BYPASS back to 1 on pipes 0/3, nobody clears it
void cursorCmRoundEnd();
void cursorCmSetOff(bool off);              // NVRAM navi48-nocmfix=1   // 0.1.134: selector 36 (Navi48UserClientABI.h)          // 0.1.133: one log line
bool hdmicBigPlane(bool on);   // Before `disp2c-plane`: buffers for the monitor's own sizes (3840 x 2400); false = the plane's own buffers
uint64_t dp2AperBytes();       // Instance 1's buffers when the HDMI row lists rows of other sizes, else 0
uint32_t hdmicAdopt();   // The HdmiC display (RX 9060 XT) adopted by the HDMI row; 0 = adopted, else n48hdmic::Why
// hp1 (live hot-plug, stage P1; navi48_dp2_idle_pure.h): the second display's slot without a display at boot. dp2IdleWanted: this boot gets it (n48dp2i::wanted);
// dp2IdleConnector: the connector it is parked on (kDp2NoConnector = none may carry a second link); dp2IdleSlot: it came up idle and no display has been adopted yet.
constexpr uint32_t kDp2NoConnector = 0xffffffffu;
bool dp2IdleWanted(uint32_t nvram, bool dp2Allowed, bool foreign, bool hdmi, bool dp2Sink);
bool dp2IdleSlot(); uint32_t dp2IdleConnector();
// An HDMI display at boot is lit on the idle slot by the watcher instead of the boot HDMI stage (n48dp2i::hdmi_on_slot, and a connector to park on)
bool dp2HdmiOnSlot(bool hdmiEdid, bool searched, bool dp2Sink, uint32_t idleNvram, bool dp2Allowed, bool foreign, bool hdmiRow, bool routeD, bool oldStage);
void dp2SetHdmiAllowed(bool on); bool dp2HdmiLive();
bool dp2LinkLive();   // local patch (m6-routing E): the second DisplayPort link is trained and its stream runs (read only)
void dp2SetHdmiBootRelease(bool on);   // The boot gave the HDMI display to the slot (no boot HDMI stage): a lit HDMI encoder is the firmware's leftover
void scanXSetRevokeLate(bool late);   // NVRAM navi48-norevokemark=1 = a size change marks the instance as taken back only after its restore (as before 0.1.124)
void dp2SetRingCarryOff(bool off); uint32_t dp2RingCarries();   // The pre-OS firmware ring is carried over its end before a transaction (NVRAM navi48-noringcarry=1 = off)
void dp2SetHdmiSizes(bool on);   // The HDMI row may change the plane's size (4K60) and the idle slot gets 4K buffers   // hp2 (stage P3 / H1): NVRAM navi48-dp2hdmi; OTG1 drives the HDMI connector now
// 864 (C3 S2b): the second DisplayPort display's refresh rate. mode 1..4 = 60 / 120 / 144 / 165 Hz; waitMs = how long to wait for a running 4K transition.
void dp2RateSet(uint32_t mode, uint32_t waitMs, struct ::Navi48Dp2Report *out);
uint32_t dp2RateMode();   // the verified mode (0 = unknown after a failed change)
uint32_t dp2LinkKhz();    // 865: the link rate `up` trained (0 = the link is down)
// 866: the connector of the second link (the card's own number, 0..2). Set BEFORE `up`; the hot-plug watcher moves it when the cable moves.
bool dp2SetConnector(uint32_t real);
// 869 (S3b): the second display's run-time mode table (built from its EDID with the display model when the link comes up)
bool dp2ModeRow(const struct N48DispSnap *s, uint32_t ordinal, struct N48DispMode4 *out);
bool dp2ModeOffered(const struct N48DispSnap *s, uint32_t id);
// Option 4 (4b): the 4K's 120 / 144 / 160 Hz rows of the second display (navi48_dp2_engine_rows.inc). Inert unless dp2EngineTarget().
bool dp2EngineTarget();
uint32_t dp2EngineViewBoot(uint32_t port);   // stage 5: the native boot turns the engine's view on (0 = on)
void dp2EngineSetMaxHz(uint32_t hz);         // the second display's own top rate (its EDID): engine rows above it are not listed
bool dp2EngineRow(const struct N48DispSnap *s, uint32_t k, struct N48DispMode4 *out);
int dp2EngineSetMode(const struct N48DispSnap *s, uint32_t mode, uint32_t *now);   // -1 = not the engine's: the old path decides
bool dp2EngineModeState(uint32_t *now, uint32_t *flags);                           // false = not the engine's
uint64_t dp2PixHzForRaster(uint32_t hTot, uint32_t vTot);   // 0 = no mode with these totals
uint32_t dp2Connector();
void dp2SwapForget();   // 876 (live swap): the user chose a mode: nothing is restored over it later
void dp2SetLiveOff(uint32_t bits);   // 917 (stage L2): NVRAM navi48-dp2liveoff (bit 0: never report "offline"; bit 1: no table change)
uint32_t dp2LiveSeq();               // 917: odd while the second display's mode table and snapshot change (the nub's hooks answer "not now")
void dp2SetBaseVic(uint32_t vic);   // 873 (S3c step 3): the base-timing trial switch (a CTA video code; 0 = the EDID's preferred timing)
uint32_t dp2ThirdTemplate(uint32_t tpl, struct ::Navi48Dp2Report *out, amdgpu::BringupContext *ctx);   // The boot HDMI stage's firmware commands under the loaded DAL firmware
void dp2BaseInfo(uint32_t v[6]);   // 873: what the last `up` decided (w, h, kHz, source, verdict, model fields)
bool dp2BaseRaster(uint32_t v[9]);   // 873: instance 1's raster when it is not the table's 1920x1080@60
uint32_t xgeomBlob(uint8_t *out, uint32_t cap);   // 872 (S3c step 2): the Metal nub's "Navi48,XGeom" bytes
const ::n48d1_geom *dp2Geom();   // 871 (S3c step 1): the geometry instance 1's pipe was brought up with (navi48_disp2.h); changes only while that instance has no plane
bool dp2RateBusy();
// (A1b) the link follows the mode macOS selects (navi48_dp_want_runtime.inc). Arm: idempotent, after a successful op 6.
void dpWantArm();
void dpWantBootArm(uint32_t displays);   // 851 (N3)
void scanS3Hold(bool on);                // (S3 resume) the scan watchdogs stand still / run again (navi48_dcn.cpp)
uint32_t coldSinkWake(char *note, size_t cap);   // The main monitor back to D0 by one raw AUX write (navi48_coldlight.inc)
uint32_t coldLinkKhz();   // The link (x 4 lanes) the last cold light trained; 0 = none (navi48_coldlight.inc)
bool mainS3Ready();   // A foreign DisplayPort main display the cold light can light in its own boot mode (navi48_main_rate.inc)
void mainS3Hold(bool on, bool lit, uint32_t linkKhz, uint32_t lanes);   // The foreign rate engine around a system sleep
void dpWantS3Hold(bool on);              // (S3 resume) the rate reconciler and the HDR tick stand still
uint32_t dpS3Return60(char *note, size_t cap);   // A live high-rate pair back to 60 Hz before the sleep (op 7)
uint32_t s3ScanReplay(char *note, size_t cap, bool flipLast = true);
void s3ScanTrace(const char *when);
void s3CursorTrace(const char *when);      // The 160 Hz cursor engine + the DMUB inbox pointers (log only)
void s3DcnSnapshot(uint32_t which);         // All display registers, 0 = before the sleep (returned 60 Hz), 1 = after the resume
void s3DcnDiff();
uint32_t s3DcnRestorePipe0();
uint32_t s3DcnRestoreCursor0(char *note, size_t cap);
void s3RoundCapture();                      // Before the sleep (working 60 Hz): power-domain configs + boot-proof registers
uint32_t s3RoundPrep(char *note, size_t cap);
uint32_t s3PolicyReacquire(char *note, size_t cap, bool restFloorsDone = false);   // Memory hold + DCF policy again on the new SMU epoch
uint32_t s3SecondRelight(amdgpu::BringupContext *ctx, char *note, size_t cap);   // The second DisplayPort display lit again after the wake             // 0.1.47: pipe 0 DPP + FMT back to the working state before the sleep          // 0.1.44: the scan owner's counters, logged   // 0.1.31: the scan owner's frame counter re-anchored after the cold light; reports what pipe 0 shows
uint32_t thermalMonitorRead(struct ::Navi48ThermalReading *out);   // roadmap-4k160 885 (selector 35): one temperature / fan reading, read-only
uint32_t foreignClockRun(bool second, char *text, uint32_t cap);   // 880: the 720 MHz clock floor beside a foreign main (native boot only)
void dpSetMainForeign(bool on);         // 879: pipe 0 carries a display the rate engines are not qualified on: they refuse
bool dpMainForeign();
void dp2SetBaseOnly(bool on);
uint32_t dp2DrawSize();                 // 884: the second display's drawing-size step (0 = the plane's size)
void dp2SetDrawSize(uint32_t step);
void dp2SetSizes(bool on);              // 919 (resolution change): NVRAM navi48-dp2sizes=1, before `up`
void dp2SetDownSizes(bool on);          // List the smaller drawing sizes (built in)
void dp2SetDrawSizes(bool on);          // 884: list the drawing sizes (before the display nub is published: the aux kext asks the list once)           // 879: the second display's mode table keeps its base mode only
void dpSetOneDisplay(bool one);           // 852 (H2): no second display, see navi48_dcn.cpp
bool dpOneDisplay();
void dpWantClose();
void vrrArm();      // The VRR tick (navi48_vrr_tick.inc), once the native boot is active
void vrrClose();
void dp2VrrWant(bool on, uint32_t minHz, uint32_t rate);   // The nub: macOS selected a Variable (on) or fixed row of the second display
bool dp2VrrWanted();
void dp2HdrWant(bool on, const uint8_t *sdp);   // The nub: macOS selected an HDR10 twin (on, its 36-byte packet) or an SDR row / another display (off)
bool dp2HdrWanted();
void dp2HotplugStart();              // Declared here for single-display boot arming (navi48_dp2_hotplug.inc)
void dp2HotplugPause(bool paused);   // Declared here for the S3 resume (navi48_dp2_hotplug.inc)
// (global monitor modes, Navi48MainRates.h) the main display's rates beside a FOREIGN main monitor, behind NVRAM navi48-mainrates=1.
uint32_t mainRatesInit(const uint8_t *edid, uint32_t len);   // 0 = the list is published and the rate follows macOS
void mainRatesSetLower(bool on);      // A rate the link carries only at 8 bpc is listed and its change lowers the stream's depth (default on); before mainRatesInit
void mainRatesClose();
bool mainRateBusy();
// (HDR on a foreign main monitor) true = no rate change of the foreign main display runs and no sleep holds it. bpc = the depth its
// DisplayPort stream runs at NOW (0 = not understood); onePipe = its rate list is ready (the firmware's mode scans on one pipe).
bool mainHdrLook(uint32_t *bpc, bool *onePipe);
// Generic 4K high-refresh DP 1.4 + DSC 1.2 + ODM 2:1 engine (behind boot-arg navi48-dp4k=1|2; default 0 = off).
uint32_t dp4kLevel();
bool dp4kActive();
bool dp4kPromoted();
bool dp4kNeedsPromote(const uint8_t *edid, uint32_t len);
bool dp4kOtgActive4k();
uint32_t dp4kBootPromote(const uint8_t *edid, uint32_t len, char *note, size_t cap);
uint32_t dp4kInit(const uint8_t *edid, uint32_t len, uint32_t displays);
bool dp4kS3Ready();
bool dp4kS3NeedClocks(uint32_t &needDispKhz, uint32_t &needDppKhz);
bool dp4kS3LiveClocks(uint32_t &liveDispKhz, uint32_t &liveDppKhz);
uint32_t dp4kS3PreLightClocks(bool &restFloorsDone, bool &policyDone, char *pnote, size_t pnoteCap);
void dp4kS3ResetWake();
uint32_t dp4kS3ColdLight(char *note, size_t cap);
// roadmap-4k160 D4: DMUB firmware mode (dcn/navi48_dmub_mode.h). D2 sets Replaced right before the PSP
// load; D3 sets Dal (with the inbox1 it programmed) only after QUERY_FEATURE_CAPS completed. Exclusive = gDmBusy
// held (no DP transport, HDMI firmware send or dmubsend verb can run) and no DP operation active.
uint32_t dmubMode();
void dmubDalRing(uint64_t *mc, uint32_t *size);
bool dmubExclusiveBegin();
void dmubExclusiveEnd();
uint32_t dmubS3Takeover();   // (S3 resume) the firmware-command flag and mode back to "no firmware" (navi48_dp160_trial.inc)
void dmubSetMode(uint32_t mode, uint64_t ringMc, uint32_t ringSize);
uint32_t dp160TransportReadiness(struct ::Navi48DpReadinessReport *out);   // roadmap-4k160 E13 (selector 30, read-only)
uint32_t dpTimingKeys(uint32_t op, uint64_t magic, struct ::Navi48DpTimingKeysReport *out);   // roadmap-4k160 795 (selector 33)
uint32_t dp120LinkTest(uint32_t op, uint64_t magic, struct ::Navi48Dp120Report *out);
bool dp120Attempted(); // CPU-only: an explicit GO/clock-only admission was seen this boot.
bool hdmiLeaseReady(uint32_t token);
bool hdmiLeaseMutating(uint32_t token);
bool hdmiLeaseCancel(uint32_t token);
bool hdmiLeaseFinish(uint32_t token, bool verified);
// roadmap-4k160 Option A (dcn/navi48_prehold_owner.h). With no published
// pre-desktop hold these behave exactly as hdmiLeaseBegin / Finish / Cancel.
bool hdmiPreholdPublish(uint32_t token);        // CPU-only; one publication per boot
uint32_t hdmiPreholdAdoptable();                 // CPU-only; published token if adoptable now, else 0
void hdmiPreholdRetire();                        // sticky: no later adoption this boot
uint32_t hdmiLeaseBeginForTrial(bool *adopted);  // adopt the hold token instead of reserving
bool hdmiLeaseEndAdopted(uint32_t token, bool verified, bool mutationAttempted);
bool dpHdrPendingSdrWhilePq(uint32_t slot, bool flag10);
void zeroConsoleIfGraphical(uint64_t vramStart);
bool shutdownBlankDisplays(const char *why, bool powerOff);

}  // namespace n48dcn

namespace n48dcn {
int auxOwnerPhase(IOService *, void *, void *);
int dpCoordPhase(IOService *, void *, void *);
void dpWantKick();
}

#endif /* Navi48Dcn_hpp */

#include "../Navi48OwnershipABI.h"
namespace n48dcn { int ownershipDiagnostic(Navi48Bringup&,uint32_t,uint64_t,Navi48OwnershipReport*); }

#include "../Navi48OwnedClockABI.h"
namespace n48dcn { int ownedClockDiagnostic(Navi48Bringup&,uint32_t,uint64_t,Navi48OwnedClockReport*); }
