//
//  Navi48DisplayNub.cpp - see the header. Pure logic: amd/native_fb_pure.h (tests/native_disp_test.cpp), the shared interface: Navi48DisplayOps.h.
//
// (ABI 2) ONE nub PER DISPLAY INDEX. `fbpublish 2` publishes index 1 (the monitor B: instance 2, OTG2, DDC line 3, 2560x1440), `fbpublish 1` index 2 (the monitor A: instance 1, OTG1, DDC line 2, 1920x1080); the verb's
//  argument is the disp2 INSTANCE and ONE table (Navi48DisplayOps.h n48disp_geom_for_index) maps it. Publishing one index reads and writes only that instance's state: the other nub, snapshot and flags are untouched.
//
//  What this file WRITES: nothing on the hardware. `fbpublish <inst>` reads the live plane gates (n48dcn::fbLive: reads only) and the display's EDID blocks 0 and 1 over its DDC line (n48dcn::fbEdid: the same
//  engine sequence as `accel ddcread`, the DC_I2C engine's registers only, through the DCN allowlist), then allocates one nub object and its property dictionary and registers the nub in the
//  IORegistry under the GPU's IOPCIDevice. The order is the contract: the software-only refusals (n48fb::pre_verdict) BEFORE any hardware read, the live gates BEFORE the DDC engine is touched,
//  the snapshot judged (n48disp_snap_valid) BEFORE the nub exists.
//
#include "Navi48DisplayNub.hpp"
#include "Navi48Bringup.hpp"
#include "Navi48DisplayOps.h"
#include "amd/native_fb_pure.h"
#include "amd/native_disp.h"          // n48disp_pipe_adopted
#include "amd/card_profile.h"         // Amdgpu::tester_desktop()
#include "amd/native_s1c.h"           // n1c_ws_is_open
#include "amd/amdgpu_log.h"
#include "dcn/navi48_dcn.hpp"         // fbView / fbLive / fbEdid
#include "dcn/navi48_disp2.h"         // N48D2_GATES, N48D2_GT_*
#include "amd/native_fb_geom.h"       // 871 (S3c step 1): instance 1's row from the geometry its pipe was brought up with
#include "dcn/navi48_hdmic_why.h"     // N48hdmic::aper_len (the aperture length when rows of other sizes are listed)
#include "dcn/navi48_dispread.h"      // N48DR_ statuses
#include "dcn/navi48_dp2_modes_pure.h" // 865 (C3 S2c): the mode list / answer codes of the second DisplayPort display
#include "dcn/navi48_dp2_engine_rows_pure.h" // option 4 (4b): the 4K's 120 / 144 / 160 Hz engine rows
#include "Navi48VrrEdid.h"            // The second display's Variable rows
#include "Navi48HdrEdid.h"            // The second display's HDR10 rows
#include "Navi48DpHdr.h"             // Its HDR static metadata packet
#include "dcn/navi48_dp2_idle_pure.h"  // hp1 (live hot-plug, stage P1): the stand-in EDID of the slot that came up without a display
// HDMI47-BEGIN
#include "dcn/navi48_hdmiretime.h"     // the same-clock HDMI rate engine (navi48-hdmirate=1)
// HDMI47-END
// HDMI40-BEGIN
#include "dcn/navi48_hdmiedid.hpp"
#include "dcn/navi48_hdmiedid_pure.h"
// HDMI40-END

#include <IOKit/IOLib.h>
#include <libkern/OSAtomic.h>
#include <pexpert/pexpert.h>

#define FBLOG(fmt, ...) AMDGPU_LOG("fb", fmt, ##__VA_ARGS__)

IOService *navi48_bringup_pci(void);   // Navi48Bringup.cpp: the GPU's IOPCIDevice (not retained)

OSDefineMetaClassAndStructors(Navi48DisplayNub, IOService)

// ---- state (one nub per boot; never withdrawn) ------------------------------------------------------------------------------------------------------------------------------------------
namespace {
constexpr unsigned   kNubs = 2;        // Slot 0 = display index 1 (the monitor B), slot 1 = display index 2 (the monitor A): slot = index - 1
bool gTrialLifetimeHeld=false; // explicit trial boot: retain owner/provider until reboot
IOLock              *gLock;            // created on first use; held across a whole fbpublish (serialises two callers, of either instance)
Navi48DisplayNub    *gNub[kNubs];      // our reference while the nub lives
volatile uint32_t    gExists[kNubs];   // 1 from the moment the nub is attached; NEVER cleared (no re-publish of that index this boot, even if the object is freed)
volatile uint32_t    gHaveSnap[kNubs]; // 1 once gSnap[slot] holds the published snapshot (set BEFORE the nub is registered, never cleared)
N48DispSnap          gSnap[kNubs];     // the IMMUTABLE snapshots: each written once, under gLock, before its registerService
uint8_t              gPropScratch[128]; // RDNA4FB's EDID,DDC<line> bytes: scratch of the verb, used only under gLock (file scope keeps the verb's stack frame at its 0.0.657 size)
volatile UInt32      gFb2Latch = 0;    // 0 unread, 1 off, 2 on (boot-arg navi48-fb2)
// 917 (live swap, stage L2; Navi48DisplayOps.h ABI 5): the second DisplayPort display towards an aux framebuffer that watches. gConnGen / gConnFlags: what conn_state
// answers (written by n48fb_dp2_notify, the hot-plug watcher's thread). gWatchFn / gWatchCtx: the aux framebuffer's callback, called and changed only under gWatchLock
// (so "stop" returns with no callback running). gDp2Power: the framebuffer's last power state (2 = on).
volatile uint32_t    gConnGen = 1u, gConnFlags = N48_DCS_ONLINE, gWatched = 0u, gDp2Power = 2u;
IOLock              *gWatchLock;
N48DispWatchFn       gWatchFn;
void                *gWatchCtx;

void ensure_lock() {
	if (gLock) return;
	IOLock *l = IOLockAlloc();
	if (l && !OSCompareAndSwapPtr(nullptr, l, &gLock)) IOLockFree(l);
}
void ensure_watch_lock() {
	if (gWatchLock) return;
	IOLock *l = IOLockAlloc();
	if (l && !OSCompareAndSwapPtr(nullptr, l, &gWatchLock)) IOLockFree(l);
}

// boot-arg navi48-fb2 == 1, read and latched ONCE (first writer wins; never re-read)
bool fb2_latched_on() {
	UInt32 l = gFb2Latch;
	if (l == 0u) {
		uint32_t v = 0;
		bool present = PE_parse_boot_argn("navi48-fb2", &v, sizeof(v));
		if (amdgpu::tester_desktop()) { present = true; v = 1u; }   // The RX 9060 XT desktop step publishes its second display
		OSCompareAndSwap(0u, n48fb::fb2_on(present, v) ? 2u : 1u, &gFb2Latch);
		l = gFb2Latch;
		FBLOG("boot-arg navi48-fb2 %s: fbpublish is %s for this boot", present ? (v == 1u ? "=1" : "present but not 1") : "absent", l == 2u ? "ENABLED" : "OFF");
	}
	return l == 2u;
}

// ---- the ops table's hooks (Navi48DisplayOps.h) -------------------------------------------------------------------------------------------------------------------------------------------
int op_snapshot(void *nub, N48DispSnap *out) {
	int slot = -1;                                          // the slot whose nub this is (identity); a nub of ours answers only with ITS OWN index's snapshot
	for (unsigned i = 0; i < kNubs; i++) if (nub != nullptr && nub == (void *)gNub[i]) slot = (int)i;
	const bool ok = n48fb::snapshot_hook_verdict(slot >= 0, slot >= 0 && __atomic_load_n(&gHaveSnap[slot], __ATOMIC_ACQUIRE) != 0u, out != nullptr) == 0;
	if (!ok) return -1;
	// 917: the second DisplayPort display's snapshot may change its DISPLAY part (EDID, refresh of mode 1) when another display is adopted: never read across such a change
	const uint32_t seq = slot == 1 ? n48dcn::dp2LiveSeq() : 0u;
	if (seq & 1u) return -1;
	*out = gSnap[slot];                                     // the plane part of gSnap[slot] is immutable once gHaveSnap[slot] is 1
	if (slot == 1 && n48dcn::dp2LiveSeq() != seq) return -1;
	return 0;
}
int op_power(void *nub, uint32_t state) {
	if (nub != nullptr && nub == (void *)gNub[1]) __atomic_store_n(&gDp2Power, state, __ATOMIC_RELEASE);      // 917: "offline" is told only while macOS has the display powered
	FBLOG("framebuffer power state %u recorded (M5: no hardware action; the monitor B keeps its last image)", state);
	return 0;
}
volatile uint32_t gAuxHdr = 0;   // The aux kext answers HDR10 twin rows (aux 0.0.24 says N48_DTR_AUX_HDR before it asks the list)
void op_trace(uint32_t ev, uint64_t a, uint64_t b) {
	if (ev == N48_DTR_AUX_HDR) __atomic_store_n(&gAuxHdr, a == 1u ? 1u : 0u, __ATOMIC_RELEASE);
	FBLOG("framebuffer trace: event %u a %#llx b %#llx", ev, (unsigned long long)a, (unsigned long long)b);
}
const N48DispOps gDispOps = {
	N48_DISP_OPS_MAGIC, N48_DISP_ABI, (uint32_t)sizeof(N48DispOps), 664u, 0u, 0u,
	op_snapshot, op_power, op_trace,
	nullptr, nullptr, nullptr,
	nullptr,                                                // ABI 3 set_mode: no qualified transition backend yet, so flags stays 0 (no N48_DISP_FLAG_MODESET) and the framebuffer offers mode 1 only
	nullptr,                                                // ABI 3 mode_state: NULL with set_mode (dcn/navi48_hdmi_modeset.h is host-tested, not wired)
};

// Experimental table exists only for monitor B and explicit boot opt-in.
int op_trial_mode(void*nub,uint32_t mode,uint32_t*now){
 if(!now)return N48_SMR_REFUSED;*now=0;
 if(!nub||nub!=gNub[0]||!__atomic_load_n(&gHaveSnap[0],__ATOMIC_ACQUIRE)){FBLOG("HDMI144 refused: nub-or-snapshot");return N48_SMR_REFUSED;}
 uint32_t flags;n48dcn::hdmiTrial144State(now,&flags);
 N48DispMode m{};
 if(mode!=1&&(!n48disp_mode_for_id(1,mode,&m)||(n48dcn::hdmiTrialMode()!=5&&mode!=n48dcn::hdmiTrialMode())||!n48disp_edid_has_mode(gSnap[0].edid,gSnap[0].edidLen,&m))){FBLOG("HDMI144 refused: EDID mode %u",mode);return N48_SMR_REFUSED;}
 if(mode==4&&!n48disp_sink165(gSnap[0].edid,gSnap[0].edidLen)){FBLOG("HDMI165 refused: SCDC/rate capability");return N48_SMR_REFUSED;}
 return n48dcn::hdmiTrial144Set(mode,now);
}
int op_trial_state(void*nub,uint32_t*now,uint32_t*flags){
 if(!nub||nub!=gNub[0])return -1;
 return n48dcn::hdmiTrial144State(now,flags);
}
const N48DispOps gTrialOps={
 N48_DISP_OPS_MAGIC,N48_DISP_ABI,(uint32_t)sizeof(N48DispOps),672u,N48_DISP_FLAG_MODESET|N48_DISP_FLAG_TRIAL144,0u,
 op_snapshot,op_power,op_trace,nullptr,nullptr,nullptr,op_trial_mode,op_trial_state
};

const N48DispOps gTrial165Ops={
 N48_DISP_OPS_MAGIC,N48_DISP_ABI,(uint32_t)sizeof(N48DispOps),672u,N48_DISP_FLAG_MODESET|N48_DISP_FLAG_TRIAL165,0u,
 op_snapshot,op_power,op_trace,nullptr,nullptr,nullptr,op_trial_mode,op_trial_state
};

// All EDID high-rate rows; explicit manual transitions, no automatic fallback.
const N48DispOps gRatesOps={
 N48_DISP_OPS_MAGIC,N48_DISP_ABI,(uint32_t)sizeof(N48DispOps),672u,N48_DISP_FLAG_MODESET,0u,
 op_snapshot,op_power,op_trace,nullptr,nullptr,nullptr,op_trial_mode,op_trial_state
};

// ---- 865 (C3 S2c): the ABI-4 table of the SECOND DisplayPort display (index 2 while the second link is up). An aux kext >= 0.0.10 asks "n48.disp.ops4" first;
// an older aux never asks and keeps getting gDispOps through the old symbol (mode 1 only), exactly as before.
bool dp2_nub(void *nub) { return nub != nullptr && nub == (void *)gNub[1] && __atomic_load_n(&gHaveSnap[1], __ATOMIC_ACQUIRE) != 0u && n48dcn::dp2SlotNub(); }      // Or the adopted HdmiC display
static int op4_mode_at_fixed(void *nub, uint32_t ordinal, N48DispMode4 *out) {
	if (!dp2_nub(nub) || !out) return -1;
	const uint32_t seq = n48dcn::dp2LiveSeq();                       // 917: never a row of a table that is being replaced
	if (seq & 1u) return -1;
	const bool have = n48dcn::dp2ModeRow(&gSnap[1], ordinal, out);   // 869: the run-time table (EDID + display model)
	if (n48dcn::dp2LiveSeq() != seq) return -1;
	return have ? 0 : 1;
}
static int op4_set_mode_fixed(void *nub, uint32_t mode, uint32_t *now) {
	if (!now) return N48_SMR_REFUSED;
	// Option 4 (4b): while the 160 Hz engine serves this display, its rows and the way back to 60 are the engine's (recorded, not programmed here).
	if (dp2_nub(nub)) { const int er = n48dcn::dp2EngineSetMode(&gSnap[1], mode, now); if (er >= 0) return er; }
	// 884: a mode id = rate id | drawing-size step << 8 (n48dp2m). The rate part goes to the engine as before; the step is only recorded.
	const uint32_t rate = n48dp2m::rate_of(mode), step = n48dp2m::size_of(mode);
	*now = n48dp2m::mode_id(n48dcn::dp2RateMode(), n48dcn::dp2DrawSize());
	if (!dp2_nub(nub) || !n48dcn::dp2ModeOffered(&gSnap[1], mode)) { FBLOG("second DisplayPort display: mode %#x REFUSED (not this nub, or not an offered mode)", mode); return *now ? N48_SMR_REFUSED : N48_SMR_FAILED; }
	if (rate == n48dcn::dp2RateMode()) {      // only the drawing size changes: nothing is programmed, the plane keeps its size and timing
		n48dcn::dp2SetDrawSize(step); *now = mode;
		FBLOG("second DisplayPort display: set_mode %#x -> drawing-size step %u recorded (rate mode %u unchanged; nothing programmed)", mode, step, rate);
		return N48_SMR_OK;
	}
	Navi48Dp2Report *r = IONew(Navi48Dp2Report, 1);            // not on the kernel stack
	if (!r) return *now ? N48_SMR_REFUSED : N48_SMR_FAILED;
	memset(r, 0, sizeof(*r));
	r->version = 1; r->connector = 2;
	n48dcn::dp2RateSet(rate, 6000u, r);                         // waits up to 6 s for a running 4K transition, then takes about 0.4 s itself
	uint32_t rnow = 0;
	const int rc = n48dp2m::smr(r->rc, r->rate_now, r->rate_from, r->rate_mutated, r->rate_restored, rate, &rnow);
	if (rc == N48_SMR_OK) { n48dcn::dp2SwapForget(); n48dcn::dp2SetDrawSize(step); }              // 876 (live swap): a mode chosen through macOS is the one to keep; 884: with its drawing size
	*now = n48dp2m::mode_id(rnow, n48dcn::dp2DrawSize());      // 884: the answer names rate AND step (the step is the old one unless the change succeeded)
	FBLOG("second DisplayPort display: set_mode %u -> answer %d (engine rc %u stage %u reason %u; from %u, now %u; %u mHz measured, %llu us)", mode, rc, r->rc, r->stage, r->reason, r->rate_from, *now, r->rate_mhz, (unsigned long long)r->us);
	IODelete(r, Navi48Dp2Report, 1);
	return rc;
}
static int op4_mode_state_fixed(void *nub, uint32_t *now, uint32_t *flags) {
	if (!dp2_nub(nub) || !now || !flags) return -1;
	if (n48dcn::dp2EngineModeState(now, flags)) return 0;      // option 4 (4b): what the engine's link scans
	const uint32_t rnow = n48dcn::dp2RateMode();
	*now = n48dp2m::mode_id(rnow, n48dcn::dp2DrawSize()); *flags = n48dp2m::mst(rnow, n48dcn::dp2RateBusy());      // 884: rate | step << 8
	return 0;
}
// ---- 0.1.149: Variable (Adaptive-Sync) rows of the second DisplayPort display ------------------------------------------------------------------------------------------------------------
// When the display's EDID says DisplayPort + continuous frequency + a range (CoreDisplay's rule), every fixed row whose rate is the range's top gets a copy after the fixed rows:
// id | n48vrredid::kRowBit, flags Valid | N48_DM4_VRR | (range bottom << 16). Selecting one selects its fixed row (the same engine call) and records that macOS wants variable
// refresh (n48dcn::dp2VrrWant); the VRR tick turns OTG1's range on once the monitor itself announces Adaptive-Sync (DPCD 0x007 bit 6). No DisplayPort EDID (the HDMI row,
// the HdmiC display) = no Variable rows. NVRAM / boot-arg navi48-vrr=0 = none.
static bool dp2_vrr_range(n48vrredid::Range *r) {
	static uint32_t gate = 0;   // 0 unread, 1 on, 2 off
	if (!gate) { uint32_t v = 1; gate = (PE_parse_boot_argn("navi48-vrr", &v, sizeof(v)) && v == 0u) ? 2u : 1u; }
	return gate == 1u && n48vrredid::edid_range(gSnap[1].edid, gSnap[1].edidLen, r);
}
static bool dp2_vrr_row_ok(const N48DispMode4 &m, const n48vrredid::Range &r) {
	const uint32_t hz = (m.refresh1616 + 0x8000u) >> 16;
	return m.id != 0u && m.id < n48vrredid::kRowBit && m.htotal && m.vtotal && m.pixHz && n48vrredid::copy_rate(hz, r) &&
	       n48vrredid::extension(m.pixHz, m.htotal, m.vtotal, r.minHz) != 0u;
}
// The k-th Variable row (k counts from 0), or false.
static bool dp2_vrr_row(void *nub, uint32_t k, N48DispMode4 *out, uint32_t *fixedCount) {
	n48vrredid::Range r{};
	uint32_t ord = 0;
	N48DispMode4 m{};
	while (ord < N48_DISP_MODES4_MAX && op4_mode_at_fixed(nub, ord, &m) == 0) ++ord;
	if (fixedCount) *fixedCount = ord;
	if (!dp2_vrr_range(&r)) return false;
	for (uint32_t i = 0; i < ord; ++i) {
		if (op4_mode_at_fixed(nub, i, &m) != 0 || !dp2_vrr_row_ok(m, r)) continue;
		if (k-- != 0u) continue;
		*out = m; out->id = m.id | n48vrredid::kRowBit; out->flags = N48_DM4_VALID | N48_DM4_VRR | ((r.minHz & 0xffu) << 16);
		return true;
	}
	return false;
}
// Is `fixedId` a row with a Variable copy? (minHz out)
static bool dp2_vrr_has(void *nub, uint32_t fixedId, uint32_t *minHz) {
	N48DispMode4 m{};
	for (uint32_t k = 0; k < N48_DISP_MODES4_MAX; ++k) {
		if (!dp2_vrr_row(nub, k, &m, nullptr)) return false;
		if ((m.id & ~n48vrredid::kRowBit) == fixedId) { if (minHz) *minHz = N48_DM4_VRR_MIN(m.flags); return true; }
	}
	return false;
}
static int op4_mode_at_vrr(void *nub, uint32_t ordinal, N48DispMode4 *out) {
	const int rc = op4_mode_at_fixed(nub, ordinal, out);
	if (rc != 1 || !out) return rc;
	const uint32_t seq = n48dcn::dp2LiveSeq();
	if (seq & 1u) return -1;
	uint32_t fixed = 0;
	N48DispMode4 v{};
	if (!dp2_vrr_row(nub, 0u, &v, &fixed) || ordinal < fixed) return rc;
	const bool have = dp2_vrr_row(nub, ordinal - fixed, out, nullptr);
	if (n48dcn::dp2LiveSeq() != seq) return -1;
	return have ? 0 : 1;
}
// Option 4 (4b): after the fixed and Variable rows, the 4K's 120 / 144 / 160 Hz rows of the engine (only while it serves this display). They
// are the LAST rows of this layer, so the HDR layer's twins of them are the last rows of all and end the list (no HDR twin of an engine row).
static int op4_mode_at_base(void *nub, uint32_t ordinal, N48DispMode4 *out) {
	const int rc = op4_mode_at_vrr(nub, ordinal, out);
	if (rc != 1 || !out || !dp2_nub(nub)) return rc;
	uint32_t n = 0;
	N48DispMode4 m{};
	while (n < N48_DISP_MODES4_MAX && op4_mode_at_vrr(nub, n, &m) == 0) ++n;
	if (ordinal < n) return rc;
	return n48dcn::dp2EngineRow(&gSnap[1], ordinal - n, out) ? 0 : 1;
}
static int op4_set_mode_base(void *nub, uint32_t mode, uint32_t *now) {
	const bool vrr = (mode & n48vrredid::kRowBit) != 0u;
	const uint32_t fixed = mode & ~n48vrredid::kRowBit;
	uint32_t minHz = 0;
	if (vrr && (!dp2_nub(nub) || !dp2_vrr_has(nub, fixed, &minHz))) {
		FBLOG("second DisplayPort display: Variable mode %#x REFUSED (no such row)", mode);
		if (now) { uint32_t fl = 0; if (op4_mode_state_fixed(nub, now, &fl) != 0) *now = 0; }
		return (now && *now) ? N48_SMR_REFUSED : N48_SMR_FAILED;
	}
	const int rc = op4_set_mode_fixed(nub, fixed, now);
	if (rc == N48_SMR_OK) {
		n48dcn::dp2VrrWant(vrr, minHz, n48dp2m::rate_of(fixed));
		if (vrr && now && *now == fixed) *now = mode;
	}
	return rc;
}
static int op4_mode_state_base(void *nub, uint32_t *now, uint32_t *flags) {
	const int rc = op4_mode_state_fixed(nub, now, flags);
	if (rc == 0 && now && *now && n48dcn::dp2VrrWanted() && dp2_vrr_has(nub, *now, nullptr)) *now |= n48vrredid::kRowBit;   // What macOS selected
	return rc;
}
// ---- 0.1.154: HDR10 twin rows of the second DisplayPort display ------------------------------------------------------------------------------------------------------------------------------
// When the display's EDID says DisplayPort and has the HDR static metadata block with ST 2084 (RDNA4FB's rule, Navi48HdrEdid.h) and the aux kext answers twins
// (N48_DTR_AUX_HDR), every row above (fixed and Variable) gets a copy after them: id | N48_DM4_HDR_ID, flags | N48_DM4_HDR. CoreDisplay offers HDR when the current
// mode has such a twin with an equal timing (aux 0.0.24 answers both). Selecting one selects its row (the same engine call) and records the wish with the packet built
// from this EDID (n48dcn::dp2HdrWant); the VRR tick sends it while the link is stable (dcn/navi48_dp2_hdr.inc). NVRAM / boot-arg navi48-hdr2=0 = no twins.
static bool dp2_hdr_rows(void *nub) {
	static uint32_t gate = 0;   // 0 unread, 1 on, 2 off
	if (!gate) { uint32_t v = 1; gate = (PE_parse_boot_argn("navi48-hdr2", &v, sizeof(v)) && v == 0u) ? 2u : 1u; }
	return gate == 1u && __atomic_load_n(&gAuxHdr, __ATOMIC_ACQUIRE) != 0u && dp2_nub(nub) && n48hdredid::dp_hdr10(gSnap[1].edid, gSnap[1].edidLen);
}
static bool dp2_hdr_sdp(uint8_t sdp[n48dphdr::SdpBytes]) {
	const n48hdredid::Sink k = n48hdredid::parse(gSnap[1].edid, gSnap[1].edidLen);
	n48dphdr::Meta meta{};
	if (!k.hdr || !k.pq || !n48dphdr::meta_from_edid(gSnap[1].edid, n48hdredid::max_nits(k.maxLum), n48hdredid::max_nits(k.maxAvg), k.minLum, &meta)) return false;
	n48dphdr::build(meta, sdp);
	return n48dphdr::sdp_ok(sdp);
}
int op4_mode_at(void *nub, uint32_t ordinal, N48DispMode4 *out) {
	const int rc = op4_mode_at_base(nub, ordinal, out);
	if (rc != 1 || !out || !dp2_hdr_rows(nub)) return rc;
	const uint32_t seq = n48dcn::dp2LiveSeq();
	if (seq & 1u) return -1;
	uint32_t n = 0;
	N48DispMode4 m{};
	while (n < N48_DISP_MODES4_MAX && op4_mode_at_base(nub, n, &m) == 0) ++n;
	if (ordinal < n || ordinal - n >= n) return rc;
	const int r2 = op4_mode_at_base(nub, ordinal - n, out);
	if (n48dcn::dp2LiveSeq() != seq) return -1;
	if (r2 != 0) return r2;
	if (n48e2r::is_engine(n48dp2m::rate_of(out->id))) return 1;   // option 4 (4b): no HDR twin of an engine row, at any drawing size (they are the last: the list ends)
	out->id |= N48_DM4_HDR_ID;
	out->flags = (out->flags & ~(N48_DM4_SAFE | N48_DM4_DEFAULT)) | N48_DM4_HDR;
	return 0;
}
int op4_set_mode(void *nub, uint32_t mode, uint32_t *now) {
	const bool hdr = (mode & N48_DM4_HDR_ID) != 0u;
	const uint32_t base = mode & ~N48_DM4_HDR_ID;
	uint8_t sdp[n48dphdr::SdpBytes] = {};
	if (hdr && (!dp2_hdr_rows(nub) || !dp2_hdr_sdp(sdp) || n48e2r::is_engine(n48dp2m::rate_of(base)))) {
		FBLOG("second DisplayPort display: HDR10 mode %#x REFUSED (no HDR10 rows for this display)", mode);
		if (now) { uint32_t fl = 0; if (op4_mode_state_base(nub, now, &fl) != 0) *now = 0; }
		return (now && *now) ? N48_SMR_REFUSED : N48_SMR_FAILED;
	}
	const int rc = op4_set_mode_base(nub, base, now);
	if (rc == N48_SMR_OK) {
		n48dcn::dp2HdrWant(hdr, hdr ? sdp : nullptr);
		if (hdr && now && *now == base) *now = mode;
	}
	return rc;
}
int op4_mode_state(void *nub, uint32_t *now, uint32_t *flags) {
	const int rc = op4_mode_state_base(nub, now, flags);
	if (rc == 0 && now && *now && n48dcn::dp2HdrWanted() && dp2_hdr_rows(nub)) *now |= N48_DM4_HDR_ID;
	return rc;
}
int op4_edid_block(void *nub, uint32_t block, uint8_t *out128) { (void)nub; (void)block; (void)out128; return -1; }      // the engine keeps two blocks today; the snapshot holds both
// ---- 917 (live swap, stage L2): ABI 5. conn_state: the generation and N48_DCS_ONLINE as the hot-plug watcher last set them. watch: the aux framebuffer's callback.
int op5_conn_state(void *nub, uint32_t *generation, uint32_t *flags) {
	if (!dp2_nub(nub) || !generation || !flags) return -1;
	*flags = __atomic_load_n(&gConnFlags, __ATOMIC_ACQUIRE);
	*generation = __atomic_load_n(&gConnGen, __ATOMIC_ACQUIRE);
	return 0;
}
int op5_watch(void *nub, N48DispWatchFn fn, void *ctx) {
	if (nub == nullptr || nub != (void *)gNub[1]) return -1;
	ensure_watch_lock();
	if (!gWatchLock) return -1;
	IOLockLock(gWatchLock);
	gWatchFn = fn; gWatchCtx = ctx;
	__atomic_store_n(&gWatched, fn ? 1u : 0u, __ATOMIC_RELEASE);
	IOLockUnlock(gWatchLock);
	FBLOG("second DisplayPort display: the aux framebuffer %s its connect-change watcher (ABI 5)", fn ? "registered" : "withdrew");
	return 0;
}
// The hardware cursor of the second DisplayPort display (dcn/navi48_dp2_cursor.inc); only this nub's, only this table's
int op6_cursor(void *nub, const N48DispCursor *c) {
	if (!dp2_nub(nub) || !c) return -1;
	return n48dcn::dp2Cursor(c);
}
const N48DispOps4 gDp2Ops4 = {
	N48_DISP_OPS4_MAGIC, N48_DISP_ABI5, (uint32_t)sizeof(N48DispOps4), 917u, N48_DISP4_FLAG_CURSOR, 0u,
	op_snapshot, op_power, op_trace, op4_mode_at, op4_set_mode, op4_mode_state, op4_edid_block, op5_conn_state, op5_watch, op6_cursor
};

#include "dcn/navi48_hdmic_hidpi.inc"   // HDMI second monitors (RX 9060 XT PHY C, RX 9070 XT monitor B): drawing sizes (HiDPI)
// HDMI40-BEGIN
#include "dcn/navi48_hdmiedid_nub.inc"

// HDMI40-END
// RDNA4FB's "EDID,DDC<line>" property (the monitor B: EDID,DDC3, the monitor A: EDID,DDC2): the framebuffer child of OUR PCI function that carries Console,* (the node scanout_geometry in Navi48Bringup.cpp finds) publishes it as 128 bytes of OSData.
bool rdna4fb_edid_prop(const char *name, uint8_t out[128]) {
	IOService *pci = navi48_bringup_pci();
	if (!pci || !name) return false;
	bool found = false;
	if (OSIterator *it = pci->getChildIterator(gIOServicePlane)) {
		while (OSObject *o = it->getNextObject()) {
			IOService *svc = OSDynamicCast(IOService, o);
			if (!svc || !svc->metaCast("IOFramebuffer")) continue;
			OSData *d = OSDynamicCast(OSData, svc->getProperty(name));
			if (d && d->getLength() == 128u && d->getBytesNoCopy()) { memcpy(out, d->getBytesNoCopy(), 128u); found = true; break; }
		}
		it->release();
	}
	return found;
}
}  // namespace

// ---- 917 (live swap, stage L2): what the hot-plug watcher (dcn/navi48_dp2_live.inc) uses
bool n48fb_dp2_watched(void) { return __atomic_load_n(&gWatched, __ATOMIC_ACQUIRE) != 0u; }
bool n48fb_dp2_power_on(void) { return __atomic_load_n(&gDp2Power, __ATOMIC_ACQUIRE) >= 2u; }
void n48fb_dp2_notify(uint32_t generation, uint32_t flags) {
	__atomic_store_n(&gConnFlags, flags, __ATOMIC_RELEASE);
	__atomic_store_n(&gConnGen, generation, __ATOMIC_RELEASE);
	if (!gWatchLock) return;
	IOLockLock(gWatchLock);
	if (gWatchFn) gWatchFn(gWatchCtx, generation);      // the aux framebuffer only raises IOFramebuffer's connect-change interrupt here (an event-source signal: it does not block)
	IOLockUnlock(gWatchLock);
}
void n48fb_dp2_snap_update(const uint8_t edid[256], uint32_t edidLen, uint32_t refresh1616, uint64_t pixHz) {
	if (!edid || (edidLen != 128u && edidLen != 256u) || __atomic_load_n(&gHaveSnap[1], __ATOMIC_ACQUIRE) == 0u) return;
	memcpy(gSnap[1].edid, edid, 256u);
	gSnap[1].edidLen = edidLen; gSnap[1].refresh1616 = refresh1616; gSnap[1].pixHz = pixHz;
	n48dcn::dp2HdrWant(false, nullptr);   // Another display starts in SDR (macOS selects its HDR10 row again if it wants)
	FBLOG("second DisplayPort display: the snapshot now carries another display (EDID %u bytes, mode 1 refresh %#x, %llu Hz pixel clock); the plane is unchanged", edidLen, refresh1616, (unsigned long long)pixHz);
}
bool n48fb_nub_exists_idx(uint32_t index) { return index >= 1u && index <= kNubs && __atomic_load_n(&gExists[index - 1u], __ATOMIC_ACQUIRE) != 0u; }      // The nub of ONE display index
bool n48fb_nub_exists(void) { return n48fb_nub_exists_idx(N48_DISP_INDEX) || n48fb_nub_exists_idx(N48_DISPA_INDEX); }                                         // ANY display nub (the interlocks: pipeadopt, pipearm 1, the Metal publish)

// ---- the verb ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
uint32_t Navi48DisplayNub::publishVerb(Navi48Bringup *owner, uint64_t arg, uint64_t *out, unsigned count) {
	(void)owner;
	if (!out || count < 13u) return n48fb::kBadArg;
	for (unsigned i = 0; i < count; i++) out[i] = 0u;
	ensure_lock();
	if (!gLock) { out[0] = n48fb::kPublishFailed; return n48fb::kPublishFailed; }
	IOLockLock(gLock);
	uint32_t st;
	Navi48DisplayNub *nub = nullptr;
	// The argument is the disp2 INSTANCE; ONE table (n48disp_geom_for_index) gives its display index, OTG, DDC line and mode. A bad argument leaves index 0 / no geometry and is refused by pre_verdict before anything is used.
	const uint32_t inst = n48fb::inst_of_arg(arg), index = n48fb::index_of_arg(arg);
	N48DispGeom geom;
	bzero(&geom, sizeof geom);
	const bool haveGeom = n48disp_geom_for_index(index, &geom) != 0;
	// 871 (S3c step 1): instance 1's mode is its pipe's geometry (today the table's 1920x1080@60, value for value); the aperture check, the snapshot and the log below read this row
	if (haveGeom && inst == N48D2_INST_MONA) n48fbg::row_apply(&geom, *n48dcn::dp2Geom());
	do {
		// ---- phase 1: software facts only (no register is read)
		n48dcn::FbView v;
		bzero(&v, sizeof v);
		n48dcn::fbView(&v, inst);
		n48fb::Pre pre;
		bzero(&pre, sizeof pre);
		pre.argOk = n48fb::arg_ok(arg) && haveGeom;
		pre.latched = fb2_latched_on();
		pre.nubExists = n48fb_nub_exists_idx(index);                      // THIS index's nub: publishing the monitor B never blocks the monitor A and the reverse
		pre.held = v.held; pre.pinned = v.pinned; pre.devOk = v.devOk;
		pre.pipeAdopted = n48disp_pipe_adopted();
		pre.wsOpen = amdgpu::n1c_ws_is_open();
		pre.metalNub = n48metal_nub_published();                         // The Metal nub (and the accelerator behind it) was published earlier this boot
		pre.m6 = n48m6_latched_on();                                     // (M6 Stage 1a, R2) under navi48-m6 the three interlocks above are lifted (the routing guard replaces them)
		st = n48fb::pre_verdict(pre);
		FBLOG("fbpublish %llu (instance %u -> display index %u, OTG%u, DDC line %u): arg %d latched %d nub %d held %d pinned %d dev %d pipe-adopted %d ws-open %d metal-nub %d -> %u (%s)", (unsigned long long)arg, inst, index, geom.otg, geom.ddcLine,
		      (int)pre.argOk, (int)pre.latched, (int)pre.nubExists, (int)pre.held, (int)pre.pinned, (int)pre.devOk, (int)pre.pipeAdopted, (int)pre.wsOpen, (int)pre.metalNub, st, n48fb::status_name(st));
		if (st != n48fb::kOk) break;
		// ---- phase 2a: the plane's live gates (READS ONLY), before the DDC engine is touched
		uint32_t holdBad = 0xFFFFFFFFu, gates[N48D2_GATES];
		for (uint32_t i = 0; i < N48D2_GATES; i++) gates[i] = 0u;
		const uint32_t ls = n48dcn::fbLive(inst, &holdBad, gates);
		if (ls == N48D2_BUSY) { st = n48fb::kBusy; break; }
		if (ls != N48D2_OK) { st = n48fb::kNoDevice; break; }
		out[10] = ((uint64_t)(gates[N48D2_GT_EARLY_HI] & 0xFFFFu) << 32) | gates[N48D2_GT_EARLY_LO];
		out[11] = (uint64_t)gates[N48D2_GT_HUBP_CNTL] | ((uint64_t)gates[N48D2_GT_FLIP_CTL] << 32);
		out[12] = (uint64_t)gates[N48D2_GT_VMFAULT] | ((uint64_t)holdBad << 32);
		FBLOG("fbpublish: live gates (instance %u): EARLIEST_INUSE %#llx (A %#llx) HUBP<inst>_DCHUBP_CNTL %#010x FLIP_CONTROL %#010x DCN_VM_FAULT_STATUS %#010x -> hold verdict %#x", inst, (unsigned long long)out[10], (unsigned long long)v.mc[0],
		      gates[N48D2_GT_HUBP_CNTL], gates[N48D2_GT_FLIP_CTL], gates[N48D2_GT_VMFAULT], holdBad);
		st = n48fb::live_verdict(holdBad);
		if (st != n48fb::kOk) break;
		// ---- phase 2b: the display's EDID (blocks 0 and 1, its DDC line) and RDNA4FB's EDID,DDC<line> property
		uint8_t edid[256];
		uint8_t *const prop = gPropScratch;
		bzero(prop, 128u);
		// (C3 M-B2) instance 1 over the second DisplayPort link has no DDC (I2C) line. Block 0 is the framebuffer driver's own AUX read
		// (EDID,AUX2); the extension block is NOT read (this kext's AUX engine is native-only): it is published as a ONE-block EDID (extension
		// count 0, checksum adjusted, block 1 zero). The comparison with the property covers the 126 bytes before those two.
		const bool dpSrc = index == N48_DISPA_INDEX && n48dcn::dp2LinkUp();
		static const char *const kAuxKey[3] = { "EDID,AUX0", "EDID,AUX1", "EDID,AUX2" };      // 866: the connector the second link was brought up on
		const uint32_t ddcL = (index == N48_DISP_INDEX && ::n48d2_monb_on_c) ? 2u : geom.ddcLine;      // local 3display: instance 2 on PHY C reads DDC line 2
		const char *const propName = dpSrc ? kAuxKey[n48dcn::dp2Connector() < 3u ? n48dcn::dp2Connector() : 2u] : n48fb::edid_prop_name(ddcL);
		uint32_t es;
		bool dpFull = false;
		// hp1 (live hot-plug, stage P1): the slot came up WITHOUT a display (op UPIDLE). There is no EDID to read or to compare: the snapshot carries the stand-in
		// block (n48dp2i::idle_edid over the raster the pipe scans) and the aux framebuffer is told OFFLINE from its start; the first display's adoption replaces both.
		const bool idleSrc = dpSrc && n48dcn::dp2IdleSlot();
		if (idleSrc) {
			bzero(edid, sizeof edid);
			n48dp2i::idle_edid(n48dp2r::kBootTiming, edid);
			memcpy(prop, edid, 128u);
			es = (uint32_t)N48DR_OK;
		} else if (dpSrc) {
			bzero(edid, sizeof edid);
			es = rdna4fb_edid_prop(propName, prop) ? (uint32_t)N48DR_OK : (uint32_t)N48DR_NO_DEVICE;
			if (es == N48DR_OK) {
				// 863 (S2): the display's REAL first two blocks when the link read them over AUX2 (block 0 then equals the property byte for
				// byte, unless the display announces more than one extension: only one is carried, so the count becomes 1). Otherwise 858's
				// one-block form.
				if (n48dcn::dp2Edid256(edid)) { dpFull = edid[126] == 1u; if (!dpFull) { edid[127] = (uint8_t)(edid[127] + edid[126] - 1u); edid[126] = 1u; } }
				else { memcpy(edid, prop, 128u); edid[127] = (uint8_t)(edid[127] + edid[126]); edid[126] = 0u; }
			}
		} else es = n48dcn::fbEdid(ddcL, edid);
		if (es == N48DR_BUSY) { st = n48fb::kBusy; break; }
		n48fb::Data d;
		bzero(&d, sizeof d);
		d.edidStatus = es;
		d.block0Sum = n48disp_edid_sum_ok(edid); d.block0Hdr = n48disp_edid_header_ok(edid); d.block1Sum = n48disp_edid_sum_ok(edid + 128);
		d.propPresent = idleSrc || rdna4fb_edid_prop(propName, prop);      // hp1: the idle slot has no display, hence no property (prop = the stand-in block)
		d.block0EqProp = d.propPresent && memcmp(edid, prop, (dpSrc && !dpFull) ? 126u : 128u) == 0;
		// local patch v17: RDNA4FB read the DP2 sink in standby (its scaler's stand-in EDID, Novatek 3a d4); the link's EDID is the monitor's own (NVRAM navi48-dp2edid)
		if (dpSrc && !idleSrc && d.propPresent && !d.block0EqProp && prop[8] == 0x3au && prop[9] == 0xd4u && !(edid[8] == 0x3au && edid[9] == 0xd4u)) {
			d.block0EqProp = true;
			FBLOG("fbpublish: RDNA4FB's %s is the sink's standby stand-in; the link's own EDID is published instead - local patch v17", propName);
		}
		// local patch v18: two identical monitors give byte-identical EDIDs (same vendor, product AND serial), so macOS takes them for one display and
		// mirrors them. The second display's serial gets its top byte flipped (checksum fixed) whenever its block 0 equals the main display's.
		if (dpSrc && !idleSrc && d.block0EqProp) {
			uint8_t m[128];
			if (rdna4fb_edid_prop("EDID,AUX0", m) && memcmp(edid, m, 126u) == 0) {      // v18b: 126 - byte 126 (the extension count) was rewritten above, 127 follows it
				edid[15] ^= 0x80u;
				uint8_t sum = 0; for (unsigned i = 0; i < 127u; ++i) sum = (uint8_t)(sum + edid[i]);
				edid[127] = (uint8_t)(0u - sum);
				FBLOG("fbpublish: the second display's EDID equals the main display's; its serial is made distinct for macOS - local patch v18");
			}
		}
// HDMI40-BEGIN
		if (index == N48_DISP_INDEX && n48dcn::hdmiEdidOn())
			d.block0EqProp = d.propPresent && n48dcn::hdmiEdidMatchesBase(prop);
// HDMI40-END
		// The HDMI row lists rows of other sizes on instance 1 (the RX 9060 XT's monitor on PHY C; the RX 9070 XT's HDMI row since 0.1.105): the aux
		// framebuffer takes such a row as an ordinary one only when its frame fits the aperture it was told (n48disp_mode4_ok), and it was told one frame of the
		// plane's size, so every larger row was dropped (4 Dec 2026, 0.1.107: 7 of 9). The aperture is the plane's buffer A: its real length is told when it lies in BAR0.
		if (haveGeom && inst == N48D2_INST_MONA) {
			const uint64_t big = n48dcn::dp2AperBytes();
			const uint64_t len = n48hdmic::aper_len(geom.aperLen, big, big != 0u && n48fb::aperture_ok_len(v.bar0Phys, v.bar0Size, v.offA, big) && n48fb::len_in_alloc(big, v.bufBytes));
			if (big != 0u) FBLOG("fbpublish: instance 1 lists rows of other sizes: aperture length %llu bytes (one frame %llu, the buffer %llu)%s", (unsigned long long)len, (unsigned long long)geom.aperLen,
			                     (unsigned long long)big, len == geom.aperLen ? ": the buffer does not lie inside BAR0, the larger rows are not offered" : "");
			geom.aperLen = len;
		}
		d.apertureOk = n48fb::aperture_ok_len(v.bar0Phys, v.bar0Size, v.offA, geom.aperLen) && n48fb::len_in_alloc(geom.aperLen, v.bufBytes);
		out[9] = (uint64_t)d.block0Sum | ((uint64_t)d.block0Hdr << 1) | ((uint64_t)d.block1Sum << 2) | ((uint64_t)d.propPresent << 3) | ((uint64_t)d.block0EqProp << 4) | ((uint64_t)d.apertureOk << 5) | ((uint64_t)es << 8);
		FBLOG("fbpublish: EDID read status %u (%s); block 0 checksum %d header %d, block 1 checksum %d; RDNA4FB %s %s, block 0 %s it; aperture BAR0 phys %#llx + offset %#llx (BAR0 size %#llx, %llu bytes, plane buffer %llu bytes) %s",
		      es, n48dr_status_name(es), (int)d.block0Sum, (int)d.block0Hdr, (int)d.block1Sum, propName, d.propPresent ? "present" : "MISSING", d.block0EqProp ? "EQUALS" : "DIFFERS from",
		      (unsigned long long)v.bar0Phys, (unsigned long long)v.offA, (unsigned long long)v.bar0Size, (unsigned long long)geom.aperLen, (unsigned long long)v.bufBytes, d.apertureOk ? "ok" : "REFUSED");
		st = n48fb::data_verdict(d);
		if (st != n48fb::kOk) break;
		// ---- the snapshot, judged before the nub exists
		N48DispSnap snap;
		n48fb::snap_build_idx(&snap, index, v.bar0Phys, v.offA, v.mc[0], v.mc[1], edid);
		n48fbg::snap_apply(&snap, geom);
		const uint32_t sv = n48fbg::snap_verdict(&snap, geom);
		if (sv != N48_DSV_OK) { FBLOG("fbpublish: the snapshot failed validation (verdict %u)", sv); st = n48fb::kSnapshot; break; }
// HDMI40-BEGIN
		if (index == N48_DISP_INDEX && n48dcn::hdmiEdidOn()) snap.edidLen = edid[126] ? 256u : 128u;
// HDMI40-END
		// ---- publish: the nub is created, the snapshot stored BEFORE registration (the aux kext reads it in start), the nub attached to the GPU's PCI device
		const unsigned slot = index - 1u;
		IOService *pci = navi48_bringup_pci();
		OSDictionary *props = OSDictionary::withCapacity(3);
		nub = OSTypeAlloc(Navi48DisplayNub);
		st = n48fb::kPublishFailed;
		if (pci && props && nub && nub->init(props)) {
			OSNumber *idx = OSNumber::withNumber((uint64_t)index, 32);
			OSNumber *abi = OSNumber::withNumber((uint64_t)N48_DISP_ABI, 32);
			if (idx && abi) {
				nub->setProperty(N48_DISP_INDEX_KEY, idx);
				nub->setProperty("Navi48,DisplayABI", abi);
// HDMI42-BEGIN
                if (index == N48_DISP_INDEX && n48dcn::hdmiEdidOn())
                    nub->setProperty("Navi48,HdmiRate", "922 checkpoint mode=1 measured=not-sampled backend=unavailable; alternate rates refused");
// HDMI42-END
// HDMI44-BEGIN
                if (index == N48_DISP_INDEX && n48dcn::hdmiEdidOn())
                    hdmi_rate44_status(nub,snap,1u,N48_SMR_OK,false);
// HDMI44-END
				if (idleSrc) {      // hp1: what conn_state answers from the aux framebuffer's start: generation 1, OFFLINE
					__atomic_store_n(&gConnFlags, 0u, __ATOMIC_RELEASE); __atomic_store_n(&gConnGen, 1u, __ATOMIC_RELEASE);
					FBLOG("second DisplayPort display: the slot has NO display yet: stand-in EDID, published OFFLINE (generation 1); the first display on a free DisplayPort connector is adopted by the hot-plug watcher");
				}
				gSnap[slot] = snap;
				__atomic_store_n(&gHaveSnap[slot], 1u, __ATOMIC_RELEASE);
				if (nub->attach(pci)) {
					if(index==1 && n48dcn::hdmiTrial144Enabled() && owner && owner->getProvider()) {
						owner->retain(); owner->getProvider()->retain(); gTrialLifetimeHeld=true;
					}
					gNub[slot] = nub;                                                 // our reference (from alloc) is kept for the rest of the boot
					__atomic_store_n(&gExists[slot], 1u, __ATOMIC_RELEASE);
					st = n48fb::kOk;
				} else __atomic_store_n(&gHaveSnap[slot], 0u, __ATOMIC_RELEASE);
			}
			if (idx) idx->release();
			if (abi) abi->release();
		}
		if (props) props->release();
		if (st != n48fb::kOk) break;
		out[1] = nub->getRegistryEntryID();
		out[2] = snap.aperPhys; out[3] = snap.aperLen; out[4] = snap.mcA; out[5] = snap.mcB;
		out[6] = (uint64_t)snap.w | ((uint64_t)snap.h << 16) | ((uint64_t)snap.index << 32);
		out[7] = (uint64_t)snap.refresh1616 | ((uint64_t)snap.edidLen << 32);
		out[8] = snap.pixHz;
		nub->retain();                                                                // held across registerService(): see below
	} while (false);
	if (st != n48fb::kOk) {
		IOLockUnlock(gLock);
		if (nub && !n48fb_nub_exists_idx(index)) nub->release();                     // a failed publish: AFTER the unlock
		out[0] = st;
		FBLOG("fbpublish %llu: REFUSED / FAILED: %s", (unsigned long long)arg, n48fb::status_name(st));
		return st;
	}
	IOLockUnlock(gLock);
	FBLOG("fbpublish: nub published (id %llu), Navi48DisplayIndex %u (instance %u), aperture %#llx + %#llx, A %#llx B %#llx, %ux%u refresh %#x: the aux framebuffer may now match it",
	      (unsigned long long)out[1], index, inst, (unsigned long long)out[2], (unsigned long long)out[3], (unsigned long long)out[4], (unsigned long long)out[5], geom.w, geom.h, (unsigned)geom.refresh1616);
	nub->registerService();                                                           // outside the lock: matching runs the aux kext's start, which calls the ops
	nub->release();                                                                   // the extra reference taken above
	// local patch (m6-routing E): the display becomes usable now if its link is live (HDMI: lit by the stage before this publish; DP2: only if its link is up,
	// else when the hot-plug watcher's relink makes it live)
	if (inst == 2u) n48disp_arrival(2u, "published, HDMI lit");
	else if (inst == 1u && n48dcn::dp2LinkLive()) n48disp_arrival(1u, "published with a live DP2 link");
	out[0] = n48fb::kOk;
	return n48fb::kOk;
}

IOService *Navi48DisplayNub::framebufferOf(uint32_t index) {
	if (index < 1u || index > kNubs || !gLock) return nullptr;
	IOLockLock(gLock);
	Navi48DisplayNub *nub = gNub[index - 1u];
	if (nub) nub->retain();
	IOLockUnlock(gLock);
	if (!nub) return nullptr;
	IOService *found = nullptr;
	if (OSIterator *it = nub->getChildIterator(gIOServicePlane)) {
		while (OSObject *o = it->getNextObject()) {
			IOService *svc = OSDynamicCast(IOService, o);
			const OSMetaClass *mc = svc ? svc->getMetaClass() : nullptr;
			const char *cn = mc ? mc->getClassName() : nullptr;
			if (cn && strcmp(cn, "Navi48Framebuffer") == 0 && svc->metaCast("IOFramebuffer")) { found = svc; found->retain(); break; }      // the aux class of BOTH personalities
		}
		it->release();
	}
	nub->release();
	return found;
}

IOService *Navi48DisplayNub::published() { return gNub[0] ? gNub[0] : gNub[1]; }      // The first published nub (the monitor B's, else the monitor A's); NOT retained

void Navi48DisplayNub::shutdown() {
	if (!gLock) return;
	for (unsigned i = 0; i < kNubs; i++) {
		IOLockLock(gLock);
		Navi48DisplayNub *nub = gNub[i];
		gNub[i] = nullptr;
		IOLockUnlock(gLock);
		if (nub) { nub->terminate(); nub->release(); FBLOG("display nub (index %u) terminated at kext stop", i + 1u); }
	}
}

IOReturn Navi48DisplayNub::callPlatformFunction(const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2, void *param3, void *param4) {
	if (functionName && functionName->isEqualTo(N48_DISP_FN_SYMBOL4)) {      // 865: only the second DisplayPort display has an ABI-4 table; every other nub answers "unsupported" (the aux then asks the old symbol)
		if (!param1) return kIOReturnBadArgument;
		if (hdmic_hidpi_nub((void *)this)) { *(const N48DispOps4 **)param1 = &gHdmicOps4; FBLOG("HDMI second display: ABI-4 table with drawing sizes (HiDPI) handed to the aux framebuffer"); return kIOReturnSuccess; }   // 0.1.105
// HDMI40-BEGIN
		if (hdmi_edid_nub((void *)this)) { *(const N48DispOps4 **)param1 = &gHdmiEdidOps; return kIOReturnSuccess; }
// HDMI40-END
		if (!dp2_nub((void *)this)) return kIOReturnUnsupported;
		*(const N48DispOps4 **)param1 = &gDp2Ops4;
		return kIOReturnSuccess;
	}
	if (functionName && functionName->isEqualTo(N48_DISP_FN_SYMBOL)) {
		if (!param1) return kIOReturnBadArgument;
		*(const N48DispOps **)param1 = (this==gNub[0]&&gTrialLifetimeHeld&&n48dcn::hdmiTrial144Enabled())?(n48dcn::hdmiTrialMode()==5?&gRatesOps:n48dcn::hdmiTrialMode()==4?&gTrial165Ops:&gTrialOps):&gDispOps;
		return kIOReturnSuccess;
	}
	return super::callPlatformFunction(functionName, waitForFunction, param1, param2, param3, param4);
}

void Navi48DisplayNub::free() {
	for (unsigned i = 0; i < kNubs; i++) if (gNub[i] == this) gNub[i] = nullptr;      // gExists[i] stays 1: no re-publish of that index this boot, and the interlocks stay on
	super::free();
}
