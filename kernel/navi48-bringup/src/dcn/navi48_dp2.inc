// roadmap-4k160 844 (C3, milestone M-A): a SECOND DisplayPort link from scratch (Navi48Dp2ABI.h, navi48_dp2_pure.h).
// Connector 2 (PHY C / DIG2 / DP2 / AUX2 / HPD2, DDC pad 3) driven from pipe 1 (OTG1 + the DPG test pattern that `disp2 timing` sets up).
// The firmware never lights a second DisplayPort output (c0/SONUC-C0.md, measurements C and E), so every step is ours:
//   pad -> sink capabilities over AUX2 -> pixel clock (DP DTO 1) -> OTG1 timing + pattern (the existing disp2 flow) -> encoder route and clocks
//   -> transmitter ENABLE (firmware command, REAL PHY 2) -> sink link configuration -> link training -> training exit -> stream attributes -> unblank.
// What it never touches: pipe 0 / OTG0 / the 4K monitor's encoder, pipe 2 / OTG2 / the HDMI encoder, global clocks, the SMU.
// 853: single flight with the 4K transitions through THEIR flag (gDpLtBusy): a 4K rate change is refused while an op of this file runs and the reverse.
// The firmware-command flag (gDmBusy) is taken when it is free; while the 4K is live at a high rate (or came back from one) its idle transport keeps
// that flag for the whole period, so the op BORROWS the idle ring instead (ring_owner below) and hands the moved ring pointers back when it is done:
// the transport's later return / rate change checks its cached pointers against the hardware and would refuse a ring someone else moved.
// A failure stops where it is, reports the step, and `down` is the cleanup (nothing is retried automatically).
namespace dp2e {
using namespace n48dp2;
volatile uint32_t gBusy = 0;
uint32_t gUp = 0;            // 1 after a completed `up`
uint32_t gLinkKhz = 0;       // 864: the link rate `up` trained (what the rate changes of navi48_dp2_rate.inc may fill)
// 866 (hot-plug): the connector is a run-time value. gConnReal = the card's own connector number; R = every per-connector register for the number the
// accessors take (the main display's connector exchange maps it back); set together by set_connector, only under gBusy.
uint32_t gConnReal = kConnector;
Regs R = regs(kConnector);
uint32_t gLinkLive = 0;      // 1 while the link is trained and the stream runs (gUp stays 1 across an unplug: pipe 1 and its plane keep running)
uint32_t gRateMode = 1u;     // what the second display is verified to scan: 1 = 60 Hz (as the link came up), 2 / 3 / 4 = 120 / 144 / 165 Hz, 0 = unknown (navi48_dp2_rate.inc)
// 876 (live swap, stage L1): the display on the link now, against the one read at boot (n48dp2m::swap_plan). gSinkMask: the table rows it lists; gSwapWant: the mode the
// watcher changes to once the link is live; gSwapBefore: the mode to restore when the boot display returns; gFakeSink: the test switch (ops FAKEON / FAKEOFF).
uint32_t gSinkMask = n48dp2m::kMaskAll, gSinkState = 0, gSwapWant = 0, gSwapBefore = 0, gFakeSink = 0;
// 877 (H-B): the main display's move to another connector (navi48_mainmove.inc). gMainHp: the watcher acts by itself (ops MAINHPON / MAINHPOFF; off at boot in this build);
// gMainMoves: moves done; gMainMoveDead: a move stopped after it had changed something (no further move in this boot).
uint32_t gMainHp = 0, gMainMoves = 0, gMainMoveDead = 0, gMainMoveSwitch = 0, gMainMoveDry = 0, gMainMoveObserve = 0, gMainMoveBox = 0;      // gMainMoveSwitch: NVRAM navi48-mainmove=1 was read at the watcher's start (10 Dec 2026)
struct Ctx;
bool run_main_move(Ctx &c, uint32_t newReal);
void mm_crumb(const char *text); void mm_trace_boot(); void mm_box_start(); extern volatile uint32_t gMmBoxStarted; n48mm::Why mm_verdict(uint32_t newReal);      // 10 Dec 2026: one step of a main move, written to a file and flushed before it is taken (navi48_mainmove.inc): it survives a freeze
bool hp_sense(uint32_t real);
uint8_t gFakeEdid[256];
uint8_t gEdidBoot[128]; uint32_t gEdidBootValid = 0;   // the base block read at the first `up` (a relink says whether the same monitor came back)
// 917 (live swap, stage L2; navi48_dp2_live.inc): the display macOS knows (gEdidPub: its base block; the boot display until a change is adopted). gLiveWant: a relink
// found another one and the watcher adopts it. gLive: what the aux framebuffer is told (generation, online). gLiveOff: NVRAM navi48-dp2liveoff. gLiveSeq: odd while the
// table and the nub's snapshot change. gLiveEdid: the adoption's work area (under the engine's flags).
uint8_t gEdidPub[128]; uint32_t gEdidPubValid = 0;
n48dp2l::State gLive = n48dp2l::kStart;
uint32_t gLiveWant = 0, gLiveOff = 0, gLiveAdopts = 0, gLiveRefused = 0;
volatile uint32_t gLiveSeq = 0;
uint8_t gLiveEdid[256];
bool live_swap_on();
// hp1 (live hot-plug, stage P1; navi48_dp2_idle_pure.h): the slot came up WITHOUT a display (op UPIDLE). gEdidPubValid stays 0 until the first display is adopted.
uint32_t gIdleStart = 0;
// macOS knows a display on the slot: always in a boot that had one (917's rules, also when its EDID could not be read), after the first adoption in an idle-slot boot
inline bool slot_known() { return gEdidPubValid != 0u || gIdleStart == 0u; }
// hp2 (live hot-plug, stage P3 / H1; navi48_dp2_hdmi.inc): the slot's HDMI row. gHdmiAllowed: NVRAM navi48-dp2hdmi=1; gHdmiLive: OTG1 drives the HDMI connector now
// (the slot has no DisplayPort link then); gHdmiEdid: the HDMI monitor's EDID read at the last HDMI up.
uint32_t gHdmiAllowed = 0, gHdmiLive = 0, gHdmiUps = 0, gHdmiDowns = 0;
// hp3 (H2): the HDMI monitor's capabilities read at the last HDMI up (EDID HF-VSDB) and the back end's atom digmode now (2 DVI after an up, 3 HDMI after a rate change)
uint32_t gHdmiScdc = 0, gHdmiLimitKhz = n48dp2h::kMaxDviKhz, gHdmiMode = n48dp2h::kDviMode;
uint8_t gHdmiEdid[256]; uint32_t gHdmiEdidLen = 0;
// The HDMI row's back end (navi48_dp2_hdmi_pure.h Route). UNIPHY_D (the RX 9070 XT's HDMI connector) unless something sets another:
// nothing does yet, so every command and register of the HDMI row is what it was. The RX 9060 XT's connector is kRouteC.
const n48dp2h::Route *gHdmiRoute = &n48dp2h::kRouteD;
inline const n48dp2h::Route &hr() { return *gHdmiRoute; }
// The HdmiC display (RX 9060 XT, PHY C) adopted by the HDMI row (navi48_dp2_hdmic.inc). gUp stays 0 then (nothing of the DisplayPort
// slot ran: the VCN and publish rules that key on gUp see what they saw before); the HDMI row's own gates and the nub take slot_up().
volatile uint32_t gHdmic = 0;
inline bool slot_up() { return gUp != 0u || __atomic_load_n(&gHdmic, __ATOMIC_ACQUIRE) != 0u; }
n48dp2h::State gHdmiHp{};
n48dp2h::Kick gKick{};
n48dp2h::Yield gYield{}; uint32_t gOpBusyVcn = 0;      // hp5: an op answered busy (reason 2) while a VCN bracket held the display lock      // hp4 (968): one redraw request if no frame of a display that went online reached the slot within 3 s
bool run_hdmi_up(Ctx &c); bool run_hdmi_down(Ctx &c); bool hdmi_sense(); bool run_hdmi_rate(Ctx &c, uint32_t mode);
bool run_idle_base(Ctx &c);      // (navi48_dp2_rate.inc) the unlinked slot back to mode 1
uint32_t gIdleBase = 0;         // how often it ran
uint32_t gHpState = 0, gHpEvents = 0, gHpFails = 0;
uint32_t gHdmiBootRelease = 0;      // This boot gave the HDMI display to the slot: an HDMI encoder found on at the first up is the firmware's (released once)
uint32_t gHdmiWaitWatcher = 0;      // The HDMI row waits for an aux framebuffer before it lights a never-published slot (logged once)
// 873 (S3c step 3): the BASE timing (mode id 1) the pipe was brought up with: CEA 1920x1080@60 until `up` takes one from the display's EDID (stage_base).
// gBaseVic: the switch (NVRAM navi48-dp2base = a CTA video code the EDID must list, or 254 = keep the typed 1080p60 bring-up for that raster; 0 = the EDID's preferred timing through the model). gBaseSrc / gBaseWhy: n48dp2m::pick_base / n48dp2r::BaseWhy of the last `up`.
Edid::DetailedTiming gBase = n48dp2r::kBootTiming;
uint32_t gBaseVic = 0, gBaseSrc = 0, gBaseWhy = 0;
uint32_t gSizes = 0;          // 919 (resolution change): the table also lists the display's timings of OTHER sizes that fit the plane's buffers (NVRAM navi48-dp2sizes=1)
n48d1_geom gD1Base = N48D1_GEOM_1080P60_INIT; uint32_t gD1BaseValid = 0;      // 919: the plane's geometry before its first size change (the way back to mode 1)
uint32_t gDownSizes = 1;      // The smaller drawing sizes (1600x900, 1280x720 on a 1080p plane) are listed; built in, NVRAM navi48-dp2nodown=1 = off
uint32_t gDrawSizes = 0, gDrawSize = 0;      // 884: the second display's drawing sizes are listed (the boot switch); the step macOS selected (0 = the plane's size)
uint32_t gBaseOnly = 0;      // 879: the mode table keeps the base mode only (the second display beside a foreign main: the firmware's display clock is the foreign display's)
n48d1_geom gBaseScratch = N48D1_GEOM_1080P60_INIT;      // stage_base's work area (single flight under the engine's flags; never on the kernel stack)
// (HDMI 4K60 on the slot's HDMI row) gHdmiSizes = the HDMI row's table also lists the monitor's timings of OTHER sizes that fit the plane's
// buffers, and its rate change may change the plane's size (RX 9070 / 9070 XT; NVRAM navi48-nohdmisizes=1 = off, the table of the plane's size only).
// gIdleBig: the idle slot's plane gets buffers for the largest plane pipe 1 builds (3840 x 2160: two of 33 MiB instead of two of 8 MiB), so that an
// HDMI monitor plugged later can be taken to 4K; the raster, the plane and every register stay those of the typed 1920x1080@60 bring-up.
uint32_t gHdmiSizes = 0, gIdleBig = 0;
constexpr uint32_t kBigPlaneW = 3840u, kBigPlaneH = 2160u;
bool model_plan(const Edid::DetailedTiming &t, n48dp2r::Image &img);      // navi48_dp2_model.inc
n48dp2r::Table gModes{};     // 869 (S3b): the display's modes, built from its EDID with the display model when the link comes up (modes_build)
uint32_t gModelRuns = 0, gModelFails = 0;
inline uint32_t conn_virt(uint32_t real) { return virt_of(real, amdgpu::gPortSwap.on != 0u, amdgpu::gPortSwap.port); }
inline bool conn_allowed(uint32_t real) { return !amdgpu::gPortsIrregular && conn_ok(real, amdgpu::gPortSwap.on != 0u, amdgpu::gPortSwap.port); }      // This engine addresses AUX by connector number
void set_connector(uint32_t real) { gConnReal = real; R = regs(conn_virt(real)); }

struct Ctx {
    Navi48Dp2Report *r; uint64_t start, deadline; bool faulted;
    dcn41_dev device{}; dcn41_dmub_state observed{}; dcn41_dmub_ring ring{}; uint64_t fbBase = 0, ringVram = 0; uint32_t mode = 0; bool ringReady = false;
    dcn41_aux1_state aux{}; dcn41_dp_link link{}; Plan plan{};
    uint32_t msa[4] = {}, pixKhz = 0;      // 866: the stream attributes of the mode the pipe runs (60 Hz at `up`; the current rate at a relink)
    amdgpu::BringupContext *bctx = nullptr;
};
inline uint64_t us_now() { return ::now_ns() / 1000ull; }
inline uint32_t abs2(uint32_t off) { return gDcn.seg[2] + off; }
inline uint32_t abs1(uint32_t off) { return gDcn.seg[1] + off; }
inline uint32_t rd(uint32_t a) { return dcn_rreg(&gDcn, a); }
bool stop(Ctx &c, uint32_t rc, uint32_t reason, uint32_t reg = 0, uint32_t value = 0, uint32_t expect = 0) {
    if (!c.faulted) { c.faulted = true; c.r->rc = rc; c.r->reason = reason; c.r->reg = reg; c.r->value = value; c.r->expect = expect; }
    return false;
}
bool alive(Ctx &c) { return !c.faulted && us_now() < c.deadline && gDcn.dev && __atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE); }
bool wr(Ctx &c, uint32_t a, uint32_t v) {
    if (!alive(c)) return stop(c, N48DP2_STATE, 90, a, v);
    if (!dcn41_allow_write(&gDcn.allow, a, v, "dp2")) return stop(c, N48DP2_ALLOW, 91, a, v);
    amdgpu::WREG32(*gDcn.dev, a, v);
    return true;
}
// REG_UPDATE: read, replace the masked field, write, read back the masked field
bool upd(Ctx &c, uint32_t a, uint32_t mask, uint32_t bits) {
    const uint32_t v = rd(a);
    if (v == 0xffffffffu) return stop(c, N48DP2_STATE, 92, a, v);
    if (!wr(c, a, (v & ~mask) | (bits & mask))) return false;
    const uint32_t b = rd(a);
    return (b & mask) == (bits & mask) || stop(c, N48DP2_STATE, 93, a, b, bits & mask);
}
bool wait_field(Ctx &c, uint32_t a, uint32_t mask, uint32_t want, uint32_t tries, uint32_t stepUs, uint32_t reason) {
    uint32_t v = 0;
    for (uint32_t i = 0; i <= tries; ++i) {
        v = rd(a);
        if ((v & mask) == want) return true;
        if (!alive(c)) break;
        dcn_udelay(nullptr, stepUs);
    }
    return stop(c, N48DP2_STREAM, reason, a, v, want);
}
// The stream stages (attributes, unblank) imitate registers whose fields are partly double-buffered or status-only (854 stopped on
// DP_STEER_FIFO_CNTL keeping nothing while the link was already trained): a read-back or a wait that does not match is COUNTED and reported, the
// sequence goes on. A refused write is still fatal. The proof of the stage is the stream status in `verify` and the picture.
void soft_note(Ctx &c, uint32_t a, uint32_t v, uint32_t want) {
    if (!c.r->soft_count++) { c.r->soft_reg = a; c.r->soft_value = v; c.r->soft_expect = want; }
    N48LOG("DP2 soft: register 0x%x reads 0x%08x, wanted 0x%08x under its mask (stage %u); continuing", a, v, want, c.r->stage);
}
bool upd_soft(Ctx &c, uint32_t a, uint32_t mask, uint32_t bits) {
    const uint32_t v = rd(a);
    if (v == 0xffffffffu) return stop(c, N48DP2_STATE, 92, a, v);
    if (!wr(c, a, (v & ~mask) | (bits & mask))) return false;
    const uint32_t b = rd(a);
    if ((b & mask) != (bits & mask)) soft_note(c, a, b, bits & mask);
    return true;
}
bool wait_soft(Ctx &c, uint32_t a, uint32_t mask, uint32_t want, uint32_t tries, uint32_t stepUs) {
    uint32_t v = 0;
    for (uint32_t i = 0; i <= tries; ++i) { v = rd(a); if ((v & mask) == want) return true; if (!alive(c)) return stop(c, N48DP2_STATE, 94, a, v, want); dcn_udelay(nullptr, stepUs); }
    soft_note(c, a, v, want);
    return true;
}
void pause_us(uint32_t us) { if (us >= 1000u) IOSleep((us + 999u) / 1000u); else dcn_udelay(nullptr, us); }

// ---- AUX channel 2 through the existing AUX engine (its offsets are AUX1's: + R.kAuxDelta) ---------------------------------------------------------
bool auxRead(void *, uint32_t off, uint32_t *v) { *v = rd(abs2(off + R.kAuxDelta)); return *v != 0xffffffffu; }
bool auxWrite(void *p, uint32_t off, uint32_t v) { return wr(*static_cast<Ctx *>(p), abs2(off + R.kAuxDelta), v); }
bool auxGuard(void *p) { return alive(*static_cast<Ctx *>(p)); }
void auxDelay(void *, uint32_t us) { dcn_udelay(nullptr, us); }
unsigned gChunkedReads = 0;   // local patch v4: multi-byte reads that needed the 1-byte fallback this op
bool dpcd_read(Ctx &c, uint32_t address, uint8_t *out, unsigned n) {
    int rc = (int)dcn41_aux1_transfer(&c.link.aux_io, &c.link.aux, true, false, address, out, n);
    // local patch v4: this MSI sink answers 1-byte AUX reads but times out on longer replies right after power-on.
    // Fall back to one byte per transfer (same DPCD contents, more transactions) instead of failing the whole native boot.
    if (rc == DCN41_AUX_TIMEOUT && n > 1u && !c.link.aux.engine_held && alive(c)) {
        c.link.aux.poisoned = false;
        uint8_t tmp[16];
        unsigned i = 0;
        for (; i < n && i < sizeof tmp; ++i) {
            rc = (int)dcn41_aux1_transfer(&c.link.aux_io, &c.link.aux, true, false, address + i, &tmp[i], 1);
            if (rc != DCN41_AUX_OK) break;
        }
        if (rc == DCN41_AUX_OK) { memcpy(out, tmp, n); ++gChunkedReads; }
        N48LOG("DP2 dpcd read 0x%05x x%u: timed out whole, 1-byte fallback rc %d after %u byte(s)", address, n, rc, i);
    }
    return rc == DCN41_AUX_OK || stop(c, N48DP2_AUX, 100u + (uint32_t)rc, 0x80000000u | address);
}
bool dpcd_write(Ctx &c, uint32_t address, uint8_t v) {
    uint8_t b = v;
    const int rc = (int)dcn41_aux1_transfer(&c.link.aux_io, &c.link.aux, true, true, address, &b, 1);
    return rc == DCN41_AUX_OK || stop(c, N48DP2_AUX, 120u + (uint32_t)rc, 0x80000000u | address, v);
}
bool dpcd_set(Ctx &c, uint32_t address, uint8_t v) {       // write and read back
    uint8_t back = 0;
    if (!dpcd_write(c, address, v) || !dpcd_read(c, address, &back, 1)) return false;
    return back == v || stop(c, N48DP2_SINK_SETUP, 140, 0x80000000u | address, back, v);
}

// ---- the firmware command ring (the same protocol code the 4K transport uses; one command at a time, completion awaited) ---------------------------
uint32_t ringRreg(void *, uint32_t a) { return rd(a); }
void ringWreg(void *p, uint32_t a, uint32_t v) {
    Ctx &c = *static_cast<Ctx *>(p);
    if (a != abs2(DCN41_DMCUB_INBOX1_WPTR)) { stop(c, N48DP2_FIRMWARE, 200, a, v); return; }
    (void)wr(c, a, v);
}
void ringDelay(void *, uint32_t us) { dcn_udelay(nullptr, us); }
bool memOffset(Ctx &c, uint64_t gpu, uint64_t &off) {
    if (gpu < c.ring.ring_addr || (gpu - c.ring.ring_addr) % 4 || gpu - c.ring.ring_addr > c.ring.capacity - 4 || gpu < c.fbBase) return false;
    off = gpu - c.fbBase;
    return off <= gDcn.dev->vramSizeBytes && gDcn.dev->vramSizeBytes - off >= 4;
}
uint32_t memRead(void *p, uint64_t gpu) {
    Ctx &c = *static_cast<Ctx *>(p); uint32_t v = 0xffffffffu; uint64_t off;
    if (!memOffset(c, gpu, off)) stop(c, N48DP2_FIRMWARE, 201, (uint32_t)gpu);
    else if (!navi48_vram_read_mm(off, &v, 1)) stop(c, N48DP2_FIRMWARE, 202, (uint32_t)gpu);
    return c.faulted ? 0xffffffffu : v;
}
void memWrite(void *p, uint64_t gpu, uint32_t value) {
    Ctx &c = *static_cast<Ctx *>(p); uint64_t off;
    if (gpu < c.ring.ring_addr + c.ring.wptr || gpu - c.ring.ring_addr - c.ring.wptr >= 64) stop(c, N48DP2_FIRMWARE, 203, (uint32_t)gpu);   // only the next 64-byte slot
    else if (!memOffset(c, gpu, off)) stop(c, N48DP2_FIRMWARE, 204, (uint32_t)gpu);
    else if (!alive(c)) stop(c, N48DP2_STATE, 205, (uint32_t)gpu);
    else if (!navi48_vram_write_mm(off, &value, 1)) stop(c, N48DP2_FIRMWARE, 206, (uint32_t)gpu, value);
}
bool ring_begin(Ctx &c, bool nearEnd = false) {      // nearEnd = ring_reserve, which may carry the pre-OS ring over its end
    if (c.ringReady) return true;
    c.mode = dmubMode(); c.r->dmub_mode = c.mode;
    n48dmubmode::DalRing dal{}; dmubDalRing(&dal.mc, &dal.size);
    if (dcn41_dev_init(&c.device, &c, ringRreg, ringWreg, ringDelay, gDcn.seg, (uint32_t)(gDcn.dev->rmmioSize / 4), 0) != DCN41_OK ||
        dcn41_dmub_probe(&c.device, &c.observed) != DCN41_OK || !n48dmubmode::acceptBegin(c.mode, c.observed, dal, nearEnd))
        return stop(c, N48DP2_FIRMWARE, 210, c.observed.scratch0, (uint32_t)c.observed.verdict, c.mode);
    c.fbBase = c.observed.fb_base_mc; c.ringVram = c.observed.ring_addr - c.fbBase;
    const uint64_t needed = c.observed.inbox1_size > N48DM_VAR_LASTSIZE + 12 ? c.observed.inbox1_size : N48DM_VAR_LASTSIZE + 12;
    if ((n48dmubmode::vbiosRingVariables(c.mode) && needed - 1 > (c.observed.region4_top & DCN41_DMCUB_REGION4_TOP_ADDRESS__DMCUB_REGION4_TOP_ADDRESS_MASK)) ||
        c.ringVram > gDcn.dev->vramSizeBytes || needed > gDcn.dev->vramSizeBytes - c.ringVram ||
        dcn41_dmub_ring_attach(&c.ring, &c.device, &c.observed, memRead, memWrite, &c) != DCN41_OK)
        return stop(c, N48DP2_FIRMWARE, 211, c.observed.region4_top, (uint32_t)c.ringVram);
    c.ring.wrap_ok = n48dpringreturn::wraps(c.mode);
    c.ringReady = true;
    return true;
}
// One command: the firmware must be alive and idle with the ring exactly where we left it, then submit, wait for consumption, bookkeeping.
// Carry = a padding command of ring_reserve: it may take the last slot, and the pointer after it may be 0.
bool send(Ctx &c, const dcn41_dmub_cmd &cmd, uint32_t reason, bool carry = false) {
    if (!ring_begin(c, carry)) return false;
    dcn41_dmub_state st{};
    const uint32_t old = c.ring.wptr;
    if (carry ? !(c.ring.capacity && !(c.ring.capacity & 63u) && c.ring.wptr == c.ring.rptr && !(old & 63u) && old + 64u <= c.ring.capacity) : !dcn41_dmub_ring_room(&c.ring, 64u))
        return stop(c, N48DP2_FIRMWARE, reason, old, c.ring.capacity, 1);
    if (dcn41_dmub_probe(&c.device, &st) != DCN41_OK || st.verdict != DCN41_DMUB_ALIVE_IDLE || st.ring_addr != c.ring.ring_addr ||
        st.inbox1_size != c.ring.capacity || st.inbox1_wptr != old || st.inbox1_rptr != old)
        return stop(c, N48DP2_FIRMWARE, reason, st.inbox1_wptr, st.inbox1_rptr, 2);
    int rc = dcn41_dmub_ring_submit(&c.ring, &cmd);
    if (rc != DCN41_OK || c.faulted) return stop(c, N48DP2_FIRMWARE, reason, (uint32_t)rc, 0, 3);
    const uint64_t t0 = us_now();
    for (;;) {
        rc = dcn41_dmub_ring_wait_idle(&c.ring, 1);
        if (rc == DCN41_OK) break;
        if (rc != DCN41_E_TIMEOUT || us_now() - t0 > 100000ull || !alive(c)) return stop(c, N48DP2_FIRMWARE, reason, (uint32_t)rc, (uint32_t)(us_now() - t0), 4);
    }
    const uint32_t next = c.ring.wptr;
    if (next != (carry ? (old + 64u) % c.ring.capacity : n48dpringreturn::next_wptr(c.mode, c.ring.capacity, old)) || next >= c.ring.capacity) return stop(c, N48DP2_FIRMWARE, reason, next, old, 5);
    const uint32_t rp = rd(abs2(DCN41_DMCUB_INBOX1_RPTR)), wp = rd(abs2(DCN41_DMCUB_INBOX1_WPTR));
    if (rp != next || wp != next) return stop(c, N48DP2_FIRMWARE, reason, rp, wp, 6);
    if (n48dmubmode::vbiosRingVariables(c.mode)) {      // the pre-OS firmware keeps three ring variables next to its inbox
        uint32_t vals[3] = { N48DM_VAR_CMDSIZE_VALUE, old, next }, back[3] = {};
        if (!navi48_vram_write_mm(c.ringVram + N48DM_VAR_LASTSIZE, vals, 3) || !navi48_vram_read_mm(c.ringVram + N48DM_VAR_LASTSIZE, back, 3) ||
            back[0] != vals[0] || back[1] != vals[1] || back[2] != vals[2]) return stop(c, N48DP2_FIRMWARE, reason, back[1], back[2], 7);
    }
    ++c.r->commands;
    return true;
}
// The firmware commands of a transaction (its plan AND its way back, `cmds` of them) are reserved before its first write; see
// n48dmubmode::reserve. false = nothing of the display was changed (the report carries the reason); the caller refuses the transaction.
uint32_t gRingCarryOff = 0, gRingCarries = 0, gRingCarryFails = 0;
bool ring_reserve(Ctx &c, uint32_t cmds, uint32_t reason) {
    if (!ring_begin(c, true)) return false;
    const uint32_t bytes = cmds * 64u, w0 = c.ring.wptr;
    const n48dmubmode::Reserve how = c.ring.wptr != c.ring.rptr ? n48dmubmode::Reserve::Refuse : n48dmubmode::reserve(c.mode, c.ring.capacity, w0, bytes);
    if (how == n48dmubmode::Reserve::Fits) return true;
    if (how == n48dmubmode::Reserve::Refuse || gRingCarryOff || gRingCarryFails) {
        N48LOG("DP2 ring: %u firmware command(s) do not fit the pre-OS ring (write pointer 0x%x of 0x%x, read 0x%x) and it is not carried over its end (%s): refused before anything was changed; a restart gives a fresh ring",
               cmds, w0, c.ring.capacity, c.ring.rptr, how == n48dmubmode::Reserve::Refuse ? "pointers not sane" : gRingCarryOff ? "NVRAM navi48-noringcarry=1" : "an earlier carry of this boot was not followed");
        return stop(c, N48DP2_FIRMWARE, reason, w0, c.ring.capacity, (uint32_t)how);
    }
    const uint32_t n = n48dmubmode::carry_cmds(c.ring.capacity, w0);
    for (uint32_t i = 0; i < n; ++i) {
        dcn41_dmub_cmd pad; dcn41_dmub_build_query_feature_caps(&pad);
        if (!send(c, pad, reason, true)) {
            ++gRingCarryFails;
            N48LOG("DP2 ring: the carry over the end of the pre-OS ring STOPPED at padding command %u of %u (write pointer 0x%x, registers WPTR 0x%x RPTR 0x%x; value 0x%x expect 0x%x): the firmware did not follow; nothing of the display was changed, firmware transactions are refused until a restart",
                   i + 1u, n, c.ring.wptr, rd(abs2(DCN41_DMCUB_INBOX1_WPTR)), rd(abs2(DCN41_DMCUB_INBOX1_RPTR)), c.r->value, c.r->expect);
            return false;
        }
    }
    c.r->commands -= n;      // the padding is not counted with the transaction's own commands
    ++gRingCarries;
    N48LOG("DP2 ring: the pre-OS ring is carried over its end: %u padding command(s) from 0x%x, the firmware followed (WPTR 0x%x RPTR 0x%x); carry %u of this boot",
           n, w0, rd(abs2(DCN41_DMCUB_INBOX1_WPTR)), rd(abs2(DCN41_DMCUB_INBOX1_RPTR)), gRingCarries);
    return (c.ring.wptr == 0u && n48dmubmode::reserve(c.mode, c.ring.capacity, 0u, bytes) == n48dmubmode::Reserve::Fits) || stop(c, N48DP2_FIRMWARE, reason, c.ring.wptr, c.ring.capacity, 9);
}
inline uint8_t phy() { return (uint8_t)gConnReal; }                 // REAL numbers (the firmware is not behind the accessors' exchange): PHY = connector,
inline uint8_t hpdsel() { return (uint8_t)(gConnReal + 1u); }       // hot-plug select one based
bool cmd_enable(Ctx &c) {       // dcn41_dp_source enable packet, on this link's transmitter
    dcn41_dmub_cmd cmd; dcn41_dmub_build_transmitter_control_raw(&cmd, phy(), 1, 0, 4, c.plan.link_khz, hpdsel(), 0, 0, 0xf4, 0);
    return send(c, cmd, 220);
}
bool cmd_lanes(Ctx &c, uint8_t voltage, uint8_t pre) {      // dcn41_dp_phy lane-settings packet, four identical ones as Linux's four-lane loop
    for (unsigned lane = 0; lane < 4; ++lane) {
        dcn41_dmub_cmd cmd; dcn41_dmub_build_transmitter_control_raw(&cmd, phy(), 11, (uint8_t)(voltage | (pre << 3)), 4, c.plan.link_khz, hpdsel(), 0, 0x13, 0xf6, 0);
        if (!send(c, cmd, 230u + lane)) return false;
    }
    return true;
}
bool cmd_disable(Ctx &c) {      // dcn41_dp_stop disable packet
    dcn41_dmub_cmd cmd; dcn41_dmub_build_transmitter_control_raw(&cmd, phy(), 0, 0, 0, 0, hpdsel(), 0, 0x13, 0xf4, 0);
    return send(c, cmd, 240);
}

// ---- 863 (C3 S2): the sink's complete EDID over AUX2 (E-DDC). The session logic is RDNA4FB's own (dcn/edidaux.hpp, pure); the transport is one raw
// AUX transaction (dcn41_aux1_raw) over this link's AUX registers. The result is kept for the publication of display index 2 (fbpublish 1). ----
uint8_t gEdid[EdidAux::CacheBytes];
uint32_t gEdidLen = 0, gEdidStatus = 0xffu, gEdidBlock = 0;
int edidXfer(void *p, uint8_t action, uint32_t address, const uint8_t *data, uint8_t length, uint8_t *reply, uint8_t capacity, uint8_t *actual) {
    Ctx &c = *static_cast<Ctx *>(p); uint8_t wire[20] = {}; size_t bytes = 0; unsigned n = 0;
    if (actual) *actual = 0;
    if (!alive(c) || !EdidAux::encodeRequest(action, address, data, length, wire, bytes)) return -1;
    const int code = dcn41_aux1_raw(&c.link.aux_io, &c.link.aux, wire, (unsigned)bytes, reply, capacity, &n);
    if (actual) *actual = (uint8_t)n;
    return code;
}
void edidDelay(void *, unsigned us) { dcn_udelay(nullptr, us); }
// Never fatal for the link: a failed read leaves the cache empty and the publication falls back to the one-block EDID.
uint8_t gEdidSeed[256]; uint32_t gEdidSeedLen = 0;   // local patch v13: the framebuffer driver's EDID of the second sink
// local patch v17: a DP2 sink in standby answers with its scaler's stand-in EDID (Novatek "NVT", 1080p preferred) and only shows its own once
// training woke it. The last real EDID seen on DP2 is kept in NVRAM navi48-dp2edid and stands in for the stand-in at the next boot, so the
// slot is built at the monitor's own (4K) timing instead of 1080p. Written by the watcher thread, only when it changed.
bool edid_standin(const uint8_t *e, uint32_t n) { return n >= 128u && e[8] == 0x3au && e[9] == 0xd4u; }
uint8_t gEdidCache[EdidAux::CacheBytes]; uint32_t gEdidCacheLen = 0;
uint8_t gEdidSave[EdidAux::CacheBytes]; uint32_t gEdidSaveLen = 0; volatile uint32_t gEdidSavePending = 0;
void edid_persist() {
    if (!__atomic_exchange_n(&gEdidSavePending, 0u, __ATOMIC_ACQ_REL)) return;
    IORegistryEntry *o = IORegistryEntry::fromPath("/options", gIODTPlane);
    OSData *d = o ? OSData::withBytes(gEdidSave, gEdidSaveLen) : nullptr;
    const bool wr = d && o->setProperty("navi48-dp2edid", d);
    if (d) d->release();
    if (o) o->release();
    if (wr) { memcpy(gEdidCache, gEdidSave, gEdidSaveLen); gEdidCacheLen = gEdidSaveLen; }
    N48LOG("DP2 EDID cache: the display's own EDID (%u bytes) %s NVRAM navi48-dp2edid - local patch v17", gEdidSaveLen, wr ? "written to" : "NOT written to");
}
bool read_edid(Ctx &c) {
    static uint8_t base[EdidAux::BlockBytes], all[EdidAux::CacheBytes];      // single flight (gBusy): not on the kernel stack
    const EdidAux::Transport io { &c, edidXfer, edidDelay };
    size_t len = 0; uint32_t failed = 0;
    // local patch v11: single attempt again (v10's 3x retry busy-waited long on a half-awake sink; a spinlock-timeout panic followed).
    EdidAux::Status st = EdidAux::readBlock(io, 0, base);
    if (st == EdidAux::Status::Ok && !EdidAux::baseValid(base)) st = EdidAux::Status::Header;
    if (st == EdidAux::Status::Ok) st = EdidAux::readComplete(io, base, all, sizeof all, len, failed);
    if (c.link.aux.poisoned && !c.link.aux.engine_held) c.link.aux.poisoned = false;
    gEdidStatus = (uint32_t)st; gEdidBlock = failed; gEdidLen = 0;
    if (st == EdidAux::Status::Ok && len >= EdidAux::BlockBytes && len <= sizeof gEdid) { memcpy(gEdid, all, len); gEdidLen = (uint32_t)len; }
    // local patch v17: a real EDID that differs from the cache is handed to the watcher thread to store (never written from here)
    if (gEdidLen && !edid_standin(gEdid, gEdidLen) && !gEdidSavePending && (gEdidLen != gEdidCacheLen || memcmp(gEdid, gEdidCache, gEdidLen))) {
        memcpy(gEdidSave, gEdid, gEdidLen); gEdidSaveLen = gEdidLen; __atomic_store_n(&gEdidSavePending, 1u, __ATOMIC_RELEASE);
    }
    // local patch v13: the sink is often still waking when this runs (before training), so the read comes back empty. The framebuffer
    // driver (RDNA4FB) read the same monitor's EDID earlier at boot; use that copy so the slot gets the monitor's own timing and name.
    if (gEdidLen == 0u && gEdidSeedLen >= EdidAux::BlockBytes && gEdidSeedLen <= sizeof gEdid) {
        memcpy(gEdid, gEdidSeed, gEdidSeedLen); gEdidLen = gEdidSeedLen; gEdidStatus = 0u;
        N48LOG("DP2 EDID over AUX2: read failed (status %u); using the framebuffer driver's copy (%u bytes) - local patch v13", (unsigned)st, gEdidSeedLen);
    }
    if ((gEdidLen == 0u || edid_standin(gEdid, gEdidLen)) && gEdidCacheLen >= EdidAux::BlockBytes) {
        N48LOG("DP2 EDID over AUX2: %s; using the last EDID this connector showed awake (NVRAM navi48-dp2edid, %u bytes) - local patch v17", gEdidLen ? "the sink's standby stand-in EDID" : "nothing read", gEdidCacheLen);
        memcpy(gEdid, gEdidCache, gEdidCacheLen); gEdidLen = gEdidCacheLen; gEdidStatus = 0u;
    }
    N48LOG("DP2 EDID over AUX2: status %u (0 = ok), %u byte(s), failed block %u, extension blocks announced %u; AUX transfers %u",
           gEdidStatus, gEdidLen, failed, (unsigned)base[126], c.link.aux.transfers);
    return gEdidLen != 0u;
}
void report_edid(Navi48Dp2Report *r) {
    r->edid_len = gEdidLen; r->edid_status = gEdidStatus; r->edid_block = gEdidBlock;
    memcpy(r->edid, gEdid, gEdidLen < sizeof r->edid ? gEdidLen : sizeof r->edid);
}

// ---- training callbacks (dcn41_dp_link) ----------------------------------------------------------------------------------------------------------
bool trainPattern(void *p, unsigned tps) {
    Ctx &c = *static_cast<Ctx *>(p);
    const uint32_t sel = pattern_sel(tps);
    if (sel == 0xffffffffu) return stop(c, N48DP2_TRAINING, 300, tps);
    return wr(c, abs2(R.kPatternSel), sel) && upd(c, abs2(R.kLinkCntl), 0x10u, 0u) && upd(c, abs2(R.kDphyCntl), 0x10000u, 0u) && upd(c, abs2(R.kPrbs), 1u, 0u);
}
bool trainLanes(void *p, uint8_t v, uint8_t e) { return cmd_lanes(*static_cast<Ctx *>(p), v, e); }
bool trainWait(void *p, uint32_t us) { pause_us(us); return alive(*static_cast<Ctx *>(p)); }
bool trainHealthy(void *p) { Ctx &c = *static_cast<Ctx *>(p); return alive(c) && (rd(abs2(R.kHpdStatus)) & 2u) != 0u; }

void report_regs(Navi48Dp2Report *r) {
    const RR t[24] = { {2, R.kHpdStatus}, {2, R.kAuxControl}, {2, R.kDdcMask}, {2, kAuxCtrl5}, {1, kRateCntl}, {1, kDtoPhase}, {1, kDtoModulo}, {1, kDtbclkP},
        {1, R.kSymclk}, {2, R.kMapper}, {2, R.kFeCntl}, {2, R.kFeClk}, {2, R.kFeEn}, {2, R.kBeCntl}, {2, R.kBeClk}, {2, R.kBeEn},
        {2, R.kLinkCntl}, {2, R.kVidStream}, {2, R.kVidM}, {2, R.kFifo0}, {2, kOtgControl}, {2, kOtgFrame}, {2, R.kPatternSel}, {2, R.kSteerFifo} };      // = kReportRegs for the current connector
    for (unsigned i = 0; i < 24; ++i) r->regs[i] = rd(gDcn.seg[t[i].seg] + t[i].off);
    r->conn_real = gConnReal; r->conn_virt = R.conn; r->link_live = gLinkLive; r->hp_state = gHpState; r->hp_events = gHpEvents; r->hp_fails = gHpFails;
    r->hp_rsv = (gSinkState & 0xfu) | ((gFakeSink & 1u) << 4) | ((gMainHp & 1u) << 5) | ((gMainMoveDead & 1u) << 6) | ((gMainMoves & 1u) << 7) | ((gSwapBefore & 0xffu) << 8) | ((gSinkMask & 0xffffu) << 16);      // 876; 877: bits 5..7 = main-move watcher armed / dead / moved
    r->mode_n = gModes.n; r->mode_now = gRateMode; r->model_runs = gModelRuns; r->model_fails = gModelFails;
    for (uint32_t i = 0; i < 16u; ++i) {
        const bool have = i < gModes.n;
        r->mode_id[i] = have ? gModes.m[i].id : 0u; r->mode_mhz[i] = have ? gModes.m[i].t.refreshMilliHz() : 0u;
        r->mode_info[i] = have ? (gModes.m[i].source | (gModes.m[i].proven << 4) | (gModes.m[i].agrees << 8) | (gModes.m[i].vic << 16)) : 0u;
    }
}

// ---- stages ------------------------------------------------------------------------------------------------------------------------------------
bool stage_pad(Ctx &c) {
    c.r->stage = 2;
    const uint32_t mask = rd(abs2(R.kDdcMask)), ctl = rd(abs2(kAuxCtrl5));
    if (mask == 0xffffffffu || ctl == 0xffffffffu) return stop(c, N48DP2_PAD, 1, abs2(R.kDdcMask), mask, kPadAuxMode);
    // 867: a connector nothing used since power-on still has its pad in the I2C role (866 refused here; live: DC_GPIO_DDCn_MASK 0x00400000 on the
    // unused connector, 0x00410000 on both lit ones). Linux hw_ddc.c, GPIO_DDC_CONFIG_TYPE_MODE_AUX: AUX_PAD_MODE = 1.
    if (!(mask & kPadAuxMode)) {
        if (!wr(c, abs2(R.kDdcMask), mask | kPadAuxMode)) return false;
        const uint32_t back = rd(abs2(R.kDdcMask));
        N48LOG("DP2 pad %u: AUX pad mode set (DC_GPIO_DDC_MASK 0x%08x -> 0x%08x)", gConnReal + 1u, mask, back);
        if (back == 0xffffffffu || !(back & kPadAuxMode)) return stop(c, N48DP2_PAD, 3, abs2(R.kDdcMask), back, kPadAuxMode);
    }
    if (ctl & R.kPadI2cBit) {      // Linux hw_ddc.c GPIO_DDC_CONFIG_TYPE_MODE_AUX clears DDC_PADn_I2CMODE before AUX use
        if (!wr(c, abs2(kAuxCtrl5), ctl & ~R.kPadI2cBit)) return false;
        const uint32_t back = rd(abs2(kAuxCtrl5));
        N48LOG("DP2 pad %u: I2C-mode bit cleared (AUX_CTRL_5 0x%08x -> 0x%08x)", gConnReal + 1u, ctl, back);
        if (back & R.kPadI2cBit) return stop(c, N48DP2_PAD, 2, abs2(kAuxCtrl5), back);
    }
    // 867: the AUX engine of this connector as both lit links have it (0x01140101 / 0x01240101; the unused one read 0x01140001 with the hot-plug
    // select of another line): engine on, LS read on, and ITS OWN hot-plug line. Everything else of the block already equals the lit ones.
    const uint32_t ac = rd(abs2(R.kAuxControl));
    if (ac == 0xffffffffu) return stop(c, N48DP2_PAD, 4, abs2(R.kAuxControl), ac);
    const uint32_t want = (ac & ~kAuxHpdSelMask) | (R.conn << 20) | kAuxEngineBits;
    if (ac != want) {
        if (!wr(c, abs2(R.kAuxControl), want)) return false;
        const uint32_t back = rd(abs2(R.kAuxControl));
        N48LOG("DP2 AUX engine of connector %u: AUX_CONTROL 0x%08x -> 0x%08x", gConnReal, ac, back);
        if ((back & (kAuxHpdSelMask | kAuxEngineBits)) != (want & (kAuxHpdSelMask | kAuxEngineBits))) return stop(c, N48DP2_PAD, 5, abs2(R.kAuxControl), back, want);
    }
    return true;
}
// local patch (sleeping sink): a monitor whose DP receiver dozes at power-on misses the first AUX transfer (TIMEOUT x3 -> poisoned).
// Linux wraps the per-transfer budget in an outer loop (drm_dp_dpcd_access: 32 tries, plus a wake-up read of DPCD 0x000); do the same
// here, bounded to ~2 s of the op's 4 s deadline. Only a silent sink (TIMEOUT, engine released) is retried; anything else falls through.
// local patch v3/v4: wake read of DPCD 0x000 (retried on timeout, as Linux's outer loop), then SET_POWER = D0 (drm_dp_link_power_up).
int aux_retry(Ctx &c, bool write, uint32_t address, uint8_t *buf, unsigned n, unsigned maxTries, unsigned gapMs, unsigned *triesOut) {
    int rc = DCN41_AUX_TIMEOUT; unsigned t = 0;
    for (; t < maxTries; ++t) {
        rc = (int)dcn41_aux1_transfer(&c.link.aux_io, &c.link.aux, true, write, address, buf, n);
        if (rc != DCN41_AUX_TIMEOUT || c.link.aux.engine_held || !alive(c)) break;
        c.link.aux.poisoned = false;
        IOSleep(gapMs);
    }
    if (rc == DCN41_AUX_TIMEOUT && !c.link.aux.engine_held) c.link.aux.poisoned = false;
    *triesOut = t;
    return rc;
}
void wake_sink(Ctx &c) {
    // v6: wake read only (retried on timeout). No SET_POWER write: this MSI sink rejects it (reply class 5) and that poisoned the AUX state,
    // so every relink failed at the caps read. Never leave the state poisoned for the stock reads that follow.
    uint8_t rev = 0; unsigned t1 = 0;
    gChunkedReads = 0;
    const int r1 = aux_retry(c, false, 0x000, &rev, 1, 20u, 50u, &t1);
    if (c.link.aux.poisoned && !c.link.aux.engine_held) c.link.aux.poisoned = false;
    N48LOG("DP2 sink wake: rev read rc %d (%u retries, rev 0x%02x)", r1, t1, rev);
}
bool stage_caps(Ctx &c) {
    c.r->stage = 3;
    wake_sink(c);
    if (!dpcd_read(c, 0x000, c.r->dpcd, 16)) return false;
    Caps caps = decode(c.r->dpcd);
    if (caps.extended) { if (!dpcd_read(c, 0x2200, c.r->ext, 16)) return false; c.r->have_ext = 1; caps = decode(c.r->ext); }
    if (!dpcd_read(c, 0x202, c.r->status, 6) || !dpcd_read(c, 0x600, &c.r->sink_power, 1)) return false;
    c.plan = plan(caps);
    c.r->link_khz = c.plan.link_khz; c.r->lanes = caps.lanes; c.r->eq_pattern = c.plan.eq_pattern; c.r->cr_us = caps.cr_us; c.r->eq_us = caps.eq_us;
    N48LOG("DP2 sink: DPCD rev 0x%02x max rate 0x%02x lanes %u enhanced %u TPS3 %u TPS4 %u downspread %u extended %u; plan ok %u link %u kHz eq pattern TPS%u cr %u us eq %u us; power 0x%02x",
           caps.rev, caps.rate, caps.lanes, caps.enhanced, caps.tps3, caps.tps4, caps.downspread, caps.extended, c.plan.ok, c.plan.link_khz, c.plan.eq_pattern, caps.cr_us, caps.eq_us, c.r->sink_power);
    return c.plan.ok || stop(c, N48DP2_CAPS, 1, 0x80000000u, ((uint32_t)caps.rev << 16) | (caps.rate << 8) | caps.lanes);
}
bool stage_clock(Ctx &c) {       // dccg401_set_dp_dto(otg 1, DP 8b/10b): gates, DTBCLK_P source, phase / modulo, integer part, then the DTO itself
    c.r->stage = 4;
    const uint32_t modulo = rd(abs1(kDto0Modulo));               // the reference in Hz: what DP DTO 0 (the 4K) runs from right now
    if (modulo < 600000000u || modulo > 800000000u) return stop(c, N48DP2_CLOCK, 1, abs1(kDto0Modulo), modulo);
    c.r->dto_modulo = modulo; c.r->dto_phase = c.pixKhz * 1000u;      // 873: the base timing's pixel clock (148.5 MHz for CEA 1920x1080@60, as always)
    if (!upd(c, abs1(kGate5), kGate5Bit, kGate5Bit) || !upd(c, abs2(kGate3Seg2), kGate3Bits, kGate3Bits)) return false;
    if (!upd(c, abs1(kDtbclkP), kDtbclkP1SrcMask | kDtbclkP1En, kDtbclkP1En)) return false;      // source 0 = DPREFCLK, enabled
    if ((uint64_t)c.pixKhz * 1000ull >= modulo || c.pixKhz == 0u) return stop(c, N48DP2_CLOCK, 4, abs1(kDtoPhase), c.pixKhz * 1000u, modulo);      // 873: a DTO needs phase < modulo
    if (!wr(c, abs1(kDtoPhase), c.pixKhz * 1000u) || !wr(c, abs1(kDtoModulo), modulo)) return false;
    if (rd(abs1(kDtoPhase)) != c.pixKhz * 1000u || rd(abs1(kDtoModulo)) != modulo) return stop(c, N48DP2_CLOCK, 2, abs1(kDtoPhase), rd(abs1(kDtoPhase)));
    if (!upd(c, abs1(kRateDiv), kDpDto1IntMask, 0u)) return false;
    if (!upd(c, abs1(kRateCntl), kRateDtoEnable | kRateSrcSel, kRateDtoEnable | kRateSrcSel)) return false;
    uint32_t v = 0;
    for (unsigned i = 0; i < 200; ++i) { v = rd(abs1(kRateCntl)); if (v & kRateDtoStatus) break; dcn_udelay(nullptr, 10); }
    N48LOG("DP2 pixel clock: DP DTO %u phase %u modulo %u, OTG%u_PIXEL_RATE_CNTL 0x%08x (enable status %u)", kOtg, c.pixKhz * 1000u, modulo, kOtg, v, (v >> 7) & 1u);
    // 854: the status bit is reported, not judged: the proof that the clock runs is OTG1's frame counter in the next stage
    c.r->dto_status = (v & kRateDtoStatus) ? 1u : 0u;
    return true;
}
bool stage_timing(Ctx &c) {      // the existing second-display flow: OTG1 + ODM1 + OPP1 + DPG1 at 1920x1080@60 with its colour-square pattern, master enable
    c.r->stage = 5;
    uint64_t out[13] = {};
    const uint32_t st = disp2Dp(N48D2_OP_TIMING, out, 13);
    c.r->d2_status = st;
    N48LOG("DP2 timing: disp2 timing (instance %u) -> status %u (%s)", (unsigned)N48D2_INST_MONA, st, n48d2_status_name(st));
    if (st != N48D2_OK) return stop(c, N48DP2_TIMING, 1, 0, st);
    const uint32_t f0 = rd(abs2(kOtgFrame)); IOSleep(40); const uint32_t f1 = rd(abs2(kOtgFrame));
    return f1 != f0 || stop(c, N48DP2_TIMING, 2, abs2(kOtgFrame), f1, f0);       // OTG1 must be counting on the DTO clock
}
bool stage_route(Ctx &c) {       // enable_symclk_se, map_to_link, connect_dig_be_to_fe, link-encoder setup (DP SST), stream-encoder enable
    c.r->stage = 6;
    if (!upd(c, abs1(R.kSymclk), 0x710u, 0x10u | (R.conn << 8))) return false;                 // SYMCLK of this link: front-end clock on, source = this link
    if (!upd(c, abs2(R.kMapper), 7u, R.conn)) return false;                                    // this link's front end -> this link
    if (!upd(c, abs2(R.kFeCntl), 7u, kOtg)) return false;                                          // DIG_SOURCE_SELECT = OTG1
    if (!upd(c, abs2(R.kBeCntl), 0x70007f00u, (R.conn << 28) | (1u << (8u + R.conn)))) return false;   // this connector's hot-plug line, fed by its own front end
    if (!upd(c, abs2(R.kBeClk), 7u, 0u) || !upd(c, abs2(R.kBeClk), 0x10u, 0x10u)) return false;      // DIG_BE_MODE 0 = DP SST, back-end clock on
    if (!upd(c, abs2(R.kFeClk), 7u, 0u) || !upd(c, abs2(R.kFeClk), 0x10u, 0x10u)) return false;      // DIG_FE_MODE 0, front-end clock on
    if (!upd(c, abs2(R.kFeEn), 1u, 1u)) return false;
    if (!wr(c, abs2(R.kConfig), 3u) || rd(abs2(R.kConfig)) != 3u) return stop(c, N48DP2_ROUTE, 1, abs2(R.kConfig), rd(abs2(R.kConfig)), 3);   // four lanes
    return upd(c, abs2(R.kScram), 0x10u, 0x10u);                                                   // DPHY_SCRAMBLER_ADVANCE
}
bool stage_enable(Ctx &c) {
    c.r->stage = 7;
    if (!cmd_enable(c)) return false;
    const uint32_t be = rd(abs2(R.kBeEn));
    N48LOG("DP2 transmitter ENABLE (PHY %u, %u kHz, 4 lanes) consumed; DIG back end enable reads 0x%x, SYMCLK 0x%08x", (unsigned)phy(), c.plan.link_khz, be, rd(abs1(R.kSymclk)));
    if (!(be & 1u)) return stop(c, N48DP2_FIRMWARE, 250, abs2(R.kBeEn), be, 1);
    // 854: the lit links have their symbol clock's root enable set (bit 0); when the firmware's ENABLE did not set it for link C, set it here
    const uint32_t sc = rd(abs1(R.kSymclk));
    c.r->symclk_after_enable = sc;
    if (!(sc & kSymclkRootEnable)) { N48LOG("DP2: SYMCLKC root enable was 0 after the transmitter ENABLE (0x%08x): setting it", sc); if (!upd(c, abs1(R.kSymclk), kSymclkRootEnable, kSymclkRootEnable)) return false; }
    return true;
}
// local patch v7: a sink in standby (this MSI) does not ACK the setup writes cleanly (first one, D0, gave reply class 5), and the stock code stopped
// here, before any training pattern reached the wire. Linux keeps going: retry, give the sink time after D0, then train - the patterns on the
// main link are what bring a dozing receiver up. Each write is retried and logged; failures no longer end the op before training.
bool sink_set(Ctx &c, uint32_t a, uint8_t v) {
    for (unsigned t = 0; t < 5u; ++t) {
        uint8_t b = v;
        const int rc = (int)dcn41_aux1_transfer(&c.link.aux_io, &c.link.aux, true, true, a, &b, 1);
        if (rc == DCN41_AUX_OK) {
            uint8_t back = 0xff;
            const int rr = (int)dcn41_aux1_transfer(&c.link.aux_io, &c.link.aux, true, false, a, &back, 1);
            if (rr == DCN41_AUX_OK && back == v) { if (t) N48LOG("DP2 sink set 0x%03x=0x%02x: ok after %u retr%s", a, v, t, t == 1u ? "y" : "ies"); return true; }
            N48LOG("DP2 sink set 0x%03x=0x%02x: try %u write ok, read-back rc %d value 0x%02x", a, v, t, rr, back);
        } else {
            N48LOG("DP2 sink set 0x%03x=0x%02x: try %u rc %d reply %u status 0x%08x", a, v, t, rc, (unsigned)c.link.aux.reply, c.link.aux.status);
        }
        if (c.link.aux.engine_held || !alive(c)) return false;
        c.link.aux.poisoned = false;
        IOSleep(20);
    }
    return false;
}
bool stage_sink(Ctx &c) {
    c.r->stage = 8;
    const bool d0 = sink_set(c, 0x600, 1);                        // D0
    IOSleep(d0 ? 2 : 100);                                         // a sink that did not take D0 cleanly gets time to power up
    unsigned bad = d0 ? 0u : 1u;
    if (!sink_set(c, 0x102, 0)) ++bad;                             // no training pattern
    if ((c.r->have_ext ? c.r->ext[0] : c.r->dpcd[0]) >= 0x14u && !sink_set(c, 0x120, 0)) ++bad;      // FEC not ready (DP 1.4 register)
    if (!sink_set(c, 0x108, 1)) ++bad;                             // 8b/10b channel coding
    if (!sink_set(c, 0x107, (uint8_t)c.plan.downspread_ctrl)) ++bad;
    if (!sink_set(c, 0x101, (uint8_t)c.plan.lane_count_set)) ++bad;
    if (!sink_set(c, 0x100, (uint8_t)c.plan.bw)) ++bad;
    if (bad) N48LOG("DP2 sink setup: %u write(s) not confirmed; training anyway (local patch v7)", bad);
    if (c.link.aux.engine_held || !alive(c)) return stop(c, N48DP2_SINK_SETUP, 1, 0x80000600u);
    c.link.aux.poisoned = false;
    return true;
}
bool stage_train(Ctx &c) {
    c.r->stage = 9;
    c.link.source_ctx = &c; c.link.pattern = trainPattern; c.link.lanes = trainLanes; c.link.wait = trainWait; c.link.healthy = trainHealthy;
    const dcn41_dp_training_config cfg{ true, c.r->cr_us, c.r->eq_us, c.plan.eq_pattern };
    const auto e = dcn41_dp_link_train(&c.link, &cfg);
    const auto &t = c.link.training;
    c.r->train_error = (uint32_t)e; c.r->train_stage = t.stage; c.r->train_iter = t.iteration; c.r->voltage = t.voltage; c.r->preemphasis = t.preemphasis;
    for (unsigned i = 0; i < 6; ++i) c.r->status[i] = t.status[i];
    c.r->train_status_valid = 1;
    N48LOG("DP2 training: result %u stage %u iteration %u first %u; lane status %02x %02x align %02x adjust %02x %02x; voltage %u pre-emphasis %u; AUX transfers %u",
           (unsigned)e, t.stage, t.iteration, (unsigned)t.first_error, t.status[0], t.status[1], t.status[2], t.status[4], t.status[5], t.voltage, t.preemphasis, c.link.aux.transfers);
    return e == DCN41_DP_TRAIN_OK || stop(c, N48DP2_TRAINING, 1000u + (uint32_t)e, 0, t.stage, t.iteration);
}
bool stage_exit(Ctx &c) {        // dcn41_dp_stream exit_training: sink out of training, source to video idle
    c.r->stage = 10;
    if (!dpcd_write(c, 0x102, 0) || !wr(c, abs2(R.kDphyInternal), 0u)) return false;
    if (!upd(c, abs2(R.kFraming), 0x0003ffffu | 0x01000000u | 0x10000000u, 0x2000u | ((c.plan.lane_count_set & 0x80u) ? 0x10000000u : 0u))) return false;
    if (!upd(c, abs2(R.kScram), 0x0003ff00u, 0x1ffu << 8) || !upd(c, abs2(R.kLinkCntl), 0x10u, 0x10u) || !upd(c, abs2(R.kDphyCntl), 0x10000u, 0u) || !upd(c, abs2(R.kPrbs), 1u, 0u)) return false;
    IOSleep(5);
    uint8_t st[3] = {};
    if (!dpcd_read(c, 0x202, st, 3)) return false;
    c.r->status[0] = st[0]; c.r->status[1] = st[1]; c.r->status[2] = st[2];
    N48LOG("DP2 training exit: lane status %02x %02x align %02x", st[0], st[1], st[2]);
    return ((st[0] & 0x77) == 0x77 && (st[1] & 0x77) == 0x77 && (st[2] & 1) && st[0] != 255) || stop(c, N48DP2_TRAINING, 2, 0x80000202u, ((uint32_t)st[0] << 16) | ((uint32_t)st[1] << 8) | st[2]);
}
bool stage_attributes(Ctx &c) {  // enc401_stream_encoder_dp_set_stream_attribute, RGB 8 bpc, no DSC, no secondary data
    c.r->stage = 11;
    if (!upd_soft(c, abs2(R.kPixelFormat), 0x00010731u, kPixelFormat8)) return false;                   // encoding type 0, RGB, depth code 1, not compressed
    if (!upd_soft(c, abs2(R.kMsaColorimetry), 0xff000000u, kMisc0Rgb8) || !wr(c, abs2(R.kMsaMisc), 0u)) return false;
    if (!wr(c, abs2(R.kMsa1), c.msa[0]) || !wr(c, abs2(R.kMsa2), c.msa[1]) || !wr(c, abs2(R.kMsa3), c.msa[2]) || !wr(c, abs2(R.kMsa4), c.msa[3])) return false;      // 866: of the mode the pipe runs (= kMsa1Value.. at 60 Hz)
    if (!upd_soft(c, abs2(R.kSteerFifoCntl), 0x00030000u, 0x00020000u)) return false;              // as the firmware's lit stream reads (854: kept nothing before the stream runs)
    return upd_soft(c, abs2(R.kPixelFormatDb), 1u, 1u);
}
bool stage_unblank(Ctx &c) {     // enc401_stream_encoder_dp_unblank, one pixel per container and per cycle
    c.r->stage = 12;
    const uint32_t m = vid_m(c.pixKhz, c.plan.link_khz); c.r->vid_m = m;
    if (!upd_soft(c, abs2(R.kVidTiming), 0x100u, 0u) || !wr(c, abs2(R.kVidN), 0x8000u) || !wr(c, abs2(R.kVidM), m) || !upd_soft(c, abs2(R.kVidTiming), 0xc000u, 0u) || !upd_soft(c, abs2(R.kVidTiming), 0x100u, 0x100u)) return false;
    if (!upd_soft(c, abs2(R.kVidStream), 1u, 0u) || !wait_soft(c, abs2(R.kVidStream), 0x10000u, 0u, 500, 10)) return false;
    if (!wr(c, abs2(R.kSteerFifo), (rd(abs2(R.kSteerFifo)) & ~3u) | 2u)) return false;               // reset on
    dcn_udelay(nullptr, 10);
    if (!wr(c, abs2(R.kSteerFifo), rd(abs2(R.kSteerFifo)) & ~2u) || !upd_soft(c, abs2(R.kSteerFifo), 1u, 1u)) return false;
    if (!upd_soft(c, abs2(R.kVidStream), 0x301u, 0x201u)) return false;                            // enable + disable-defer 2
    dcn_udelay(nullptr, 200);
    if (!upd_soft(c, abs2(R.kFifo0), 0x7cu, 7u << 2)) return false;                                // read start level 7
    if (!wr(c, abs2(R.kFifo0), rd(abs2(R.kFifo0)) | 2u) || !wait_soft(c, abs2(R.kFifo0), 0x100000u, 0x100000u, 500, 10)) return false;
    if (!wr(c, abs2(R.kFifo0), rd(abs2(R.kFifo0)) & ~2u) || !wait_soft(c, abs2(R.kFifo0), 0x100000u, 0u, 500, 10)) return false;
    if (!upd_soft(c, abs2(R.kFifo0), 1u, 1u)) return false;
    dcn_udelay(nullptr, 100);
    return upd_soft(c, abs2(R.kVidStream), 1u, 1u);
}
bool stage_verify(Ctx &c) {
    c.r->stage = 13;
    IOSleep(50);
    uint8_t st[4] = {};
    if (!dpcd_read(c, 0x202, st, 4)) return false;
    c.r->status[0] = st[0]; c.r->status[1] = st[1]; c.r->status[2] = st[2]; c.r->status[3] = st[3];
    const uint32_t vs = rd(abs2(R.kVidStream)), fifo = rd(abs2(R.kFifo0));
    N48LOG("DP2 live: sink lane status %02x %02x align %02x sink-status %02x; VID_STREAM 0x%08x FIFO 0x%08x VID_M %u", st[0], st[1], st[2], st[3], vs, fifo, rd(abs2(R.kVidM)));
    if (!(vs & 0x10000u)) return stop(c, N48DP2_STREAM, 10, abs2(R.kVidStream), vs, 0x10000);
    return ((st[0] & 0x77) == 0x77 && (st[1] & 0x77) == 0x77 && (st[2] & 1)) || stop(c, N48DP2_STREAM, 11, 0x80000202u, ((uint32_t)st[0] << 16) | ((uint32_t)st[1] << 8) | st[2]);
}

bool preconditions(Ctx &c, bool wantIdle) {
    c.r->stage = 1;
    if (!conn_allowed(gConnReal)) return stop(c, N48DP2_LAYOUT, 1, 0, gConnReal, amdgpu::gPortSwap.port);      // never the main display's connector
    const uint32_t hpd = rd(abs2(R.kHpdStatus));
    if (hpd == 0xffffffffu || !(hpd & 2u)) return stop(c, N48DP2_NO_SINK, 1, abs2(R.kHpdStatus), hpd);
    if (wantIdle) {
        const uint32_t be = rd(abs2(R.kBeEn)), otg = rd(abs2(kOtgControl));
        if (be & 1u) return stop(c, N48DP2_NOT_IDLE, 1, abs2(R.kBeEn), be);
        if (otg & 1u) return stop(c, N48DP2_NOT_IDLE, 2, abs2(kOtgControl), otg);
    }
    return true;
}
void aux_init(Ctx &c) { c.link.aux_io = { &c, auxRead, auxWrite, auxGuard, auxDelay }; }
// 866: the stream attributes (MSA, pixel clock for VID_M) of a rate mode; mode 1 gives exactly the constants `up` always used
bool ctx_mode(Ctx &c, uint32_t mode) {
    Edid::DetailedTiming t{};
    if (!n48dp2r::timing(gModes, mode, t)) return false;
    ModeSet::dpMsa(t, c.msa); c.pixKhz = t.pixelClockKHz;
    return true;
}

// 873 (S3c step 3): the base timing. The candidate is the EDID's preferred detailed timing (or the trial switch's video code); it becomes pipe 1's geometry when it is
// inside what the pipe is proven for, the display model plans it and the plane layer can build it. Otherwise - and whenever the candidate IS CEA 1920x1080@60 - the pipe
// comes up exactly as before. The geometry is set here, before any clock or timing register is written; the stream attributes and the pixel-rate DTO follow the base timing.
bool stage_base(Ctx &c) {
    Edid::DetailedTiming cand = n48dp2r::kBootTiming;
    uint32_t src = 0, makeRc = 0;
    const bool have = n48dp2m::pick_base(gEdidLen >= 128u ? gEdid : nullptr, gEdidLen, gBaseVic, cand, &src);
    n48dp2r::BaseWhy why = n48dp2r::BaseWhy::Default;
    if (have) why = n48dp2r::base_geometry(cand, c.plan.link_khz, false, model_plan, gBaseScratch, &makeRc);
    else gBaseScratch = n48d1_geom_1080p60;
    if (gIdleBig && gEdidLen == 0u) {      // The idle slot (no display): room for a 4K plane behind the typed raster (only buf_bytes moves)
        const uint64_t big = (n48dp2m::frame_bytes(kBigPlaneW, kBigPlaneH) + 0xFFFFull) & ~0xFFFFull;
        if (big > gBaseScratch.surf.buf_bytes) gBaseScratch.surf.buf_bytes = (uint32_t)big;
    }
    const bool own = why == n48dp2r::BaseWhy::Ok;
    N48LOG("DP2 base timing: candidate %ux%u %u.%03u Hz %u kHz (totals %ux%u) from %s -> %s%s (geometry verdict %u); the pipe comes up at %ux%u, %u model field(s)",
           cand.hActive, cand.vActive, cand.refreshMilliHz() / 1000u, cand.refreshMilliHz() % 1000u, cand.pixelClockKHz, cand.hTotal(), cand.vTotal(),
           src == 2u ? "the trial switch's video code" : src == 3u ? "nothing (escape switch 254: the typed CEA 1920x1080@60 bring-up)" : src == 1u ? "the EDID's preferred timing" : "nothing (no usable EDID)",
           why == n48dp2r::BaseWhy::Ok ? "TAKEN" : why == n48dp2r::BaseWhy::Default ? "the typed CEA 1920x1080@60 bring-up" : why == n48dp2r::BaseWhy::Timing ? "beyond pipe 1's pipe clock or the link" :
           why == n48dp2r::BaseWhy::Model ? "the display model has no plan for it on pipe 1 (192 KiB detile buffer; beside the 4K at 60 and at 160 Hz)" : "the plane layer cannot build it", own || why == n48dp2r::BaseWhy::Default ? "" : ": CEA 1920x1080@60 instead", makeRc,
           gBaseScratch.surf.w, gBaseScratch.surf.h, gBaseScratch.n_ovr);
    if (!d1GeomSet(gBaseScratch)) return stop(c, N48DP2_TIMING, 3, 0, (uint32_t)why);      // a plane of another geometry exists: nothing was written
    gBase = own ? cand : n48dp2r::kBootTiming; gBaseSrc = src; gBaseWhy = (uint32_t)why;
    n48dp2r::fixed_table(gModes, gBase);      // id 1 = the base timing until dp2ModesBuild lists the display's modes of this size
    return ctx_mode(c, 1u) || stop(c, N48DP2_STATE, 63);
}
bool run_up(Ctx &c) {
    if (!(preconditions(c, true) && stage_pad(c) && stage_caps(c))) return false;
    (void)read_edid(c);          // 863: the complete EDID while nothing else uses the AUX channel; never fatal
    if (c.faulted || c.link.aux.poisoned) return stop(c, N48DP2_AUX, 150, 0x80000050u);      // a poisoned AUX engine could not train either
    return stage_base(c) && stage_clock(c) && stage_timing(c) && stage_route(c) && stage_enable(c) &&
           stage_sink(c) && stage_train(c) && stage_exit(c) && stage_attributes(c) && stage_unblank(c) && stage_verify(c);
}
// hp1 (live hot-plug, stage P1): `up` for a boot WITHOUT a second display. No sink is asked for and nothing of a link is touched: the base geometry (no EDID: the typed
// CEA 1920x1080@60 bring-up), the pixel-rate DTO and OTG1 with its pattern - `up`'s own three stages. What is left is exactly what an unlink leaves: a pipe that runs
// with no link, which the hot-plug watcher's RELINK lights on whichever allowed connector gets a sink.
bool run_up_idle(Ctx &c) {
    c.r->stage = 1;
    if (gUp) return stop(c, N48DP2_STATE, 80, 0, gUp);
    if (!conn_allowed(gConnReal)) return stop(c, N48DP2_LAYOUT, 1, 0, gConnReal, amdgpu::gPortSwap.port);      // never the main display's connector
    const uint32_t be = rd(abs2(R.kBeEn)), otg = rd(abs2(kOtgControl));
    if (be == 0xffffffffu || (be & 1u)) return stop(c, N48DP2_NOT_IDLE, 1, abs2(R.kBeEn), be);
    if (otg == 0xffffffffu || (otg & 1u)) return stop(c, N48DP2_NOT_IDLE, 2, abs2(kOtgControl), otg);
    gEdidLen = 0u;               // no display: stage_base takes the typed bring-up
    return stage_base(c) && stage_clock(c) && stage_timing(c);
}
// `down`: every step is attempted even when an earlier one failed (best effort, in the reverse order); the first failure is what the report keeps.
bool run_down(Ctx &c) {
    Navi48Dp2Report keep = *c.r; bool all = true;
    auto step = [&](uint32_t stage, bool ok) { if (!ok && all) { all = false; keep = *c.r; keep.stage = stage; } c.faulted = false; return ok; };
    c.r->stage = 19;
    {   // 856: a plane on pipe 1 comes down first (`disp2 off` refuses under a running HUBP1); with no plane this reads one register and is OK
        const uint32_t st = disp2DpPlane(N48D2_OP_PLANEOFF, c.r->d2, c.bctx);
        N48LOG("DP2 down: disp2 planeoff (instance 1) -> status %u (%s)", st, n48d2_status_name(st));
        if (st != N48D2_OK && all) { all = false; keep = *c.r; keep.stage = 19; keep.rc = N48DP2_PLANE; keep.value = st; }
    }
    c.r->stage = 20;
    step(20, upd(c, abs2(R.kVidStream), 1u, 0u));
    step(21, upd(c, abs2(R.kFifo0), 1u, 0u));
    if (rd(abs2(R.kBeEn)) & 1u) { uint8_t d3 = 2; (void)dcn41_aux1_transfer(&c.link.aux_io, &c.link.aux, true, true, 0x600, &d3, 1); step(22, cmd_disable(c)); }
    step(23, upd(c, abs2(R.kLinkCntl), 0x10u, 0u));
    step(24, upd(c, abs2(R.kFeEn), 1u, 0u) && upd(c, abs2(R.kFeClk), 0x10u, 0u) && upd(c, abs2(R.kBeCntl), 0x7f00u, 0u) && upd(c, abs1(R.kSymclk), 0x10u, 0u));
    {
        uint64_t out[13] = {};
        const uint32_t st = disp2Dp(N48D2_OP_OFF, out, 13);
        c.r->d2_status = st; keep.d2_status = st;
        N48LOG("DP2 down: disp2 off (instance %u) -> status %u (%s)", (unsigned)N48D2_INST_MONA, st, n48d2_status_name(st));
        if (st != N48D2_OK && all) { all = false; keep = *c.r; keep.stage = 25; keep.rc = N48DP2_TIMING; keep.value = st; }
    }
    step(26, upd(c, abs1(kRateCntl), kRateDtoEnable | kRateSrcSel, 0u) && upd(c, abs1(kDtbclkP), kDtbclkP1En, 0u) && upd(c, abs1(R.kSymclk), kSymclkRootEnable, 0u));
    if (!all) { const uint32_t cmds = c.r->commands; *c.r = keep; c.r->commands = cmds; c.faulted = true; }
    return all;
}
// ---- 866 (hot-plug) ---------------------------------------------------------------------------------------------------------------------------------
// The sink left its connector: the stream, the encoder and the transmitter of the link go off (the same steps as `down`, 20..24 and the symbol clock),
// and NOTHING else: pipe 1 keeps its clock, its timing, its plane and its rate, so macOS keeps presenting to a display it still has.
bool run_unlink(Ctx &c) {
    c.r->stage = 70;
    if (!gUp || !gLinkLive) return stop(c, N48DP2_STATE, 70, 0, gLinkLive);
    if (gHdmiLive) return stop(c, N48DP2_STATE, 70, 0, 2u);      // hp2: the DisplayPort unlink never touches the HDMI row
    bool all = true; Navi48Dp2Report first = *c.r;
    auto step = [&](uint32_t stage, bool ok) { if (!ok && all) { all = false; first = *c.r; first.stage = stage; } c.faulted = false; };
    step(71, upd_soft(c, abs2(R.kVidStream), 1u, 0u));
    step(72, upd_soft(c, abs2(R.kFifo0), 1u, 0u));
    if (rd(abs2(R.kBeEn)) & 1u) step(73, cmd_disable(c));
    step(74, upd_soft(c, abs2(R.kLinkCntl), 0x10u, 0u));
    step(75, upd_soft(c, abs2(R.kFeEn), 1u, 0u) && upd_soft(c, abs2(R.kFeClk), 0x10u, 0u) && upd_soft(c, abs2(R.kBeCntl), 0x7f00u, 0u) && upd_soft(c, abs1(R.kSymclk), 0x10u, 0u));
    step(76, upd_soft(c, abs1(R.kSymclk), kSymclkRootEnable, 0u));
    gLinkLive = 0;
    N48LOG("DP2 unlink (connector %u): %s; back end enable reads 0x%x; pipe 1 keeps running (OTG1_CONTROL 0x%08x)", gConnReal, all ? "done" : "done with a failed step", rd(abs2(R.kBeEn)), rd(abs2(kOtgControl)));
    if (!all) { const uint32_t cmds = c.r->commands; *c.r = first; c.r->commands = cmds; c.faulted = true; }
    return all;
}
// A sink is on connector `real`: the link comes up again for the pipe that never stopped. `up` without its clock and timing stages (the pixel-rate DTO
// and OTG1 are live) and with the stream attributes of the rate the pipe runs now.
bool run_relink(Ctx &c, uint32_t real) {
    c.r->stage = 60;
    if (!gUp || gLinkLive) return stop(c, N48DP2_STATE, 60, 0, gLinkLive);
    if (gHdmiLive) return stop(c, N48DP2_STATE, 60, 0, 2u);      // hp2: never while HDMI drives the slot
    if (!conn_allowed(real)) return stop(c, N48DP2_LAYOUT, 2, 0, real, amdgpu::gPortSwap.port);
    if (!gRateMode || !ctx_mode(c, gRateMode)) return stop(c, N48DP2_STATE, 61, 0, gRateMode);
    const uint32_t otg = rd(abs2(kOtgControl));
    if ((otg & 0x10001u) != 0x10001u) return stop(c, N48DP2_STATE, 62, abs2(kOtgControl), otg, 0x10001);          // the pipe must be running
    set_connector(real);
    c.r->connector = real;
    if (!preconditions(c, false)) return false;
    const uint32_t be = rd(abs2(R.kBeEn));
    if (be == 0xffffffffu || (be & 1u)) return stop(c, N48DP2_NOT_IDLE, 3, abs2(R.kBeEn), be);                     // an encoder someone else lit is never taken
    if (!(stage_pad(c) && stage_caps(c))) return false;
    (void)read_edid(c);
    c.r->edid_same = (gEdidBootValid && gEdidLen >= 128u && !memcmp(gEdid, gEdidBoot, 128u)) ? 1u : 0u;
    // 876 (live swap, stage L1): which display is this, and does it list the mode the pipe scans? Decided here, taken only if the link comes up. An EDID that could not
    // be read decides nothing (everything stays as it was).
    bool swapKnown = false; uint32_t swapMask = n48dp2m::kMaskAll; n48dp2m::Swap swap{ 0u, gSwapBefore, gSinkState };
    if (gEdidBootValid && gEdidLen >= 128u) {
        const uint8_t *e = gEdid; uint32_t el = gEdidLen;
        if (gFakeSink) { el = n48dp2m::fake_sink(gEdid, gEdidLen, gFakeEdid); e = gFakeEdid; c.r->edid_same = 0u; }
        const bool same = c.r->edid_same != 0u;
        swapMask = same ? n48dp2m::kMaskAll : n48dp2m::sink_mask(e, el, gModes, c.plan.link_khz);
        swap = n48dp2m::swap_plan(gModes, same, swapMask, gRateMode, gSwapBefore);
        swapKnown = true;
    }
    if (c.faulted || c.link.aux.poisoned) return stop(c, N48DP2_AUX, 150, 0x80000050u);
    if (c.pixKhz > n48dp2r::link_max_khz(c.plan.link_khz, 4u)) return stop(c, N48DP2_CAPS, 2, 0, c.pixKhz, c.plan.link_khz);   // this sink's link does not carry the running rate
    const bool ok = stage_route(c) && stage_enable(c) && stage_sink(c) && stage_train(c) && stage_exit(c) && stage_attributes(c) && stage_unblank(c) && stage_verify(c);
    if (ok) { gLinkLive = 1; gLinkKhz = c.plan.link_khz; }
    if (ok && swapKnown) {
        gSinkMask = swapMask; gSinkState = swap.state; gSwapBefore = swap.before; gSwapWant = swap.want;
        N48LOG("DP2 relink: %s; it lists table rows 0x%04x; the pipe scans mode %u -> %s%s", swap.state == 0u ? "the display read at boot" : gFakeSink ? "ANOTHER display (test switch)" : "ANOTHER display",
               swapMask & ((1u << gModes.n) - 1u), gRateMode, swap.want ? "the watcher changes to mode" : "stays", swap.state == 3u ? " (it does not list the base timing either: a restart is needed for its own modes)" : "");
        if (swap.want) N48LOG("DP2 relink: mode wanted %u (to restore later: %u)", swap.want, swap.before);
    }
    // 917 (stage L2): is this the display macOS knows? If not (and an aux framebuffer watches), the watcher adopts it BEFORE stage L1's mode change is considered.
    if (ok) {
        const uint8_t *seen = (gFakeSink && swapKnown) ? gFakeEdid : gEdid;
        // hp1: with no display published yet (the idle slot) every display whose EDID was read is adopted; one that cannot be (nobody watches, EDID not read) is held
        const bool read = gEdidLen >= 128u;
        const bool want917 = gEdidPubValid && gEdidLen >= 128u && memcmp(seen, gEdidPub, 128u) != 0 && live_swap_on();      // 917's rule, unchanged: what decides while macOS knows a display
        const n48dp2i::Relinked rl = n48dp2i::relinked(slot_known(), want917, read, live_swap_on());
        gLiveWant = rl == n48dp2i::Relinked::Adopt ? 1u : 0u;
        if (gLiveWant) N48LOG("DP2 relink: %s -> the watcher adopts it (stage L2)", slot_known() ? "this is not the display macOS knows" : "the first display of the idle slot");
        else if (rl == n48dp2i::Relinked::Hold) N48LOG("DP2 relink: the idle slot's first display cannot be given to macOS (EDID %s, aux watcher %s): the slot stays offline", read ? "read" : "NOT read", live_swap_on() ? "on" : "off");
    }
    if (!ok) {      // leave nothing half-lit: the same steps as an unlink, best effort. The first failure stays in the report
        const Navi48Dp2Report keep = *c.r; c.faulted = false;
        (void)upd_soft(c, abs2(R.kVidStream), 1u, 0u); (void)upd_soft(c, abs2(R.kFifo0), 1u, 0u);
        if (rd(abs2(R.kBeEn)) & 1u) (void)cmd_disable(c);
        c.faulted = false;
        (void)(upd_soft(c, abs2(R.kLinkCntl), 0x10u, 0u) && upd_soft(c, abs2(R.kFeEn), 1u, 0u) && upd_soft(c, abs2(R.kFeClk), 0x10u, 0u) && upd_soft(c, abs2(R.kBeCntl), 0x7f00u, 0u) && upd_soft(c, abs1(R.kSymclk), 0x10u, 0u));
        const uint32_t cmds = c.r->commands; *c.r = keep; c.r->commands = cmds; c.faulted = true;
    }
    N48LOG("DP2 relink on connector %u (accessor number %u): %s; rate mode %u (%u kHz), link %u kHz, EDID %s the one read at boot", real, R.conn, ok ? "LIVE" : "FAILED", gRateMode, c.pixKhz, c.plan.link_khz,
           c.r->edid_same ? "is" : "is NOT");
    return ok;
}
// The transport that keeps the firmware-command flag while nothing runs (the caller holds gDpLtBusy, so nothing can start): the forward transport of a
// live high rate, or the return transport of a completed return. nullptr = the flag is held by something that is working (or broken): refuse.
dcn41_dmub_ring *ring_owner() {
    auto idle = [](const dcn41_dmub_ring &r) { return r.magic == n48dpringreturn::RingMagic && r.wptr == r.rptr && r.submitted == r.reported && r.capacity && r.wptr < r.capacity; };
    auto &f = gDpTransport; auto &b = gDp160ReturnHardware.transport;
    if (f.active && f.locked && !f.faulted && !f.transferredToReturn && !f.capturing && !f.phy.poisoned && !f.link.aux.poisoned && !f.link.aux.engine_held &&
        !f.stream.faulted && !f.pipeline.faulted && !f.modes.faulted && idle(f.ring)) return &f.ring;
    if (b.completedReturnIdle() && idle(b.ring)) return &b.ring;
    return nullptr;
}
}   // namespace dp2e

bool dp2LinkUp() { return dp2e::gUp != 0u; }
// hp1: the slot came up without a display and none has been adopted yet (the nub's snapshot carries the stand-in EDID, macOS is told offline)
bool dp2IdleSlot() { return dp2e::gIdleStart != 0u && dp2e::gEdidPubValid == 0u; }
bool dp2IdleWanted(uint32_t nvram, bool dp2Allowed, bool foreign, bool hdmi, bool dp2Sink) { return n48dp2i::wanted(nvram, dp2Allowed, foreign, hdmi, dp2Sink); }
uint32_t dp2IdleConnector();
bool dp2HdmiOnSlot(bool hdmiEdid, bool searched, bool dp2Sink, uint32_t idleNvram, bool dp2Allowed, bool foreign, bool hdmiRow, bool routeD, bool oldStage) {      // 0.1.114
    return n48dp2i::hdmi_on_slot(hdmiEdid, searched, dp2Sink, idleNvram, dp2Allowed, foreign, hdmiRow, routeD, oldStage) && dp2IdleConnector() != n48dp2i::kNone;
}
static_assert(kDp2NoConnector == n48dp2i::kNone, "the boot path's 'no connector' is the pure header's");
// hp1: the connector the idle slot is parked on at boot (n48dp2i::kNone = none may carry a second link)
uint32_t dp2IdleConnector() { const bool a[3] = { dp2e::conn_allowed(0u), dp2e::conn_allowed(1u), dp2e::conn_allowed(2u) }; return n48dp2i::first_connector(a); }
// 863: the first two blocks of the EDID read over AUX2 (false = not read, or the display has no extension block: the caller uses the one-block form)
void dp2CacheEdid(const uint8_t *e, uint32_t n) { dp2e::gEdidCacheLen = 0; if (e && n >= 128u && n % 128u == 0u && n <= sizeof dp2e::gEdidCache && !dp2e::edid_standin(e, n)) { memcpy(dp2e::gEdidCache, e, n); dp2e::gEdidCacheLen = n; } }   // local patch v17
void dp2SeedEdid(const uint8_t *e, uint32_t n) { dp2e::gEdidSeedLen = 0; if (e && n >= 128u && n <= sizeof dp2e::gEdidSeed) { memcpy(dp2e::gEdidSeed, e, n); dp2e::gEdidSeedLen = n; } }   // local patch v13
bool dp2Edid256(uint8_t out[256]) {
    if (dp2e::gEdidLen < 256u || !out) return false;
    memcpy(out, dp2e::gEdid, 256u);
    return true;
}
void dp2RateSet(uint32_t mode, uint32_t waitMs, struct ::Navi48Dp2Report *out);   // navi48_dp2_rate.inc
void dp2HotplugStart();   // navi48_dp2_hotplug.inc
void dp2ModelRun(uint32_t mode, struct ::Navi48Dp2Report *out);   // navi48_dp2_model.inc
void dp2ModesBuild();     // navi48_dp2_model.inc (869)
void dp2HotplugPause(bool paused);
// 866: which connector the second link is brought up on (the boot path names it before `up`). Refused while the link exists
bool dp2SetConnector(uint32_t real) { if (dp2e::gUp || !dp2e::conn_allowed(real) || __atomic_load_n(&dp2e::gBusy, __ATOMIC_ACQUIRE)) return false; dp2e::set_connector(real); return true; }
uint32_t dp2Connector() { return dp2e::gConnReal; }
// 873 (S3c step 3): the base-timing trial switch; read by the next `up` (stage_base). 0 = the EDID's preferred timing.
// 876: a mode the user chose through macOS is the mode to keep: nothing is restored over it when the boot display returns
void dp2SwapForget() { dp2e::gSwapBefore = 0u; }
void dp2SetBaseVic(uint32_t vic) { dp2e::gBaseVic = vic < 256u ? vic : 0u; }
void dp2SetBaseOnly(bool on) { dp2e::gBaseOnly = on ? 1u : 0u; }
// what the last `up` decided: the geometry's w, h, the base timing's pixel clock (kHz), n48dp2m::pick_base's source, n48dp2r::BaseWhy, the number of model fields
void dp2BaseInfo(uint32_t v[6]) { v[0] = gD1Geom.surf.w; v[1] = gD1Geom.surf.h; v[2] = dp2e::gBase.pixelClockKHz; v[3] = dp2e::gBaseSrc; v[4] = dp2e::gBaseWhy; v[5] = gD1Geom.n_ovr; }
// Selector 34. Returns non-zero only for a malformed call; everything else is in the report (rc).
// `tpl` != 0 = one firmware command template (navi48_dmubcmd.h) instead of the op's own work: dp2ThirdTemplate below.
uint32_t dp2x(uint32_t op, uint64_t magic, struct ::Navi48Dp2Report *out, amdgpu::BringupContext *ctx, uint32_t tpl) {
    using namespace dp2e;
    if (!out || op > N48DP2_OP_LAST) return 1;
    memset(out, 0, sizeof(*out));
    out->version = 1; out->op = op; out->connector = dp2e::gConnReal;
    const uint64_t t0 = us_now();
    if (!d2_latched_on()) { out->rc = N48DP2_OFF; return 0; }
    if (!gDcn.dev || !__atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE)) { out->rc = N48DP2_NO_DEVICE; return 0; }
    if (op == N48DP2_OP_STATUS) { report_regs(out); out->us = us_now() - t0; return 0; }
    if (magic != N48DP2_MAGIC) return 1;
    if (op >= N48DP2_OP_MODEL60 && op <= N48DP2_OP_MODEL165) { dp2ModelRun(op - N48DP2_OP_MODEL60 + 1u, out); return 0; }      // 868: arithmetic only: no flag, no register
    if (op == N48DP2_OP_FAKEOFF || op == N48DP2_OP_FAKEON) { dp2e::gFakeSink = op == N48DP2_OP_FAKEON ? 1u : 0u; N48LOG("DP2 live swap test: the next relink treats the display as %s", dp2e::gFakeSink ? "ANOTHER one (base block, another serial, no extension)" : "itself"); report_regs(out); out->us = us_now() - t0; return 0; }
    // 878 withdrew the live move of 877 (it froze the machine on its first hardware trial, 12 Nov 2026; the cause was never found). 10 Dec 2026: it
    // is back for TRIALS behind NVRAM navi48-mainmove=1 (read once at the watcher's start), with a trace file of every step (mm_crumb). The ops
    // only pause / resume the watcher of a boot that has the switch; without the switch they are ignored as in 878.
    if (op == N48DP2_OP_MAINHPOFF || op == N48DP2_OP_MAINHPON) {
        if (dp2e::gMainMoveSwitch) dp2e::gMainHp = op == N48DP2_OP_MAINHPON ? 1u : 0u; else dp2e::gMainHp = 0u;
        N48LOG("DP main move: op %u: the watcher is %s%s", op, dp2e::gMainHp ? "ARMED" : "off", dp2e::gMainMoveSwitch ? "" : " (NVRAM navi48-mainmove is not 1: the op is ignored)"); report_regs(out); out->us = us_now() - t0; return 0; }
    if (op == N48DP2_OP_HPOFF || op == N48DP2_OP_HPON) { dp2HotplugPause(op == N48DP2_OP_HPOFF); report_regs(out); out->us = us_now() - t0; return 0; }
    // Stage 5: the 4K engine has this link (high rate on pipes 1 + 3, or in a round): nothing of this engine may run on it. Asked again later.
    if (dp2EngineOwnsLink()) { out->rc = N48DP2_BUSY; out->reason = 3; report_regs(out); out->us = us_now() - t0; return 0; }
    if (op >= N48DP2_OP_RATE60 && op <= N48DP2_OP_RATE165) { dp2RateSet(op - N48DP2_OP_RATE60 + 1u, 0u, out); return 0; }   // 864 (S2b): takes both flags itself
    if (op > N48DP2_OP_MODE_BASE && op <= N48DP2_OP_MODE_BASE + 16u) { dp2RateSet(op - N48DP2_OP_MODE_BASE, 0u, out); return 0; }      // 869: any id of the mode table
    if (__atomic_exchange_n(&dp2e::gBusy, 1u, __ATOMIC_ACQ_REL)) { out->rc = N48DP2_BUSY; out->reason = 1; return 0; }
    if (!dpOperationAcquire()) { __atomic_store_n(&dp2e::gBusy, 0u, __ATOMIC_RELEASE); out->rc = N48DP2_BUSY; out->reason = 2; if (vcnHoldsDisplay()) dp2e::gOpBusyVcn = 1u; return 0; }   // a 4K transition (or its plan) is running; hp5: or a VCN bracket
    struct Unlock { ~Unlock() { __atomic_store_n(&gDpLtBusy, 0u, __ATOMIC_RELEASE); __atomic_store_n(&dp2e::gBusy, 0u, __ATOMIC_RELEASE); } } unlock;
    vrrSuspendPipe(1u, "a second-display operation");   // 0.1.149
    if (op == N48DP2_OP_UFCLEAR) {    // 862: diagnosis of the pipe-3 underflow seen with the second display active. Each register: read, bit 31 = 1, bit 31 = 0, read.
        out->stage = 40;
        static const uint32_t kCntl[3] = { 0x5f4u, 0x6d0u, 0x888u };      // HUBP0 / HUBP1 / HUBP3 _DCHUBP_CNTL (segment 2)
        for (unsigned i = 0; i < 3 && out->rc == 0u; ++i) {
            const uint32_t a = abs2(kCntl[i]), before = rd(a);
            out->d2[i * 2u] = before;
            if (before == 0xffffffffu) { out->rc = N48DP2_STATE; out->reason = 40; out->reg = a; break; }
            if (i == 1u) { out->d2[3] = before; continue; }      // pipe 1 (the second display's held plane) is only read: its bit 31 was left set by `show`
            if (!dcn41_allow_write(&gDcn.allow, a, before | 0x80000000u, "dp2-ufclear")) { out->rc = N48DP2_ALLOW; out->reason = 41; out->reg = a; break; }
            amdgpu::WREG32(*gDcn.dev, a, before | 0x80000000u);
            dcn_udelay(nullptr, 50);
            amdgpu::WREG32(*gDcn.dev, a, rd(a) & ~0x80000000u);
            out->d2[i * 2u + 1u] = rd(a);
        }
        out->us = us_now() - t0;
        N48LOG("DP2 underflow clear: HUBP0 0x%08llx -> 0x%08llx, HUBP1 0x%08llx -> 0x%08llx, HUBP3 0x%08llx -> 0x%08llx (rc %u)",
               out->d2[0], out->d2[1], out->d2[2], out->d2[3], out->d2[4], out->d2[5], out->rc);
        return 0;
    }
    if (op >= N48DP2_OP_PLANE && op <= N48DP2_OP_PLANEOFF) {      // 864: 863 had `op >= PLANE`, which sent `edid` (8) to disp2 as a planeoff (refused only because the plane was held). 856 (M-B1): the plane ops send no firmware command: no ring. The link must be up; the 4K must be at 60 Hz (pipe 1 has detile buffer).
        out->stage = 30u + (op - N48DP2_OP_PLANE);
        const uint32_t det1 = rd(abs2(0x4bcu));
        out->det1 = det1;
        if (op != N48DP2_OP_PLANEOFF && !dp2e::gUp) { out->rc = N48DP2_STATE; out->reason = 30; }
        else if (op == N48DP2_OP_PLANE && (det1 == 0xffffffffu || !(det1 & 0x1fu))) { out->rc = N48DP2_PLANE; out->reason = 31; out->reg = abs2(0x4bcu); out->value = det1; }
        else if (op == N48DP2_OP_PLANE && !ctx) { out->rc = N48DP2_STATE; out->reason = 32; }
        else {
            const uint32_t d2op = op == N48DP2_OP_PLANE ? N48D2_OP_PLANE : op == N48DP2_OP_SHOW ? N48D2_OP_SHOW : N48D2_OP_PLANEOFF;
            const uint32_t st = disp2DpPlane(d2op, out->d2, ctx);
            out->d2_status = st;
            if (st != N48D2_OK) { out->rc = N48DP2_PLANE; out->reason = 33; out->value = st; }
        }
        report_regs(out);
        out->us = us_now() - t0;
        N48LOG("DP2 op %u (plane): rc %u reason %u disp2 status %u (%s); DET1_CTRL 0x%08x; %llu us", op, out->rc, out->reason, out->d2_status, n48d2_status_name(out->d2_status), det1, (unsigned long long)out->us);
        return 0;
    }
    // the firmware-command ring: ours when the flag is free, else borrowed from the 4K's idle transport (nothing else may hold the flag)
    dcn41_dmub_ring *lender = nullptr; bool ownFlag = false;
    if (!__atomic_exchange_n(&gDmBusy, 1u, __ATOMIC_ACQ_REL)) ownFlag = true;
    else if ((lender = ring_owner()) == nullptr) { out->rc = N48DP2_BUSY; out->reason = 3; return 0; }
    out->ring_mode = ownFlag ? 1u : lender == &gDpTransport.ring ? 2u : 3u;
    Ctx *c = IONew(Ctx, 1);
    if (!c) { if (ownFlag) __atomic_store_n(&gDmBusy, 0u, __ATOMIC_RELEASE); out->rc = N48DP2_STATE; out->reason = 3; return 0; }
    memset((void *)c, 0, sizeof(*c));
    c->r = out; c->start = t0; c->deadline = t0 + 4000000ull; c->faulted = false; c->bctx = ctx;
    out->dmub_mode = dmubMode();
    aux_init(*c);
    if (!dp2e::gModes.n) n48dp2r::fixed_table(dp2e::gModes);      // 869: before the first `up` built the real table
    (void)ctx_mode(*c, 1u);      // `up` always starts the pipe at 60 Hz
    bool ok = false;
    if (tpl) {      // (third display) the monitor B's template through THIS sender (the ring of whichever firmware runs)
        const n48dm_tpl *t = n48dm_tpl_get(tpl);
        out->stage = 240u + (tpl & 15u);
        if (!t) ok = stop(*c, N48DP2_BAD_ARG, 247, tpl);
        else if (disp2Held() || dp2e::gHdmiLive) ok = stop(*c, N48DP2_STATE, 248, tpl, dp2e::gHdmiLive);      // the monitor B's plane is held, or the slot's HDMI row owns PHY D / DIG3 / PLL3
        else {
            dcn41_dmub_cmd cmd; dcn41_dmub_cmd_zero(&cmd);
            cmd.header = t->dw[0]; memcpy(cmd.payload, &t->dw[1], 16);
            ok = send(*c, cmd, 249);
            N48LOG("DP2 engine: template %s (%08x %08x %08x %08x %08x) %s, firmware mode %u", t->name, t->dw[0], t->dw[1], t->dw[2], t->dw[3], t->dw[4], ok ? "sent and consumed" : "NOT sent", c->mode);
        }
    }
    else if (op == N48DP2_OP_PROBE) ok = preconditions(*c, false) && stage_pad(*c) && stage_caps(*c);
    else if (op == N48DP2_OP_EDID) { ok = preconditions(*c, false) && stage_pad(*c) && read_edid(*c); if (!ok && !out->rc) { out->rc = N48DP2_AUX; out->reason = 151; out->value = dp2e::gEdidStatus; } }
    else if (op == N48DP2_OP_UP) {
        ok = run_up(*c);
        if (ok) {
            dp2e::gUp = 1; dp2e::gLinkLive = 1; dp2e::gLinkKhz = c->plan.link_khz; dp2e::gRateMode = 1u;
            dp2e::gSinkMask = n48dp2m::kMaskAll; dp2e::gSinkState = 0u; dp2e::gSwapWant = 0u; dp2e::gSwapBefore = 0u;      // 876: this display IS the boot display
            if (dp2e::gEdidLen >= 128u) { memcpy(dp2e::gEdidBoot, dp2e::gEdid, 128u); dp2e::gEdidBootValid = 1; memcpy(dp2e::gEdidPub, dp2e::gEdid, 128u); dp2e::gEdidPubValid = 1; }
            dp2e::gLiveWant = 0u;      // 917: this display IS the one macOS gets
            dp2ModesBuild();      // 869: the mode table from the EDID that `up` just read (thread context: the model's arithmetic is allowed here)
            dp2HotplugStart();
        }
    }
    else if (op == N48DP2_OP_UPIDLE) {      // hp1: the slot without a display
        ok = run_up_idle(*c);
        if (ok) {
            dp2e::gUp = 1; dp2e::gLinkLive = 0; dp2e::gLinkKhz = 0; dp2e::gRateMode = 1u;
            dp2e::gSinkMask = n48dp2m::kMaskAll; dp2e::gSinkState = 0u; dp2e::gSwapWant = 0u; dp2e::gSwapBefore = 0u;
            dp2e::gEdidBootValid = 0; dp2e::gEdidPubValid = 0; dp2e::gLiveWant = 0u;
            dp2e::gIdleStart = 1u; dp2e::gLive = n48dp2i::kStart;      // macOS is told OFFLINE from the framebuffer's start
            N48LOG("DP2 idle slot: pipe 1 runs at the typed 1920x1080@60 raster with no link (parked on connector %u); the watcher lights it on the first free DisplayPort connector that gets a sink", dp2e::gConnReal);
            dp2HotplugStart();
        }
    }
    else if (op == N48DP2_OP_HDMIUP) ok = run_hdmi_up(*c);                                                   // hp2: the slot's HDMI row
    else if (op == N48DP2_OP_HDMIDOWN) ok = dp2e::gHdmiLive ? run_hdmi_down(*c) : stop(*c, N48DP2_STATE, 147);
    else if (op > N48DP2_OP_HDMIRATE_BASE && op <= N48DP2_OP_LAST) ok = run_hdmi_rate(*c, op - N48DP2_OP_HDMIRATE_BASE);      // hp3: the HDMI row's rate
    else if (op == N48DP2_OP_UNLINK) ok = run_unlink(*c);
    else if (op >= N48DP2_OP_RELINK0 && op <= N48DP2_OP_RELINK2) ok = run_relink(*c, op - N48DP2_OP_RELINK0);
    else if (op >= N48DP2_OP_MAINMOVE0 && op <= N48DP2_OP_MAINMOVE2) ok = dp2e::gMainMoveSwitch ? run_main_move(*c, op - N48DP2_OP_MAINMOVE0) : stop(*c, N48DP2_LAYOUT, 79u, 0, op, 0);      // 878: the live move of 877 is WITHDRAWN (it froze the machine); run_main_move is not reachable
    else if (op == N48DP2_OP_DOWN) { ok = preconditions(*c, false) && run_down(*c); dp2e::gUp = 0; dp2e::gLinkLive = 0; dp2e::gLinkKhz = 0; }
    else { out->rc = N48DP2_BAD_ARG; }
    if (ok) out->rc = N48DP2_OK;
    report_regs(out);
    report_edid(out);
    out->us = us_now() - t0;
    N48LOG("DP2 op %u: rc %u stage %u reason %u reg 0x%x value 0x%x expect 0x%x; %u firmware command(s); %llu us", op, out->rc, out->stage, out->reason, out->reg, out->value, out->expect,
           out->commands, (unsigned long long)out->us);
    if (lender && c->ringReady) {     // hand the moved ring back: only an idle ring whose hardware pointers are exactly ours
        const uint32_t rp = rd(abs2(DCN41_DMCUB_INBOX1_RPTR)), wp = rd(abs2(DCN41_DMCUB_INBOX1_WPTR));
        const bool idle = rp == c->ring.wptr && wp == c->ring.wptr && c->ring.wptr < c->ring.capacity && lender->capacity == c->ring.capacity && lender->ring_addr == c->ring.ring_addr;
        N48LOG("DP2 ring: borrowed from the 4K transport at 0x%x, now 0x%x (hardware read 0x%x write 0x%x): %s", lender->wptr, c->ring.wptr, rp, wp,
               idle ? "handed back" : "NOT handed back (the 4K's next rate change will refuse; restart to change rates)");
        if (idle) { lender->wptr = c->ring.wptr; lender->rptr = c->ring.wptr; }
        else out->ring_mode |= 0x100u;
    }
    IODelete(c, Ctx, 1);
    if (ownFlag) __atomic_store_n(&gDmBusy, 0u, __ATOMIC_RELEASE);
    return 0;
}
uint32_t dp2(uint32_t op, uint64_t magic, struct ::Navi48Dp2Report *out, amdgpu::BringupContext *ctx) { return dp2x(op, magic, out, ctx, 0u); }
// (third display, stage 1) the three firmware commands of the boot HDMI stage (pixel clock for OTG2 on PLL3, PHY D on, DIG3 stream setup; 1920x1080@60 DVI)
// when the second DisplayPort display's firmware is already loaded: verb 95 speaks the pre-OS ring only and refuses there (status 22). 1 = bad template.
uint32_t dp2ThirdTemplate(uint32_t tpl, struct ::Navi48Dp2Report *out, amdgpu::BringupContext *ctx) {
    if (tpl != N48DM_TPL_PCLK_OTG2_ON && tpl != N48DM_TPL_PHYD_ENABLE_DVI && tpl != N48DM_TPL_DIGD_SETUP_DVI &&
        !(::n48d2_monb_on_c && tpl >= N48DM_TPL_PCLK_OTG2C_ON && tpl <= N48DM_TPL_DIGC2_SETUP_DVI)) return 1;      // local 3display
    return dp2x(N48DP2_OP_PROBE, N48DP2_MAGIC, out, ctx, tpl);
}
