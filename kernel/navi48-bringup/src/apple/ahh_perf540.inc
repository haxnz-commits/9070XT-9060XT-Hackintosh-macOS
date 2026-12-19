// ahh_perf540.inc — part of AppleHardwareHook.cpp: the perf540 instrument (switch 96) and its readout.
// Included in place by AppleHardwareHook.cpp (one translation unit: the statics and the order are those of the
// original single file). Not compiled on its own.

// =============================================================================================================================
// (instrument list T1-T11; gfx_perf540.h) SWITCH 96, perf540: THE CORE. A LOG-ONLY instrument:
// nothing here writes a register, a page table or anything of Apple's, and no answer of any rule reads what it counts. OFF (the
// default and the boot value; the `gfxneuter 96` verb is gN48Pf540On's only writer, Navi48Bringup.cpp owns it) every timed site
// pays ONE load of the switch (pf_t0 / pf_on) and reads no clock. ON a timed site adds ONE clock pair (clock_get_uptime, the
// glass531 wrappers' clock) and relaxed-atomic adds into these file-scope statics. Constant for an arm: the continuous mid-arm
// guard refuses a change while one stands.
static n48_pf_tot gPf {};              // the live accumulators (t, histograms, counters, walks, hook_max); pm / x filled at a snapshot
static n48_pf_dm gPfWalkDm {};         // T11: the shadow walk cache (would-hit only)
static n48_pf_dm gPfHmapDm {};         // T11: the shadow host-page cache (would-hit only)
static n48_pf_dm gPfXfDm {};           // T8: the shadow cross-frame pgmid memo (would-hit only)
static volatile uint32_t gPfGen { 0u };   // bumped at every GFX hook call while ON: "per pass" / "per call" for the shadows
static inline uint32_t pf_on() { return __atomic_load_n(&gN48Pf540On, __ATOMIC_RELAXED); }
static inline uint64_t pf_ticks() { uint64_t t = 0ull; clock_get_uptime(&t); return t; }
// A timed site's start: n48_pf_begin reads the clock only when ON (0 = not timed).
static inline uint64_t pf_t0() { return n48_pf_begin(pf_on(), &pf_ticks); }
static inline uint64_t pf_ns(uint64_t t0, uint64_t t1)
{
    uint64_t ns = 0ull;
    if (t1 >= t0) absolutetime_to_nanoseconds(t1 - t0, &ns);
    return ns;
}
static inline void pf_add(uint32_t id, uint64_t ns)
{
    if (id >= N48_PF_T_N) return;
    __atomic_fetch_add(&gPf.t[id].n, 1ull, __ATOMIC_RELAXED);
    __atomic_fetch_add(&gPf.t[id].ns, ns, __ATOMIC_RELAXED);
}
static inline void pf_count(uint32_t c, uint64_t v) { if (c < N48_PF_C_N) __atomic_fetch_add(&gPf.c[c], v, __ATOMIC_RELAXED); }
static __attribute__((noinline)) void pf_note_slow(uint32_t id, uint64_t t0) { pf_add(id, pf_ns(t0, pf_ticks())); }
// A timed site's end: a test of the site's own start (0 = OFF: nothing, no clock).
static inline void pf_note(uint32_t id, uint64_t t0) { if (t0) pf_note_slow(id, t0); }
// A whole function as one timed site (every return path), optionally under a JUDGE MM sub-tag (gfx_mmhold.h N48_MMT_J_*).
struct Pf540Scope {
    explicit Pf540Scope(uint32_t id, uint32_t sub = 0u) : id_(id), t_(pf_t0()), tok_(t_ && sub ? navi48_mm_taker_push_sub(sub) : 0u) {}
    ~Pf540Scope() { if (tok_) navi48_mm_taker_pop(tok_); pf_note(id_, t_); }
    Pf540Scope(const Pf540Scope &) = delete;
    Pf540Scope &operator=(const Pf540Scope &) = delete;
private:
    uint32_t id_;
    uint64_t t_;
    uint32_t tok_;
};
// T7 + T11: one host page's IOMemoryDescriptor create -> release (ON only), and the shadow host-page cache's would-hit.
static __attribute__((noinline)) void pf_hmap(uint32_t id, uint64_t t0, uint64_t page)
{
    pf_add(id, pf_ns(t0, pf_ticks()));
    uint32_t any = 0u;
    const uint32_t same = n48_pf_dm_probe(&gPfHmapDm, (page >> 12) | 1ull << 63, __atomic_load_n(&gPfGen, __ATOMIC_RELAXED), &any);
    pf_count(N48_PF_C_HMAP_ASKED, 1u);
    if (same) pf_count(N48_PF_C_HMAP_HIT_CALL, 1u);
    if (any) pf_count(N48_PF_C_HMAP_HIT_ANY, 1u);
}
static void pf_arm_stop();   // at the CONTINUOUS STOP (xd_shot_finish); defined with the reports below
static void wc98_arm_stop();   // (switch 98) defined with its report below
static void hm100_arm_stop();  // build 0.0.543 item A (switch 100): defined with its report below
static void wo99_arm_stop();   // build 0.0.541 item 6 (switch 99): defined beside gXdDepArm below
static void lr107_arm_stop();  // (switch 107) defined beside lr107_report_line below
static void r5w_arm_stop();    // (switch 104) defined beside gR5Ring below
static void rfb_arm_stop();    // (switch 105) defined beside gRect92S below
static void st103_arm_stop();  // (switch 103) defined beside gP87Ts below
static __attribute__((noinline)) void pf_present(uint64_t t0, uint32_t copy);   // T10, hw_p73_present (ON only); below too

// `vmib`'s line through WindowServer's own root (verb thread). Refreshes the selection first, so the binding it names is the
// one the evidence supports NOW, and resolves only through the VMID recorded for it while that VMID's base still names its root.
// R1-MEMDST.md Q2 ("UNRESOLVED (gfxc_page extended to return the leaf)") — `leafOut`, DEFAULTED so all 21 existing
// call sites are unchanged: when supplied, filled with the RAW leaf PTE this walk resolved through (whichever
// level actually terminated it, matching `isSys`'s own source), 0 on any return-false path. Nothing else about the
// walk changes.
static bool gfxc_page(const GfxcVm &vm, uint64_t va, uint64_t &pageBase, bool &isSys, uint64_t *leafOut = nullptr);   // defined just below
static void ws_vmib_line(uint64_t va) {
    if (!gWsLock) { HWLOG("vmib: through WindowServer's OWN root: NOT AVAILABLE (the source hook never installed)"); return; }
    WsLive L;
    ws_liveness(L);
    IOLockLock(gWsLock);
    WsFrame tmp {};
    static n48_ws_rec recs3[kVmCtxSlots];   // verb thread, under gWsLock
    uint32_t complete = 0;
    const uint32_t n = ws_snapshot(recs3, 0ull, tmp, L, &complete);
    (void)n48_ws_update_table(&gWs, recs3, n, complete);
    wc98_ws_gen_note();   // (switch 98) a moved binding bumps the walk cache's generation
    const n48_ws w = gWs;
    IOLockUnlock(gWsLock);
    GfxcVm v {};
    uint32_t c1 = 0, c2 = 0;
    uint64_t page = 0; bool sys = false, ok = false;
    const char *why = "WindowServer NOT IDENTIFIED by owner";
    if (w.state == N48_WS_BOUND && !w.vmid) why = "WindowServer's VMID not yet recorded (no judged frame)";
    else if (w.state == N48_WS_BOUND) {
        if (gfxc_vm_open_vmid(v, w.vmid, c1, c2) != kVmidOpenOk) why = "its VMID's context not openable";
        else if (v.root != w.root) why = "its VMID no longer names its root";
        else if (!(ok = gfxc_page(v, va & ~0xfffull, page, sys))) why = "NOT MAPPED in WindowServer's root";
        else why = "resolved";
    }
    bool vok = false;
    const uint64_t voff = (ok && !sys) ? vmib_to_vram_off(page, v.fbStart, v.vramSize, vok) : 0u;
    HWLOG("vmib: VA %#llx through WindowServer's OWN root (by owner, 0.0.362): state %s, create #%u pid %d VMID %u root %#llx -> "
          "%s: %s page %#llx%s%#llx", (unsigned long long)va, w.state == N48_WS_BOUND ? "BOUND" : n48_ws_state_name(w.state),
          w.seq, w.pid, w.vmid, (unsigned long long)w.root, why, ok ? (sys ? "HOST" : "VRAM") : "UNRESOLVED",
          (unsigned long long)page, (ok && !sys && vok) ? ", VRAM offset " : ", -", (unsigned long long)voff);
}

// The verb's report (`gfxneuter` reads): the binding, the frame verdicts, and per VMID who owned it and what happened to its frames.
static void ws_ident_report() {
    if (!gWsLock) { HWLOG("ws-ident: NOT RUNNING (no lock: the source hook was never installed) - nothing was judged"); return; }
    IOLockLock(gWsLock);
    const n48_ws w = gWs;
    const auto wv = gWsv;
    IOLockUnlock(gWsLock);
    // M4-WS-VMID-VALID: the VALID bit's tally (all zero unless COMMIT was armed; `gfxneuter 4 | 1 << 8` arms it,).
    HWLOG("ws-valid: COMMIT arm now %u; decisions: WRITE %llu, already valid %llu, not bound %llu, not judged %llu, VMID %llu, CNTL "
          "%llu, root %llu, shape %llu, SDMA not proven idle %llu (lock busy %llu, drain not live %llu, not consumed %llu, rptr "
          "unreadable %llu, writer unknown %llu); writes %llu, read-back mismatches %llu, invalidates ACKED %llu / NOT %llu, "
          "retries %llu (ok %llu), unacked now %u (VMID %u); drain keep-rule: armed submissions %llu, bases kept %llu, refused %llu, "
          "ws lock busy %llu", xd_arm_now(), (unsigned long long)wv.decided[N48_WSV_WRITE],
          (unsigned long long)wv.decided[N48_WSV_ALREADY], (unsigned long long)wv.decided[N48_WSV_NOT_BOUND],
          (unsigned long long)wv.decided[N48_WSV_NOT_JUDGED], (unsigned long long)wv.decided[N48_WSV_VMID],
          (unsigned long long)wv.decided[N48_WSV_CNTL_BAD], (unsigned long long)wv.decided[N48_WSV_ROOT],
          (unsigned long long)wv.decided[N48_WSV_SHAPE], (unsigned long long)wv.decided[N48_WSV_BUSY],
          (unsigned long long)wv.idleWhy[7], (unsigned long long)wv.idleWhy[1], (unsigned long long)wv.idleWhy[4],
          (unsigned long long)(wv.idleWhy[2] + wv.idleWhy[3]), (unsigned long long)wv.idleWhy[6], (unsigned long long)wv.writes,
          (unsigned long long)wv.readbackBad, (unsigned long long)wv.flushAcked, (unsigned long long)wv.flushUnacked,
          (unsigned long long)wv.flushRetries, (unsigned long long)wv.flushRetryOk, gWsvUnacked, gWsvUnackedVmid,
          (unsigned long long)gDx.wsKeepArmedSubs, (unsigned long long)gDx.wsBasesKept, (unsigned long long)gDx.wsKeepRefused,
          (unsigned long long)gDx.wsKeepLockBusy);
    HWLOG("ws-ident: state %s%s; bound create #%u ctx %#llx pid %d root %#llx VMID %u%s; candidates at the last selection %u; "
          "binds %llu (rebinds %llu), unbinds %llu (of which dropped at unmapVA/release %llu), ambiguous %llu, VMIDs recorded "
          "%llu; frames: JUDGED %llu, dropped - none identified %llu, ambiguous %llu, VMID 0/range %llu, context unreadable %llu, "
          "NOT WindowServer's %llu, moved VMID %llu; no-lock %llu, incomplete table %llu",
          n48_ws_state_name(w.state), w.state == N48_WS_BOUND ? "" : " (the fields below are the last binding's, cleared)", w.seq,
          (unsigned long long)w.ctx, w.pid, (unsigned long long)w.root, w.vmid, w.vmid ? "" : " (not recorded)",
          w.ncand == 0xFFFFFFFFu ? 0u : w.ncand, (unsigned long long)w.binds, (unsigned long long)w.rebinds,
          (unsigned long long)w.unbinds, (unsigned long long)w.gone, (unsigned long long)w.ambiguous_seen,
          (unsigned long long)w.vmid_latched, (unsigned long long)w.frames[N48_WSF_JUDGE],
          (unsigned long long)w.frames[N48_WSF_NONE], (unsigned long long)w.frames[N48_WSF_AMBIGUOUS],
          (unsigned long long)w.frames[N48_WSF_VMID], (unsigned long long)w.frames[N48_WSF_HW],
          (unsigned long long)w.frames[N48_WSF_OTHER], (unsigned long long)w.frames[N48_WSF_MOVED],
          (unsigned long long)gWsNoLock, (unsigned long long)gWsSnapIncomplete);
    for (uint32_t v = 0; v < 16u; v++) {
        const auto &t = gWsVm[v];
        if (!t.frames) continue;
        HWLOG("ws-ident:   VMID %u: %llu frame(s), JUDGED as WindowServer's %llu, dropped %llu (none %llu, ambiguous %llu, "
              "unreadable %llu, not WindowServer's %llu, moved %llu); its root's owner at the last frame: %u record(s) - create "
              "#%u pid %d '%s', base %#llx", v, (unsigned long long)t.frames, (unsigned long long)t.judged,
              (unsigned long long)(t.frames - t.judged), (unsigned long long)t.dropped[N48_WSF_NONE],
              (unsigned long long)t.dropped[N48_WSF_AMBIGUOUS], (unsigned long long)t.dropped[N48_WSF_HW],
              (unsigned long long)t.dropped[N48_WSF_OTHER], (unsigned long long)t.dropped[N48_WSF_MOVED], t.owners, t.ownerSeq,
              t.ownerPid, t.ownerName, (unsigned long long)t.lastBase);
    }
}

// The same three-level walk as vm_ib_dump_impl, without its log lines. false = not mapped.
// (switch 96, T6) the walk itself, unchanged, with `lv` (switch 96 ON only; null OFF) counting its level reads.
static inline bool gfxc_page_walk(const GfxcVm &vm, uint64_t va, uint64_t &pageBase, bool &isSys, uint64_t *leafOut, uint32_t *lv) {
    if (leafOut) *leafOut = 0ull;
    if (!vm.ok || va < vm.startVa) return false;
    uint32_t dw[2] = { 0, 0 };
    bool ok = false;
    const uint32_t rootIdx = (uint32_t)((va - vm.startVa) >> 28);
    if (lv && rootIdx < 512) (*lv)++;
    if (rootIdx >= 512 || !navi48_vram_read_mm(vm.rootOff + (uint64_t)rootIdx * 8u, dw, 2)) return false;
    const uint64_t rootEnt = ((uint64_t)dw[1] << 32) | dw[0];
    if (!(rootEnt & 1ull)) return false;
    const uint64_t l1Base = vmib_to_vram_off(rootEnt & 0x0000FFFFFFFFF000ull, vm.fbStart, vm.vramSize, ok);
    if (lv && ok) (*lv)++;
    if (!ok || !navi48_vram_read_mm(l1Base + ((va >> 16) & 0xfffull) * 8u, dw, 2)) return false;
    const uint64_t l1Ent = ((uint64_t)dw[1] << 32) | dw[0];
    if (!(l1Ent & 1ull)) return false;
    uint64_t leaf = l1Ent;
    bool viaSub = false;
    if (!((l1Ent >> 63) & 1ull)) {
        const uint64_t subBase = vmib_to_vram_off(l1Ent & 0x0000FFFFFFFFFF80ull, vm.fbStart, vm.vramSize, ok);
        if (lv && ok) (*lv)++;
        if (!ok || !navi48_vram_read_mm(subBase + ((va >> 12) & 0xfull) * 8u, dw, 2)) return false;
        leaf = ((uint64_t)dw[1] << 32) | dw[0];
        viaSub = true;
    }
    if (!(leaf & 1ull)) return false;
    const uint64_t leafAddr = leaf & 0x0000FFFFFFFFF000ull;
    isSys = ((leaf >> 1) & 1ull) != 0;
    pageBase = viaSub ? leafAddr : ((leafAddr + (va & 0xf000ull)) & ~0xfffull);
    if (leafOut) *leafOut = leaf;
    return true;
}
// (switch 96 ON only; T6, T11, T5's JUDGE sub-tag WALK) the same walk, timed, its level reads and failures
// counted by the caller's MM sub-tag, its MM holds tagged J_WALK when the caller is the judge, and the shadow walk cache probed
// (keyed on (root, page); "per pass" = the same GFX hook call). The walk's answer is the walk's: nothing here changes it.
// (switch 98) `lvOut` (default null; only gfxc_page_wc's walk passes it) receives the walk's level count.
static __attribute__((noinline)) bool gfxc_page_pf(const GfxcVm &vm, uint64_t va, uint64_t &pageBase, bool &isSys, uint64_t *leafOut,
                                                   uint32_t *lvOut = nullptr) {
    const uint64_t t0 = pf_ticks();
    const uint32_t cls = n48_pf_walk_class(navi48_mm_taker_now());
    const uint32_t tok = navi48_mm_taker_push_sub(N48_MMT_J_WALK);
    uint32_t lv = 0u;
    const bool ok = gfxc_page_walk(vm, va, pageBase, isSys, leafOut, &lv);
    if (lvOut) *lvOut = lv;
    if (tok) navi48_mm_taker_pop(tok);
    n48_pf_walk *w = &gPf.w[cls < N48_PF_W_N ? cls : (uint32_t)N48_PF_W_OTHER];
    __atomic_fetch_add(&w->calls, 1ull, __ATOMIC_RELAXED);
    __atomic_fetch_add(&w->levels, (uint64_t)lv, __ATOMIC_RELAXED);
    if (!ok) __atomic_fetch_add(&w->fails, 1ull, __ATOMIC_RELAXED);
    __atomic_fetch_add(&w->ns, pf_ns(t0, pf_ticks()), __ATOMIC_RELAXED);
    uint32_t any = 0u;
    const uint32_t same = n48_pf_dm_probe(&gPfWalkDm, n48_pf_walk_key(vm.root, va), __atomic_load_n(&gPfGen, __ATOMIC_RELAXED), &any);
    pf_count(N48_PF_C_WALK_ASKED, 1u);
    if (same) pf_count(N48_PF_C_WALK_HIT_PASS, 1u);
    if (any) pf_count(N48_PF_C_WALK_HIT_ANY, 1u);
    return ok;
}
// SWITCH 98, THE PROVENANCE-ASK WALK CACHE. `gWc98Mode` holds the switch's M (OFF at
// boot; written ONLY by `gfxneuter 98`). `gWc` is the cache (static, ~23 KiB, never on a stack), touched only by the thread that
// opened its scope - Wc98AskScope, in gfxsrc_desc_tiled_ok ALONE, under gXdLock like every ask. Every other gfxc_page (the gate's
// keystone, cprov and R1 walks, commit, decide, pgmid, descriptor reads, the verbs) finds no scope of its own and walks as 0.0.540.
static volatile uint32_t gWc98Mode { N48_WC_OFF };
static n48_wc gWc {};
static uint32_t gWcAskHit { 0u };          // the open scope saw a hit (the owner thread only)
static n48_wc_st gWcArmSnap {};            // the CONTINUOUS START's snapshot (under gXdLock)
static n48_wc_cen gWcCenSnap {};           // build 0.0.543 item B (switch 101): the census's START snapshot (under gXdLock)
static uint32_t gWcArmSnapValid { 0u };
// The cache's walk: exactly gfxc_page's own (through gfxc_page_pf while switch 96 is ON), plus the level count.
static uint32_t wc98_walk_cb(void *ctx, uint64_t va, uint64_t *page, uint32_t *sys, uint64_t *leaf, uint32_t *levels)
{
    const GfxcVm &vm = *static_cast<const GfxcVm *>(ctx);
    uint64_t pb = 0ull, lf = 0ull;
    bool sy = false;
    uint32_t lv = 0u;
    const bool ok = pf_on() ? gfxc_page_pf(vm, va, pb, sy, &lf, &lv) : gfxc_page_walk(vm, va, pb, sy, &lf, &lv);
    *page = pb; *sys = sy ? 1u : 0u; *leaf = lf; *levels = lv;
    return ok ? 1u : 0u;
}
// build 0.0.543 item B (switch 101): one unstable walk's attribution into perf540's per-second counters (ON only).
static __attribute__((noinline)) void wc101_pf(uint32_t m)
{
    if (!pf_on()) return;
    pf_count(N48_PF_C_WCU_ALL, 1u);
    if (m & N48_WC_K_NONE_BIT) { pf_count(N48_PF_C_WCU_NONE, 1u); return; }
    if (m & (1u << N48_WC_K_MAP)) pf_count(N48_PF_C_WCU_MAP, 1u);
    if (m & (1u << N48_WC_K_UNMAP)) pf_count(N48_PF_C_WCU_UNMAP, 1u);
    if (m & (1u << N48_WC_K_CG)) pf_count(N48_PF_C_WCU_CG, 1u);
    if (m & (1u << N48_WC_K_OTHER)) pf_count(N48_PF_C_WCU_OTHER, 1u);
}
// gfxc_page inside the caller's own open scope. A failed answer leaves pageBase/isSys untouched and *leafOut 0, as the walk does.
static __attribute__((noinline)) bool gfxc_page_wc(const GfxcVm &vm, uint64_t va, uint64_t &pageBase, bool &isSys, uint64_t *leafOut)
{
    const n48_wc_vmk k { vm.rootOff, vm.startVa, vm.fbStart, vm.vramSize, vm.ok ? 1ull : 0ull };
    uint64_t pg = 0ull, lf = 0ull;
    uint32_t sy = 0u, hit = 0u, di = N48_WC_DIS;
    const uint32_t ok = n48_wc_page(&gWc, &gN48WcGen, &k, va, &wc98_walk_cb, const_cast<GfxcVm *>(&vm), &pg, &sy, &lf, &hit, &di);
    if (hit) gWcAskHit = 1u;
    if (pf_on()) { pf_count(N48_PF_C_WC_LOOK, 1u); if (hit) pf_count(N48_PF_C_WC_HIT, 1u); }
    if (gWc.census && gWc.last_m) wc101_pf(gWc.last_m);   // build 0.0.543 item B (switch 101): perf540's per-second census
    if (di < N48_WC_DIS) HWLOG(N48_WC_DIS_FMT, N48_WC_DIS_ARGS(di, &gWc.dis[di]));
    if (leafOut) *leafOut = ok ? lf : 0ull;
    if (!ok) return false;
    pageBase = pg; isSys = sy != 0u;
    return true;
}
// One provenance ask's scope (RAII: every return of gfxsrc_desc_tiled_ok closes it). OFF: one load, nothing opened.
struct Wc98AskScope {
    Wc98AskScope() : opened_(0u) {
        const uint32_t m = __atomic_load_n(&gWc98Mode, __ATOMIC_RELAXED);
        if (m != N48_WC_OFF) wc98_open(m);
    }
    ~Wc98AskScope() { if (opened_) n48_wc_scope_close(&gWc, gWcAskHit); }
    Wc98AskScope(const Wc98AskScope &) = delete;
    Wc98AskScope &operator=(const Wc98AskScope &) = delete;
private:
    __attribute__((noinline)) void wc98_open(uint32_t m) {
        opened_ = n48_wc_scope_open(&gWc, m, (uintptr_t)current_thread());
        if (opened_) gWcAskHit = 0u;
    }
    uint32_t opened_;
};
static bool gfxc_page(const GfxcVm &vm, uint64_t va, uint64_t &pageBase, bool &isSys, uint64_t *leafOut) {
    // (switch 98) only inside THIS thread's open ask scope; OFF (never opened) one load and on to 0.0.540's code
    if (__atomic_load_n(&gWc.open, __ATOMIC_ACQUIRE) && n48_wc_mine(&gWc, (uintptr_t)current_thread()))
        return gfxc_page_wc(vm, va, pageBase, isSys, leafOut);
    if (pf_on()) return gfxc_page_pf(vm, va, pageBase, isSys, leafOut);   // OFF one load, then 0.0.539's walk
    return gfxc_page_walk(vm, va, pageBase, isSys, leafOut, nullptr);
}

// WHICH refusal ends a host-page read, and at WHICH physical page. arm11's frame 1 read `got 1024` of `len 1040` at
// VA 0x4000d0000: the second page TRANSLATED and was counted system (sysPages reached 2), then the read stopped - and NOTHING in
// the log said whether it stopped at the RAM-range guard below or at the IOMemoryDescriptor map, because neither leaves a trace.
// These counters and the rate-capped line are READ-ONLY INSTRUMENTATION: no control flow changes, no bound moves, nothing new is
// mapped. They exist so one reproducing boot decides between the two, and so a rejected page's PHYSICAL address is on the record
// (the guard's 32 GiB bound is SUSPECTED of rejecting legitimate RAM: hw.memsize is exactly 32 GiB = 0x800000000 and the sub-4 GiB
// PCI hole pushes real RAM that far ABOVE the bound, so a host page CAN be legitimate and still be refused here).
static uint64_t gGfxcRejRange = 0;   // stopped at the RAM-range guard (which half is on the line)
static uint64_t gGfxcRejMap   = 0;   // translated, passed the guard, and the IOMemoryDescriptor map failed
static uint32_t gGfxcRejLines = 0;
enum { kGfxcRejLines = 12u };

// gRamTop. THE BOUND ITSELF, DERIVED AT BOOT FROM THE EFI MEMORY MAP INSTEAD OF ASSUMED.
// arm12 settled it: all 12 `gfxc-hostreject:` lines were the RAM-range half, IOMemoryDescriptor map 0 of 12,
// at host pages 0x800559000 and 0x809c47000 - real RAM 5.35 MiB and 156.3 MiB above the 0x800000000 constant, because the
// machine has EXACTLY 32 GiB and the sub-4 GiB PCI hole remaps that much of it upwards. gfx_ramtop.h carries the derivation,
// the type table, the validation and the aperture refusal, and is host-tested with planted defects; this file holds only the
// three globals, the one-shot init and the two call sites.
//
// gRamTopUse IS INITIALISED TO THE LEGACY CONSTANT and is only ever widened, never narrowed: n48_rt_eval floors its answer at
// N48_RT_LEGACY_TOP, so no page that 0.0.385 accepted can become refused by this change. Every failure path lands on exactly
// 0.0.385's bound. `accel gfxneuter 25 | 1 << 8` forces the legacy constant back for an A/B within one boot.
static uint64_t         gRamTopDerived = N48_RT_LEGACY_TOP;   // what the map said (already floored); the switch's ON value
static volatile uint64_t gRamTopUse    = N48_RT_LEGACY_TOP;   // WHAT THE GUARD READS. Aligned 8 bytes: an x86_64 load is atomic.
static uint32_t         gRamTopForced  = 0u;                  // 1 = the switch is holding the legacy constant
static uint32_t         gRamTopDone    = 0u;                  // the one-shot ran (start(), single-threaded, before any hook)
static uint64_t         gRamTopPhysMem = 0u;                  // boot_args.PhysicalMemorySize, for the cross-check and the line
static n48_rt_res       gRamTopRes {};

static void gfxc_host_reject(uint64_t va, uint64_t page, const char *why) {
    if (gGfxcRejLines >= kGfxcRejLines) return;
    gGfxcRejLines++;
    // n48log truncates at 512 bytes: this line is kept short on purpose. The EFI map's own reason, the descriptor counts
    // and the boot totals live on the `gfxc-ramtop:` lines, which every gfxneuter report prints.
    HWLOG("gfxc-hostreject: VA %#llx -> HOST page %#llx REFUSED (%s); boot totals: RAM-range guard %llu, "
          "IOMemoryDescriptor map %llu. Bound in force %#llx (%s). Line %u of %u - the LINES are capped, the COUNTERS "
          "are not; the boot total is on the `gfxc-ramtop:` line.",
          (unsigned long long)va, (unsigned long long)page, why,
          (unsigned long long)gGfxcRejRange, (unsigned long long)gGfxcRejMap, (unsigned long long)gRamTopUse,
          gRamTopForced ? "LEGACY FORCED" : "derived", gGfxcRejLines, (unsigned)kGfxcRejLines);
}

// The boot line. Printed once from hw_hook_ramtop_init and again by `accel gfxneuter 25`, so "the map was not read" is a
// recorded fact and never an absence.
static void gfxc_ramtop_line(const char *how) {
    HWLOG("gfxc-ramtop: host-page RAM bound IN FORCE %#llx (%s; %s). Derived %#llx, legacy floor %#llx, map reason %s. "
          "EFI map: %u descriptor(s), %u RAM, %u device window(s), %u empty, %u out of order; RAM total %llu MiB vs "
          "installed %llu MiB.",
          (unsigned long long)gRamTopUse, gRamTopForced ? "LEGACY CONSTANT FORCED" : "derived, floored at the legacy constant",
          how, (unsigned long long)gRamTopDerived, (unsigned long long)N48_RT_LEGACY_TOP,
          n48_rt_reason_name(gRamTopRes.reason), gRamTopRes.descs, gRamTopRes.ram_descs, gRamTopRes.dev_descs,
          gRamTopRes.empty_descs, gRamTopRes.unsorted, (unsigned long long)(gRamTopRes.ram_bytes >> 20),
          (unsigned long long)(gRamTopPhysMem >> 20));
    for (uint32_t i = 0; i < gRamTopRes.tops; i++)
        HWLOG("gfxc-ramtop:   top RAM descriptor %u of %u: [%#llx, %#llx) EfiMemoryType %u (%llu MiB)", i + 1u,
              gRamTopRes.tops, (unsigned long long)gRamTopRes.top_start[i], (unsigned long long)gRamTopRes.top_end[i],
              gRamTopRes.top_type[i], (unsigned long long)((gRamTopRes.top_end[i] - gRamTopRes.top_start[i]) >> 20));
    if (gRamTopRes.reason == N48_RT_BAD_DESC || gRamTopRes.reason == N48_RT_APERTURE)
        HWLOG("gfxc-ramtop:   the descriptor that refused the derivation: index %u, EfiMemoryType %u, [%#llx, %#llx)",
              gRamTopRes.bad_index, gRamTopRes.bad_type, (unsigned long long)gRamTopRes.bad_start,
              (unsigned long long)gRamTopRes.bad_end);
}

// THE REJECT COUNTERS' REPORT LINE. arm12 printed the whole 12-line `gfxc-hostreject:` budget, and because gGfxcRejRange++
// runs BEFORE the line cap the boot total was "at least 12 and not otherwise observable". This is the observation:
// both counters, uncapped, on every read of the gfxneuter report and of `gfxneuter 25`. A run with the fix in force should
// show the RAM-range figure at or near zero; a non-zero one with the derived bound in force is either the PCI-hole half or
// a page above real RAM, and the per-page lines say which.
static void gfxc_reject_line() {
    HWLOG("gfxc-ramtop: host-page reject totals this boot (NOT capped): RAM-range guard %llu, IOMemoryDescriptor map %llu; "
          "%u of %u per-page `gfxc-hostreject:` line(s) printed. Bound in force %#llx (%s). 0 at the range guard with the "
          "derived bound in force is the fix working; a non-zero one is NOT by itself a defect - read the lines for which "
          "half fired.",
          (unsigned long long)gGfxcRejRange, (unsigned long long)gGfxcRejMap, gGfxcRejLines, (unsigned)kGfxcRejLines,
          (unsigned long long)gRamTopUse, gRamTopForced ? "LEGACY CONSTANT FORCED" : "derived");
}

// THE ONE-SHOT. Called from Navi48Bringup::start - once, single-threaded, before any hook is installed and therefore long
// before anything can call gfxc_read. It reads boot_args through PE_state (pexpert/pexpert.h, already included; the symbol
// comes from com.apple.kpi.unsupported, which Info.plist already declares) and maps the descriptor array by PHYSICAL address:
// boot_args.MemoryMap is a physical address that xnu itself converts with ml_static_ptovirt at use, not a pointer.
//
// EVERY FAILURE PATH LEAVES gRamTopUse AT THE LEGACY CONSTANT. Nothing here can make the guard wider than the map says, and
// nothing here can make it narrower than 0.0.385's.
void hw_hook_ramtop_init() {
    if (gRamTopDone) return;
    gRamTopDone = 1u;

    const boot_args *ba = reinterpret_cast<const boot_args *>(PE_state.bootArgs);
    if (!ba) { gRamTopRes.reason = N48_RT_NO_MAP; gRamTopRes.value = N48_RT_LEGACY_TOP; gfxc_ramtop_line("PE_state.bootArgs is null"); return; }

    const uint64_t phys  = ba->MemoryMap;                 // uint32_t by construction: always below 4 GiB
    const uint64_t bytes = ba->MemoryMapSize;
    const uint32_t dsz   = ba->MemoryMapDescriptorSize;
    gRamTopPhysMem       = ba->PhysicalMemorySize;

    // The map's own address must itself be somewhere a page can be RAM: page-aligned, not page 0, and below the 32-bit PCI
    // hole already refuses. This is the same question the guard asks, asked of the guard's own input.
    if (!phys || (phys & 0xfffull) || !bytes || bytes > (uint64_t)N48_RT_DESC_MAX * N48_RT_DESC_COUNT_MAX ||
        phys + bytes > N48_RT_HOLE_LO) {
        gRamTopRes.reason = N48_RT_BAD_HEADER; gRamTopRes.value = N48_RT_LEGACY_TOP;
        gfxc_ramtop_line("boot_args names a map we refuse to map");
        return;
    }

    const char *how = "read";
    if (IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)phys, (IOByteCount)bytes,
                                                                         kIODirectionIn)) {
        if (md->prepare(kIODirectionIn) == kIOReturnSuccess) {
            if (IOMemoryMap *map = md->map()) {
                n48_rt_map in {};
                in.desc      = reinterpret_cast<const uint8_t *>(map->getVirtualAddress());
                in.bytes     = bytes;
                in.desc_size = dsz;
                in.phys_mem  = gRamTopPhysMem;
                in.floor     = N48_RT_LEGACY_TOP;
                (void)n48_rt_eval(&in, &gRamTopRes);
                map->release();
            } else { how = "IOMemoryMap::map failed"; gRamTopRes.reason = N48_RT_NO_MAP; }
            md->complete(kIODirectionIn);
        } else { how = "IOMemoryDescriptor::prepare failed"; gRamTopRes.reason = N48_RT_NO_MAP; }
        md->release();
    } else { how = "IOMemoryDescriptor::withPhysicalAddress failed"; gRamTopRes.reason = N48_RT_NO_MAP; }

    if (gRamTopRes.value < N48_RT_LEGACY_TOP) gRamTopRes.value = N48_RT_LEGACY_TOP;   // belt and braces over the header's floor
    gRamTopDerived = gRamTopRes.value;
    gRamTopUse     = gRamTopDerived;
    gfxc_ramtop_line(how);
}

uint64_t hw_hook_ramtop_derived_or_zero() { return (gRamTopDone != 0u && gRamTopRes.reason == N48_RT_OK) ? gRamTopDerived : 0ull; }

// 915: READ-ONLY evidence for the APFS boot panic "The global payload bytes pointer is NULL" (apfs authenticate_efi_forwarded_roothash:
// the root hash and the manifest that boot.efi leaves in physical memory and names in boot_args were missing or failed validation on
// that boot). boot_args version 2 revision 1 continues after apfsDataSize with nine 64-bit words: KC_hdrs_vaddr, arvRootHashStart /
// Size, arvManifestStart / Size, bsARVRootHashStart / Size, bsARVManifestStart / Size (xnu pexpert/i386/boot.h; this SDK's header
// stops at apfsDataSize). On a good boot APFS logs the sizes 229 and 3658: the same numbers here prove the layout.
// The bytes are hashed (FNV-1a) through the mapping hw_hook_ramtop_init uses; a range that is not plain RAM below the PCI hole or
// below the derived top of RAM is not mapped. Nothing is written anywhere.
static uint32_t arv_fnv(uint64_t phys, uint64_t bytes, const char **how) {
    *how = "ok";
    if (!phys || !bytes) { *how = "absent"; return 0u; }
    if (bytes > 0x10000ull || phys < 0x1000ull || phys > ~0ull - bytes) { *how = "refused-size"; return 0u; }
    const uint64_t top = hw_hook_ramtop_derived_or_zero(), end = phys + bytes;
    if (!(end <= N48_RT_HOLE_LO || (phys >= 0x100000000ull && top && end <= top))) { *how = "refused-not-ram"; return 0u; }
    const uint64_t page = phys & ~0xfffull, span = ((end + 0xfffull) & ~0xfffull) - page;
    uint32_t h = 0u;
    if (IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)page, (IOByteCount)span, kIODirectionIn)) {
        if (md->prepare(kIODirectionIn) == kIOReturnSuccess) {
            if (IOMemoryMap *map = md->map()) {
                const uint8_t *p = reinterpret_cast<const uint8_t *>(map->getVirtualAddress()) + (phys - page);
                h = 0x811c9dc5u;
                for (uint64_t i = 0; i < bytes; ++i) h = (h ^ p[i]) * 0x01000193u;
                map->release();
            } else *how = "map-failed";
            md->complete(kIODirectionIn);
        } else *how = "prepare-failed";
        md->release();
    } else *how = "descriptor-failed";
    return h;
}
void hw_hook_arv_probe(char *out, unsigned long cap) {
    if (!out || cap < 96ul) return;
    const boot_args *ba = reinterpret_cast<const boot_args *>(PE_state.bootArgs);
    if (!ba) { snprintf(out, cap, "boot_args null"); return; }
    uint64_t f[9];
    const uint8_t *src = reinterpret_cast<const uint8_t *>(&ba->apfsDataSize) + sizeof(ba->apfsDataSize);
    for (unsigned i = 0; i < sizeof f; ++i) reinterpret_cast<uint8_t *>(f)[i] = src[i];
    if (ba->Version != 2u) {   // a revision-0 structure has zeros there: reported as absent below
        snprintf(out, cap, "boot_args version %u revision %u: no authenticated-root fields", (unsigned)ba->Version, (unsigned)ba->Revision);
        return;
    }
    const char *hr = "", *hm = "";
    const uint32_t cr = arv_fnv(f[1], f[2], &hr), cm = arv_fnv(f[3], f[4], &hm);
    snprintf(out, cap, "boot_args v%u r%u; root hash phys %#llx size %llu fnv %#010x (%s); manifest phys %#llx size %llu fnv %#010x (%s); "
             "base-system root hash %#llx / %llu, manifest %#llx / %llu; apfs data %#x / %u",
             (unsigned)ba->Version, (unsigned)ba->Revision, (unsigned long long)f[1], (unsigned long long)f[2], cr, hr,
             (unsigned long long)f[3], (unsigned long long)f[4], cm, hm, (unsigned long long)f[5], (unsigned long long)f[6],
             (unsigned long long)f[7], (unsigned long long)f[8], (unsigned)ba->apfsDataStart, (unsigned)ba->apfsDataSize);
}

// 918: the ARV WATCH (apple/arv_watch_pure.h says why and what the breadcrumb means). From this driver's start until n48arv::kUntilMs of uptime the
// two forwarded blobs are compared with the bytes of the first sample every n48arv::kPeriodMs; the NVRAM breadcrumb survives a panic. Read-only
// towards the blobs (an IN mapping); the only writes are the breadcrumb (two at most per boot: "run", then "CHANGED" or the deletion). Off:
// boot-arg navi48-arvwatch=0. Everything runs in its own thread (an NVRAM write that blocks never holds up the start).
namespace {
struct ArvBlob { uint64_t phys, bytes; IOMemoryDescriptor *md; IOMemoryMap *map; const uint8_t *p; uint32_t hash0; uint8_t first[n48arv::kMaxBlob]; };
ArvBlob gArvB[2];
char gArvPrev[240];
char gArvSummary[300];
volatile uint32_t gArvState = 0u;      // 0 not started, 1 running, 2 done
uint64_t arv_ms() { uint64_t t = 0, ns = 0; clock_get_uptime(&t); absolutetime_to_nanoseconds(t, &ns); return ns / 1000000ull; }
bool arv_fields(uint64_t f[9]) {
    const boot_args *ba = reinterpret_cast<const boot_args *>(PE_state.bootArgs);
    if (!ba || ba->Version != 2u) return false;
    const uint8_t *src = reinterpret_cast<const uint8_t *>(&ba->apfsDataSize) + sizeof(ba->apfsDataSize);
    for (unsigned i = 0; i < 9u * 8u; ++i) reinterpret_cast<uint8_t *>(f)[i] = src[i];
    return true;
}
bool arv_map(ArvBlob &b) {
    b.md = nullptr; b.map = nullptr; b.p = nullptr;
    if (!b.phys || !b.bytes || b.bytes > n48arv::kMaxBlob || b.phys < 0x1000ull || b.phys > ~0ull - b.bytes) return false;
    const uint64_t top = hw_hook_ramtop_derived_or_zero(), end = b.phys + b.bytes;
    if (!(end <= N48_RT_HOLE_LO || (b.phys >= 0x100000000ull && top && end <= top))) return false;
    const uint64_t page = b.phys & ~0xfffull, span = ((end + 0xfffull) & ~0xfffull) - page;
    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)page, (IOByteCount)span, kIODirectionIn);
    if (!md) return false;
    if (md->prepare(kIODirectionIn) != kIOReturnSuccess) { md->release(); return false; }
    IOMemoryMap *map = md->map();
    if (!map) { md->complete(kIODirectionIn); md->release(); return false; }
    b.md = md; b.map = map; b.p = reinterpret_cast<const uint8_t *>(map->getVirtualAddress()) + (b.phys - page);
    memcpy(b.first, b.p, (size_t)b.bytes);
    b.hash0 = n48arv::fnv(b.first, (uint32_t)b.bytes);
    return true;
}
void arv_unmap(ArvBlob &b) {
    if (b.map) b.map->release();
    if (b.md) { b.md->complete(kIODirectionIn); b.md->release(); }
    b.map = nullptr; b.md = nullptr; b.p = nullptr;
}
void crumb_write(const char *text) {
    if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
        if (OSData *d = OSData::withBytes(text, (unsigned)strlen(text))) {
            const bool w = options->setProperty(n48arv::kCrumb, d);
            const bool s = options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", n48arv::kCrumb);
            HWLOG("arv watch: breadcrumb %s (written %d, synced %d): %s", n48arv::kCrumb, (int)w, (int)s, text);
            d->release();
        }
        options->release();
    }
}
void crumb_delete() {
    if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
        const bool del = options->setProperty("IONVRAM-DELETE-PROPERTY", n48arv::kCrumb);
        const bool s = options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", n48arv::kCrumb);
        HWLOG("arv watch: breadcrumb deleted (%d, synced %d)", (int)del, (int)s);
        options->release();
    }
}
void arv_thread(void *, wait_result_t) {
    const uint64_t t0 = arv_ms();
    const bool pinR = gArvB[0].map && gArvB[0].hash0 == n48arv::kPinnedRoot, pinM = gArvB[1].map && gArvB[1].hash0 == n48arv::kPinnedManifest;
    char text[240];
    snprintf(text, sizeof text, "run t=%llums root %#x manifest %#x pinned %s/%s phys %#llx/%#llx", (unsigned long long)t0, gArvB[0].hash0, gArvB[1].hash0,
             pinR ? "yes" : "no", pinM ? "yes" : "no", (unsigned long long)gArvB[0].phys, (unsigned long long)gArvB[1].phys);
    crumb_write(text);
    uint32_t samples = 0, changed = 0;
    while (arv_ms() < n48arv::kUntilMs && !changed) {
        IOSleep(n48arv::kPeriodMs);
        ++samples;
        for (unsigned k = 0; k < 2u && !changed; ++k) {
            ArvBlob &b = gArvB[k];
            if (!b.map) continue;
            const uint32_t n = (uint32_t)b.bytes;
            const uint32_t off = n48arv::first_diff(b.first, b.p, n);
            if (off >= n) continue;
            static uint8_t now[n48arv::kMaxBlob];
            memcpy(now, b.p, n);
            char was[17], is[17];
            n48arv::hex8(b.first, n, off, was); n48arv::hex8(now, n, off, is);
            snprintf(text, sizeof text, "CHANGED t=%llums blob %s off %u (%u bytes differ, %u samples) was %s now %s; first sample t=%llums pinned %s/%s",
                     (unsigned long long)arv_ms(), k ? "manifest" : "root", off, n48arv::diff_count(b.first, now, n), samples, was, is, (unsigned long long)t0,
                     pinR ? "yes" : "no", pinM ? "yes" : "no");
            crumb_write(text);
            changed = 1u;
        }
    }
    if (!changed) crumb_delete();
    snprintf(gArvSummary, sizeof gArvSummary, "%s; first sample %llu ms (pinned %s/%s), %u samples until %llu ms",
             changed ? text : "no change", (unsigned long long)t0, pinR ? "yes" : "no", pinM ? "yes" : "no", samples, (unsigned long long)arv_ms());
    arv_unmap(gArvB[0]); arv_unmap(gArvB[1]);
    __atomic_store_n(&gArvState, 2u, __ATOMIC_RELEASE);
}
}   // namespace
// Called once from Navi48Bringup::start right after the 915 probe. Reads what the previous boot left, maps the blobs, starts the thread.
void hw_hook_arv_watch_start() {
    gArvPrev[0] = 0; gArvSummary[0] = 0;
    if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
        if (OSObject *v = options->copyProperty(n48arv::kCrumb)) {
            if (OSData *d = OSDynamicCast(OSData, v)) {
                const size_t n = d->getLength() < sizeof gArvPrev - 1u ? d->getLength() : sizeof gArvPrev - 1u;
                memcpy(gArvPrev, d->getBytesNoCopy(), n); gArvPrev[n] = 0;
            }
            v->release();
        }
        options->release();
    }
    if (!gArvPrev[0]) snprintf(gArvPrev, sizeof gArvPrev, "none");
    HWLOG("arv watch: breadcrumb of the previous boot: %s", gArvPrev);
    uint32_t v = 0u;      // 919: OFF by default (918 showed this driver starts at ~11 s, after the APFS check at ~3 s: the watch sees nothing useful); boot-arg navi48-arvwatch=1 = on
    if (!PE_parse_boot_argn("navi48-arvwatch", &v, sizeof v) || v != 1u) { snprintf(gArvSummary, sizeof gArvSummary, "off (boot-arg navi48-arvwatch=1 turns it on)"); return; }
    uint64_t f[9];
    if (!arv_fields(f)) { snprintf(gArvSummary, sizeof gArvSummary, "off (no boot_args v2)"); return; }
    gArvB[0].phys = f[1]; gArvB[0].bytes = f[2]; gArvB[1].phys = f[3]; gArvB[1].bytes = f[4];
    const bool m0 = arv_map(gArvB[0]), m1 = arv_map(gArvB[1]);
    if (!m0 && !m1) { snprintf(gArvSummary, sizeof gArvSummary, "off (neither blob could be mapped: %#llx/%llu, %#llx/%llu)", (unsigned long long)f[1], (unsigned long long)f[2], (unsigned long long)f[3], (unsigned long long)f[4]); return; }
    __atomic_store_n(&gArvState, 1u, __ATOMIC_RELEASE);
    thread_t th = nullptr;
    if (kernel_thread_start(&arv_thread, nullptr, &th) != KERN_SUCCESS) { arv_unmap(gArvB[0]); arv_unmap(gArvB[1]); __atomic_store_n(&gArvState, 0u, __ATOMIC_RELEASE); snprintf(gArvSummary, sizeof gArvSummary, "off (no thread)"); return; }
    thread_deallocate(th);
}
const char *hw_hook_arv_prev() { return gArvPrev; }
const char *hw_hook_arv_summary() { return __atomic_load_n(&gArvState, __ATOMIC_ACQUIRE) == 1u ? "running" : gArvSummary; }

// build 0.0.543 item A ( ranked change A; gfx_hm100.h) — SWITCH 100, THE PER-CALL HOST-PAGE MAP CACHE. `gHm100Mode` holds
// the switch's M (OFF at boot; written ONLY by `gfxneuter 100`). `gHm` is the table (static, never on a stack), opened by Hm100Scope at
// the FIRST statement of hook_gfxCommitIB_timed and closed by its destructor on every return, and touched only by the thread that
// opened it: gfxc_read_core / gfxc_write_sys take the cached path only when hm100_mine() (the scope is open AND its owner is
// current_thread()); every other caller - another thread, or this thread outside a GFX call - runs 0.0.542's map-per-page code.
// The walk (gfxc_page) and the RAM-range guard (n48_rt_refuse) run before hm100_mine() is asked, on every access, as before; the
// cached path hands n48_hm_get the guard's verdict again, so a refused page is never looked up, mapped or kept.
static volatile uint32_t gHm100Mode { N48_HM_OFF };
static n48_hm gHm {};
static n48_hm_st gHmArmSnap {};            // the CONTINUOUS START's snapshot (under gXdLock)
static uint32_t gHmArmSnapValid { 0u };
static inline bool hm100_mine()
{
    return __atomic_load_n(&gHm.open, __ATOMIC_ACQUIRE) == 1u && n48_hm_mine(&gHm, (uintptr_t)current_thread()) != 0u;
}
// gfx_hm100.h's mk: ONE physical 4 KiB page, direction N48_HM_DIR_OUTIN (kIODirectionOutIn) or N48_HM_DIR_IN (kIODirectionIn).
static uint32_t hm100_mk(void *, uint64_t page, uint32_t dir, void **mdOut, void **mapOut, uint64_t *kva)
{
    static bool sVtdLogged;
    if (vtd_refuse("hm100_mk", sVtdLogged)) return 0u;
    const IODirection d = dir == N48_HM_DIR_OUTIN ? kIODirectionOutIn : kIODirectionIn;
    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)page, 4096, d);
    if (!md) return 0u;
    if (md->prepare(d) != kIOReturnSuccess) { md->release(); return 0u; }
    IOMemoryMap *map = md->map();
    if (!map) { md->complete(d); md->release(); return 0u; }
    *mdOut = md; *mapOut = map; *kva = (uint64_t)map->getVirtualAddress();
    return 1u;
}
// gfx_hm100.h's rel: exactly the uncached path's release order (the map, then complete, then the descriptor).
static void hm100_rel(void *, void *mdv, void *mapv, uint32_t dir)
{
    const IODirection d = dir == N48_HM_DIR_OUTIN ? kIODirectionOutIn : kIODirectionIn;
    IOMemoryDescriptor *md = static_cast<IOMemoryDescriptor *>(mdv);
    IOMemoryMap *map = static_cast<IOMemoryMap *>(mapv);
    if (map) map->release();
    if (md) { md->complete(d); md->release(); }
}
// The cached READ of k dwords at byte `off` of host page `page` (the caller's walk resolved it and its guard passed). ON: from the
// call's own map; SHADOW: from a fresh map, compared with the cached one. 1 = read.
static __attribute__((noinline)) bool hm100_host_read(uint64_t page, uint32_t off, uint32_t *dst, uint32_t k)
{
    const uint64_t pfM = pf_t0();   // build 0.0.543 item A: a map this access made (none on an ON hit); OFF one load
    n48_hm_use u {};
    if (!n48_hm_get(&gHm, (uintptr_t)current_thread(), page, n48_rt_refuse(page, gRamTopUse), 0u, N48_HM_DIR_IN, &hm100_mk, nullptr, &u))
        return false;
    const volatile uint32_t *src = reinterpret_cast<const volatile uint32_t *>(u.kva + off);
    for (uint32_t i = 0; i < k; i++) dst[i] = src[i];
    if (u.shadow_kva && !n48_hm_compare(&gHm, page, off, dst, u.shadow_kva, k, 0u) && gHm.ndis && gHm.ndis <= N48_HM_DIS)
        HWLOG(N48_HM_DIS_FMT, N48_HM_DIS_ARGS(gHm.ndis - 1u, &gHm.dis[gHm.ndis - 1u]));
    if (u.rel) hm100_rel(nullptr, u.md, u.map, u.dir);
    if (pfM && u.md) pf_hmap(N48_PF_T_HMAP_R, pfM, page);
    return true;
}
// The cached WRITE (gfxc_write_sys's host page, guard passed): ON through the call's own OUTIN map; SHADOW through a fresh map, then
// the cached map's view is compared with what was written. 1 = written.
static __attribute__((noinline)) bool hm100_host_write(uint64_t page, uint32_t off, const uint32_t *src, uint32_t k)
{
    const uint64_t pfM = pf_t0();   // build 0.0.543 item A: as the read's
    n48_hm_use u {};
    if (!n48_hm_get(&gHm, (uintptr_t)current_thread(), page, n48_rt_refuse(page, gRamTopUse), 1u, N48_HM_DIR_OUTIN, &hm100_mk, nullptr, &u))
        return false;
    volatile uint32_t *dst = reinterpret_cast<volatile uint32_t *>(u.kva + off);
    for (uint32_t i = 0; i < k; i++) dst[i] = src[i];
    if (u.shadow_kva) {
        __asm__ __volatile__("mfence" ::: "memory");
        if (!n48_hm_compare(&gHm, page, off, src, u.shadow_kva, k, 1u) && gHm.ndis && gHm.ndis <= N48_HM_DIS)
            HWLOG(N48_HM_DIS_FMT, N48_HM_DIS_ARGS(gHm.ndis - 1u, &gHm.dis[gHm.ndis - 1u]));
    }
    if (u.rel) hm100_rel(nullptr, u.md, u.map, u.dir);
    if (pfM && u.md) pf_hmap(N48_PF_T_HMAP_W, pfM, page);
    return true;
}
// ONE GFX call's scope (RAII: every return of hook_gfxCommitIB_timed closes it and releases every kept map). OFF: one load, nothing
// opened. A call that finds the scope already open (another thread's concurrent call) opens nothing and runs uncached.
struct Hm100Scope {
    Hm100Scope() : opened_(0u) {
        const uint32_t m = __atomic_load_n(&gHm100Mode, __ATOMIC_RELAXED);
        if (m != N48_HM_OFF) hm100_open(m);
    }
    ~Hm100Scope() { if (opened_) hm100_close(); }
    Hm100Scope(const Hm100Scope &) = delete;
    Hm100Scope &operator=(const Hm100Scope &) = delete;
private:
    __attribute__((noinline)) void hm100_open(uint32_t m) { opened_ = n48_hm_open(&gHm, m, (uintptr_t)current_thread()); }
    __attribute__((noinline)) static void hm100_close() { (void)n48_hm_close(&gHm, (uintptr_t)current_thread(), &hm100_rel, nullptr); }
    uint32_t opened_;
};

// Read up to n dwords at VMID-2 VA `va` (page by page). Returns dwords read; stops at the first unmapped page.
// `rec`, if non-null, is fed every VRAM page this
// call actually reads (n48_cg_pagerec_note, gfx_copyguard.h). `gfxc_read` itself always passes null (below), so
// every existing caller is byte-identical to before this brief; `gfxc_read_rs` is the ONLY entry point that passes
// a non-null recorder, and it is used ONLY by the descriptor-read and program-identity callbacks (gfxsrc_desc_gfxc,
// gfxsrc_pgm_profile_headfirst/id_read) — every other reader (the IB fetch, the identity witness scan, xlat12
// itself) is untouched, exactly as the design asks.
static uint32_t gfxc_read_core(const GfxcVm &vm, uint64_t va, uint32_t *dst, uint32_t n, uint32_t *sysPages, n48_cg_pagerec *rec) {
    uint32_t got = 0;
    while (got < n) {
        const uint64_t cur = va + (uint64_t)got * 4u;
        uint64_t page = 0; bool isSys = false;
        if (!gfxc_page(vm, cur, page, isSys)) break;
        const uint32_t off = (uint32_t)(cur & 0xfffu);
        uint32_t k = (4096u - off) / 4u;
        if (k > n - got) k = n - got;
        bool ok = false;
        if (isSys) {
            if (sysPages) (*sysPages)++;
            static bool sVtdLogged;
            if (vtd_refuse("gfxc_read_core", sVtdLogged)) break;
            // 0.0.277, bound replaced 0.0.386: only map what can be RAM on this machine - below the RAM top and
            // outside the 32-bit PCI hole [0xA0000000, 0x100000000) where BAR0 (arm11 read 0xd0000000) and the MMIO windows
            // live - so a stale leaf cannot make us read a device register. THE PCI-HOLE HALF IS'S, UNCHANGED; the RAM
            // top is no longer the assumed 32 GiB constant but gRamTopUse, derived at boot from the EFI memory map
            // (gfx_ramtop.h) and floored at that constant, because the constant refused real RAM on arm12. n48_rt_refuse is
            // the SINGLE definition the gfxc_write_sys mirror below calls too.
            if (const uint32_t rr = n48_rt_refuse(page, gRamTopUse)) {
                gGfxcRejRange++;
                gfxc_host_reject(cur, page, n48_rt_refuse_name(rr));
                break;
            }
            // build 0.0.543 item A (switch 100): inside THIS thread's own GFX-call scope the page comes from the call's map
            // cache (after the walk and the guard above, keyed by the physical `page`); otherwise 0.0.542's map-per-page code.
            if (hm100_mine()) ok = hm100_host_read(page, off, &dst[got], k);
            else {
            const uint64_t pfM = pf_t0();   // (switch 96, T7) the map's create -> release; OFF one load
            if (IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)page, 4096, kIODirectionIn)) {
                if (md->prepare(kIODirectionIn) == kIOReturnSuccess) {
                    if (IOMemoryMap *map = md->map()) {
                        const volatile uint32_t *src = reinterpret_cast<const volatile uint32_t *>(map->getVirtualAddress() + off);
                        for (uint32_t i = 0; i < k; i++) dst[got + i] = src[i];
                        ok = true;
                        map->release();
                    }
                    md->complete(kIODirectionIn);
                }
                md->release();
            }
            if (pfM) pf_hmap(N48_PF_T_HMAP_R, pfM, page);
            }
            if (!ok) {
                gGfxcRejMap++;
                gfxc_host_reject(cur, page, "the page PASSED the RAM-range guard and IOMemoryDescriptor::withPhysicalAddress / "
                                            "prepare / map failed");
            }
        } else {
            bool inRange = false;
            const uint64_t voff = vmib_to_vram_off(page, vm.fbStart, vm.vramSize, inRange) + off;
            ok = inRange;
            for (uint32_t i = 0; ok && i < k; i += 64) {
                const uint32_t c = (k - i < 64) ? (k - i) : 64;
                ok = navi48_vram_read_mm(voff + (uint64_t)i * 4u, &dst[got + i], c);
            }
            // Note the VRAM bytes actually read, ONLY when a recorder was handed in
            // (gfxc_read itself never passes one - see this function's header comment).
            if (ok && rec) n48_cg_pagerec_note(rec, voff, k * 4u);
        }
        if (!ok) break;
        got += k;
    }
    return got;
}
// The byte-identical entry point every caller before this brief keeps using: no recorder, so gfxc_read_core's new
// `if (ok && rec)` note is never taken and this is 0.0.434's gfxc_read, unchanged.
static inline uint32_t gfxc_read(const GfxcVm &vm, uint64_t va, uint32_t *dst, uint32_t n, uint32_t *sysPages) {
    return gfxc_read_core(vm, va, dst, n, sysPages, nullptr);
}
// build 0.0.515 D2: the same calls under a DECIDE sub-tag (Navi48MmSubScope: a no-op outside DECIDE). Read-only
// instrument; noinline so the scope's token lives here, not in gfxsrc_decide_frame's frame.
static __attribute__((noinline)) uint32_t gfxc_read_sub(uint32_t sub, const GfxcVm &vm, uint64_t va, uint32_t *dst, uint32_t n,
                                                        uint32_t *sysPages) {
    Pf540Scope pfs(N48_PF_T_GATHER);   // (switch 96, T3) the IB gather (this function's only caller); OFF one load
    Navi48MmSubScope mmSub(sub);
    return gfxc_read(vm, va, dst, n, sysPages);
}
static __attribute__((noinline)) bool gfxc_page_sub(uint32_t sub, const GfxcVm &vm, uint64_t va, uint64_t &pageBase, bool &isSys) {
    Navi48MmSubScope mmSub(sub);
    return gfxc_page(vm, va, pageBase, isSys);
}
static __attribute__((noinline)) bool vram_read_sub(uint32_t sub, uint64_t off, uint32_t *dst, uint32_t n) {
    Navi48MmSubScope mmSub(sub);
    return navi48_vram_read_mm(off, dst, n);
}
// THE RECORDING ENTRY POINT. Same read, plus every VRAM page it touches is noted into `rec`.
static inline uint32_t gfxc_read_rs(const GfxcVm &vm, uint64_t va, uint32_t *dst, uint32_t n, uint32_t *sysPages, n48_cg_pagerec *rec) {
    return gfxc_read_core(vm, va, dst, n, sysPages, rec);
}
// (X2 - THE READER CENSUS) a VRAM read inside the policy pass that does NOT go through
// gfxc_read_rs, and whose bytes the granule model would otherwise stop protecting "by accident" (CG84.md R5: under the page model it
// was covered whenever a recorded reader noted the same page), notes its WHOLE page(s) into the active recorder's CENSUS list. Only a
// fine check (switch 84 ON's counted check, SHADOW's instrument) reads that list, so OFF - and SHADOW's counted check - is 0.0.528's.
// Only while the pass latched SHADOW or ON (OFF: one test, no page walk). Host pages note nothing (our copier never writes them).
static __attribute__((noinline)) void gfxc_census_note(const GfxcVm &vm, uint64_t va, uint32_t bytes) {
    n48_cg_pagerec *rec = navi48_cg_active_recorder();
    if (!bytes || !rec || (rec->m84 != N48_CG84_SHADOW && rec->m84 != N48_CG84_ON)) return;
    for (uint64_t p = va & ~0xfffull; p < va + bytes; p += 4096ull) {
        uint64_t page = 0ull; bool isSys = false, ok = false;
        if (!gfxc_page(vm, p, page, isSys)) { rec->xover = 1u; continue; }   // unresolvable now: a fine check refuses (fail-closed)
        if (isSys) continue;
        const uint64_t voff = vmib_to_vram_off(page, vm.fbStart, vm.vramSize, ok);
        if (ok) n48_cg_pagerec_note_census(rec, voff);
    }
}

// X1: THE ONLY FUNCTION IN THIS FILE THAT WRITES A CLIENT'S MEMORY THROUGH THE SUBMITTER'S PAGE TABLE.
// The mirror of gfxc_read above, with three differences, and every one of them is a refusal the read does not need:
//   1. HOST PAGES ONLY. gfxc_read will happily read a VRAM page through the MM window; this refuses one. The IB rewrite is
//      defined on host pages, and a VRAM page reached here would mean the ladder's ib-not-host rung was wrong about
//      this frame - in which case writing is exactly what must not happen.
//   2. AN UNRESOLVABLE PAGE STOPS THE WRITE. It does not skip the page and continue: the caller compares the dwords placed
//      against the dwords asked for, and a short write refuses the commit. This is deliberately the OPPOSITE of
//      `if (ok && !isSys) f.target_vram = 1;` next door, which sets no flag when the walk FAILS and therefore does not refuse.
//   3. THE SAME RAM-RANGE GUARD AS THE READ (bound replaced 0.0.386), so a stale leaf cannot make us write a device
//      register: below the RAM top and outside the 32-bit PCI hole [0xA0000000, 0x100000000) where BAR0 and the MMIO windows
//      live. Both sites now call the SAME predicate, n48_rt_refuse(page, gRamTopUse) - "byte-identical mirror" is true by
//      construction rather than by inspection, and the PCI-hole half inside it is's, unchanged.
// Returns the number of dwords actually placed, and *pages / *sysPages the pages it crossed and how many of those were host
// memory. The caller must require written == n AND sysPages == pages; nothing here decides anything.
static uint32_t gfxc_write_sys(const GfxcVm &vm, uint64_t va, const uint32_t *src, uint32_t n,
                               uint32_t *pages, uint32_t *sysPages) {
    if (pages) *pages = 0;
    if (sysPages) *sysPages = 0;
    if (!src) return 0;
    uint32_t put = 0;
    while (put < n) {
        const uint64_t cur = va + (uint64_t)put * 4u;
        uint64_t page = 0; bool isSys = false;
        if (pages) (*pages)++;
        if (!gfxc_page(vm, cur, page, isSys)) break;       // unresolvable: STOP, never skip
        if (!isSys) break;                                  // VRAM: STOP. The rewrite is a host-page operation
        if (sysPages) (*sysPages)++;
        const uint32_t off = (uint32_t)(cur & 0xfffu);
        uint32_t k = (4096u - off) / 4u;
        if (k > n - put) k = n - put;
        static bool sVtdLogged;
        if (vtd_refuse("gfxc_write_sys", sVtdLogged)) break;
        if (n48_rt_refuse(page, gRamTopUse)) break;    // the read's guard, same predicate, same bound (difference 3 above)
        bool ok = false;
        // build 0.0.543 item A (switch 100): inside THIS thread's own GFX-call scope, through the call's OUTIN map (after the
        // walk and the guard above, keyed by the physical `page`); otherwise 0.0.542's map-per-page code.
        if (hm100_mine()) ok = hm100_host_write(page, off, &src[put], k);
        else {
        const uint64_t pfM = pf_t0();   // (switch 96, T7) the map's create -> release; OFF one load
        if (IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)page, 4096,
                                                                             kIODirectionOutIn)) {
            if (md->prepare(kIODirectionOutIn) == kIOReturnSuccess) {
                if (IOMemoryMap *map = md->map()) {
                    volatile uint32_t *dst = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress() + off);
                    for (uint32_t i = 0; i < k; i++) dst[i] = src[put + i];
                    ok = true;
                    map->release();
                }
                md->complete(kIODirectionOutIn);
            }
            md->release();
        }
        if (pfM) pf_hmap(N48_PF_T_HMAP_W, pfM, page);
        }
        if (!ok) break;
        put += k;
    }
    if (put) __asm__ __volatile__("mfence" ::: "memory");
    return put;
}

static const char *gfxc_pgm_name(uint32_t absReg) {
    switch (absReg) {
    case 0x2c08: return "PS"; case 0x2c48: return "VS"; case 0x2c88: return "GS"; case 0x2cc8: return "ES";
    case 0x2d08: return "HS"; case 0x2d48: return "LS"; case 0x2e0c: return "CS"; default: return nullptr;
    }
}

static void gfxc_owner(uint64_t root, int &pid, const char *&name, uint32_t &seq) {
    pid = -1; name = "unknown root"; seq = 0;
    for (unsigned i = 0; i < kVmCtxSlots; i++) {
        VmCtxObs &e = gVmCtx[i];
        if (e.state != 1) continue;
        uint64_t r = 0; const char *why = "ok";
        if (!vmctx_read_root(e, r, &why) || r != root) continue;
        pid = e.pid; name = e.pname; seq = e.seq;
        return;
    }
}

static void gfxc_ib(uint64_t fr, uint32_t ibn, const GfxcVm &vm, uint64_t va, uint32_t len, uint32_t vmid) {
    const uint32_t want = len < kGfxcIbDwords ? len : kGfxcIbDwords;
    uint32_t sysPages = 0;
    const uint32_t got = gfxc_read(vm, va, gGfxcBuf, want, &sysPages);
    gGfxc.ibs++;
    gGfxc.ibDwords += got;
    if (got < want) gGfxc.ibReadFail++;
    HWLOG("gfx-census: F%llu IB%u VA %#llx len %u vmid %u -> read %u of %u dword(s) (%u host page(s))%s", (unsigned long long)fr,
          ibn, (unsigned long long)va, len, vmid, got, want, sysPages, got < want ? " - SHORT (a page was not mapped)" : "");
    for (uint32_t i = 0; i < got && i < 32; i += 8)
        HWLOG("gfx-census: F%llu IB%u hex[%03x] %08x %08x %08x %08x %08x %08x %08x %08x", (unsigned long long)fr, ibn, i,
              gGfxcBuf[i], i + 1 < got ? gGfxcBuf[i + 1] : 0, i + 2 < got ? gGfxcBuf[i + 2] : 0, i + 3 < got ? gGfxcBuf[i + 3] : 0,
              i + 4 < got ? gGfxcBuf[i + 4] : 0, i + 5 < got ? gGfxcBuf[i + 5] : 0, i + 6 < got ? gGfxcBuf[i + 6] : 0,
              i + 7 < got ? gGfxcBuf[i + 7] : 0);
    uint32_t hist[256] = { 0 };
    uint32_t pk = 0, i = 0, stop = 0;
    uint64_t pgmVa[8] = { 0 }; uint32_t pgmReg[8] = { 0 }; uint32_t npgm = 0;
    while (i < got) {
        const uint32_t h = gGfxcBuf[i];
        const uint32_t type = h >> 30;
        if (type == 2) { i++; continue; }
        if (type != 3) { stop = h; break; }
        const uint32_t op = (h >> 8) & 0xffu, cnt = (h >> 16) & 0x3fffu, plen = cnt + 2u;
        hist[op]++;
        const uint32_t b0 = i + 1 < got ? gGfxcBuf[i + 1] : 0, b1 = i + 2 < got ? gGfxcBuf[i + 2] : 0,
                       b2 = i + 3 < got ? gGfxcBuf[i + 3] : 0, b3 = i + 4 < got ? gGfxcBuf[i + 4] : 0;
        const char *nm = vmib_pm4_opname(op);
        if (op == 0x68 || op == 0x69 || op == 0x76 || op == 0x79) {
            const uint32_t base = (op == 0x68) ? 0x2000u : (op == 0x69) ? 0xa000u : (op == 0x76) ? 0x2c00u : 0xc000u;
            const uint32_t abs0 = base + (b0 & 0xffffu);
            if (pk < kGfxcPackets)
                HWLOG("gfx-census: F%llu IB%u +%03x %s x%u @%#x = %08x %08x %08x", (unsigned long long)fr, ibn, i, nm, cnt ? cnt - 1u : 0u,
                      abs0, b1, b2, b3);
            if (op == 0x76) {
                for (uint32_t r = 0; r + 1 < cnt && i + 2 + r < got; r++) {
                    const uint32_t reg = abs0 + r;
                    if (gfxc_pgm_name(reg) && npgm < 8 && i + 3 + r < got) {
                        // Gfx10 SPI_SHADER_PGM_LO holds MEM_BASE = VA >> 8 and PGM_HI the 8 bits above
                        // (VA >> 40); measured COMPUTE_PGM_LO/HI 0x0400017b/0 for the shader at VA 0x400017b00. 0.0.276
                        // read (HI << 32 | LO) and so read every program head from the wrong address.
                        pgmReg[npgm] = reg;
                        pgmVa[npgm] = ((uint64_t)(gGfxcBuf[i + 3 + r] & 0xffu) << 40) | ((uint64_t)gGfxcBuf[i + 2 + r] << 8);
                        npgm++;
                    }
                }
            }
        } else if (op == 0x3f) {
            if (pk < kGfxcPackets)
                HWLOG("gfx-census: F%llu IB%u +%03x NESTED INDIRECT_BUFFER VA %#llx len %u vmid %u", (unsigned long long)fr, ibn, i,
                      (unsigned long long)(((uint64_t)b1 << 32) | (b0 & ~3u)), b2 & 0xfffffu, (b2 >> 24) & 0xfu);
        } else if (pk < kGfxcPackets) {
            HWLOG("gfx-census: F%llu IB%u +%03x %s(%#x) cnt %u %08x %08x %08x %08x", (unsigned long long)fr, ibn, i, nm ? nm : "op",
                  op, cnt, b0, b1, b2, b3);
        }
        pk++;
        if (plen == 0) break;
        i += plen;
    }
    char line[400]; int at = 0;
    for (uint32_t op = 0; op < 256 && at < (int)sizeof(line) - 40; op++) {
        if (!hist[op]) continue;
        const char *nm = vmib_pm4_opname(op);
        at += snprintf(line + at, sizeof(line) - (size_t)at, " %s:%u", nm ? nm : "op", hist[op]);
        if (!nm) at += snprintf(line + at, sizeof(line) - (size_t)at, "(%#x)", op);
    }
    line[at] = 0;
    HWLOG("gfx-census: F%llu IB%u %u packet(s)%s%s; opcodes:%s", (unsigned long long)fr, ibn, pk, stop ? ", walk STOPPED at a non-type-3 header " : "",
          "", line);
    for (uint32_t k = 0; k < npgm; k++) {
        uint32_t head[8] = { 0 };
        const uint64_t pva = pgmVa[k];
        const uint32_t n = pva ? gfxc_read(vm, pva, head, 8, nullptr) : 0u;
        gGfxc.pgms++;
        HWLOG("gfx-census: F%llu IB%u PGM %s VA %#llx head (%u) %08x %08x %08x %08x %08x %08x %08x %08x", (unsigned long long)fr, ibn,
              gfxc_pgm_name(pgmReg[k]), (unsigned long long)pva, n, head[0], head[1], head[2], head[3], head[4], head[5], head[6], head[7]);
    }
}

// Called under gRenderDrainLock from hook_gfxWriteTail, before Apple's doorbell. `g`/`from`/`n`/`size` are the frame.
static void gfx_census_frame(const volatile uint32_t *g, uint64_t from, uint64_t n, uint32_t size) {
    gGfxc.frames++;
    if (gGfxc.detailed >= kGfxcFrames) return;
    gGfxc.detailed++;
    const uint64_t fr = gGfxc.frames;
    GfxcVm vm {};
    (void)gfxc_vm_open(vm);
    int opid = -1; const char *oname = "unknown root"; uint32_t oseq = 0;
    if (vm.ok) gfxc_owner(vm.root, opid, oname, oseq);
    char tn[24] = { 0 };
    proc_selfname(tn, (int)sizeof(tn));
    HWLOG("gfx-census: F%llu frame [%llu..%llu) %llu dw on the thread of pid %d (%s); CONTEXT2 root %#llx start %#llx -> owner pid %d (%s) "
          "vmctx #%u; CP_RB0_RPTR %#x WPTR %#x", (unsigned long long)fr, (unsigned long long)from, (unsigned long long)(from + n),
          (unsigned long long)n, proc_selfpid(), tn, (unsigned long long)vm.root, (unsigned long long)vm.startVa, opid, oname, oseq,
          navi48_reg_read32(kRegCpRb0Rptr), navi48_reg_read32(kRegCpRb0Wptr));
    uint32_t ibn = 0, pk = 0;
    for (uint64_t i = 0; i < n; ) {
        const uint32_t h = g[(from + i) % size];
        if (h == kFlushDropNop) { i++; continue; }
        const uint32_t type = h >> 30;
        if (type == 2) { i++; continue; }
        if (type != 3) { HWLOG("gfx-census: F%llu frame walk STOPPED at +%llu header %#010x", (unsigned long long)fr, (unsigned long long)i, h); break; }
        const uint32_t cnt = (h >> 16) & 0x3FFFu, op = (h >> 8) & 0xFFu;
        const uint32_t b[6] = { g[(from + i + 1) % size], g[(from + i + 2) % size], g[(from + i + 3) % size],
                                g[(from + i + 4) % size], g[(from + i + 5) % size], g[(from + i + 6) % size] };
        const char *nm = vmib_pm4_opname(op);
        if (pk < 24)
            HWLOG("gfx-census: F%llu fr+%03llx %s(%#x) cnt %u: %08x %08x %08x %08x %08x %08x", (unsigned long long)fr,
                  (unsigned long long)i, nm ? nm : "op", op, cnt, b[0], b[1], b[2], b[3], b[4], b[5]);
        pk++;
        if (op == 0x3F && cnt == 2 && ibn < kGfxcIbs) {
            const uint64_t va = ((uint64_t)b[1] << 32) | (b[0] & ~3u);
            gfxc_ib(fr, ibn++, vm, va, b[2] & 0xFFFFFu, (b[2] >> 24) & 0xFu);
        }
        i += (uint64_t)cnt + 2u;
    }
    // Wscap2's F3-F5 walked to the end with no type-3 packet, i.e. padding only, but their bytes were never
    // shown. A frame with no packet now prints its first and last 8 dwords.
    if (pk == 0u && n >= 16u)
        HWLOG("gfx-census: F%llu has NO type-3 packet: head %08x %08x %08x %08x %08x %08x %08x %08x tail %08x %08x %08x %08x %08x %08x %08x %08x",
              (unsigned long long)fr, g[from % size], g[(from + 1) % size], g[(from + 2) % size], g[(from + 3) % size],
              g[(from + 4) % size], g[(from + 5) % size], g[(from + 6) % size], g[(from + 7) % size], g[(from + n - 8) % size],
              g[(from + n - 7) % size], g[(from + n - 6) % size], g[(from + n - 5) % size], g[(from + n - 4) % size],
              g[(from + n - 3) % size], g[(from + n - 2) % size], g[(from + n - 1) % size]);
}

// action 61 `gfxcensus [1|2]`: 1 arms, 2 disarms, 0 reads. out[0] armed, [1] frames seen, [2] frames detailed, [3] IBs read,
// [4] IB reads short, [5] IB dwords read, [6] program heads read.
uint32_t hw_hook_gfx_census(uint64_t arg, uint64_t *out, unsigned count) {
    if (arg == 1) gGfxCensus = 1; else if (arg == 2) gGfxCensus = 0;
    const uint64_t v[7] = { gGfxCensus, gGfxc.frames, gGfxc.detailed, gGfxc.ibs, gGfxc.ibReadFail, gGfxc.ibDwords, gGfxc.pgms };
    HWLOG("gfx-census: control %llu -> %s; frames %llu (detailed %llu of %u), IBs %llu (short %llu, %llu dwords), program heads %llu",
          (unsigned long long)arg, gGfxCensus ? "ARMED" : "off", (unsigned long long)gGfxc.frames, (unsigned long long)gGfxc.detailed,
          kGfxcFrames, (unsigned long long)gGfxc.ibs, (unsigned long long)gGfxc.ibReadFail, (unsigned long long)gGfxc.ibDwords,
          (unsigned long long)gGfxc.pgms);
    if (out) for (unsigned i = 0; i < count && i < 7; i++) out[i] = v[i];
    return gGfxCensus;
}

// ---------------------------------------------------------------------------
// THE GFX NEUTER, action 62 `gfxneuter [1|2]`.
// ---------------------------------------------------------------------------
// wscap2: WindowServer's IOAccel2DContext::finish -> finishAllStamps waits on GFX channel 26, whose two stamps are
// SecurityAgent's Metal frames. Each frame is Apple's 10-packet wrapper around ONE VMID-2 INDIRECT_BUFFER; the wrapper and its
// stamp are proven on this silicon (milestone 1's blit frames, live3's suite and live4b's blit2 frames ran through it and
// retired), and what parks the CP is the IB: gfx10 render state and draws the gfx12 pipeline never finishes (k30: CP_IB1_CMD_BUFSZ
// 0xe90 = the IB's length, CP_STALLED_STAT2 0x00210000). When armed, at Apple's GFX writeTail and BEFORE its doorbell (the render
// drain's hook), every VMID-2 INDIRECT_BUFFER packet of the new frame is rewritten IN THE RING into a type-3 NOP of the same
// length: ONE dword, header 0xC0023F00 -> 0xC0021000 (count 2 kept, so the three body dwords are skipped, and COND_EXEC's dword
// count is unchanged), written and read back. The CP then runs the wrapper without the client's stream: its RELEASE_MEM writes
// Apple's own stamp (DATA_SEL 1, INT_SEL 2), the EOP interrupt reaches the EOP bridge, Apple's checkTimestamps reads the value the
// GPU wrote, and the channel retires. No stamp is written by us. The client's drawing is DROPPED, not executed; every log line and
// the verb say so. While armed the suite translation is not attempted. VMID-0 IBs and frames with no IB are untouched.
static volatile uint32_t gGfxNeuter { 0 };   // 1 armed
static constexpr uint32_t kGfxnLogFrames = 24u, kGfxnLogProblems = 16u, kGfxnPids = 8u;
static struct {
    uint64_t frames, ibs, mismatches, notIb, overCap, walkStopFrames, raced, logged, problemsLogged, lastVa;
    uint32_t lastLen; int lastPid;
    uint64_t otherVmidFound;   // IBs of a VMID other than 2 among `found`, all sent to the NOP
    // The committed frame's exemption. `exempted` = IBs SPARED (X9's N48_DEPC_GN_EXEMPT, a bucket of the
    // ring NOP identity); `exemptRefused[why]` = walks that met an in-flight record and NOPed anyway (gfx_neuter.h reasons).
    uint64_t exempted, exemptRefused[N48_GFXN_EX_REASONS];
} gGn {};
// The one in-flight exemption record (gfx_neuter.h n48_gfxn_exempt_t), written by hook_gfxCommitIB's
// TRANSLATE branch and read by hook_gfxWriteTail, both under gRenderDrainLock. `gCmxThread` is the thread that took the branch;
// `gCmxLastWhy` is what the walk decided under the record (N48_GFXN_EX_NONE when no walk met it). Unreachable unless COMMIT is
// armed: the TRANSLATE branch needs n48_sd_action's TRANSLATE, which needs arm == COMMIT.
static_assert(N48_GFXN_ARM_COMMIT == (uint32_t)N48_SD_ARM_COMMIT, "gfx_neuter.h's COMMIT arm value must be gfx_src_decide.h's");
// (condition (1)) gfx_dep.h bounds a spared frame's exemption by this constant; it must be the very
// submission-shape IB cap gfx_neuter.h spares, so the two headers cannot drift apart and re-open the escape identity.
static_assert(N48_DEP_EXEMPT_MAX_PER_FRAME == N48_GFXN_EX_MAX_IBS,
              "gfx_dep.h's per-frame exemption bound must be gfx_neuter.h's IB cap");
static n48_gfxn_exempt_t gCmx {};
static thread_t gCmxThread { nullptr };
static uint32_t gCmxLastWhy { N48_GFXN_EX_NONE }, gCmxSparedAt { 0xFFFFFFFFu };
// (gfx_walknop75.h) SWITCH 75. OFF (the default and the boot value) the walk asks nothing new and
// the hook's plan is today's NOT_RUN. `gGnPass` is gfx_neuter_frame's own per-frame NOP-pass counters (written every frame, read
// only by the switch-75 proof); `gCmxWn` is the walk's proof for the in-flight record, cleared where the record is set up; both
// under gRenderDrainLock like gCmx.
static volatile uint32_t gWn75On { 0u };
static n48_wn75_pass gGnPass {};
static n48_wn75_rec gCmxWn {};
static n48_wn75_stats gWn75 {};
static uint64_t gCmxRoot { 0 };          // M4-WS-VMID-VALID: the bound root the TRANSLATE branch judged the record's frame on
static uint64_t gWsvLastCommitVa { 0 };  // M4-WS-VMID-VALID: the last TRANSLATED IB's VA, for the fault-status line
// M4-WS-VMID-VALID - condition (10) of the exemption, read at the walk: that VMID's base, now, has bit 0, names the bound root and
// carries nothing else, and no validation of it waits on an unacknowledged invalidate (ws_valid.h n48_wsv_base_valid).
static uint32_t wsv_base_valid_now(uint32_t vmid) {
    const uint32_t gcb = navi48_gc_base();
    if (!gcb || vmid == 0u || vmid > 15u) return 0u;
    const uint32_t lo = navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 2u * vmid);
    const uint32_t hi = navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 1u + 2u * vmid);
    return n48_wsv_base_valid(lo, hi, gCmxRoot, (gWsvUnacked && gWsvUnackedVmid == vmid) ? 1u : 0u);
}

// M4-WS-VMID-VALID - THE FAULT-STATUS INSTRUMENT (READ-ONLY: seven register reads, nothing written, nothing cleared). Settles
// "IB fetch fault vs gfx10 content" on the next park: GCVM_L2_PROTECTION_FAULT_STATUS_LO32/HI32 and ADDR_LO32/HI32 = GC BASE_IDX 0
// + 0x15d0..0x15d3 (ref/linux-asic-reg/gc_12_0_0_offset.h:2790-2797); STATUS_LO32 fields MORE_FAULTS 0, WALKER_ERROR 3:1,
// PERMISSION_FAULTS 7:4, MAPPING_ERROR 8, CID 17:9, RW 18, VMID 23:20 (gc_12_0_0_sh_mask.h:9002-9025); ADDR_LO32 is
// LOGICAL_PAGE_ADDR_LO32, ADDR_HI32 bits 3:0 LOGICAL_PAGE_ADDR_HI4 (:9030-9034), so the VA is (HI4:LO32) << 12. CP_IB1_BASE_LO/HI
// and CP_IB1_BUFSZ = GC BASE_IDX 1 + 0x20cc/0x20cd/0x20ce (gc_12_0_0_offset.h:4494-4498). The status is FIRST-FAULT LATCHED and
// nothing here clears it, so an old fault reads until `faultclear` - the line says so. A fetch fault reads: VMID = the IB's VMID,
// VA = the IB's VA, CP_IB1_BASE 0; gfx10 content inside a fetched IB reads CP_IB1_BASE = the IB and no new fault.
static uint32_t gVmFaultLines { 0 };

// X9's C16. THE ONE READER of the fault status, shared by the instrument line below and by X9's
// gather: there is exactly one place in this kext that reads GCVM_L2_PROTECTION_FAULT_STATUS_*, so the two can never
// disagree about what was latched. READ-ONLY, exactly as the instrument was: four (or one) register reads, nothing
// written, NOTHING CLEARED. The register is first-fault latched and only `accel faultclear` (action 40) clears it.
//
// `gVmFaultLatched` counts the reads that saw a non-zero status. It is MONOTONE and never cleared, so a `faultclear`
// after a fault cannot turn X9's answer back to clean: what the fault dropped is already gone. A faulted write is a
// dropped write, which is exactly the hazard X9 exists for. Every logged run so far reads `NO fault latched` (hp5 x11,
// hp6 x15, hp8 x15), so this class reads 0 on a clean boot.
static volatile uint64_t gVmFaultLatched { 0 };
static volatile uint64_t gVmFaultReads   { 0 };

static uint32_t vm_fault_read(uint32_t *lo, uint32_t *hi, uint32_t *alo, uint32_t *ahi) {
    if (lo) *lo = 0u;
    if (hi) *hi = 0u;
    if (alo) *alo = 0u;
    if (ahi) *ahi = 0u;
    const uint32_t gcb = navi48_gc_base();
    if (!gcb) return 0u;                     // not read: the caller must NOT treat this as "no fault"
    const uint32_t l = navi48_reg_read32(gcb + 0x15d0);
    // All-ones is what RREG32 answers for a register it could not reach, and it is not a fault word: report NOT READ, so
    // the caller refuses at the OBSERVER (nobody read it) rather than at the class (a fault that never happened).
    if (l == 0xFFFFFFFFu) return 0u;
    if (lo) *lo = l;
    if (hi)  *hi  = navi48_reg_read32(gcb + 0x15d1);
    if (alo) *alo = navi48_reg_read32(gcb + 0x15d2);
    if (ahi) *ahi = navi48_reg_read32(gcb + 0x15d3);
    gVmFaultReads = gVmFaultReads + 1;
    if (l != 0u) gVmFaultLatched = gVmFaultLatched + 1;
    return 1u;
}

// =====================================================================================================================
// (b) THE REGISTER DUMP ON THE FIRST FAULT. READ-ONLY; ONCE PER BOOT; NOTHING IS WRITTEN.
// =====================================================================================================================
// ★ THE READOUT THIS RUN IS SCORED ON — the whole instrument reduces to three outcomes and every one of them is a
//   RESULT, not a failure:
//
//       the pattern 0x5A5A.... visible in the fault VA  =>  MEMORY-SOURCED, out of our own never-cleared carve.
//                                                           THE FILL IS THE FIX: class A dies when we stop handing
//                                                           the walker stale VRAM to read a base out of.
//       a register within 2 MiB of the fault VA         =>  REGISTER-SOURCED. That register is the next target, and
//                                                           the line names it.
//       neither                                          =>  HARDWARE-INTERNAL. GE/SPI-internal allocation state left
//                                                           by Apple's pre-arm gfx10.3 draws - the class NOTHING WE
//                                                           WRITE REACHES. Both cheap fixes are off the table, and we
//                                                           learn that for one run instead of for several.
//
// WHY HERE. vm_fault_status_line is this kext's ONE reader of GCVM_L2_PROTECTION_FAULT_STATUS_* (0.0.367,),
// so there is exactly one place the dump can hang off and it can never disagree with the status line above it about
// what was latched. The register is FIRST-FAULT LATCHED and nothing here clears it, so the first `lo != 0` this
// function sees IS the boot's first fault - **as long as `accel faultclear` has not run in between.** A run that
// clears the fault before reading the gfxneuter report throws the instrument away.
//
// WHAT IT COSTS. 0.0.389 (notes 881): up to 56 MMIO register reads (23 through 0.0.388), once per boot, on a
// thread that is already doing MMIO reads in this
// same function (the four fault dwords, three CP_IB1 dwords, CP_RB0_RPTR/WPTR). Both callers are operator/poll paths
// (`gfxneuter`'s report and the CP-PARKED line), never the judged-frame path.
static uint32_t gCaDumped { 0 };

static void ca_fault_dump(uint64_t va, uint32_t lo, const char *where) {
    const uint32_t base[2] = { navi48_gc_base(), navi48_gc_base_seg(1) };
    uint32_t n = 0, np = 0;
    const struct n48_ca_reg  *t = n48_ca_reg_table(&n);
    const struct n48_ca_pair *p = n48_ca_pair_table(&np);
    const uint32_t nTable = n;   // The table's own row count, before any truncation below
    // The array is the bound on the MMIO reads, not the table: if the table ever outgrows it the dump TRUNCATES and
    // SAYS SO rather than reading past the array.
    const uint32_t kMaxRegs = 64u;   // The table went 23 -> 56 rows (notes 881); 64 keeps headroom
    uint32_t v[kMaxRegs];
    uint32_t omitted = 0;
    if (n > kMaxRegs) { HWLOG("classa-dump: the register table has %u entr(y/ies) but the dump reads at most %u - "
                              "TRUNCATED, and the ones past %u are NOT read.", n, kMaxRegs, kMaxRegs); n = kMaxRegs; }
    HWLOG("classa-dump: [%s] FIRST LATCHED FAULT, status %#010x, VA %#llx, CID %#x, %s. GC base[0] %#x base[1] %#x. "
          "Reading %u gfx12 dword(s) RAW - read-only, once this boot, nothing written and nothing cleared.",
          where, lo, (unsigned long long)va, (lo >> 9) & 0x1FFu, ((lo >> 18) & 1u) ? "write" : "read",
          base[0], base[1], n);
    for (uint32_t i = 0; i < n && i < kMaxRegs; i++) {
        const uint32_t b = base[t[i].seg & 1u];
        if (!b) { v[i] = 0xFFFFFFFFu; omitted++; continue; }   // that segment base never resolved: NOT READ, never a candidate
        v[i] = navi48_reg_read32(b + t[i].off);
    }
    for (uint32_t i = 0; i < n && i < kMaxRegs; i += 4u)
        HWLOG("classa-dump:   %s(base[%u]+%#x) %08x   %s %08x   %s %08x   %s %08x",
              t[i].name, t[i].seg, t[i].off, v[i],
              (i + 1 < n) ? t[i + 1].name : "-", (i + 1 < n) ? v[i + 1] : 0u,
              (i + 2 < n) ? t[i + 2].name : "-", (i + 2 < n) ? v[i + 2] : 0u,
              (i + 3 < n) ? t[i + 3].name : "-", (i + 3 < n) ? v[i + 3] : 0u);

    // THE MATCH PASS. Rule (a) on every value read; rule (b) on the six LO/HI pairs, indexing the values already
    // read rather than issuing a second MMIO read of the same dword. A match is printed IN WORDS with its delta.
    uint32_t matches = 0, printed = 0;
    for (uint32_t i = 0; i < n && i < kMaxRegs; i++) {
        uint64_t c = 0;
        if (!n48_ca_match16(v[i], va, &c)) continue;
        matches++;
        if (printed++ < 8u)
            HWLOG("classa-dump:   *** MATCH (rule a, base>>16): %s = %08x decodes to %#llx, which is within 2 MiB of the "
                  "fault VA %#llx (delta %#llx). THE FAULT'S BASE IS REGISTER-SOURCED AND THIS REGISTER HOLDS IT.",
                  t[i].name, v[i], (unsigned long long)c, (unsigned long long)va,
                  (unsigned long long)n48_ca_delta(c, va));
    }
    for (uint32_t k = 0; k < np; k++) {
        const uint32_t ih = n48_ca_reg_index(p[k].hi, p[k].seg), il = n48_ca_reg_index(p[k].lo, p[k].seg);
        if (ih >= n || il >= n) continue;
        uint64_t c = 0;
        if (!n48_ca_match40(v[ih], v[il], va, &c)) continue;
        matches++;
        if (printed++ < 8u)
            HWLOG("classa-dump:   *** MATCH (rule b, 40-bit LO/HI): the %s program pair HI %08x LO %08x decodes to %#llx, "
                  "within 2 MiB of the fault VA %#llx (delta %#llx). THE BASE IS THAT PROGRAM ADDRESS.",
                  p[k].name, v[ih], v[il], (unsigned long long)c, (unsigned long long)va,
                  (unsigned long long)n48_ca_delta(c, va));
    }

    // THE PATTERN PASS. The carve's page count, not the fill's, so the question is asked even on a boot where the
    // fill did not run - and the line SAYS whether it ran, because a pattern hit with no fill would mean something
    // else entirely and must not be read as proof.
    uint32_t pages = 0, shift = 0, page = 0;
    const int tagged = n48_ca_fill_pages_ok((uint64_t)XLAT12_GE_RING_TOTAL, &pages)
                       ? n48_ca_va_tagged(va, pages, &shift, &page) : 0;
    if (tagged)
        HWLOG("classa-dump:   **** THE FILL PATTERN IS IN THE FAULT VA: %#llx carries 0x5A5A.... at shift %u, page index "
              "%#x (0xffffffff = inside the 2 MiB tolerance, not the window itself). The walker read its base OUT OF "
              "OUR OWN CARVE. The fill ran this boot: %s.",
              (unsigned long long)va, shift, page, gCaFill.ok ? "YES, and it read back" : (gCaFill.ran ? "attempted, did NOT complete" : "NO"));
    const uint32_t verdict = n48_ca_verdict(tagged, matches);
    HWLOG("classa-dump: VERDICT %u = %s. Fault VA %#llx; table %u row(s) / %u pair(s), %u register(s) read, %u "
          "omitted (segment base unresolved), %u candidate match(es) (%u printed); carve [vram+%#llx..) mapped at "
          "VA %#llx, fill ran %u completed %u.",
          verdict, n48_ca_verdict_name(verdict), (unsigned long long)va, nTable, np, n - omitted, omitted, matches,
          printed, (unsigned long long)gRingMap.base, (unsigned long long)gRingMap.vaBase, gCaFill.ran, gCaFill.ok);
}

static void vm_fault_status_line(const char *where) {
    const uint32_t gc1 = navi48_gc_base_seg(1);
    uint32_t lo = 0u, hi = 0u, alo = 0u, ahi = 0u;
    if (!vm_fault_read(&lo, &hi, &alo, &ahi)) { HWLOG("vm-fault: [%s] GC base unresolved - NOT read", where); return; }
    const uint32_t ib1Lo = gc1 ? navi48_reg_read32(gc1 + 0x20cc) : 0xFFFFFFFFu, ib1Hi = gc1 ? navi48_reg_read32(gc1 + 0x20cd) : 0xFFFFFFFFu;
    const uint32_t ib1Sz = gc1 ? navi48_reg_read32(gc1 + 0x20ce) : 0xFFFFFFFFu;
    const uint64_t va = (((uint64_t)(ahi & 0xFu) << 32) | alo) << 12;
    const uint64_t ib1 = ((uint64_t)ib1Hi << 32) | ib1Lo;
    const uint32_t fv = (lo >> 20) & 0xFu, wsVmid = gWs.vmid;   // gWs.vmid unlocked: a logging hint only
    HWLOG("vm-fault: [%s] GCVM_L2_PROTECTION_FAULT_STATUS_LO32 %#010x HI32 %#010x: VMID %u, walker error %u (%s), permission %#x, "
          "mapping %u, CID %#x, %s, more-faults %u; FAULT ADDR (page %#x:%#010x) -> VA %#llx; CP_IB1_BASE %#llx BUFSZ %#x%s; "
          "WindowServer's recorded VMID %u, last committed IB VA %#llx -> %s. (first-fault LATCHED, never cleared here; "
          "CP_RB0_RPTR %#x WPTR %#x)",
          where, lo, hi, fv, (lo >> 1) & 7u, amdgpu::gmc_walker_error_name((lo >> 1) & 7u), (lo >> 4) & 0xFu, (lo >> 8) & 1u,
          (lo >> 9) & 0x1FFu, ((lo >> 18) & 1u) ? "write" : "read", lo & 1u, ahi & 0xFu, alo, (unsigned long long)va,
          (unsigned long long)ib1, ib1Sz, gc1 ? "" : " (GC BASE_IDX 1 unresolved: not read)", wsVmid,
          (unsigned long long)gWsvLastCommitVa,
          lo == 0u ? "NO fault latched"
          : (ib1 == 0u && gWsvLastCommitVa && (va >> 12) == (gWsvLastCommitVa >> 12)) ? "an IB FETCH FAULT on the committed IB's page"
          : ib1 == 0u ? "a fault latched and CP_IB1_BASE is 0 (no IB loaded)" : "a fault latched while an IB is loaded",
          navi48_reg_read32(kRegCpRb0Rptr), navi48_reg_read32(kRegCpRb0Wptr));
    // The class-A register dump, on the FIRST non-zero status this reader sees and never again
    // this boot. Read-only. `lo == 0` is the no-fault case and costs nothing, which is why the flag is set INSIDE the
    // branch: a boot with no fault never burns the one dump it gets.
    if (lo != 0u && !gCaDumped) { gCaDumped = 1u; ca_fault_dump(va, lo, where); }
}
static struct { int pid; char name[20]; uint64_t frames, ibs; } gGnPid[kGfxnPids] {};

static void gfx_neuter_tally(int pid, const char *name, uint32_t ibs) {
    for (unsigned i = 0; i < kGfxnPids; i++)
        if (gGnPid[i].frames && gGnPid[i].pid == pid) { gGnPid[i].frames++; gGnPid[i].ibs += ibs; return; }
    for (unsigned i = 0; i < kGfxnPids; i++)
        if (!gGnPid[i].frames) {
            gGnPid[i].pid = pid; strlcpy(gGnPid[i].name, name, sizeof(gGnPid[i].name)); gGnPid[i].frames = 1; gGnPid[i].ibs = ibs;
            return;
        }
}

// Under gRenderDrainLock from hook_gfxWriteTail, before Apple's doorbell. pos[] holds the ring dword index (already modulo the
// ring size) of each INDIRECT_BUFFER header the walk found - VMID 2 first, then every other VMID - npos of `found`.
static void gfx_neuter_frame(void *cpu, uint64_t from, uint64_t wptr, uint32_t size, const uint32_t *pos, uint32_t npos,
                             uint32_t found, bool walkStopped, uint64_t ibVa, uint32_t ibLen, uint32_t foundOther,
                             uint32_t firstOtherVmid) {
    volatile uint32_t *gw = reinterpret_cast<volatile uint32_t *>(cpu);
    const uint32_t rptr0 = navi48_reg_read32(kRegCpRb0Rptr), wptr0 = navi48_reg_read32(kRegCpRb0Wptr);
    // The race witness: the CP's write pointer must not already include this frame. CP_RB0_WPTR is in dwords; the frame
    // starts at `from`. A register already past the frame start means the CP was told before this doorbell.
    // CP_RB0_WPTR reads Apple's UNWRAPPED count, so it is compared with the unwrapped `from`
    // (gfx_dep.h n48_cp_told_past); 0.0.358 compared it with `from % size` and went blind at the first wrap.
    (void)size;
    const bool raced = n48_cp_told_past(wptr0, from, wptr);
    uint32_t done = 0, bad = 0, notIb = 0;
    uint32_t hdr0 = 0;
    for (uint32_t k = 0; k < npos; k++) {
        const uint32_t h = gw[pos[k]];
        if (k == 0) hdr0 = h;
        const uint32_t nop = n48_gfxn_nop_for(h);            // gfx_neuter.h, host-tested (tests/gfx_neuter_test.cpp)
        if (!nop) { notIb++; continue; }
        gw[pos[k]] = nop;
        if (gw[pos[k]] == nop) done++; else bad++;
    }
    const uint32_t over = found > npos ? found - npos : 0u;
    // (switch 75) this frame's NOP pass, for the walk's proof (read only when switch 75 is ON).
    gGnPass.npos = npos; gGnPass.done = done; gGnPass.bad = bad; gGnPass.not_ib = notIb; gGnPass.over = over;
    gGnPass.stopped = walkStopped ? 1u : 0u; gGnPass.raced = raced ? 1u : 0u;
    gGnPass.cp0 = wptr0;   // The pre-NOP read itself, for switch 75's strict witness
    char nm[20] = { 0 };
    proc_selfname(nm, (int)sizeof(nm));
    gGn.frames++;
    gGn.ibs += done; gGn.mismatches += bad; gGn.notIb += notIb; gGn.overCap += over;
    gGn.otherVmidFound += foundOther;
    if (walkStopped) gGn.walkStopFrames++;
    if (raced) gGn.raced++;
    gGn.lastVa = ibVa; gGn.lastLen = ibLen; gGn.lastPid = proc_selfpid();
    gfx_neuter_tally(gGn.lastPid, nm, done);
    const bool problem = bad || notIb || over || walkStopped || raced || foundOther;
    const bool logIt = gGn.logged < kGfxnLogFrames || (problem && gGn.problemsLogged < kGfxnLogProblems);
    if (!logIt) return;
    if (gGn.logged < kGfxnLogFrames) gGn.logged++; else gGn.problemsLogged++;
    HWLOG("gfx-neuter: frame #%llu [%llu..%llu) on the thread of pid %d (%s): %u INDIRECT_BUFFER(s) found (%u of a VMID other than "
          "2, first VMID %u), %u NOPed IN THE "
          "RING (first header %#010x -> %#010x, first VMID-2 IB VA %#llx len %u) with %u read-back mismatch(es), %u no longer an IB, %u over "
          "the per-frame cap%s; CP_RB0_RPTR %#x WPTR %#x before the doorbell%s - the client's stream is DROPPED, the wrapper and its "
          "stamp run", (unsigned long long)gGn.frames, (unsigned long long)from, (unsigned long long)wptr, gGn.lastPid, nm, found,
          foundOther, firstOtherVmid, done, hdr0, npos ? (uint32_t)gw[pos[0]] : 0u, (unsigned long long)ibVa, ibLen, bad, notIb, over,
          walkStopped ? "; the frame walk STOPPED, IBs after the stop were NOT neutered" : "", rptr0, wptr0,
          raced ? " - RACE: the CP was already told about this frame" : "");
}

// ---------------------------------------------------------------------------
// THE SOURCE CAPTURE, action 64 `gfxcapture [1|2]`. READ-ONLY: it translates, writes and neuters nothing.
// ---------------------------------------------------------------------------
// step 1. At AMDGFX10PM4GraphicsChannel::commitIndirectCommandBuffer (our hook_gfxCommitIB, before the verdict and before the
// neuter zeroes any entry) every submission on the render drain's GFX channel is recorded into the BINARY capture ring
// (amd/n48cap.h), which `navi48test capstream` streams to disk every 250 ms (rule 92): the submit info, each IB's full dwords, and
// the memory the IB points at, read through the submitting client's VMID-2 page table with the census walker (gfxc_page/gfxc_read):
//   - programs: every SPI_SHADER_PGM_LO/HI_{PS,VS,GS,ES,HS,LS} and COMPUTE_PGM_LO/HI (VA = HI<<40 | LO<<8,) up to its gfx10
//     s_endpgm, with the shader cache's key (FNV-1a-64 over u32le(L) and the L dwords, src/shadercache/README.md);
//   - user data: every adjacent (lo, hi) pair in a SET_SH_REG / SET_SH_REG_INDEX body that reads as a client VA (G2: buffers and the
//     class-19 descriptor table are 64-bit pairs in the SGPRs), 256 dwords, and one level below it (the table's image and sampler
//     table pointers), 64 dwords each;
//   - LOAD_CONTEXT/SH/UCONFIG_REG register images, DRAW_INDEX_2 / INDEX_BASE index buffers, DMA_DATA sources, nested IBs;
//   - render and depth targets (CB_COLORn_BASE/_EXT, DB_*_BASE/_HI): 16 dwords and, above all, whether the page is HOST memory or
//     VRAM, which decides whether a translated draw can reach WindowServer's CPU compositor without a copy-back.
// WHOSE page table: at commit time CONTEXT2 is not guaranteed to name the submitter, so every live VM context we recorded at
// createVMContext is probed at IB 0's VA; the capture reads through CONTEXT2's root when that context maps a type-3 header there,
// else through the one other context that does, and counts the disagreement. Identical regions are recorded once (a REF record).
static volatile uint32_t gGcapArmed { 0 };
static IOLock   *gGcapLock { nullptr };
static uint32_t *gGcapIb   { nullptr };   // kGcapIbDwords
static uint32_t *gGcapReg  { nullptr };   // kGcapRegDwords
static constexpr uint32_t kGcapRingBytes = 32u * 1024u * 1024u, kGcapIbDwords = 32768u, kGcapRegDwords = 4096u;
static constexpr uint32_t kGcapFullFrames = 160u, kGcapRegionsPerFrame = 96u, kGcapDedupe = 1024u, kGcapLogFrames = 32u;
enum : uint32_t { kGcapRecArm = N48_GCAP_REC_ARM, kGcapRecFrame = N48_GCAP_REC_FRAME, kGcapRecIb = N48_GCAP_REC_IB, kGcapRecRegion = N48_GCAP_REC_REGION };
static struct {
    uint64_t seen, full, ibs, regions, refs, programs, ctx2Mismatch, noReader, busy, appendFail, logged, scanOverflow;
} gGc {};
static struct { uint64_t va; uint32_t fnv, got; } gGcapSeen[kGcapDedupe] {};
static uint32_t gGcapSeenNext { 0 };
// build 0.0.540 item 6(a) (gfx_late540.h): the capture's LATE WINDOW - the signature table (a file-scope static, 1.3 KiB) and
// its budgets, under gGcapLock; reset when the capture is armed. The bodies land in the same 32 MiB ring (no new allocation).
static n48_lt_cap gGcLate {};

typedef n48_gcap_frame_hdr GcapFrameHdr;    // layouts in gfx_capture_scan.h, shared with the host test and capdecode.py
typedef n48_gcap_probe GcapProbe;
typedef n48_gcap_ib_hdr GcapIbHdr;
typedef n48_gcap_region_hdr GcapRegHdr;

static uint32_t gcap_fnv32(const uint32_t *d, uint32_t n) {
    uint32_t h = 0x811c9dc5u;
    for (uint32_t i = 0; i < n; i++)
        for (unsigned b = 0; b < 4; b++) { h ^= (d[i] >> (8u * b)) & 0xffu; h *= 0x01000193u; }
    return h;
}
// The shader cache key (src/shadercache/README.md "The key"): FNV-1a-64 over u32le(L) then the L dwords, no mask set.
static uint64_t gcap_sc_key(const uint32_t *d, uint32_t L) {
    uint64_t h = 0xcbf29ce484222325ull;
    for (unsigned b = 0; b < 4; b++) { h ^= (L >> (8u * b)) & 0xffu; h *= 0x100000001b3ull; }
    for (uint32_t i = 0; i < L; i++)
        for (unsigned b = 0; b < 4; b++) { h ^= (d[i] >> (8u * b)) & 0xffu; h *= 0x100000001b3ull; }
    return h;
}

static bool gcap_vm_for_root(const GfxcVm &base, uint64_t root, GfxcVm &out) {
    out = base;
    out.root = root & 0x0000FFFFFFFFF000ull;
    bool ok = false;
    out.rootOff = vmib_to_vram_off(out.root, out.fbStart, out.vramSize, ok);
    out.ok = ok && out.root != 0 && base.startVa != 0;
    return out.ok;
}

// One memory region: read, dedupe, append. Returns dwords read (0 = unmapped, nothing appended).
static uint32_t gcap_region(const GfxcVm &vm, uint32_t frame, uint32_t kind, uint64_t va, uint64_t parentVa, uint32_t ib,
                            uint32_t dword, uint32_t want, uint32_t &regionsLeft) {
    if (!regionsLeft || !va || va < vm.startVa || want == 0) return 0;
    if (want > kGcapRegDwords) want = kGcapRegDwords;
    regionsLeft--;
    uint64_t page = 0; bool isSys = false;
    if (!gfxc_page(vm, va & ~0xfffull, page, isSys)) return 0;
    uint32_t sys = 0;
    uint32_t got = gfxc_read(vm, va, gGcapReg, want, &sys);
    if (!got) return 0;
    GcapRegHdr h {};
    h.frame = frame; h.kind = kind; h.va = va; h.parentVa = parentVa; h.ib = ib; h.dword = dword; h.want = want; h.got = got;
    h.isSys = isSys ? 1u : 0u; h.firstPage = page;
    if ((kind & 0xf0u) == N48_GCAP_PGM) {
        uint32_t L = 0;
        for (uint32_t i = 0; i < got; i++) if (gGcapReg[i] == 0xBF810000u) { L = i + 1u; break; }
        h.extent = L;
        if (L) { h.key = gcap_sc_key(gGcapReg, L); if (got > L + 64u) got = L + 64u; }
        h.got = got;
        gGc.programs++;
    }
    h.fnv = gcap_fnv32(gGcapReg, got);
    for (uint32_t i = 0; i < kGcapDedupe; i++)
        if (gGcapSeen[i].va == va && gGcapSeen[i].fnv == h.fnv && gGcapSeen[i].got == got) { h.ref = 1; break; }
    if (!h.ref) {
        gGcapSeen[gGcapSeenNext % kGcapDedupe] = { va, h.fnv, got };
        gGcapSeenNext++;
    }
    const bool ok = amdgpu::n48_cap_append(kGcapRecRegion, &h, sizeof(h), h.ref ? nullptr : gGcapReg, h.ref ? 0u : got * 4u);
    if (!ok) gGc.appendFail++;
    gGc.regions++;
    if (h.ref) gGc.refs++;
    return got;
}

// Walk one IB's packets and record what it points at (gfx_capture_scan.h, host-tested by tests/gfx_capture_scan_test.cpp).
static void gcap_ib_pointers(const GfxcVm &vm, uint32_t frame, uint32_t ibn, const uint32_t *d, uint32_t n, uint32_t &regionsLeft,
                             uint32_t &pgmsOut, char *pgmLog, size_t pgmLogLen) {
    static n48_gcap_item items[kGcapRegionsPerFrame];   // static, not stack: this runs deep in Apple's submit path, under gGcapLock
    uint32_t total = 0;
    (void)n48_gcap_scan(d, n, vm.startVa, items, kGcapRegionsPerFrame, &total);
    const uint32_t stored = total < kGcapRegionsPerFrame ? total : kGcapRegionsPerFrame;
    if (total > stored) gGc.scanOverflow += total - stored;
    int at = 0;
    // Targets FIRST. The scan lists them last, and in gfxcap1 SecurityAgent's frames spent all 96 regions on
    // prefetch sources and user data before any CB/DB item was reached, so no target page type was recorded.
    for (uint32_t pass = 0; pass < 2; pass++)
    for (uint32_t k = 0; k < stored; k++) {
        const n48_gcap_item &it = items[k];
        const bool target = it.kind == N48_GCAP_CB || it.kind == N48_GCAP_DB;
        if ((pass == 0) != target) continue;
        const uint32_t kind = (it.kind == N48_GCAP_CB || it.kind == N48_GCAP_DB) ? (it.kind | (it.index << 8)) : it.kind;
        const uint32_t got = gcap_region(vm, frame, kind, it.va, 0, ibn, it.dword, it.want, regionsLeft);
        if ((it.kind & 0xf0u) == N48_GCAP_PGM) {
            if (got) pgmsOut++;
            if (at < (int)pgmLogLen - 40)
                at += snprintf(pgmLog + at, pgmLogLen - (size_t)at, " %s@%#llx%s", it.index == 0 ? "PS" : it.index == 1 ? "VS" :
                               it.index == 2 ? "GS" : it.index == 3 ? "ES" : it.index == 4 ? "HS" : it.index == 5 ? "LS" : "CS",
                               (unsigned long long)it.va, got ? "" : "(unmapped)");
        } else if (it.kind == N48_GCAP_USER && got) {
            // One level below: the pointers inside what the user data names (the class-19 table -> image / sampler tables).
            static uint32_t sub[256];
            const uint32_t ns = got < 256u ? got : 256u;
            for (uint32_t q = 0; q < ns; q++) sub[q] = gGcapReg[q];
            uint64_t cva[16]; uint32_t cpos[16];
            const uint32_t nc = n48_gcap_pairs(sub, ns, vm.startVa, cva, cpos, 16u);
            for (uint32_t q = 0; q < nc && q < 16u; q++)
                (void)gcap_region(vm, frame, N48_GCAP_USER2, cva[q], it.va, ibn, cpos[q], 64u, regionsLeft);
            //  THE SLOT CENSUS: the fixed
            // 64-dword window above starts at the IMAGE heap's own BASE (cpos[q] == 0, XLAT12_DESC_TABLE_IMG_OFF/4),
            // and never reaches a texture index past dword 16 (byte 64) - U's second texture (idx 46, byte 1472)
            // and Y's (idx 21, byte 672) are examples. For EVERY image index this draw's own user data
            // names (n48_gcap_user_indices, gfx_capture_scan.h - a census heuristic, read-only, never a translation
            // decision), ALSO capture the T# AT heap_base + idx*32 (the same sext32(idx<<5) arithmetic every
            // kDTableAbi program runs - xlat12_ib.c's d_tbl_off), 8 dwords (one T# record), under the SAME
            // regionsLeft cap as every other region this frame. Still entirely inside `full` (this function's own
            // caller only runs it there): the existing capture switch, unchanged.
            for (uint32_t q = 0; q < nc && q < 16u; q++) {
                if (cpos[q] != 0u) continue;   // the SAMPLER heap base (cpos 4) carries no texture indices
                uint32_t idxArr[N48_GCAP_USER_IDX_MAX];
                const uint32_t ni = n48_gcap_user_indices(d, n, vm.startVa, it.dword, idxArr, N48_GCAP_USER_IDX_MAX);
                for (uint32_t z = 0; z < ni && z < N48_GCAP_USER_IDX_MAX; z++)
                    (void)gcap_region(vm, frame, N48_GCAP_USER2, cva[q] + (uint64_t)idxArr[z] * 32ull, it.va, ibn, idxArr[z], 8u, regionsLeft);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// build 0.0.450 item 4 — THE CENSUS CAPTURE, exactly per the review of 0.0.448: a
// SEPARATE census-only pass run alongside gcap_ib_pointers (which stays untouched above), over the SAME IB dwords,
// using gfx_capture_scan.h's n48_gcap_census_ib (host-tested by tests/gfx_capture_scan_test.cpp). Runs only inside
// `full`, under gGcapLock (gcap_submission's own lock), exactly like gcap_ib_pointers.
// ---------------------------------------------------------------------------
static constexpr uint32_t kGcapCensusPerFrame = 48u;
static struct { uint64_t rows, dup, budgetOut, heapReads, heapReadFail, appendFail, attempted; } gGcCensus {};

// One N48_GCAP_CENSUS record: a register FACT (this SGPR held this value at this draw), no memory read, no body -
// va/want/got/isSys/firstPage/fnv all left at their zero default (fnv 0x811c9dc5, gcap_fnv32's own seed for an
// empty body, matching what capdecode.py's fnv32(b"") computes for the record's own FNV cross-check).
static void gcap_census_row(uint32_t frame, uint32_t ibn, uint64_t tableVa, uint32_t sgpr, uint32_t idx, uint32_t dword) {
    GcapRegHdr h {};
    h.frame = frame; h.kind = N48_GCAP_CENSUS; h.parentVa = tableVa; h.ib = ibn; h.dword = dword;
    h.extent = (sgpr << 16) | idx;
    h.fnv = 0x811c9dc5u;
    // A census row is still a REGION record (kGcapRecRegion, the wire TYPE) - N48_GCAP_CENSUS is the header's OWN
    // `kind` field, exactly like N48_GCAP_CB/N48_GCAP_USER2/... are for every other region, not a new record type.
    if (!amdgpu::n48_cap_append(kGcapRecRegion, &h, sizeof(h), nullptr, 0)) gGcCensus.appendFail++;
    gGcCensus.rows++;
}

// Called once per IB of a `full` frame, in order, with the SAME `censusPs`/`censusSeen`/`censusTableVa`/`censusBudget`
// across every IB of the frame (declared by the caller, gcap_submission, OUTSIDE its own k loop and cleared once per
// frame) - "PS user data tracked per slot across IBs" (the review). `censusBudget` is the CENSUS'S OWN counter,
// NEVER `regionsLeft` (the brief: "never charged to regionsLeft") - every attempt (a candidate row BEFORE its own
// dedup check) is charged one, whether or not it turns out to be a duplicate, so worst-case work this frame is
// bounded regardless of how many draws repeat the same (table, slot, index).
static void gcap_census_step(const GfxcVm &vm, uint32_t frame, uint32_t ibn, const uint32_t *d, uint32_t n,
                             uint32_t *censusPs, uint64_t *censusTableVa, uint32_t *censusTables,
                             uint64_t *censusSeenVa, uint32_t *censusSeenIdx, uint32_t *censusSeenSgpr, uint32_t *censusSeenN,
                             uint32_t *censusBudget) {
    static n48_gcap_census_row rows[kGcapCensusPerFrame];   // static, not stack: this runs deep in Apple's submit path, under gGcapLock
    uint32_t total = 0;
    (void)n48_gcap_census_ib(d, n, vm.startVa, censusPs, rows, kGcapCensusPerFrame, &total);
    const uint32_t stored = total < kGcapCensusPerFrame ? total : kGcapCensusPerFrame;
    for (uint32_t k = 0; k < stored; k++) {
        if (!*censusBudget) { gGcCensus.budgetOut++; continue; }
        gGcCensus.attempted++;
        const n48_gcap_census_row &row = rows[k];
        // build 0.0.451 item 6 (CENSUS HYGIENE, reviewer fix): dedup key is (heap base, index, SGPR) - a
        // DIFFERENT SGPR holding the SAME index value at the SAME table is a DIFFERENT fact, not a duplicate of an
        // earlier row. A duplicate is NOT charged to the budget (checked BEFORE the decrement below, unlike the
        // first pass, which charged every attempt including duplicates).
        int dup = 0;
        for (uint32_t z = 0; z < *censusSeenN && z < kGcapCensusPerFrame; z++)
            if (censusSeenVa[z] == row.va && censusSeenIdx[z] == row.idx && censusSeenSgpr[z] == row.sgpr) { dup = 1; break; }
        if (dup) { gGcCensus.dup++; continue; }
        (*censusBudget)--;
        if (*censusSeenN < kGcapCensusPerFrame) {
            censusSeenVa[*censusSeenN] = row.va; censusSeenIdx[*censusSeenN] = row.idx; censusSeenSgpr[*censusSeenN] = row.sgpr;
            (*censusSeenN)++;
        }
        // one 6-dword heap-base read per DISTINCT table VA, at most 2 per frame - never charged to regionsLeft
        // (a throwaway local counter, exactly like `censusBudget` above but scoped to just this one read).
        int known = 0;
        for (uint32_t z = 0; z < *censusTables && z < 2u; z++) if (censusTableVa[z] == row.va) { known = 1; break; }
        if (!known && *censusTables < 2u) {
            uint32_t heapBudget = 1u;
            const uint32_t got = gcap_region(vm, frame, N48_GCAP_USER2, row.va, 0, ibn, 0u, 6u, heapBudget);
            if (got) gGcCensus.heapReads++; else gGcCensus.heapReadFail++;
            censusTableVa[*censusTables] = row.va; (*censusTables)++;
        }
        gcap_census_row(frame, ibn, row.va, row.sgpr, row.idx, row.dword);
    }
}

// ---------------------------------------------------------------------------
// THE COPY-BACK PROBE, action 65 `gfxprobe [1|2]`. It WRITES CLIENT VRAM; it writes nothing else.
// ---------------------------------------------------------------------------
// gfxcap1: SecurityAgent's frames render the login clock's glyph layers into small BGR10A2 drawables that live in VRAM
// (vmib on its root: 0x400110000 -> VRAM 0x10089000, SYSTEM bit clear), while WindowServer composes on the CPU. Before any
// translator is worth building, one question decides whether a translated draw can ever be seen: does what lands in such a VRAM
// drawable reach WindowServer's compositor? Armed, for each SecurityAgent submission the capture already reads, the probe takes the
// LAST draw's colour target 0 (gfx_probe_plan.h: an 8-8-8-8 or 2-10-10-10 UNORM buffer enabled by CB_TARGET_MASK, scissor from the
// origin), walks every page of width x height x 4 bytes through the SUBMITTER'S page table (the capture's reader root), requires
// every page to be device VRAM inside [0x10000000, 0x3cb000000) - above our BAR0 pool, below our ring reservation and Apple's
// page-table arena - and only then fills those bytes with opaque magenta through the MM window, reading back the first 64 dwords.
// The frame's IB is still neutered, so the GPU never draws over it; Apple still believes the GPU rendered into the target. The
// probe never runs on a frame the capture did not read through a root that maps its IB, never on another process, and at most
// kGprobeFrames times per boot.
static volatile uint32_t gGprobeArmed { 0 };
static constexpr uint64_t kGprobeVramLo = 0x10000000ull, kGprobeVramHi = 0x3cb000000ull;
static constexpr uint32_t kGprobeFrames = 400u, kGprobeLog = 64u, kGprobeMaxPages = 1024u;
static struct {
    uint64_t considered, filled, refusedPlan, refusedPage, refusedRange, writeFail, readbackBad, pages, bytes, logged, notOwner, budget;
    uint64_t lastVa; uint32_t lastW, lastH, lastWhy;
} gGp {};

static void gprobe_frame(const GfxcVm &vm, const GcapFrameHdr &fh, const uint32_t *d, uint32_t n) {
    if (gGprobeArmed != 1u) return;
    gGp.considered++;
    if (strncmp(fh.ownerName, "SecurityAgent", sizeof(fh.ownerName)) != 0 || (fh.readerWhy != 1u && fh.readerWhy != 2u)) {
        gGp.notOwner++; return;
    }
    if (gGp.filled >= kGprobeFrames) { gGp.budget++; return; }
    n48_probe_target t {};
    uint32_t why = 0;
    if (!n48_probe_last_target(d, n, &t, &why)) { gGp.refusedPlan++; gGp.lastWhy = why; return; }
    const uint64_t bytes = (uint64_t)t.width * (uint64_t)t.height * 4u;
    // Pass 1: every page must resolve to device VRAM inside the window. Nothing is written unless all do.
    static uint64_t voffs[kGprobeMaxPages];   // under gGcapLock (the caller holds it)
    uint32_t np = 0;
    for (uint64_t pva = t.va & ~0xFFFull; pva < t.va + bytes; pva += 0x1000u) {
        uint64_t page = 0; bool isSys = false, ok = false;
        if (np >= kGprobeMaxPages || !gfxc_page(vm, pva, page, isSys)) { gGp.refusedPage++; gGp.lastWhy = 16u; return; }
        if (isSys) { gGp.refusedPage++; gGp.lastWhy = 17u; return; }
        const uint64_t voff = vmib_to_vram_off(page, vm.fbStart, vm.vramSize, ok);
        if (!ok || voff < kGprobeVramLo || voff + 0x1000u > kGprobeVramHi || (voff & 0xFFFu)) {
            gGp.refusedRange++; gGp.lastWhy = 18u; return;
        }
        voffs[np++] = voff;
    }
    // Pass 2: fill.
    const uint32_t val = n48_probe_magenta(t.info);
    uint32_t buf[64];
    for (unsigned k = 0; k < 64; k++) buf[k] = val;
    uint64_t written = 0;
    for (uint32_t p = 0; p < np; p++) {
        const uint64_t pageVa = (t.va & ~0xFFFull) + (uint64_t)p * 0x1000u;
        uint64_t from = (pageVa < t.va) ? (t.va - pageVa) : 0u;
        uint64_t to = t.va + bytes - pageVa;
        if (to > 0x1000u) to = 0x1000u;
        from &= ~3ull; to &= ~3ull;
        for (uint64_t o = from; o < to; ) {
            uint32_t c = (uint32_t)((to - o) / 4u);
            if (c > 64u) c = 64u;
            if (!navi48_vram_write_mm(voffs[p] + o, buf, c)) { gGp.writeFail++; gGp.lastWhy = 19u; return; }
            o += (uint64_t)c * 4u;
            written += (uint64_t)c * 4u;
        }
    }
    uint32_t back[64] = { 0 };
    const uint64_t first = voffs[0] + ((t.va & 0xFFFull) & ~3ull);
    uint32_t bad = 0;
    const uint32_t chk = bytes >= 256u ? 64u : (uint32_t)(bytes / 4u);
    if (!navi48_vram_read_mm(first, back, chk)) bad = 64u;
    for (uint32_t k = 0; k < chk && !bad; k++) if (back[k] != val) bad++;
    if (bad) gGp.readbackBad++;
    gGp.filled++; gGp.pages += np; gGp.bytes += written;
    gGp.lastVa = t.va; gGp.lastW = t.width; gGp.lastH = t.height; gGp.lastWhy = 0;
    if (gGp.logged < kGprobeLog) {
        gGp.logged++;
        uint64_t now = 0; clock_get_uptime(&now);
        HWLOG("gfx-probe: F%u pid %d (%s) stamp %#x: last draw at +%#x of %u targets VA %#llx INFO %#x %ux%u (mask %#x) -> %u VRAM page(s) "
              "from %#llx, %llu byte(s) of %#010x WRITTEN, read-back %u of %u dword(s) differ - the frame's IB stays neutered (uptime %llu)",
              fh.frame, fh.ownerPid, fh.ownerName, fh.stamp, t.draw_at, t.draws, (unsigned long long)t.va, t.info, t.width, t.height, t.mask,
              np, (unsigned long long)voffs[0], (unsigned long long)written, val, bad, chk, (unsigned long long)now);
    }
}

static void gcap_submission(void *self, const uint8_t *info, uint32_t srcCheck) {
    if (gGcapArmed != 1u || !gGcapIb || !gGcapReg || !gGcapLock) return;
    gGc.seen++;
    if (!IOLockTryLock(gGcapLock)) { gGc.busy++; return; }
    Navi48MmTakerScope mmTaker(N48_MMT_CAPTURE);   // build 0.0.514 A3: this stream's gVramMmLock holds (read-only instrument)
    GcapFrameHdr fh {};
    fh.frame = (uint32_t)gGc.seen; fh.srcCheck = srcCheck;
    fh.flags = n48_rd32(info, N48_SCB_FLAGS); fh.vmidField = n48_rd32(info, N48_SCB_VMID); fh.count = n48_rd32(info, N48_SCB_COUNT);
    fh.stamp = n48_rd32(info, N48_SCB_STAMP); fh.chanId = n48_rd32(info, 0x1cu);
    uint32_t nIb = fh.count <= N48_SCB_MAX_IBS ? fh.count : N48_SCB_MAX_IBS;
    // AMDAccelChannel::submitBuffer builds this struct as a 0xe8-byte local (bdc7ef4-bdc7f03: leaq -0x130(%rbp); movl $0xe8, %esi; the
    // bzero), so four entries (0x4c + 0xa0 = 0xec) would run 4 bytes past it: copy at most 0xe8.
    fh.infoBytes = N48_SCB_ENTRY0 + N48_SCB_ENTRY_SIZE * nIb;
    if (fh.infoBytes > 0xe8u) fh.infoBytes = 0xe8u;
    fh.threadPid = proc_selfpid(); proc_selfname(fh.threadName, (int)sizeof(fh.threadName));
    fh.rptr = navi48_reg_read32(kRegCpRb0Rptr); fh.wptr = navi48_reg_read32(kRegCpRb0Wptr);
    GfxcVm vm {};
    (void)gfxc_vm_open(vm);
    fh.ctx2Root = vm.root; fh.startVa = vm.startVa;
    fh.ownerPid = -1; strlcpy(fh.ownerName, "unknown root", sizeof(fh.ownerName));
    uint64_t va0 = 0;
    if (nIb) va0 = (uint64_t)n48_rd32(info, N48_SCB_ENTRY0 + N48_SCB_ENTRY_VA) |
                   ((uint64_t)n48_rd32(info, N48_SCB_ENTRY0 + N48_SCB_ENTRY_VA + 4u) << 32);
    // Probe every live recorded context at IB 0's VA.
    static GcapProbe probes[16];   // under gGcapLock
    for (unsigned i = 0; i < 16; i++) probes[i] = GcapProbe {};
    uint32_t np = 0;
    int readerIdx = -1, ctx2Idx = -1, otherOk = 0, otherIdx = -1;
    GfxcVm readVm {};
    for (unsigned i = 0; i < kVmCtxSlots && np < 16 && va0; i++) {
        VmCtxObs &e = gVmCtx[i];
        if (e.state != 1) continue;
        uint64_t r = 0; const char *why = "ok";
        if (!vmctx_read_root(e, r, &why) || !r) continue;
        GcapProbe &p = probes[np];
        p.pid = e.pid; p.seq = e.seq; p.root = r;
        GfxcVm pv {};
        uint32_t two[2] = { 0, 0 };
        if (vm.fbStart && gcap_vm_for_root(vm, r, pv)) p.got = gfxc_read(pv, va0, two, 2, nullptr);
        p.dw0 = two[0]; p.dw1 = two[1];
        const bool typed = p.got == 2u && (two[0] >> 30) == 3u;
        if ((r & 0x0000FFFFFFFFF000ull) == vm.root) {
            ctx2Idx = (int)np; fh.ownerPid = e.pid; fh.ownerSeq = e.seq; strlcpy(fh.ownerName, e.pname, sizeof(fh.ownerName));
        } else if (typed) { otherOk++; otherIdx = (int)np; }
        if (typed && (r & 0x0000FFFFFFFFF000ull) == vm.root) readerIdx = (int)np;
        np++;
    }
    fh.nprobe = np;
    if (readerIdx >= 0) { (void)gcap_vm_for_root(vm, probes[readerIdx].root, readVm); fh.readerWhy = 1; }
    else if (otherOk == 1 && otherIdx >= 0) {
        (void)gcap_vm_for_root(vm, probes[otherIdx].root, readVm); fh.readerWhy = 2; gGc.ctx2Mismatch++;
        fh.ownerPid = probes[otherIdx].pid; fh.ownerSeq = probes[otherIdx].seq;
        for (unsigned i = 0; i < kVmCtxSlots; i++)
            if (gVmCtx[i].state == 1 && gVmCtx[i].seq == probes[otherIdx].seq) strlcpy(fh.ownerName, gVmCtx[i].pname, sizeof(fh.ownerName));
    } else {
        fh.readerWhy = otherOk > 1 ? 3u : 0u;   // 3 ambiguous, 0 nobody maps a type-3 header there
        if (ctx2Idx < 0 || otherOk) gGc.noReader++;
    }
    fh.readRoot = readVm.ok ? readVm.root : 0;
    // FRAME record: header, probes, raw info bytes.
    static uint8_t body[16 * sizeof(GcapProbe) + N48_SCB_ENTRY0 + N48_SCB_ENTRY_SIZE * N48_SCB_MAX_IBS];   // under gGcapLock
    uint32_t bl = 0;
    memcpy(body, probes, np * sizeof(GcapProbe)); bl += np * (uint32_t)sizeof(GcapProbe);
    memcpy(body + bl, info, fh.infoBytes); bl += fh.infoBytes;
    if (!amdgpu::n48_cap_append(kGcapRecFrame, &fh, sizeof(fh), body, bl)) gGc.appendFail++;
    // build 0.0.540 item 6(a): every full-capture candidate records its IB-length signature; past the first kGcapFullFrames
    // (whose behaviour is unchanged) a never-seen signature or one of the six the capsule study names is still captured in full,
    // under gfx_late540.h's budgets (at most 36 more frames per capture arm).
    n48_lt_sig ltSig {};
    ltSig.nib = nIb <= N48_LT_MAX_IBS ? nIb : N48_LT_MAX_IBS;
    for (uint32_t k = 0; k < ltSig.nib; k++) ltSig.len[k] = n48_rd32(info, N48_SCB_ENTRY0 + N48_SCB_ENTRY_SIZE * k) & 0xFFFFFu;
    const bool ltPast = gGc.full >= kGcapFullFrames;
    const bool ltTake = readVm.ok && srcCheck == N48_SRC_OK && n48_lt_cap_note(&gGcLate, &ltSig, ltPast ? 1u : 0u) && ltPast;
    const bool full = (readVm.ok && gGc.full < kGcapFullFrames && srcCheck == N48_SRC_OK) || ltTake;
    if (full) gGc.full++;
    uint32_t regionsLeft = kGcapRegionsPerFrame, pgms = 0;
    char pgmLog[200] = { 0 };
    uint32_t ib0Len = 0, ib0Walk = 0;
    // build 0.0.450 item 4: THE CENSUS's own per-frame state - static (this runs deep in Apple's submit path,
    // under gGcapLock, exactly like `probes`/`body` above) and reset here, once per frame, BEFORE the IB loop below
    // so `censusPs` carries "PS user data tracked per slot ACROSS IBs" for exactly one frame, never across frames.
    static uint32_t censusPs[16];
    static uint64_t censusTableVa[2];
    static uint64_t censusSeenVa[kGcapCensusPerFrame]; static uint32_t censusSeenIdx[kGcapCensusPerFrame];
    static uint32_t censusSeenSgpr[kGcapCensusPerFrame];   // build 0.0.451 item 6: the dedup key's third field
    memset(censusPs, 0, sizeof(censusPs));
    uint32_t censusTables = 0, censusSeenN = 0, censusBudget = kGcapCensusPerFrame;
    // Only the IB-list shape the source neuter accepts has trustworthy entries (flags 0x2 / 0x10 frames lay the struct out otherwise, and
    // wsneuter3 saw none: `refused 0`); for any other shape the FRAME record alone is kept.
    for (uint32_t k = 0; k < nIb && readVm.ok && srcCheck == N48_SRC_OK; k++) {
        const uint32_t off = N48_SCB_ENTRY0 + N48_SCB_ENTRY_SIZE * k;
        const uint32_t len = n48_rd32(info, off) & 0xFFFFFu;
        const uint64_t va = (uint64_t)n48_rd32(info, off + N48_SCB_ENTRY_VA) | ((uint64_t)n48_rd32(info, off + N48_SCB_ENTRY_VA + 4u) << 32);
        GcapIbHdr ih {};
        ih.frame = fh.frame; ih.index = k; ih.va = va; ih.len = len; ih.root = readVm.root;
        const uint32_t want = len < kGcapIbDwords ? len : kGcapIbDwords;
        ih.got = gfxc_read(readVm, va, gGcapIb, want, &ih.sysPages);
        ih.walkLen = ih.got ? xlat12_ib_walk(gGcapIb, ih.got) : 0u;
        ih.fnv = gcap_fnv32(gGcapIb, ih.got);
        ih.bodyDwords = full ? ih.got : 0u;
        if (k == 0) { ib0Len = len; ib0Walk = ih.walkLen; }
        // The copy-back probe acts on the last IB of a submission, while its dwords are in gGcapIb.
        if (k + 1u == nIb && ih.got == len && ih.walkLen == len) gprobe_frame(readVm, fh, gGcapIb, ih.got);
        if (!amdgpu::n48_cap_append(kGcapRecIb, &ih, sizeof(ih), gGcapIb, ih.bodyDwords * 4u)) gGc.appendFail++;
        gGc.ibs++;
        if (full) gcap_ib_pointers(readVm, fh.frame, k, gGcapIb, ih.got, regionsLeft, pgms, pgmLog, sizeof(pgmLog));
        // build 0.0.450 item 4: the census pass, AFTER gcap_ib_pointers (which stays untouched), same IB
        // dwords, same `full` gate. Its own budget (censusBudget), never regionsLeft.
        if (full) gcap_census_step(readVm, fh.frame, k, gGcapIb, ih.got, censusPs, censusTableVa, &censusTables,
                                   censusSeenVa, censusSeenIdx, censusSeenSgpr, &censusSeenN, &censusBudget);
    }
    if (gGc.logged < kGcapLogFrames) {
        gGc.logged++;
        HWLOG("gfx-capture: F%u on %p stamp %#x chan %u flags %#x IBs %u (IB0 VA %#llx len %u walk %u) - CONTEXT2 root %#llx owner pid %d "
              "(%s), read through root %#llx (why %u: 1 CONTEXT2 maps it, 2 ONE OTHER context maps it, 3 ambiguous, 0 none), %u context(s) "
              "probed; %s capture, %u region(s), programs:%s", fh.frame, self, fh.stamp, fh.chanId, fh.flags, fh.count,
              (unsigned long long)va0, ib0Len, ib0Walk, (unsigned long long)fh.ctx2Root, fh.ownerPid, fh.ownerName,
              (unsigned long long)fh.readRoot, fh.readerWhy, np, full ? "FULL" : "summary-only", kGcapRegionsPerFrame - regionsLeft,
              pgmLog[0] ? pgmLog : " none");
    }
    IOLockUnlock(gGcapLock);
}

// action 65 `gfxprobe [1|2]`: 1 arms the copy-back probe (refused unless the capture is armed: the probe acts
// only on frames the capture read), 2 disarms, 0 reads. out[0] armed, [1] considered, [2] FILLED, [3] refused by the plan, [4] refused
// at a page, [5] refused by the VRAM window, [6] write failures, [7] read-back mismatching frames, [8] pages written, [9] bytes written,
// [10] not SecurityAgent / no reader, [11] last target VA, [12] last width << 32 | height << 16 | last reason.
uint32_t hw_hook_gfx_probe(uint64_t arg, uint64_t *out, unsigned count) {
    uint32_t st = 0;
    if (arg == 1) { if (gGcapArmed == 1u) gGprobeArmed = 1; else st = 1; }
    else if (arg == 2) gGprobeArmed = 0;
    const uint64_t v[13] = { gGprobeArmed, gGp.considered, gGp.filled, gGp.refusedPlan, gGp.refusedPage, gGp.refusedRange, gGp.writeFail,
                             gGp.readbackBad, gGp.pages, gGp.bytes, gGp.notOwner, gGp.lastVa,
                             ((uint64_t)gGp.lastW << 32) | ((uint64_t)gGp.lastH << 16) | gGp.lastWhy };
    HWLOG("gfx-probe: control %llu -> %s%s; considered %llu, FILLED %llu (pages %llu, bytes %llu), refused plan %llu page %llu window %llu, "
          "write failures %llu, read-back bad %llu, not SecurityAgent %llu, over budget %llu; last VA %#llx %ux%u reason %u",
          (unsigned long long)arg, gGprobeArmed ? "ARMED" : "off", st ? " (arming REFUSED: the capture is not armed)" : "",
          (unsigned long long)gGp.considered, (unsigned long long)gGp.filled, (unsigned long long)gGp.pages, (unsigned long long)gGp.bytes,
          (unsigned long long)gGp.refusedPlan, (unsigned long long)gGp.refusedPage, (unsigned long long)gGp.refusedRange,
          (unsigned long long)gGp.writeFail, (unsigned long long)gGp.readbackBad, (unsigned long long)gGp.notOwner,
          (unsigned long long)gGp.budget, (unsigned long long)gGp.lastVa, gGp.lastW, gGp.lastH, gGp.lastWhy);
    if (out) for (unsigned i = 0; i < count && i < 13; i++) out[i] = v[i];
    return st;
}

// action 64 `gfxcapture [1|2]`: 1 arms (allocates the ring and buffers once), 2 disarms, 0 reads. out[0] armed, [1] submissions seen,
// [2] captured in full, [3] IBs, [4] regions, [5] of which REF (identical to an earlier one), [6] programs, [7] CONTEXT2 disagreed with
// the one context mapping the IB, [8] no usable reader, [9] busy skips, [10] append failures, [11] ring bytes dropped, [12] records.
uint32_t hw_hook_gfx_capture(uint64_t arg, uint64_t *out, unsigned count) {
    uint32_t st = 0;
    if (arg == 1) {
        if (!gGcapLock) gGcapLock = IOLockAlloc();
        if (!gGcapIb) gGcapIb = static_cast<uint32_t *>(IOMalloc(kGcapIbDwords * sizeof(uint32_t)));
        if (!gGcapReg) gGcapReg = static_cast<uint32_t *>(IOMalloc(kGcapRegDwords * sizeof(uint32_t)));
        if (gGcapLock && gGcapIb && gGcapReg && amdgpu::n48_cap_alloc(kGcapRingBytes)) {
            n48_gcap_arm_hdr ah { 1u, kGcapRingBytes, 0u, 0u };
            static n48_gcap_arm_row rows[kVmCtxSlots];
            uint32_t nr = 0;
            for (unsigned i = 0; i < kVmCtxSlots; i++) {
                const VmCtxObs &e = gVmCtx[i];
                if (e.state == 0) continue;
                uint64_t r = 0; const char *why = "ok";
                (void)vmctx_read_root(e, r, &why);
                rows[nr].seq = e.seq; rows[nr].pid = e.pid; strlcpy(rows[nr].name, e.pname, sizeof(rows[nr].name));
                rows[nr].state = e.state; rows[nr].ctx = (uint64_t)(uintptr_t)e.ctx; rows[nr].task = (uint64_t)(uintptr_t)e.task;
                rows[nr].root = r; nr++;
            }
            ah.ctxs = nr;
            (void)amdgpu::n48_cap_append(kGcapRecArm, &ah, sizeof(ah), rows, nr * (uint32_t)sizeof(rows[0]));
            IOLockLock(gGcapLock);                 // build 0.0.540 item 6(a): a capture arm starts its late window afresh
            n48_lt_cap_reset(&gGcLate);
            IOLockUnlock(gGcapLock);
            gGcapArmed = 1;
        } else {
            st = 1;
        }
    } else if (arg == 2) {
        gGcapArmed = 0;
    }
    uint64_t held = 0, consumed = 0, dropped = 0, records = 0;
    held = amdgpu::n48_cap_consume(0, &consumed, &dropped, &records);
    const uint64_t v[13] = { gGcapArmed, gGc.seen, gGc.full, gGc.ibs, gGc.regions, gGc.refs, gGc.programs, gGc.ctx2Mismatch,
                             gGc.noReader, gGc.busy, gGc.appendFail, dropped, records };
    HWLOG("gfx-capture: control %llu -> %s%s; submissions %llu (full %llu of %u), IBs %llu, regions %llu (refs %llu), programs %llu, "
          "CONTEXT2 disagreed %llu, no reader %llu, busy %llu, append failures %llu; ring held %llu consumed %llu dropped %llu records %llu",
          (unsigned long long)arg, gGcapArmed ? "ARMED" : "off", st ? " (arming REFUSED: allocation failed)" : "",
          (unsigned long long)gGc.seen, (unsigned long long)gGc.full, kGcapFullFrames, (unsigned long long)gGc.ibs,
          (unsigned long long)gGc.regions, (unsigned long long)gGc.refs, (unsigned long long)gGc.programs,
          (unsigned long long)gGc.ctx2Mismatch, (unsigned long long)gGc.noReader, (unsigned long long)gGc.busy,
          (unsigned long long)gGc.appendFail, (unsigned long long)held, (unsigned long long)consumed, (unsigned long long)dropped,
          (unsigned long long)records);
    // build 0.0.451 item 6 (CENSUS HYGIENE): gGcCensus, on this SAME existing verb line (no new line, no new
    // verb) - measured against the real format string, well under n48log's 512-byte body cap even at every
    // numeric field's widest (20 digits x 7 fields + the fixed text above, ~380 B worst case).
    HWLOG("gfx-capture: census rows %llu, duplicates (not charged to the budget) %llu, budget exhausted %llu, heap "
          "reads %llu (failed %llu), attempted %llu, append failures %llu",
          (unsigned long long)gGcCensus.rows, (unsigned long long)gGcCensus.dup, (unsigned long long)gGcCensus.budgetOut,
          (unsigned long long)gGcCensus.heapReads, (unsigned long long)gGcCensus.heapReadFail,
          (unsigned long long)gGcCensus.attempted, (unsigned long long)gGcCensus.appendFail);
    HWLOG(N48_LT_CAP_FMT, (unsigned long long)gGcLate.asked, (unsigned long long)gGcLate.takenNew,   // build 0.0.540 item 6(a)
          (unsigned long long)gGcLate.takenTgt, (unsigned long long)gGcLate.refusedBudget, gGcLate.nseen,
          (unsigned long long)gGcLate.tableFull, gGcLate.tgtTaken[0], gGcLate.tgtTaken[1], gGcLate.tgtTaken[2], gGcLate.tgtTaken[3],
          gGcLate.tgtTaken[4], gGcLate.tgtTaken[5]);
    if (out) for (unsigned i = 0; i < count && i < 13; i++) out[i] = v[i];
    return st;
}

// ---------------------------------------------------------------------------
// THE NEUTER AT THE SOURCE, and the publish instrument.
// ---------------------------------------------------------------------------
// wsneuter1: frame 21 reached the CP before the writeTail hook ran (CP_RB0_WPTR already at the frame's end at hook
// entry), so the in-ring rewrite came too late. Apple builds every GFX frame IN THE RING BLOCK inside
// AMDGFX10PM4GraphicsChannel::commitIndirectCommandBuffer @0xbe20a00 (vtable slot 95 of __ZTV41...PM4GraphicsChannel
// @0xbf35318, 113 slots; slot 0 D1 @0xbe20842) and only then commits and submits. Hooking that slot on the ONE channel whose
// ring is the render drain's GFX ring, and zeroing the IB entries' first dwords for the call (gfx_neuter.h, host-tested),
// makes Apple itself leave the template's padding where the INDIRECT_BUFFER packets would go: no publisher can ever see
// an unneutered IB. The entries are restored as soon as the original returns. Refused shapes (single-IB or
// timestamp-only frames, VMID 0, >4 IBs, a template that is not padding) go through untouched and stay covered by the
// writeTail neuter, counted. THE SEAM: gfxsrc_verdict() is where per-frame translation will decide - TRANSLATE when the
// shader cache knows every program the IB points at, NEUTER when it does not; today it can only answer NEUTER, and both
// verdicts are counted.
static constexpr uintptr_t kStaticRingWriteTail   = 0x0be1bb5cULL;
static constexpr uintptr_t kStaticPm4GfxChanD1    = 0x0be20842ULL;
static constexpr uintptr_t kStaticPm4GfxCommitIB  = 0x0be20a00ULL;
static constexpr unsigned  kPm4GfxChanSlots       = 113, kPm4GfxCommitSlot = 95;
static constexpr uintptr_t kPm4GfxTemplateOff     = 0x138;
static void   **gPm4GfxVtCopy { nullptr };
static void    *gPm4GfxChan   { nullptr };
static void    *gOrigCommitIB { nullptr };
static struct {
    uint64_t calls, neuteredSubs, neuteredIbs, translated, passDisarmed, refused[6], logged, refusedLogged;
    uint32_t installState;   // 0 not tried, 1 installed, 2 refused
    // Submissions of any VMID but 2, in the proven shape, NEUTERED at the source (n48_gfxsrc_route).
    uint64_t neuteredOtherSubs, neuteredOtherIbs, otherLogged;
} gGs {};
enum : uint32_t { kGfxSrcNeuter = 1, kGfxSrcTranslate = 2 };

// ---------------------------------------------------------------------------
// step 3 — THE TRANSLATE-OR-NEUTER DECISION AT THE SOURCE HOOK, and its per-pid / per-key accounting.
// ---------------------------------------------------------------------------
// Until now gfxsrc_verdict() answered NEUTER unconditionally, so every client GFX frame was dropped and the desktop drew nothing
//. The decision is now REAL and is taken per frame, in the order gfx_xlat_verdict.h fixes:
//   shape -> a reader for the client's pages -> each IB read in full, walked to its exact length, on host pages -> EVERY program
//   the IB names identified -> the IB policy -> descriptors -> targets -> budget.
// Identification of one program is the new part (gfx_src_decide.h, host-tested): the bytes at the program VA are read through the
// SUBMITTER'S page table and asked of the shader cache; a verified hit is Apple's program for that key, an exact match with what
// sc_subst_image would write is OUR gfx1201 program already substituted there at the residency copy, and anything else is UNKNOWN
// with its observed key reported and a sample kept.
//
// TWO ARM LEVELS, and the reason they are separate:
//   DECIDE (`accel gfxneuter 3`)  computes the verdict on every frame and counts it, AND STILL NEUTERS. The engine-liveness
//       property that tcompose2/ rests on (source neuter armed + the tri warm-up frame) is bit-for-bit unchanged, so the
//       measurement costs no risk. This is what a hardware run uses.
//   COMMIT (`accel gfxneuter 4 | 1 << 8`) is the only level that lets a translated frame through. It is a ONE-SHOT, and the
//       refusal names what is missing rather than pretending: a frame can only be committed once its IB has been rewritten in
//       place and read back, and the IB policy that would accept a WindowServer or SecurityAgent segment does not exist yet
//       (xlat12_ib_translate_draw_ex is suite-bound; framecheck refuses SecurityAgent's segments on SET_SH_REG_INDEX 0x9b and
//       122 untabled register writes,). Until then n48_sd_action can never return TRANSLATE, which is exactly the
//       "neuter when we do not know" fallback.
// The IB policy is therefore NOT RUN: nseg stays 0, which n48_xv_decide reports as segment-policy with detail 0. A frame that
// reaches that reason is a frame whose every program we already hold - the measurement the next step needs.
extern "C" {
extern const uint8_t fw_shadercache[];
extern const size_t  fw_shadercache_size;
}
// navi48_shadercache_epoch() is declared in Navi48Ttl.hpp at global scope (as navi48_shadercache_control is) and defined in
// Navi48AccelPeer.cpp: the residency-copy count the program memo uses as its epoch.
static constexpr uint32_t kXdIbDwords    = 32768u;   // the largest IB gfxcap1 saw was 13920 dwords
// The three numbers are gfx_subst_caps.h's,
// where their static_asserts live. K3 1024 -> 1344 (glass's 5376-byte image must fit one read: our gfx1201 bytes carry no
// gfx10 terminator, so recognition always reads the full window); K2 2048 -> 5376 (glass renders to 5376 B); the cap
// 96 -> 128 (r17 holds 90 substitutable entries, r18 92-93). gXdPgm 4 -> 5.25 KiB and the gXdSubst pool 192 -> 672 KiB,
// both IOMalloc'd once at the `gfxneuter 3` arm - no stack array is sized by any of them.
static constexpr uint32_t kXdPgmDwords   = N48_XD_PGM_DWORDS;    // 1344: glass BD is 1271 dwords, Apple's allocation 5376 B
static constexpr uint32_t kXdSubstMax    = N48_XD_SUBST_MAX;     // 128: substitutable cache entries we can recognise at a VA
static constexpr uint32_t kXdSubstBytes  = N48_XD_SUBST_BYTES;   // 5376: one pool row; glass's image is the widest
static constexpr uint32_t kXdMaxFrames   = 1024u;    // default MARK (0.0.517; through 0.0.516 the cap on frames judged this boot,
                                                     // which bounded the cost on Apple's submit thread,). `accel gfxneuter
                                                     // 3 | frames << 8` sets another. build 0.0.517: frames past it
                                                     // are JUDGED like every other and counted (gXdC.pastMark); nothing stops.
static constexpr uint32_t kXdLogFrames   = 24u;
static volatile uint32_t gXdArm { N48_SD_ARM_OFF };
static uint32_t xd_arm_now() { return gXdArm; }   // M4-WS-VMID-VALID: declared above the SDMA drain, which reads it
static_assert(N48_WSV_ARM_COMMIT == (uint32_t)N48_SD_ARM_COMMIT, "ws_valid.h's COMMIT arm value must be gfx_src_decide.h's");
static IOLock   *gXdLock  { nullptr };
static uint32_t *gXdIb    { nullptr };
static uint32_t *gXdPgm   { nullptr };
// SHADOW mode's SECOND scratch, kXdIdDwords wide. Only
// SHADOW (`gfxneuter 38 | 3 << 8`) ever writes it - it holds mode T's head-first read side by side with `gXdPgm`'s
// full 512-dword read, which SHADOW leaves the downstream code reading exactly as HEAD does. Allocated with gXdPgm.
// It has always been ALLOCATED N48_PGMID_CAP wide (the "kXdIdDwords wide" above was true only while
// the two were both 512); N48_PGMID_CAP is 1344 now, so gXdPgmT is 5376 B, the same as gXdPgm.
static uint32_t *gXdPgmT  { nullptr };
static uint8_t  *gXdSubst { nullptr };
// The row type is gfx_subst_caps.h's n48_xd_subst_row, field for field the anonymous struct it
// replaces ({ key, bytes, stage }), so n48_xd_ours_find and n48_xd_subst_build read the SAME array the kext fills.
static n48_xd_subst_row gXdSubstRow[kXdSubstMax] {};
static uint32_t gXdSubstN { 0 };
// ((2): "no overflow counter") the pool build's own counts, kept for the boot and open lines.
// `dropped` = substitutable entries past kXdSubstMax that were never rendered, so a program they substituted can never be
// recognised as ours - it would read program-unknown with no other line saying why.
static n48_xd_subst_counts gXdSubstCounts {};
static sc_cache gXdSc {};
static uint32_t gXdScOpen { 0 };
static int      gXdScStatus { 0 };
static n48_sd_stats gXd {};
static n48_sd_memo  gXdMemo {};
static uint32_t gXdFrameCap { kXdMaxFrames };
// One frame in this many runs the per-segment policy, among the frames it could change.
static uint32_t gXdPolicyEvery { 8u };
static struct {
    uint64_t judged, pastMark, busy, pgmOverflow, scanOverflow, readerNone, readerOther, logged, noPgm;
    uint64_t policyRuns, policyEligible, policySkippedEarly, policySkippedSample;
    // `pgmOverflow` counts GATHER EVENTS - the gather breaks out of one IB's item loop and
    // the next IB of the same frame hits the full table again - so it is not a frame count and never was (arm9 286
    // against 285 key-0 frames, arm13 287 against 282). THIS is the frame count, incremented exactly once per judged
    // frame whose verdict is N48_XV_PGM_TABLE_OVERFLOW, so the report can state both and neither has to stand in for
    // the other. The tally row for `program-table-overflow` is the third, independent witness.
    uint64_t pgmTableOverflowFrames;
} gXdC {};
// (switch 79) the map ring's frame stamp - the judged-frame count, read (relaxed) off the policy lock.
static uint64_t t0src_judged_now(void) { return __atomic_load_n(&gXdC.judged, __ATOMIC_RELAXED); }
// build 0.0.474 item 1 (10B-COVERAGE.md Q4 item 4 contract (1), LOG-ONLY) — the boot-total counters behind the
// WSF line's new `nseg0` field: WindowServer frames whose verdict is segment-policy with nseg literally 0, by
// cause (f3_reader.h's n48_wsf_nseg_cause). Moved on EVERY such bound WindowServer frame, not only the first
// N48_WSF_LINES kept per bind - see the WSF print site's own comment.
static struct { uint64_t sampled, zeroSeg, notEligible; } gXdNseg0 {};
// build 0.0.474 item 3 (contract (3), LOG-ONLY) — the boot totals behind the new `pgm-unknown-all:` line
// (gfx_xlat_verdict.h's n48_xv_unknown_keys): frames with at least one unknown program key, the TRUE total of such
// keys across every one of them (can exceed what any capped line shows), and the line cap itself.
static struct { uint64_t frames, keysTotal; } gXdUnkKeys {};
static uint64_t gXdUnkKeyLines = 0;
static constexpr uint64_t kXdUnkKeyLines = 64ull;

// Open our own read-only view of the embedded blob and render, once, the image each substitutable entry writes. Apple's residency
// copy writes exactly these bytes (Navi48AccelPeer's shadercache_hit -> sc_subst_render), so a byte compare at a program VA is
// what tells us the code there is already ours - sc_lookup cannot, because our gfx1201 program has no gfx10 terminator to key on.
static uint32_t gfxsrc_xlat_open() {
    if (gXdScOpen) return 1u;
    gXdScStatus = sc_open(&gXdSc, fw_shadercache, fw_shadercache_size);
    if (gXdScStatus != SC_OK) {
        HWLOG("gfx-xlat: sc_open of the embedded %lu-byte shader cache REFUSED (%d %s) - the decision cannot identify any program",
              (unsigned long)fw_shadercache_size, gXdScStatus, sc_status_name(gXdScStatus));
        return 0u;
    }
    if (!gXdSubst) gXdSubst = static_cast<uint8_t *>(IOMalloc((size_t)kXdSubstMax * kXdSubstBytes));
    if (!gXdSubst) { HWLOG("gfx-xlat: IOMalloc of the substitution table failed - REFUSING"); return 0u; }
    // The loop is gfx_subst_pool.h's n48_xd_subst_build (same order, same refusals), which also counts
    // the substitutable entries it never rendered because the pool was full.
    gXdSubstN = n48_xd_subst_build(&gXdSc, gXdSubst, gXdSubstRow, kXdSubstMax, &gXdSubstCounts);
    gXdScOpen = 1;
    HWLOG("gfx-xlat: shader cache opened - %u entries, %u substitutable image(s) rendered for recognition (%u over the %u-byte "
          "row, %u refused, %u of %u substitutable DROPPED past the %u-entry cap), grid %#x", sc_entry_count(&gXdSc), gXdSubstN,
          gXdSubstCounts.tooBig, kXdSubstBytes, gXdSubstCounts.refused, gXdSubstCounts.dropped, gXdSubstCounts.substitutable,
          kXdSubstMax, gXdSc.grid);
    return 1u;
}

// ---------------------------------------------------------------------------
// — VERTEX RELOCATION, the kext half (the project notes unbuilt piece).
// ---------------------------------------------------------------------------
// The IB half EXISTS and is host-tested, but 0.0.399 withdraws "and has run on hardware": proved the KEXT
// half's PLACEMENT and the CPU-side MM read-back only, and record that no relocated program has ever been
// FETCHED or executed. The translator takes xlat12_draw_extra.vs_pgm_va and, at gfx10 0xb120 (SPI_SHADER_PGM_LO_VS), emits
// gfx12 0xb224 (PGM_LO_ES) holding OUR address >> 8 instead of re-homing Apple's - and the rest of it moves the whole
// legacy-VS stream onto the NGG path, which HAS run on hardware. What was missing is below it: where the program goes, how
// it gets there, and who may claim a piece of it (gfx_reloc.h has the reasoning).
// The room is the tail of the ring region `ringmap` carves and maps R/W/X through our OWN L1 block at root slot 511:
// [vaBase + 0xA81000, + 0xA8F000), 56 KiB since 0.0.413 — the old 60 KiB less the last 4 KiB, which is now the fence828
// owned slot page [+0xA8F000, +0xA90000) — reserved by XLAT12_RELOC_ARENA_OFF/BYTES.
// This is INERT until `accel gfxneuter 6` asks for it, and it writes nothing but our own VRAM.
static uint32_t gfxsrc_read_program(const GfxcVm &vm, uint64_t va, uint32_t &L);   // defined with the decision, below
static n48_reloc_arena gReloc {};
static struct { uint64_t uploads, reused, bytes, writeFail, mismatched, lookups, lookupHits;
                uint64_t idsKnown, idsUnknown;   /* 0.0.313: placed images whose identity we do / do not hold */
                uint32_t lastStatus; } gRelocS {};

// Write one program into the arena and read it back. `off` is relative to XLAT12_RELOC_ARENA_OFF. Returns 0 on success.
static uint32_t gfxsrc_reloc_write(uint32_t off, const uint8_t *img, uint32_t nb) {
    const uint64_t at = gRingMap.base + (uint64_t)XLAT12_RELOC_ARENA_OFF + (uint64_t)off;
    const uint32_t rounded = n48_reloc_round(nb);
    static uint32_t zero[64] = { 0 };
    // VRAM IS NOT ZEROED AT BOOT, and the hardware may prefetch past our last instruction: zero the whole
    // rounded span first, exactly as ringmap does for the ring-offsets page.
    for (uint32_t i = 0; i < rounded / 4u; i += 64u) {
        const uint32_t n = (rounded / 4u - i) < 64u ? (rounded / 4u - i) : 64u;
        if (!navi48_vram_write_mm(at + (uint64_t)i * 4u, zero, n)) return 1u;
    }
    static uint32_t buf[64], back[64];
    for (uint32_t i = 0; i < nb / 4u; i += 64u) {
        const uint32_t n = (nb / 4u - i) < 64u ? (nb / 4u - i) : 64u;
        for (uint32_t k = 0; k < n; k++) buf[k] = n48_rd32(img, (i + k) * 4u);
        if (!navi48_vram_write_mm(at + (uint64_t)i * 4u, buf, n)) return 1u;
        if (!navi48_vram_read_mm(at + (uint64_t)i * 4u, back, n)) return 1u;
        for (uint32_t k = 0; k < n; k++) if (back[k] != buf[k]) return 2u;
    }
    (void)navi48_hdp_flush_now();
    return 0u;
}

// Place and upload every VERTEX entry of the embedded cache we hold code for - SC_F_RELOCATE (the flag that exists for
// exactly this) or SC_F_SUBSTITUTE. Vertex is the stage relocation exists for: measured that no gfx1201 vertex
// program fits Apple's RectPosTexFast_VS allocation. CORRECTED 0.0.313: that 128 was the dylib's on-disk gap
// to a register-data symbol, not room in GPU memory, where the floor is 256 (PGM_LO is VA >> 8) and the measured gap
// between consecutive programs is 512. Fragment stages are substituted in place and do not need this.
static uint32_t gfxsrc_reloc_upload_all() {
    if (!gfxsrc_xlat_open()) return 1u;
    if (!gRingMap.built) {
        HWLOG("gfx-reloc: the ring region is not carved and mapped (`accel ringmap 1` first) - REFUSING; the arena is its "
              "tail [+%#x, +%#x) and there is no VA without it", XLAT12_RELOC_ARENA_OFF,
              XLAT12_RELOC_ARENA_OFF + XLAT12_RELOC_ARENA_BYTES);
        return 2u;
    }
    static uint8_t img[2048];
    const uint64_t epoch = navi48_shadercache_epoch();
    const uint32_t ne = sc_entry_count(&gXdSc);
    uint32_t placed = 0, skippedInPlace = 0;
    for (uint32_t i = 0; i < ne; i++) {
        sc_match m {};
        if (sc_entry_at(&gXdSc, i, &m) != SC_OK) continue;
        if (m.stage != SC_STAGE_VERTEX) continue;
        // SC_F_RELOCATE is the flag relocation exists for - an image we hold that must NOT be
        // written over Apple's bytes. Until it existed this predicate could never see RectPosTexFast_VS, so the
        // arena stayed empty through every run (m4c3: 409 lookups, 0 placements) and the last mile was untested.
        //
        // SC_F_SUBSTITUTE DROPPED FROM THIS PREDICATE, and run m4c10 is why it had to be
        // measured rather than assumed. predicted the arena would be EMPTY once RectPosTexFast_VS shipped in
        // place; it was not. The run read `arena 9 row(s), uploads 9 (7248 B)` with that very program at +0x1500,
        // because this test accepted EITHER flag and so uploaded every vertex image in the blob. Nothing pointed at
        // them - `placements found 0` - but only because the substituted bytes end in the gfx11+ `s_endpgm`
        // (0xBFB00000) and the lookup's gfx10 terminator scan yields L = 0, never even querying the arena. So the
        // claim "the arena is never live in this recipe" was true for a reason nobody had checked. It is now true by
        // construction: an image that goes over Apple's own bytes has no business also sitting in our arena, and the
        // two flags are alternatives by definition (shadercache.h).
        if (!(m.flags & SC_F_RELOCATE)) {
            if (m.flags & SC_F_SUBSTITUTE) skippedInPlace++;
            continue;
        }
        uint32_t nb = 0;
        if (sc_subst_image(&gXdSc, &m, img, sizeof img, &nb) != SC_OK || !nb) continue;
        uint32_t off = 0, fresh = 0;
        const uint32_t st = n48_reloc_place(&gReloc, gRingMap.vaBase, gRingMap.built ? 1u : 0u, gRingMap.base, epoch,
                                            m.key, nb, m.stage, &off, &fresh);
        gRelocS.lastStatus = st;
        if (st != N48_RELOC_OK) {
            HWLOG("gfx-reloc: key %#018llx (%u B) REFUSED: %s", (unsigned long long)m.key, nb, n48_reloc_reason(st));
            continue;
        }
        placed++;
        // The identity of the image we are placing, recorded HERE because this is the only place
        // its bytes exist. The draw resolver matches the bytes at APPLE'S address, which for a relocated program stay
        // Apple's for ever, so it could never find this row by code - and the row is what carries "this image exports
        // no parameters", which the interpolation guard needs.
        {
            const int rid = xlat12_shader_id_match(m.stage == SC_STAGE_VERTEX ? 1u : 0u,
                                                   reinterpret_cast<const uint32_t *>(img), nb / 4u);
            if (rid >= 0) { (void)n48_reloc_set_id(&gReloc, m.key, rid); gRelocS.idsKnown++; }
            else gRelocS.idsUnknown++;
        }
        if (!fresh) { gRelocS.reused++; continue; }
        const uint32_t wr = gfxsrc_reloc_write(off, img, nb);
        if (wr == 1u) gRelocS.writeFail++;
        else if (wr == 2u) gRelocS.mismatched++;
        else { gRelocS.uploads++; gRelocS.bytes += nb; }
        uint32_t nlen = 0;
        const char *name = sc_entry_name(&gXdSc, &m, &nlen);
        HWLOG("gfx-reloc: placed '%s' key %#018llx %u B at arena +%#x -> VA %#llx (vram+%#llx) - %s",
              name ? name : "?", (unsigned long long)m.key, nb, off,
              (unsigned long long)n48_reloc_va(gRingMap.vaBase, off),
              (unsigned long long)(gRingMap.base + XLAT12_RELOC_ARENA_OFF + off),
              wr == 0u ? "written and read back CLEAN" : (wr == 1u ? "the MM window REFUSED" : "READ-BACK MISMATCH"));
    }
    HWLOG("gfx-reloc: %u vertex program(s) placed, %u skipped because they are SUBSTITUTED IN PLACE (0.0.319,: "
          "an image written over Apple's own bytes does not also belong in our arena), %llu uploaded, %llu reused, "
          "%llu B, write failures %llu, read-back "
          "mismatches %llu; arena %u of %u bytes used, %u row(s) of %u, VA base %#llx",
          placed, skippedInPlace, (unsigned long long)gRelocS.uploads, (unsigned long long)gRelocS.reused,
          (unsigned long long)gRelocS.bytes, (unsigned long long)gRelocS.writeFail,
          (unsigned long long)gRelocS.mismatched, gReloc.cursor, XLAT12_RELOC_ARENA_BYTES, gReloc.used, N48_RELOC_ROWS,
          (unsigned long long)n48_reloc_va(gRingMap.vaBase, 0));
    return 0u;
}

// (DESIGN items 1-3) THE FILL-COLOUR RETARGET, KEXT HALF. The translator can rewrite
// `ws_B_ColorFill`'s colour POINTER (SPI_SHADER_USER_DATA_PS_2/_3) only if it is handed a 16-byte float4 in WindowServer's
// VA space. That is exactly what the relocation arena exists for: the tail of the ring region `ringmap` carves and maps
// R/W/X through our OWN L1 block (gfx_reloc.h,). `gfxneuter 31 | M << 8` (M1..M4 = a colour preset, M 0xFF = OFF)
// places ONE 16-byte float4 there and records its VA; `gfxsrc_policy` hands that VA to the translator for every segment
// while the switch is on. It writes no register, no page table, no IB and nothing of Apple's: the only memory written is
// our own 16 bytes inside the arena (plus the 256-byte rounding, which gfxsrc_reloc_write zeroes first by the same rule as
// every program placement).
//
// F5 CORRECTION (0.0.399,). This block used to call the float4 one "that the GPU can read", as though the load were
// established. It is NOT: proved the PLACEMENT and the CPU-side read-back through the MM window, and say
// explicitly that nothing has ever executed or been FETCHED from the arena. Whether the GPU can LOAD this float4 - a
// fragment-stage DATA read, not a program fetch - is exactly arm22's unproven question; the `vmpage` reads in its read
// block are what decide it. The retarget is worth running because the read is PLAUSIBLE, not because it is proven.
#define kN48FillColorKey 0x46494C4C434F4C52ull   /* "FILLCOLR": our own arena key, never a shader-cache key */
// TWO CLAUSES, AND WHY THE THIRD WENT. 0.0.399 also refused unless the entry WE wrote
// into root[511] still stood in the BOUND context's page table. measured that premise WRONG: `rootWritten` is set by
// `rootwrite_arm_context` from the KEYSTONE, AFTER a frame is handed COMMIT, while translation runs BEFORE it - so the
// clause refused at verb time on every fresh boot and would have refused the fill itself at policy time (arm22 as
// briefed = `retargeted 0`, a null run). The root-liveness question is answered by the COMMIT PATH itself: a frame the
// commit gate hands to the keystone gets root[511] written before it runs, and a frame that is not committed never
// reaches client memory. So the gate keeps only the clauses about the ARENA and the RING: (a) `ringmap` carved and
// mapped the region; (b) the arena's placements belong to the ring region's CURRENT VA base. A refusal leaves the fill
// translating as OFF. The root record is still READ (G2) but only as a reading that requires `!e->withdrawn`; it refuses
// nothing.
enum {
    N48_FILL_GATE_OK = 0,
    N48_FILL_GATE_NO_RING,      /* ringmap has not carved/mapped the region: there is no VA to place into */
    N48_FILL_GATE_VA_MOVED,     /* the arena's placements belong to another ring VA base */
    N48_FILL_GATE_REASONS
};
static volatile uint32_t gXdFillColorOn { 0u };
static uint32_t gXdFillColorPreset { 0u };
static uint64_t gXdFillColorVa { 0ull };
static const uint32_t gXdFillColorPresets[4][4] = {
    { 0x3F800000u, 0x00000000u, 0x00000000u, 0x3F800000u },   /* red (M1, the default): (1, 0, 0, 1) */
    { 0x00000000u, 0x3F800000u, 0x00000000u, 0x3F800000u },   /* green */
    { 0x00000000u, 0x00000000u, 0x3F800000u, 0x3F800000u },   /* blue */
    { 0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u }    /* white */
};
static struct { uint64_t places, refused, retargeted, refusals, segsOn, segsLost;
                uint64_t lastOld, lastNew; uint32_t lastStatus;
                /* 0.0.400: the gate's refusals, counted APART by clause so a run says WHICH one fired.
                 * G2: `rootLive` is a READING only - the gate no longer refuses on the root record. */
                uint64_t rootLive; uint64_t gateRefused[N48_FILL_GATE_REASONS]; } gXdFillColorS {};

// G2 (0.0.400,): is `ctx` a LIVE record whose root[511] we wrote this boot AND which we have NOT withdrawn?
// vmctx_find prefers the live record; a released one, or one our unmap path has withdrawn (it zeroes root[511] and sets
// `withdrawn` while `rootWritten` stays), must NEVER count as ours. A context we never armed has rootWritten 0.
static uint32_t gfxsrc_fillcolor_root_written(uint64_t ctx) {
    if (!ctx) return 0u;
    VmCtxObs *e = vmctx_find(reinterpret_cast<void *>(ctx));
    return (e && e->state == 1u && e->rootWritten != 0 && !e->withdrawn) ? 1u : 0u;
}
// (B4) is root[511] armed for THIS frame's bound committing context? The fence828 owned slot lives in our
// root[511] mapping, so a context whose entry we never wrote (or have withdrawn) cannot have the slot's VA resolved.
// The read is the SAME one the fill gate uses; it is named separately so the fill's own source-pinned call site in
// gfxsrc_policy keeps its single occurrence.
static uint32_t gfxsrc_fence_root_armed(uint64_t ctx) { return gfxsrc_fillcolor_root_written(ctx); }
// The TWO clauses (G1), in this order. `boundCtx` is the bound context's object: the policy passes the frame's own
// binding (`wf.wsCtx`), and the verb reads it from gWs. 0 = none established, which refuses only the ring clause when
// the ring is not built. The root record is read for the `rootLive` count (G2) and decides nothing.
static uint32_t gfxsrc_fillcolor_gate(uint64_t boundCtx) {
    if (!gRingMap.built || !gRingMap.vaBase) return N48_FILL_GATE_NO_RING;
    gXdFillColorS.rootLive += gfxsrc_fillcolor_root_written(boundCtx);
    if (gReloc.vaBase && gReloc.vaBase != gRingMap.vaBase) return N48_FILL_GATE_VA_MOVED;
    return N48_FILL_GATE_OK;
}
// The bound (WindowServer) context, read from gWs under a TRY-lock: the verb runs on the accel user-client thread and a
// binding mid-update is not something to wait on. A busy lock is "none established", and the gate then refuses.
static uint64_t gfxsrc_fillcolor_bound_ctx(void) {
    if (!gWsLock || !IOLockTryLock(gWsLock)) return 0ull;
    const uint64_t c = (gWs.state == N48_WS_BOUND) ? gWs.ctx : 0ull;
    IOLockUnlock(gWsLock);
    return c;
}

// Place (or re-write) the 16-byte float4 and return its VA, or 0 on any refusal - the caller then leaves the switch
// OFF, so the translator never sees a stale or unmapped pointer (fail-closed, item 2). Called from the verb's
// own branch, on the accel user-client thread, where the MM window gfxsrc_reloc_write uses is the one that works.
static uint64_t gfxsrc_fillcolor_place()
{
    if (!gRingMap.built) {
        gXdFillColorS.lastStatus = N48_RELOC_E_NOT_BUILT; gXdFillColorS.refused++;
        return 0ull;
    }
    uint32_t off = 0, fresh = 0;
    const uint32_t st = n48_reloc_place(&gReloc, gRingMap.vaBase, 1u, gRingMap.base, navi48_shadercache_epoch(),
                                        kN48FillColorKey, 16u, 0u, &off, &fresh);
    gXdFillColorS.lastStatus = st;
    if (st != N48_RELOC_OK) { gXdFillColorS.refused++; return 0ull; }
    (void)fresh;   /* fresh 0 means the key is already placed; we still rewrite the bytes for the preset */
    const uint32_t *w = gXdFillColorPresets[gXdFillColorPreset & 3u];
    const uint32_t wr = gfxsrc_reloc_write(off, reinterpret_cast<const uint8_t *>(w), 16u);
    if (wr != 0u) { gXdFillColorS.refused++; gXdFillColorS.lastStatus = 0x100u + wr; return 0ull; }
    gXdFillColorS.places++;
    return n48_reloc_va(gRingMap.vaBase, off);
}

// (a items 1-6,b) THE FIRST-SHOT FILL-SET RESERVATION, KEXT HALF. measured that the fill
// recurrence is a fixed start-up burst (f1 -> `0x400800000`, f13-18 -> `0x404800000`, BOTH before the first plane frame on
// every boot) and that the presenter then samples two of three surfaces per boot, so reserving the first two shots for
// those two fills is what makes a plane frame's input SURFACE always one we painted, on either boot shape. The pure rule
// is gfx_fillset.h; this is only its storage, the identity read and the ONE report line.
//
// THE IDENTITY, AND WHY IT IS COPIED FROM 0.0.398's FILL-COLOUR CODE.a item 2 asks for the "in-force PS identity
// ws_B_ColorFill". The translator resolves it per fragment program and the resolver that fills it is OURS
// (gfxsrc_pgm_profile, below), so the kext reads the SAME field the translator's own `d_fill_color` gates on: the
// profile's `ps_id` (xlat12_ib.h, set by xlat12_ib_profile_stage). The comparison is BY NAME, never by a generated index -
// the copy of xlat12_ib.c's static `d_is_fill_color_id`, whose reason is that the identity table's order is generated and
// an index here would be a second copy of generated data a regeneration could silently invalidate.
static n48_fs gFs {};   // the reservation state; all-zero at boot, so OFF and 0.0.403's behaviour until `gfxneuter 33`
// build 0.0.544 item 4b: the console size as geometry for the fill set's members (gfx_fillset.h N48_FS_GEO_*):
// 1080p is 0.0.543's set, 1440p the run11ap-r one, anything else (or no console read) no members (switch 33's OFF rule).
static uint32_t fs_geo_now() {
    uint32_t w = 0u, h = 0u;
    return navi48_console_size(w, h) ? n48_fs_geo_of(w, h) : (uint32_t)N48_FS_GEO_UNKNOWN;
}
static n48_fs_nop gFsNop {};   // build 0.0.532 item 11 (a): the walk-NOPed committed members (report only; reset with the window)
// THE RESERVED MEMBER'S COMMIT IS RECORDED AT THE TRANSLATED POINT, NOT AT THE GATE. When the
// gate answers OK for a reserved fill this struct is SET, not committed: the keystone runs AFTER the gate (in
// hook_gfxCommitIB), and it can still WITHDRAW the frame - arm26's f16 was committed at the gate and withdrawn by the
// keystone, so the old call marked a member committed whose commit never reached the ring and the reservation closed on
// a shot that did not happen. The keystone's own TRANSLATED branch consumes this and calls n48_fs_commit; a withdrawal
// leaves `active` cleared and the member uncommitted. OFF (switch 33 never thrown) no gate ever sets `active`, so the
// fillset state and the report are 0.0.409's.
static struct { uint32_t active; uint64_t cb0; } gFsPend {};
// (STEP10-PLAN P1) THE SECOND WINDOW'S PENDING COMMIT, the same shape as gFsPend: the gate RECORDS that
// a plane frame reserved and spent a shot, and the KEYSTONE's TRANSLATED branch - the one instant the frame is proved - is
// what commits it and closes the window. A plane frame the keystone withdraws never reaches that call, so the window stays
// open (for the next plane frame or its own expiry), exactly as P1 specifies. OFF (switch 35 never thrown) nothing sets it.
static uint32_t gFsPlanePend { 0u };
// Switch 85 "SOURCE FILLS" (gfx_fs85.h). All-zero at boot, so OFF, and every
// fill-set call site dispatches to the 0.0.529 n48_fs_* function until `gfxneuter 85 | 1 << 8` AND 33 AND 35 are all ON.
static n48_fs85 gFs85 {};
// Switch 106's MODE and THE LEARNER (gfx_fillset.h n48_fs_learn). All-zero at boot: mode TABLED, so
// no call below is reached and the fill set is 0.0.547's until `gfxneuter 106 | 1 << 8` (362, LEARNED) or `| 3 << 8` (874, SHADOW). gFsLJ carries
// THIS frame's P-shape answer and submitter pid from gfxsrc_decide_frame into gfxsrc_commit_try (set before every commit_try call,
// under gXdLock, like everything the learner touches).
static n48_fs_lrn gFsL {};
static struct { uint32_t pShape; int32_t pid; } gFsLJ {};
// (K1 —) THE FRAME'S IDENTIFIED-FILL FLAG, computed in the gather (before the policy divisor) from THIS
// frame's own fragment program. It is separate from gXdBuild.fill because gfxsrc_identify_pgm is defined ABOVE that struct
// and gXdBuild.fill (the policy's in-force identity) is only set by the policy the divisor may sample away. Cleared once per
// frame. OFF: never set, so nothing reads it.
static uint32_t gXdFrameFill { 0u };
static int gfxsrc_id_is_fill(int id)
{
    const char *n = xlat12_shader_id_name(id);
    static const char fill[] = "ws_B_ColorFill";
    uint32_t i = 0u;
    while (n && fill[i] && n[i] == fill[i]) i++;
    return (n && fill[i] == '\0' && n[i] == '\0') ? 1 : 0;
}
// (STEP10-PLAN P1) THE PLANE-SHAPED FRAGMENT IDENTITY, for the second window.'s P1 names the plane's
// in-force PS identity `ws_D_GPUPass`; the kext already classifies the plane shape for switch 32 (gfx_lutfill.h's
// n48_lut_plane_shape, from the translator's own input list) but THAT test is about the two-surface input list, not the
// in-force fragment program the window reserves for. The window needs the identity, so it is matched BY NAME here, copied
// from gfxsrc_id_is_fill above for the same reason (a generated-table index would be a second copy of generated data).
// The string is `xlat12_shader_ids.h`'s shipped row, not a candidate.
static int gfxsrc_id_is_plane(int id)
{
    const char *n = xlat12_shader_id_name(id);
    static const char plane[] = "ws_D_GPUPass";
    uint32_t i = 0u;
    while (n && plane[i] && n[i] == plane[i]) i++;
    return (n && plane[i] == '\0' && n[i] == '\0') ? 1 : 0;
}
// build 0.0.532 item 11 (a): "committed seq 4 (walk-NOPed)" - the fill members whose committed flight the walk
// NOPed, on their own line right after the fillset line (and once when marked). Nothing marked: nothing printed.
static void fs_nop_line()
{
    const uint32_t n0 = n48_fs_is_nopped(&gFs, &gFsNop, 0u), n1 = n48_fs_is_nopped(&gFs, &gFsNop, 1u);
    if (!n0 && !n1) return;
    HWLOG(N48_FILLSET_NOP_FMT, (unsigned long long)gFs.member_va[0], n0 ? "committed" : "-", (uint32_t)gFs.member_seq[0],
          n0 ? " (walk-NOPed)" : "", (unsigned long long)gFs.member_va[1], n1 ? "committed" : "-", (uint32_t)gFs.member_seq[1],
          n1 ? " (walk-NOPed)" : "");
}
// THE ONE REPORT LINE, printed by `gfxneuter 33` and NOWHERE on a per-frame path — a per-frame line is
// explicitly forbidden. The format lives in gfx_fillset.h so the host suite measures its widest case.
static void fillset_report_line(const char *how)
{
    const uint32_t open = n48_fs_win_open(&gFs) ? 1u : 0u;
    HWLOG(N48_FILLSET_FMT,
          gFs.on ? "ON" : "OFF (default)", how,
          gFs.members,
          (unsigned long long)gFs.member_va[0],
          gFs.member_committed[0] ? "committed" : (gFs.member_retired[0] ? "retired" : "uncommitted"),
          (uint32_t)gFs.member_seq[0],
          (unsigned long long)gFs.member_va[1],
          gFs.member_committed[1] ? "committed" : (gFs.member_retired[1] ? "retired" : "uncommitted"),
          (uint32_t)gFs.member_seq[1],
          gFs.committed_n, gFs.members, (unsigned long long)gFs.refused, (unsigned long long)gFs.expiry,
          gFs.judged, open ? "OPEN" : (gFs.expired ? "expired" : "closed"),
          (unsigned long long)gFs.retired,
          // The DEPENDENCY reason that retired the last member, so a run can READ
          // why it was given up on instead of inferring it. "none" when nothing was retired (the reason field is unset).
          gFs.retired ? n48_dep_reason_name(gFs.last_retire_reason) : "none",
          // (STEP10-PLAN P1) THE SECOND WINDOW'S FIVE FIELDS, appended to the SAME line and inside the same
          // 480-byte body budget (the width proof in gfx_fillset_test.cpp uses the widest of each). `plane win` is
          // n48_fs_plane_state (off/closed/committed/expired/waiting/OPEN); the four counters are uint16_t, bounded by
          // construction, so %u here is the type's own worst case.
          n48_fs_plane_state(&gFs),
          (uint32_t)gFs.plane_committed, (uint32_t)gFs.plane_refused,
          (uint32_t)gFs.plane_expiry, (uint32_t)gFs.plane_judged);
    fs_nop_line();   // build 0.0.532 item 11 (a)
}

// THE LEARNER'S KEXT SIDE. Reached only with switch 33 ON and switch 106 LEARNED or SHADOW (gFsL.mode
// TABLED, the default and the boot value, never calls any of these). fsl_frame runs for every frame the fill set is about to step,
// BEFORE the step (gfxsrc_commit_try, right before n48_fs85_frame): the learn (LEARNED seats the members, or lifts the window at the
// fallback), its lines, then the would-differ comparison on the same pre-step state. Log lines are capped per arm scope (the
// fallback line is not). fsl_arm_stop prints the STOP line at the arm's finish. Nothing here writes a register, a page or an IB.
static __attribute__((noinline)) void fsl_frame(uint64_t tgtVa, uint32_t eligible, uint32_t nsegPre, uint32_t fill, uint32_t plane)
{
    const uint32_t frame = (uint32_t)(gXdC.judged + 1u);
    const uint32_t judgedNext = gFs.judged + 1u;
    uint32_t idx = 0u;
    const uint32_t ev = n48_fs_learn(&gFs, &gFsL, gFsLJ.pShape, plane, tgtVa, gFsLJ.pid, frame, &idx);
    const char *mn = n48_fs_mode_name(gFsL.mode);
    if ((ev & (N48_FS_LEV_NEW | N48_FS_LEV_RESET)) && gFsL.lines < 16u) {
        gFsL.lines++;
        if (ev & N48_FS_LEV_RESET) HWLOG(N48_FSL_RESET_FMT, mn, gFsLJ.pid, frame, gFsL.resets);
        if (ev & N48_FS_LEV_NEW)
            HWLOG(N48_FSL_EVENT_FMT, mn, idx, (unsigned long long)tgtVa, frame, judgedNext, gFsLJ.pid,
                  idx == 1u ? " = member 0" : (idx == N48_FS_LEARN_NTH ? " = member 1" : ""));
    }
    if (ev & N48_FS_LEV_FALLBACK)
        HWLOG(N48_FSL_FALLBACK_FMT, mn, gFsL.fallback_at, frame, gFsL.n,
              gFsL.mode == N48_FS_MODE_LEARNED ? N48_FSL_LIFTED_WORD : "would be lifted (SHADOW: unchanged)");
    (void)n48_fs_learn_compare(&gFs, &gFsL, gFs.geo, eligible, (nsegPre == 1u && fill) ? 1u : 0u, tgtVa, frame);
}
static __attribute__((noinline)) void fsl_arm_stop(void)
{
    if (gFsL.mode == N48_FS_MODE_TABLED) return;
    const uint32_t *w = gFsL.wd_first;
    HWLOG(N48_FSL_STOP_FMT, n48_fs_mode_name(gFsL.mode), (unsigned long long)n48_fs_learn_member(&gFsL, 0u),
          (unsigned long long)n48_fs_learn_member(&gFsL, 1u), gFsL.n, gFsL.pid, gFsL.resets,
          (unsigned long long)n48_fs_member_va_of(gFs.geo, 0u), (unsigned long long)n48_fs_member_va_of(gFs.geo, 1u),
          gFsL.wd, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7],
          gFsL.fallback ? (gFsL.mode == N48_FS_MODE_LEARNED ? "FIRED (window lifted)" : "would fire (SHADOW)") : "no",
          gFsL.fallback_at, (unsigned long long)(gFsL.ref_single + gFsL.ref_multi + gFsL.ref_other),
          (unsigned long long)gFsL.ref_single, (unsigned long long)gFsL.ref_multi, (unsigned long long)gFsL.ref_other);
}

// THE LAST MILE, and what it actually took. This comment used to say "one line": read Apple's vertex program, key it,
// call n48_reloc_find() and put the answer in xlat12_draw_extra.vs_pgm_va. That was written before the verdict ladder
// existed, and it was wrong in three ways that 0.0.311 had to fix:
//   1. THE IMAGE WAS NEVER SHIPPED. SC_F_SUBSTITUTE means "may replace Apple's program IN PLACE", which is a claim
//      about size, and our 200-byte gfx1201 RectPosTexFast_VS was believed not to fit - so the entry shipped with flags 0
//      and no image, and the arena could not have held it however well the rest worked. SC_F_RELOCATE exists for that
//      class. CORRECTED 0.0.313: for THIS program the belief was wrong - GPU-side the floor is 256 bytes
//      and 200 fits - so relocation is the safer mechanism here rather than the necessary one.
//   2. THE LADDER REFUSED IT ANYWAY. A relocated program's bytes at Apple's VA stay APPLE'S by design and for ever, so
//      n48_xv_decide's !bytes_are_ours rung refused it permanently. n48_xv_program.relocated is the second route, and
//      it is set from a REAL placement (n48_reloc_find), never from the cache flag.
//   3. IT IS PER PROGRAM, NOT PER SEGMENT. xlat12_draw_extra.vs_pgm_va names ONE address for a whole translation; a
//      real segment binds several vertex programs ( measured nine draws changing program inside one), and only
//      some are placed. Pointing them all at one copy would RENDER WRONG GEOMETRY rather than refuse. The address is
//      resolved per program in gfxsrc_pgm_profile, which xlat12 calls once per program change, and d_pair_note clears
//      the field first so an unanswered program cannot inherit the previous one's address.
// The translator still does the rest (xlat12_ib.c case 0xb120 -> gfx12 0xb224, VA >> 8).

// THE DECIDE PATH READS THROUGH WINDOWSERVER'S OWN ROOT. Until 0.0.361 this chose "the CONTEXT2 root if it
// maps a PM4 header at IB 0's VA, else the one other live context that does" - a VMID-2 identity, and on hp3 CONTEXT2 was the
// draw client's. A frame reaches here only if ws_classify judged it WindowServer's by owner: the hardware page-table base of its
// own VMID is the bound WindowServer context's root, on the VMID recorded for it. That context (wf->vm) is the reader, and the
// positive control stays: IB 0's first dword read THROUGH it must be a PM4 type-3 header, else nothing is read (reader none).
// Returns kReaderWsOwner, or 0.
static constexpr uint32_t kReaderWsOwner = 4u;
static uint32_t gfxsrc_reader_ws(const uint8_t *info, uint32_t n, const WsFrame *wf, GfxcVm &readVm, int32_t &ownerPid,
                                 char *ownerName, size_t nameLen, uint32_t *ctxSeq) {
    ownerPid = -1;
    if (ctxSeq) *ctxSeq = 0u;   // M4-DESC-KEXT-PORT: the chosen context's own creation sequence number (0 = none)
    if (ownerName && nameLen) strlcpy(ownerName, "not WindowServer's", nameLen);
    if (!wf || !wf->asked || wf->verdict != N48_WSF_JUDGE || wf->wsState != N48_WS_BOUND || !wf->vm.ok || !n ||
        wf->vm.root != wf->wsRoot) { gXdC.readerNone++; return 0u; }
    const uint64_t va0 = (uint64_t)n48_rd32(info, N48_SCB_ENTRY0 + N48_SCB_ENTRY_VA) |
                         ((uint64_t)n48_rd32(info, N48_SCB_ENTRY0 + N48_SCB_ENTRY_VA + 4u) << 32);
    uint32_t two[2] = { 0, 0 };
    if (!va0 || gfxc_read(wf->vm, va0, two, 2, nullptr) != 2u || (two[0] >> 30) != 3u) { gXdC.readerNone++; return 0u; }
    readVm = wf->vm;
    ownerPid = wf->wsPid;
    if (ctxSeq) *ctxSeq = wf->wsSeq;
    if (ownerName && nameLen) strlcpy(ownerName, N48_WS_OWNER, nameLen);
    return kReaderWsOwner;
}

// Read one program's bytes, as few pages as possible: the rest of its own page first, and a second, larger read only if no
// gfx10 terminator was in it. Every Apple program in any record we hold ends by dword 335, so the second read is rare; before
// this the hook read 1024 dwords (two page mappings) for a nine-dword shader.
// (GLASS.md Q2 K3) the two-step read itself is gfx_subst_caps.h's n48_xd_read_program, unchanged, over
// this reader - so tests/gfx_pgmid_test.cpp runs the SAME code at the SAME window (kXdPgmDwords, now 1344) against glass.
static uint32_t gfxsrc_read_cb(void *ctx, uint64_t va, uint32_t *dst, uint32_t ndw) {
    return gfxc_read(*static_cast<const GfxcVm *>(ctx), va, dst, ndw, nullptr);
}
static uint32_t gfxsrc_read_program(const GfxcVm &vm, uint64_t va, uint32_t &L) {
    return n48_xd_read_program(&gfxsrc_read_cb, const_cast<GfxcVm *>(&vm), va, gXdPgm, &L);
}
