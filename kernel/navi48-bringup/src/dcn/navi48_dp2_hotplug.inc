// roadmap-4k160 866: the hot-plug watcher of the second DisplayPort display. One kernel thread, started after the first `up`; every 500 ms it reads
// the hot-plug sense bit of the three DisplayPort connectors (reads only) and lets navi48_dp2_hotplug_pure.h decide. The two things it can ask for
// are ordinary ops of the link engine (UNLINK, RELINK<connector>), with the engine's own single-flight flags, ring handling and refusals: a 4K rate
// change or another op in flight answers "busy" and the watcher asks again at the next tick.
// A display that was there at boot can therefore be unplugged and plugged again, into the same or another free DisplayPort connector, while macOS
// keeps its display (pipe 1, the plane and the frame clock never stop). Not covered here: the main display, and a display that was not there at boot.
// Off switch: boot-arg navi48-dp2hp=0; pause / resume at run time: ops HPOFF / HPON.
namespace dp2e {
volatile uint32_t gHpStarted = 0, gHpStop = 0, gHpPaused = 0, gHpAlive = 0;
n48e2r::ReplugState gEngReplug, gMainReplug;      // the watcher thread's own (the 4K as the second display / as the main display)
bool hp_sense(uint32_t real) {
    const Regs r = regs(conn_virt(real));
    const uint32_t v = rd(abs2(r.kHpdStatus));
    return v != 0xffffffffu && (v & 2u) != 0u;
}
// hp1: the observation (navi48_hpd_observe_pure.h). READS ONLY: the three DisplayPort hot-plug status registers the watcher reads anyway and the hot-plug pin word
// (DC_GPIO_HPD_Y, byte 3 = HDMI). A recorded change is one ring-log line and the property Navi48,HotplugSeen; nothing acts on it here.
void hp_observe(n48hpo::State &os) {
    bool sense[n48hpo::kLines];
    for (uint32_t i = 0; i < n48port::kDpConnectors; ++i) sense[i] = hp_sense(i);
    const uint32_t y = rd(abs2(n48port::kHpdY));
    sense[n48hpo::kHdmi] = n48dp2h::hpd_high(y, hr());      // The HDMI route's byte (3 on UNIPHY_D: (y >> 24) & 1 as before)
    const bool first = os.init == 0u;
    const uint32_t mask = n48hpo::tick(os, sense);
    // 10 Dec: the text also names the second link's connector and whether it is live; both change AFTER the pin does (the relink runs a
    // few ticks later), so the property is written again when they do (before: "second on 2 - no link" stayed after a relink on 1).
    static uint32_t saidLink = ~0u; static char last[96] = { 0 };
    const uint32_t link = (uint32_t(gConnReal) << 1) | (gLinkLive ? 1u : 0u);
    if (!mask && !first && link == saidLink) return;
    saidLink = link;
    const uint32_t mainReal = main_real(amdgpu::gPortSwap.on != 0u, amdgpu::gPortSwap.port);
    for (uint32_t i = 0; i < n48hpo::kLines; ++i) {
        if (!(mask & (1u << i))) continue;
        const uint32_t r = n48hpo::role(i, mainReal, gUp != 0u, gConnReal);
        N48LOG("hot-plug watch: connector %u (%s connector) %s (change %u of this line)%s", i, n48hpo::role_name(r), os.level[i] ? "now HAS a sink" : "LOST its sink", os.changes[i],
               (n48hpo::handled(r) || (r == 3u && gHdmiAllowed)) ? "" : ": nothing acts on this connector yet (observed only)");      // hp4: the HDMI row acts on it
        snprintf(last, sizeof(last), "connector %u (%s) %s", i, n48hpo::role_name(r), os.level[i] ? "plugged" : "unplugged");
    }
    char text[224];
    if (gUp) {
        snprintf(text, sizeof(text), "DP0 %u DP1 %u DP2 %u HDMI %u (main on %u, second on %u%s); changes %u / %u / %u / %u; last: %s", os.level[0], os.level[1], os.level[2], os.level[3], mainReal, gConnReal,
                 gLinkLive ? "" : " - no link", os.changes[0], os.changes[1], os.changes[2], os.changes[3], last[0] ? last : "none since the watcher started");
    } else {
        snprintf(text, sizeof(text), "DP0 %u DP1 %u DP2 %u HDMI %u (main on %u, single display); changes %u / %u / %u / %u; last: %s", os.level[0], os.level[1], os.level[2], os.level[3], mainReal,
                 os.changes[0], os.changes[1], os.changes[2], os.changes[3], last[0] ? last : "none since the watcher started");
    }
    if (gDcn.owner) gDcn.owner->setProperty("Navi48,HotplugSeen", text);
}
static inline bool hp_engine_live() {
    return n48e2r::high_rate_live(dp4kActive(), static_cast<uint32_t>(dp4kLinkState()), dpWantLink());
}
static inline void hp_check_main_replug() {
    const uint32_t mainReal = main_real(amdgpu::gPortSwap.on != 0u, amdgpu::gPortSwap.port);
    const bool sense = mainReal < n48port::kDpConnectors && hp_sense(mainReal);
    if (sense && dpWantNoSinkWaiting()) dpWantKick();
    const n48e2r::Replug ra = n48e2r::replug_tick(gMainReplug, hp_engine_live(), sense);
    if (ra != n48e2r::Replug::None) {
        char text[160];
        snprintf(text, sizeof(text), ra == n48e2r::Replug::Out ? "main connector %u lost its sink at a high rate: waiting for it on the same connector"
                                                                 : "main connector %u has its sink again: the link is trained again (return to 60 Hz, then the wanted rate)", mainReal);
        N48LOG("DP hot-plug (main engine): %s", text);
        if (gDcn.owner) gDcn.owner->setProperty("Navi48,EngineHotplug", text);
        if (gUp && gMainMoveBox && ra == n48e2r::Replug::Out) mm_box_start();      // the black box runs from the first lost sink to the end of the boot
        if (gUp && gMainMoveSwitch) mm_crumb(ra == n48e2r::Replug::Out ? "- main connector lost its sink (seen by the watcher)" : "- main connector has its sink again on the SAME connector: retrain asked");
        if (ra == n48e2r::Replug::Retrain) { ++gHpEvents; dpWantRetrain(); }
    }
}
void hp_thread(void *, wait_result_t) {
    n48dp2hp::State st{};
    n48hpo::State os{};
    n48mm::State mst{};
    uint32_t mmRefused = 0u;      // connector + 1 of a move the rule refused (not asked again until the cables change)
    Navi48Dp2Report *r = IONew(Navi48Dp2Report, 1);
    while (r && !__atomic_load_n(&gHpStop, __ATOMIC_ACQUIRE)) {
        IOSleep(n48dp2hp::kTickMs);
        edid_persist();      // local patch v17
        if (__atomic_load_n(&gHpStop, __ATOMIC_ACQUIRE)) break;
        const bool devReady = gDcn.dev != nullptr && __atomic_load_n(&gDcn.armed, __ATOMIC_ACQUIRE) != 0u;
        if (!devReady) { gHpState = 0u; st = n48dp2hp::State{}; gEngReplug = n48e2r::ReplugState{}; gMainReplug = n48e2r::ReplugState{}; continue; }
        // 10 Dec 2026: the black box of a trial boot (NVRAM navi48-mainmove=1) runs from the 60th second on, in EVERY layout (the freezes of the
        // 06:15 / 06:35 / 06:46 trials came about 10 s after the 4K was put into another connector, with nothing of the move run).
        if (gUp && gMainMoveBox && !gMmBoxStarted && ::now_ns() > 60000000000ull) mm_box_start();
        hp_observe(os);      // hp1: reads only; also while the watcher is paused, in single-display mode, or while an op runs
        if (__atomic_load_n(&gHpPaused, __ATOMIC_ACQUIRE)) { gHpState = 3u; st = n48dp2hp::State{}; gEngReplug = n48e2r::ReplugState{}; gMainReplug = n48e2r::ReplugState{}; continue; }
        const n48e2r::WatchMode mode = n48e2r::watch_mode(devReady, false, gUp != 0u);
        if (mode == n48e2r::WatchMode::MainOnly) {
            gHpState = 0u; st = n48dp2hp::State{}; gEngReplug = n48e2r::ReplugState{};
            hp_check_main_replug();
            continue;
        }
        {   // hp5: an op of the last tick was refused because a VCN bracket held the display lock: ask the bracket to yield (the VCN runtime ends it)
            const bool busyVcn = __atomic_exchange_n(&gOpBusyVcn, 0u, __ATOMIC_ACQ_REL) != 0u;
            const bool want = n48dp2h::yield_tick(gYield, busyVcn);
            if (want != vcnDisplayYieldWanted()) hpYieldSet(want);
        }
        if (n48dp2h::kick_tick(gKick, gSX[1].acquired, gLive.online != 0u && (gLinkLive || gHdmiLive))) {      // hp4 (968): no frame reached the new display: ask macOS to draw it again
            ++gLive.gen;
            live_notify("redraw request: no frame of the display reached the slot within 3 s");
            gKick.ticks = 0u;      // once per online transition
        }
        gHpState = gLinkLive ? 1u : 2u;
        if (__atomic_load_n(&gBusy, __ATOMIC_ACQUIRE)) continue;                       // an op is running: its connector may be changing under us
        if (dp2EngineOwnsLink()) {                                                     // stage 5: the 4K engine has this link; the ops below are looked at again at 60 Hz
            // 10 Dec 2026: the cable out and back on the same connector at a high rate -> the link is trained again (n48e2r::replug_tick)
            const bool sense = gConnReal < n48port::kDpConnectors && hp_sense(gConnReal);
            if (sense && dpWantNoSinkWaiting()) dpWantKick();
            const n48e2r::Replug ra = n48e2r::replug_tick(gEngReplug, hp_engine_live(), sense);
            if (ra != n48e2r::Replug::None) {
                char text[160];
                snprintf(text, sizeof(text), ra == n48e2r::Replug::Out ? "connector %u lost its sink at a high rate: waiting for it on the same connector"
                                                                         : "connector %u has its sink again: the link is trained again (return to 60 Hz, then the wanted rate)", gConnReal);
                N48LOG("DP2 hot-plug (engine): %s", text);
                if (gDcn.owner) gDcn.owner->setProperty("Navi48,EngineHotplug", text);
                if (ra == n48e2r::Replug::Retrain) { ++gHpEvents; dpWantRetrain(); }
            }
            continue;
        }
        gEngReplug = n48e2r::ReplugState{};
        // The same for the MAIN display when the engine is its own (the 4K on the main connector, 10 Dec 2026 05:16: the owner's cable on the other
        // port made the 4K the main display): its cable out and back on the same connector at a high rate -> the link is trained again. Reads only
        // here; the second link's watcher below goes on.
        if (!dp2EngineTarget()) hp_check_main_replug();
        else gMainReplug = n48e2r::ReplugState{};
        // 917 (stage L2): no display on the link for three seconds (and macOS has the display powered): macOS takes the display out of the desktop
        if (gHdmiLive) { gLive.absent = 0u; gLive.slept = 0u; }      // hp2: a display drives the slot over HDMI: present (n48dp2l::tick's linkLive branch)
        else if (n48dp2l::tick(gLive, gLinkLive != 0u, ::n48fb_dp2_power_on(), live_offline_on())) live_notify("no display on the link");
        // 877 (H-B): the MAIN display's connector lost its sink and one free connector has one: move the main encoder there, then the ordinary return to 60 Hz
        // retrains the link (the rate reconciler brings the wanted rate back). Armed by op MAINHPON; one attempt, then a pause; a stopped move ends it for the boot.
        if (gMainHp && !gMainMoveDead && !dp2EngineTarget()) {      // never while the 4K is the SECOND display (the engine's view is not this move's)
            const uint32_t mainReal = main_real(amdgpu::gPortSwap.on != 0u, amdgpu::gPortSwap.port);
            bool msense[n48port::kDpConnectors], mfree[n48port::kDpConnectors];
            for (uint32_t i = 0; i < n48port::kDpConnectors; ++i) { msense[i] = hp_sense(i); mfree[i] = i != mainReal && i != gConnReal; }
            const n48mm::Decision md = n48mm::tick(mst, mainReal < n48port::kDpConnectors && hp_sense(mainReal), msense, mfree);
            // A move that was REFUSED by its rule (layout, link not live, ...) is not asked again for the same connector: at 08:00 on 10 Dec 2026 a
            // refused move was repeated every 10 s and each try took the display from the video engine for 3 s. Forgotten when the main
            // connector has its sink again or the refused connector loses its own.
            if (mmRefused && ((mainReal < n48port::kDpConnectors && hp_sense(mainReal)) || !msense[mmRefused - 1u])) mmRefused = 0u;
            if (md.move && mmRefused == md.connector + 1u) { n48mm::attempted(mst); continue; }
            if (md.move && gMainMoveObserve) {
                // 10 Dec 2026 (after the 07:04 trial): the FIRST event of a boot calls NO op at all - the rule is only recorded, and the watcher
                // pauses 20 s. Four trials froze 6 - 10 s after the dry run; the same cable change without any op (the 4K as the second display,
                // 06:59) did not. If the machine lives through these 20 s, the op's entry is what starts the freeze; if not, the op is innocent.
                gMainMoveObserve = 0u;
                N48LOG("DP main move: OBSERVE ONLY: main connector %u has no sink, connector %u has one; NO op is called now; the dry run follows in 20 s", mainReal, md.connector);
                { char t[112]; snprintf(t, sizeof(t), "0o observe only: connector %u -> %u would move; NO op is called; the dry run follows in 20 s", mainReal, md.connector); mm_crumb(t); }
                n48mm::attempted(mst); mst.backoff = 40u;
                continue;
            }
            if (md.move) {
                const n48mm::Why pre = mm_verdict(md.connector);
                if (pre != n48mm::Why::Ok) {      // refused by the rule before anything is asked of the video engine or the op
                    mmRefused = md.connector + 1u; n48mm::attempted(mst);
                    N48LOG("DP main move: connector %u -> %u is REFUSED by the rule (%u: 1 argument, 2 same connector, 3 the second display's connector, 4 link not live at a high rate, 5 old connector has a sink, 6 new connector has none, 7 layout); not asked again until the cables change", mainReal, md.connector, (uint32_t)pre);
                    { char t[112]; snprintf(t, sizeof(t), "R connector %u -> %u refused by the rule (%u); not asked again until the cables change", mainReal, md.connector, (uint32_t)pre); mm_crumb(t); }
                    if (gDcn.owner) gDcn.owner->setProperty("Navi48,MainMove", "refused by the rule (see the log)");
                    continue;
                }
                N48LOG("DP main move: the main display's connector %u has no sink, connector %u has one -> op %u", mainReal, md.connector, (uint32_t)N48DP2_OP_MAINMOVE0 + md.connector);
                { char t[96]; snprintf(t, sizeof(t), "0 watcher: main connector %u has no sink, connector %u has one: the op is called next", mainReal, md.connector); mm_crumb(t); }
                const uint32_t mbad = dp2((uint32_t)N48DP2_OP_MAINMOVE0 + md.connector, N48DP2_MAGIC, r, nullptr);
                const bool mbusy = !mbad && r->rc == N48DP2_BUSY, mdone = !mbad && r->rc == N48DP2_OK;
                if (!mbusy) n48mm::attempted(mst);
                if (!mbad && !mbusy && !mdone && r->stage == 75u && r->reason >= 70u && r->reason < 78u) {
                    mmRefused = md.connector + 1u;
                    N48LOG("DP main move: REFUSED by the rule (reason %u: 71 argument, 72 same connector, 73 the second display's connector, 74 link not live at a high rate, 75 old connector has a sink, 76 new connector has none, 77 layout); not asked again for connector %u until the cables change", r->reason, md.connector);
                    { char t[112]; snprintf(t, sizeof(t), "R move refused by the rule (reason %u); not asked again for connector %u until the cables change", r->reason, md.connector); mm_crumb(t); }
                }
                if (mbusy) N48LOG("DP main move: the op was refused as BUSY (reason %u: 1 = another second-link op, 2 = a 4K transition or a video bracket holds the display, 3 = the engine owns the link / no ring); asked again at the next tick", r->reason);
                char text[128];
                if (mdone) {
                    // 10 Dec 2026: the link is trained again by the path a cable put back into the SAME connector takes every day (proven on the card:
                    // the rate reconciler's return to 60 Hz, then its round), not by a second caller of the return engine as in 877. The same-connector
                    // rule starts over (the new connector is the main one now), and the trace stays open through the return and the round.
                    gMainReplug = n48e2r::ReplugState{};
                    dpWantTraceSet(&mm_crumb, true);
                    dpWantRetrain();
                }
                snprintf(text, sizeof(text), "connector %u -> %u: move rc %u stage %u reason %u; link retrain asked %u (the return to 60 Hz and the wanted rate follow from the rate reconciler)", mainReal, md.connector, mbad ? 99u : r->rc, r->stage, r->reason, mdone ? 1u : 0u);
                N48LOG("DP main move: %s", text);
                if (gDcn.owner) gDcn.owner->setProperty("Navi48,MainMove", text);
                continue;
            }
        }
        // 917 (live swap, stage L2): a relink found a display that is not the one macOS knows: its table, its timing, then macOS is told. One try per relink ("busy"
        // asks again); a refusal leaves everything as it was and stage L1's mode change below is what remains.
        if ((gLinkLive || gHdmiLive) && gLiveWant != 0u) {      // hp2: the HDMI row is adopted the same way
            live_adopt(r);
            if (r->rc == N48DP2_BUSY) continue;
            gLiveWant = 0u;
            const bool adopted = r->rc == N48DP2_OK;
            if (!adopted) ++gLiveRefused;
            N48LOG("DP2 live: adoption -> rc %u stage %u reason %u (%s)", r->rc, r->stage, r->reason, adopted ? "done" : "not done: macOS keeps the display it knows");
            // hp1: a refused FIRST adoption (the idle slot) is never told as "online": the stand-in EDID stays offline (n48dp2i::settle; otherwise 917's rule)
            if (n48dp2i::settle(gLive, slot_known(), adopted)) live_notify(adopted ? "another display adopted" : "a display is back on the link (not adopted)");
            else live_publish(adopted ? "another display adopted" : slot_known() ? "adoption refused" : "the idle slot's first display was not adopted: offline");
            continue;
        }
        // 876 (live swap, stage L1): a relink found a display that does not list the mode the pipe scans (or the boot display came back after such a display):
        // the mode change it asked for, through the ordinary rate engine (its own flags, measurement and way back). One try per relink; "busy" asks again.
        if (gLinkLive && gSwapWant != 0u) {
            const uint32_t want = gSwapWant;
            memset(r, 0, sizeof(*r)); r->version = 1; r->connector = gConnReal;
            dp2RateSet(want, 3000u, r);
            if (r->rc != N48DP2_BUSY) gSwapWant = 0u;
            N48LOG("DP2 live swap: mode %u for the display on the link now -> rc %u stage %u reason %u (from %u, now %u; %u mHz measured)%s", want, r->rc, r->stage, r->reason, r->rate_from, r->rate_now, r->rate_mhz,
                   r->rc == N48DP2_BUSY ? "; busy, asked again at the next tick" : "");
            continue;
        }
        // hp2 (stage P3 / H1): the slot's HDMI row. A sink on the HDMI connector while the slot has no DisplayPort link: OTG1 drives it (op HDMIUP), then its EDID
        // is adopted like another DisplayPort display (gLiveWant, next tick). Its sink gone: back to the unlinked DisplayPort slot (op HDMIDOWN); macOS is told
        // "offline" by the ordinary 3 s rule above. While HDMI drives the slot, DisplayPort sinks are not considered.
        if (gHdmiAllowed && gUp) {
            n48dp2h::Act ha = n48dp2h::tick(gHdmiHp, true, !gLinkLive, gHdmiLive != 0u, hdmi_sense());
            // A slot that never had a display is lit only when macOS can be given it (an aux framebuffer watches); asked again at every tick
            if (ha == n48dp2h::Act::Up && !n48dp2i::first_light_ok(slot_known(), live_swap_on())) {
                if (!gHdmiWaitWatcher) { gHdmiWaitWatcher = 1u; N48LOG("DP2 hot-plug: the HDMI connector has a sink and the idle slot is free: waiting for the aux framebuffer to watch before it is lit"); }
                ha = n48dp2h::Act::None;
            }
            if (ha != n48dp2h::Act::None) {
                const uint32_t hop = ha == n48dp2h::Act::Up ? (uint32_t)N48DP2_OP_HDMIUP : (uint32_t)N48DP2_OP_HDMIDOWN;
                N48LOG("DP2 hot-plug: the HDMI connector %s -> op %u", ha == n48dp2h::Act::Up ? "has a sink and the slot is free" : "lost its sink", hop);
                const uint32_t hbad = dp2(hop, N48DP2_MAGIC, r, nullptr);
                const bool hbusy = !hbad && r->rc == N48DP2_BUSY, hdone = !hbad && r->rc == N48DP2_OK;
                if (ha == n48dp2h::Act::Up) {
                    n48dp2h::up_result(gHdmiHp, hdone, hbusy);
                    if (hdone) {
                        ++gHpEvents;
                        const bool read = gHdmiEdidLen >= 128u;
                        const bool want917 = gEdidPubValid && read && memcmp(gHdmiEdid, gEdidPub, 128u) != 0 && live_swap_on();
                        const n48dp2i::Relinked rl = n48dp2i::relinked(slot_known(), want917, read, live_swap_on());
                        gLiveWant = rl == n48dp2i::Relinked::Adopt ? 1u : 0u;
                        if (!gLiveWant && rl == n48dp2i::Relinked::Known && n48dp2l::live(gLive, false)) live_notify("the HDMI display is back");
                    } else if (!hbusy) ++gHpFails;
                } else if (hbusy) gHdmiHp.low = n48dp2h::kLowTicks - 1u;      // ask again at the next tick
                else ++gHpEvents;
                N48LOG("DP2 hot-plug: op %u -> rc %u stage %u reason %u (%s); HDMI %s", hop, r->rc, r->stage, r->reason, hbusy ? "busy, asked again" : hdone ? "done" : "not done",
                       gHdmiLive ? "drives the slot" : "off");
                continue;
            }
            if (gHdmiLive) continue;
        }
        bool sense[n48dp2hp::kConnectors], allowed[n48dp2hp::kConnectors];
        for (uint32_t i = 0; i < n48dp2hp::kConnectors; ++i) { allowed[i] = conn_allowed(i); sense[i] = hp_sense(i); }
        const n48dp2hp::Decision d = n48dp2hp::tick(st, gLinkLive != 0u, gConnReal, sense, allowed);
        if (d.act == n48dp2hp::Act::None) continue;
        const uint32_t op = d.act == n48dp2hp::Act::Unlink ? (uint32_t)N48DP2_OP_UNLINK : (uint32_t)N48DP2_OP_RELINK0 + d.connector;
        N48LOG("DP2 hot-plug: connector %u %s -> op %u", d.connector, d.act == n48dp2hp::Act::Unlink ? "lost its sink" : "has a sink", op);
        const uint32_t bad = dp2(op, N48DP2_MAGIC, r, nullptr);
        const bool busy = !bad && r->rc == N48DP2_BUSY, done = !bad && r->rc == N48DP2_OK;
        if (d.act == n48dp2hp::Act::Unlink) { if (busy) st.low = n48dp2hp::kLowTicks - 1u; else ++gHpEvents; }      // an unlink that stopped at a step still left the link marked down
        else { n48dp2hp::relink_result(st, d.connector, done, busy); if (done) ++gHpEvents; else if (!busy) ++gHpFails; }
        // 917 (stage L2): the display macOS knows is back on the link (another one is told after its adoption, at the next tick)
        if (d.act == n48dp2hp::Act::Relink && done && !gLiveWant && slot_known() && n48dp2l::live(gLive, false)) live_notify("the display is back on the link");      // hp1: never with the idle slot's stand-in
        N48LOG("DP2 hot-plug: op %u -> rc %u stage %u reason %u (%s); link %s on connector %u; %u event(s), %u failed relink(s)", op, r->rc, r->stage, r->reason, busy ? "busy, asked again at the next tick" : done ? "done" : "not done",
               gLinkLive ? "LIVE" : "down", gConnReal, gHpEvents, gHpFails);
        // local patch (m6-routing E): DP2's display (published while its link was down, e.g. the MSI's wake drop) becomes usable now: its place in the pipe order
        if (gLinkLive && ::n48fb_nub_exists_idx(2u)) ::n48disp_arrival(1u, "DP2 link live (relink)");
    }
    if (r) IODelete(r, Navi48Dp2Report, 1);
    gHpState = 0u;
    __atomic_store_n(&gHpAlive, 0u, __ATOMIC_RELEASE);
}
}   // namespace dp2e

bool dp2LinkLive() { return __atomic_load_n(&dp2e::gLinkLive, __ATOMIC_ACQUIRE) != 0u; }   // local patch (m6-routing E)
void dp2HotplugStart() {
    using namespace dp2e;
    static volatile uint32_t gLivePubInit = 0;
    uint32_t v = 1;
    if (PE_parse_boot_argn("navi48-dp2hp", &v, sizeof(v)) && v == 0u) { N48LOG("DP2 hot-plug: boot-arg navi48-dp2hp=0: the watcher is OFF for this boot"); return; }
    if (__atomic_exchange_n(&gHpStarted, 1u, __ATOMIC_ACQ_REL)) {
        if (gUp && !__atomic_exchange_n(&gLivePubInit, 1u, __ATOMIC_ACQ_REL)) live_publish("watcher started");
        return;
    }
    mm_trace_boot();      // 10 Dec 2026: the main move's switch
    __atomic_store_n(&gHpAlive, 1u, __ATOMIC_RELEASE);
    thread_t th = nullptr;
    if (kernel_thread_start(&hp_thread, nullptr, &th) != KERN_SUCCESS) { __atomic_store_n(&gHpAlive, 0u, __ATOMIC_RELEASE); __atomic_store_n(&gHpStarted, 0u, __ATOMIC_RELEASE); N48LOG("DP2 hot-plug: the watcher thread did not start"); return; }
    thread_deallocate(th);
    if (gUp) {
        N48LOG("DP2 hot-plug: watcher started (connector %u carries the second link)", gConnReal);
        if (!__atomic_exchange_n(&gLivePubInit, 1u, __ATOMIC_ACQ_REL)) live_publish("watcher started");      // 917: "Navi48,SecondLive" exists from the first boot second on
    } else {
        const uint32_t mainReal = main_real(amdgpu::gPortSwap.on != 0u, amdgpu::gPortSwap.port);
        N48LOG("DP2 hot-plug: watcher started (single display; watching main connector %u)", mainReal);
    }
}
void dp2HotplugPause(bool paused) { __atomic_store_n(&dp2e::gHpPaused, paused ? 1u : 0u, __ATOMIC_RELEASE); N48LOG("DP2 hot-plug: watcher %s", paused ? "paused" : "resumed"); }
// Kext stop: the thread ends within one tick (bounded wait: 2 s)
void dp2HotplugStop() {
    __atomic_store_n(&dp2e::gHpStop, 1u, __ATOMIC_RELEASE);
    for (uint32_t i = 0; i < 2000u && __atomic_load_n(&dp2e::gHpAlive, __ATOMIC_ACQUIRE) != 0u; i++) IOSleep(1);
}
