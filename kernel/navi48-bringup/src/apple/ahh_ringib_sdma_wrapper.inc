// ahh_ringib_sdma_wrapper.inc — part of AppleHardwareHook.cpp: `ringib` (action 43, read-only) and the SDMA ring-side wrapper.
// Included in place by AppleHardwareHook.cpp right after ahh_kiq_gfx_sdma_rings.inc (one translation unit: the statics and the
// order are those of the original single file). Not compiled on its own.
// ===========================================================================
// `ringib <chan>` (action 43). READ-ONLY.
//
// left one question open that no amount of register reading answers: what
// is IN chan 13's three frames? `sdmastate` decodes chan 14's ring and `dumpib`
// dumps IBs as raw hex across every channel at once; neither decodes one named
// channel's ring AND the buffers it points at. This does, for any Apple channel,
// and it writes nothing anywhere — every read of Apple's IB memory goes through
// navi48_gart_read_range, which refuses a non-resident page instead of guessing.
// ===========================================================================
static uint32_t gRingibIndirects, gRingibNull, gRingibOverCap, gRingibOverList;
static void ringib_decode(const uint32_t *d, uint32_t n, const char *what,
                          uint64_t base, uint32_t *ibsOut, uint64_t *ibAddr,
                          uint32_t *ibSize, uint32_t ibMax) {
    for (uint32_t i = 0; i < n; ) {
        const uint32_t h  = d[i];
        const uint32_t op = h & 0xFFu;
        const uint32_t sz = sdma_pkt_stride_buf(d, i, n);
        if (sz == 0 || i + sz > n) {
            HWLOG("ringib: %s [%04x] header %08x (op 0x%02x %s) has %s — stopping "
                  "the decode rather than guessing", what, i, h, op,
                  sdma_opname(op),
                  sz == 0 ? "no known stride" : "a stride past the end");
            break;
        }
        switch (op) {
        case 9: {  // COND_EXE
            const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            HWLOG("ringib: %s [%04x] COND_EXE gate @%#llx ref=%#x gates %u dwords",
                  what, i, (unsigned long long)a, d[i + 3], d[i + 4]);
            break; }
        case 4: {  // INDIRECT_BUFFER
            const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            HWLOG("ringib: %s [%04x] INDIRECT_BUFFER ib=%#llx size=%#x dwords "
                  "(csa %#x:%#x)", what, i, (unsigned long long)a, d[i + 3],
                  d[i + 5], d[i + 4]);
            if (ibsOut) {                          // Every INDIRECT counted, none dropped silently
                gRingibIndirects++;
                if (!a || !d[i + 3])                      gRingibNull++;
                else if (d[i + 3] > kSdmaIbMaxDwords)     gRingibOverCap++;
                else if (*ibsOut >= ibMax)                gRingibOverList++;
                else { ibAddr[*ibsOut] = a; ibSize[*ibsOut] = d[i + 3]; (*ibsOut)++; }
            }
            break; }
        case 5: {  // FENCE
            const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            HWLOG("ringib: %s [%04x] FENCE @%#llx data=%#x", what, i,
                  (unsigned long long)a, d[i + 3]);
            break; }
        case 6:
            HWLOG("ringib: %s [%04x] TRAP context=%#x", what, i, d[i + 0] >> 16);
            break;
        case 1: {  // COPY — the packet is hunting for
            const uint32_t sub = (h >> 16) & 0xFFu;
            const uint64_t src = ((uint64_t)d[i + 4] << 32) | d[i + 3];
            const uint64_t dst = ((uint64_t)d[i + 6] << 32) | d[i + 5];
            HWLOG("ringib: %s [%04x] *** COPY sub=%u (LINEAR=0) count=%u bytes "
                  "src=%#llx dst=%#llx (hdr %08x, CPV=%u, %u dw) ***",
                  what, i, sub, d[i + 1] + 1u, (unsigned long long)src,
                  (unsigned long long)dst, h, (h >> 28) & 1u, sz);
            break; }
        case 2: {  // WRITE (linear)
            const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            HWLOG("ringib: %s [%04x] WRITE @%#llx count=%u dwords (first %08x)",
                  what, i, (unsigned long long)a, d[i + 3] + 1u,
                  (i + 4 < n) ? d[i + 4] : 0u);
            break; }
        case 11: {  // CONST_FILL
            const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            HWLOG("ringib: %s [%04x] CONST_FILL @%#llx data=%08x count=%u",
                  what, i, (unsigned long long)a, d[i + 3], d[i + 4] + 1u);
            break; }
        case 12: {  // PTEPDE
            const uint64_t dstA = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            const uint64_t val  = ((uint64_t)d[i + 6] << 32) | d[i + 5];
            HWLOG("ringib: %s [%04x] PTEPDE dst=%#llx flags=%08x:%08x base=%#llx "
                  "incr=%08x:%08x count=%u", what, i, (unsigned long long)dstA,
                  d[i + 4], d[i + 3], (unsigned long long)val, d[i + 8], d[i + 7],
                  d[i + 9]);
            break; }
        case 8: {  // POLL_REGMEM
            const bool mem = sdma_poll_is_memory(h);
            if (mem) {
                const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
                HWLOG("ringib: %s [%04x] POLL(MEM) @%#llx ref=%08x mask=%08x",
                      what, i, (unsigned long long)a, d[i + 3], d[i + 4]);
            } else {
                HWLOG("ringib: %s [%04x] POLL(REG) reg=%#x (dword) ref=%08x "
                      "mask=%08x%s", what, i, d[i + 1] >> 2, d[i + 3], d[i + 4],
                      d[i + 4] ? "" : "   <- neutered (mask 0)");
            }
            break; }
        case 14:   // REG_WRITE / SRBM_WRITE
            HWLOG("ringib: %s [%04x] REG_WRITE hdr=%08x reg=%#x (%s) value=%08x",
                  what, i, h, (h == 0x0000000eu) ? (d[i + 1] >> 2) : d[i + 1],
                  (h == 0x0000000eu) ? "byte offset, SDMA-7 form (translated)"
                                     : "dword index, Apple/SRBM form — SDMA 7 "
                                       "IGNORES THIS",
                  d[i + 2]);
            break;
        case 0:
            HWLOG("ringib: %s [%04x] NOP x%u (header %08x)", what, i, sz, h);
            break;
        default:
            HWLOG("ringib: %s [%04x] %-16s header %08x (%u dw)", what, i,
                  sdma_opname(op), h, sz);
            break;
        }
        i += sz;
    }
    (void)base;
}

uint32_t hw_hook_ring_ib_dump(uint64_t chanArg) {
    const uint32_t want = (chanArg == 0) ? kChanIdAppleSdma : (uint32_t)chanArg;
    AppleSdmaChan list[kMaxAppleSdmaQueues] {};
    const uint32_t n = sdma_enumerate_apple_rings(list, kMaxAppleSdmaQueues, "ringib");
    if (n == 0) return 0;
    const AppleSdmaChan *ch = nullptr;
    for (uint32_t k = 0; k < n; k++) if (list[k].chanId == want) { ch = &list[k]; break; }
    if (!ch) {
        HWLOG("ringib: chan id %u is not one of the %u Apple SDMA rings slot 36 "
              "recorded - REFUSING", want, n);
        return 0;
    }
    const SdmaMappedRing *m = sdma_mapping_for_chan(ch->chanId);
    HWLOG("ringib: chan %u = Apple (queue type %u, inst %u) ring %#llx, wptr %llu "
          "dwords; hardware: %s", ch->chanId, ch->queue, ch->inst,
          (unsigned long long)ch->ringGpu, (unsigned long long)ch->wptr,
          m ? "MAPPED" : "not mapped (no engine fetches this ring)");
    if (m)
        HWLOG("ringib: chan %u is on SDMA%u QUEUE%u, doorbell dword %#x",
              ch->chanId, m->hwInstance, m->hwQueue, m->doorbell);
    if (ch->wptr == 0) {
        HWLOG("ringib: chan %u has wptr 0 — Apple has committed nothing to it",
              ch->chanId);
        return 1;
    }
    char *r = reinterpret_cast<char *>(ch->ring);
    void *cpu = *reinterpret_cast<void *volatile *>(r + kRingCpuBufOff);
    if (!cpu || reinterpret_cast<uintptr_t>(cpu) < kKernelHalfBase) {
        HWLOG("ringib: chan %u ring->0x40 = %p is not a CPU mapping we can read "
              "- REFUSING", ch->chanId, cpu);
        return 0;
    }
    const uint32_t nDw = (ch->wptr > kRingScanDwords) ? kRingScanDwords
                                                      : (uint32_t)ch->wptr;
    static uint32_t ring[kRingScanDwords];
    const volatile uint32_t *src = reinterpret_cast<const volatile uint32_t *>(cpu);
    for (uint32_t k = 0; k < nDw; k++) ring[k] = src[k];

    const uint32_t printMax = (nDw > kRingPrintDwords) ? kRingPrintDwords : nDw;
    HWLOG("ringib: chan %u ring dwords [0, %u) of %u follow (hex)", ch->chanId,
          printMax, nDw);
    for (uint32_t k = 0; k < printMax; k += 8) {
        uint32_t w[8] = {0,0,0,0,0,0,0,0};
        const uint32_t mm = (printMax - k) < 8 ? (printMax - k) : 8;
        for (uint32_t j = 0; j < mm; j++) w[j] = ring[k + j];
        HWLOG("ringib: ring [%04x] %08x %08x %08x %08x %08x %08x %08x %08x",
              k, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
    }

    static constexpr uint32_t kRingIbMax = 24;
    uint64_t ibAddr[kRingIbMax] = { 0 };
    uint32_t ibSize[kRingIbMax] = { 0 };
    uint32_t ibs = 0;
    gRingibIndirects = gRingibNull = gRingibOverCap = gRingibOverList = 0;
    ringib_decode(ring, nDw, "ring", ch->ringGpu, &ibs, ibAddr, ibSize, kRingIbMax);

    HWLOG("ringib: chan %u ring references %u indirect buffer(s) - %u INDIRECT(s) in the ring = %u listed + %u null + "
          "%u over the %u-dword cap + %u beyond the %u-entry list", ch->chanId, ibs, gRingibIndirects, ibs, gRingibNull,
          gRingibOverCap, kSdmaIbMaxDwords, gRingibOverList, kRingIbMax);
    uint32_t *buf = sdma_ib_scratch(kIbSlotRingib);
    if (!buf) { HWLOG("ringib: IOMalloc of the IB buffer failed - REFUSING"); return 0; }
    uint32_t done = 0, unreadable = 0;
    for (uint32_t k = 0; k < ibs; k++) {
        const uint32_t dw    = ibSize[k];
        const uint32_t bytes = dw * 4u;
        if (!navi48_gart_read_range(ibAddr[k], buf, bytes)) {
            HWLOG("ringib: IB %#llx (%u dw) is not readable through our GART — "
                  "skipping", (unsigned long long)ibAddr[k], dw);
            unreadable++;
            continue;
        }
        HWLOG("ringib: --- IB %u/%u @ %#llx, %u dwords ---", k + 1, ibs,
              (unsigned long long)ibAddr[k], dw);
        for (uint32_t j = 0; j < dw; j += 8) {
            uint32_t w[8] = {0,0,0,0,0,0,0,0};
            const uint32_t mm = (dw - j) < 8 ? (dw - j) : 8;
            for (uint32_t q = 0; q < mm; q++) w[q] = buf[j + q];
            HWLOG("ringib: ib [%04x] %08x %08x %08x %08x %08x %08x %08x %08x",
                  j, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
        }
        ringib_decode(buf, dw, "ib", ibAddr[k], nullptr, nullptr, nullptr, 0);
        done++;
    }
    HWLOG("ringib: chan %u — %u of %u listed indirect buffer(s) decoded, %u unreadable; %u INDIRECT(s) in the ring "
          "(%u over the cap, %u null, %u beyond the list). Nothing was written, anywhere.", ch->chanId, done, ibs,
          unreadable, gRingibIndirects, gRingibOverCap, gRingibNull, gRingibOverList);
    return done + 1u;
}

// INSTRUMENTS A and B: what root[511] reads either side of the whole
// sdmamap pass.
//
// HONEST BRACKETING, deliberately coarser than the brief asked for. The brief said to read
// "before sdmamap arms" and "after". `hw_hook_sdma_map` HAS NO SINGLE ARMING INSTANT: it
// enumerates the rings, orders them chan 14 -> 13 -> rest, maps them one at a time in a
// loop, and only sets gSdmaMapArmed AFTER the loop has finished. Any single "at the arming
// write" read would be a fiction. So A and B bracket the ENTIRE pass, and the log says so.
// If the clear lands between two rings, A/B still catch it - they just cannot say which
// ring's doorbell did it, and they do not pretend to.
// Defined DOWN with gRingMap (which it reads) rather than here: gRingMap is declared at the
// ring-mapping section, hundreds of lines below this hook, so the body cannot live at this
// point in the file. Only the declaration does.
static void sdmamap_root_slot_probe(const char *when);

// THE DECIDER for's two candidates. READ-ONLY: it writes nothing,
// anywhere, and changes no behaviour.
//
// r97's re-arm at B refused with reason 3 because GCVM_CONTEXT2 (GC base + 0x1693/0x1694)
// read ZERO there, while the verb two seconds later read 0x3d6c00000 - same function, same
// boot, same context. refused to guess between:
//   (a) CONTEXT2 really is zero at that instant: VMID 2 is not yet programmed HERE;
//   (b) that MMIO read is not reliable from this call context.
//
// The control is CONTEXT0's page-table base. It sits in the SAME register block as
// CONTEXT2, so it exercises the SAME decode path, and our own bring-up programs it (PDB0),
// so it is non-zero and stable for the whole boot. Reading it beside CONTEXT2 separates the
// candidates without altering anything we write.
//
// CONTEXT2 is read TWICE so a transient cannot masquerade as a steady state, and the whole
// probe runs at BOTH A and B so a change across the pass is witnessed rather than inferred.
//
// navi48_reg_read32 returns 0xFFFFFFFF - NOT 0 - when the device pointer is null, so a zero
// here is a real register zero and not a missing device. 0xFFFFFFFF is therefore called out
// separately rather than folded into "zero".
static void gcvm_context_probe(const char *when) {
    constexpr uint32_t kCtx2BaseLo = 0x1693;  // regGCVM_CONTEXT2_PAGE_TABLE_BASE_ADDR_LO32
    constexpr uint32_t kCtx0BaseLo = 0x168f;  // regGCVM_CONTEXT0_PAGE_TABLE_BASE_ADDR_LO32
    const uint32_t gcBase = navi48_gc_base();
    if (!gcBase) { HWLOG("gcvmprobe: %s - GC base unresolved, NOT READ", when); return; }
    const uint32_t c2lo  = navi48_reg_read32(gcBase + kCtx2BaseLo);
    const uint32_t c2hi  = navi48_reg_read32(gcBase + kCtx2BaseLo + 1);
    const uint32_t c0lo  = navi48_reg_read32(gcBase + kCtx0BaseLo);
    const uint32_t c0hi  = navi48_reg_read32(gcBase + kCtx0BaseLo + 1);
    const uint32_t c2lo2 = navi48_reg_read32(gcBase + kCtx2BaseLo);
    const uint64_t c2 = ((uint64_t)c2hi << 32) | c2lo;
    const uint64_t c0 = ((uint64_t)c0hi << 32) | c0lo;
    HWLOG("gcvmprobe: %s - CONTEXT2 (dw %#x) = %#018llx [lo %#010x hi %#010x; re-read lo %#010x, "
          "%s]; CONTROL CONTEXT0 (dw %#x) = %#018llx [lo %#010x hi %#010x]. VERDICT: %s",
          when, gcBase + kCtx2BaseLo, (unsigned long long)c2, c2lo, c2hi, c2lo2,
          c2lo2 == c2lo ? "stable" : "*** CHANGED BETWEEN TWO READS ***",
          gcBase + kCtx0BaseLo, (unsigned long long)c0, c0lo, c0hi,
          (c2lo == 0xFFFFFFFFu || c0lo == 0xFFFFFFFFu)
              ? "0xFFFFFFFF - NO DEVICE, the read never reached the register; neither candidate"
              : (c0 != 0 && c2 == 0)
                  ? "*** CONTROL READS, CONTEXT2 IS ZERO - the read path WORKS here, so VMID 2 "
                    "really is unprogrammed at this point ***"
                  : (c0 == 0 && c2 == 0)
                      ? "*** BOTH ZERO - the read path is BROKEN at this point, and CONTEXT2's "
                        "zero is NOT evidence about VMID 2 ***"
                      : "CONTEXT2 is NON-ZERO here - neither candidate applies at this point");
}

uint32_t hw_hook_sdma_map(SdmaMapInfo *out) {
    if (out) *out = SdmaMapInfo {};
    gSdmaMapResult = 2;                      // refused until proven otherwise
    gSdmaMapStep   = kSdmaMapStepNoChannel;

    const uint32_t routing = navi48_sdma_q1_test_result();
    if (out) out->q1TestResult = routing;

    AppleSdmaChan list[kMaxAppleSdmaQueues] {};
    const uint32_t n = sdma_enumerate_apple_rings(list, kMaxAppleSdmaQueues, "sdmamap");
    if (n == 0) {
        HWLOG("sdmamap: no Apple SDMA ring to map - REFUSING");
        gSdmaMapStep = kSdmaMapStepNoChannel;
        if (out) { out->mapResult = 2; out->failStep = kSdmaMapStepNoChannel; }
        return 0;
    }

    sdmamap_root_slot_probe("A (BEFORE the whole mapping pass)");
    gcvm_context_probe("A (BEFORE the whole mapping pass)");

    // PRIORITY ORDER ( + tonight's measurement): chan 14 first, exactly as
    // 0.0.185-0.0.195 did, because it is the ring already proven to execute;
    // then chan 13, which holds three real COND_EXE-gated frames nobody fetches
    // and is the best candidate for the blit's shader upload; then every other
    // ring that has a non-zero wptr. A ring with wptr 0 is not mapped at all —
    // there is nothing for the engine to fetch and a hardware queue is a scarce
    // thing; it is logged and can be mapped by re-running the verb later.
    uint32_t order[kMaxAppleSdmaQueues];
    uint32_t nOrder = 0;
    auto push = [&](uint32_t k) {
        for (uint32_t j = 0; j < nOrder; j++) if (order[j] == k) return;
        order[nOrder++] = k;
    };
    // (r25) map EVERY Apple SDMA ring, empty or not. chan 13 had wptr 0 at arm
    // time and got its frames only after chan 14 retired; an unmapped ring is never
    // fetched. An idle hardware queue costs nothing; the re-ring below only fires
    // for rings that already hold work.
    for (uint32_t k = 0; k < n; k++) if (list[k].chanId == 14) push(k);
    for (uint32_t k = 0; k < n; k++) if (list[k].chanId == 13) push(k);
    for (uint32_t k = 0; k < n; k++) push(k);

    uint32_t mapped = 0, skippedEmpty = 0, unmapped = 0, alreadyMapped = 0;
    uint32_t lastStep = kSdmaMapStepNone;
    for (uint32_t k = 0; k < n; k++)
        if (!list[k].wptr) {
            skippedEmpty++;   // counted, but MAPPED anyway
            HWLOG("sdmamap: chan %u (queue type %u, inst %u) has wptr 0 — nothing "
                  "submitted, SKIPPED (map it lazily by re-running the verb)",
                  list[k].chanId, list[k].queue, list[k].inst);
        }

    for (uint32_t o = 0; o < nOrder; o++) {
        const AppleSdmaChan &ch = list[order[o]];
        const SdmaMappedRing *already = sdma_mapping_for_chan(ch.chanId);
        if (already) {
            alreadyMapped++;
            HWLOG("sdmamap: chan %u is ALREADY on SDMA%u QUEUE%u (doorbell %#x) "
                  "— idempotent, leaving it alone", ch.chanId,
                  already->hwInstance, already->hwQueue, already->doorbell);
            /* no continue: fall through and map it */
        }
        // Find the next free hardware slot whose routing is not known-bad.
        uint32_t slot = 0xFFFFFFFFu;
        for (uint32_t sI = 0; sI < navi48_sdma_slot_count(); sI++) {
            if (sdma_slot_taken(sI)) continue;
            uint32_t hi = 0, hq = 0, db = 0; bool usable = false;
            if (!navi48_sdma_slot_info(sI, &hi, &hq, &db, &usable) || !usable) continue;
            const uint32_t t = navi48_sdma_slot_test_result(sI);
            if (t == 2 || t == 3) {
                HWLOG("sdmamap: slot %u (SDMA%u QUEUE%u doorbell %#x) is SKIPPED — "
                      "the boot self-test says %s", sI, hi, hq, db,
                      t == 2 ? "MMIO only, the doorbell does NOT route"
                             : "the queue did not execute");
                continue;
            }
            if (t == 0)
                HWLOG("sdmamap: slot %u (SDMA%u QUEUE%u doorbell %#x) is UNPROVEN "
                      "on this boot (navi48-sdma-qn-test=1 proves it); a silent "
                      "no-op is the expected failure mode if it does not route",
                      sI, hi, hq, db);
            slot = sI; break;
        }
        if (slot == 0xFFFFFFFFu) {
            unmapped++;
            // Name the refusal: if every slot was rejected by its own self-test,
            // the answer is routing, not the ring. Handing Apple a doorbell the
            // hardware does not listen on looks exactly like a takeover that
            // silently did nothing, which is why this stays a refusal.
            lastStep = kSdmaMapStepRouting;
            HWLOG("sdmamap: chan %u (queue type %u, inst %u, ring %#llx, wptr %llu) "
                  "is UNMAPPED — no routable hardware queue left",
                  ch.chanId, ch.queue, ch.inst, (unsigned long long)ch.ringGpu,
                  (unsigned long long)ch.wptr);
            continue;
        }
        uint32_t step = kSdmaMapStepNone;
        if (sdma_map_one_ring(ch, slot, out, &step)) mapped++;
        else { unmapped++; lastStep = step; }
    }

    sdmamap_root_slot_probe("B (AFTER the whole mapping pass)");
    gcvm_context_probe("B (AFTER the whole mapping pass, at the re-arm point)");

    // THE ORDERING FIX, and it is ONLY an ordering fix: this changes WHEN
    // the existing re-arm runs, never what it does. Same function, same six guards, same
    // single rootwrite_arm_context write path, same hook-path identity.
    //
    // r96 proved every part of the mechanism and still lost the draw. The B read directly
    // above already said the entry was GONE, and a re-arm from a userspace verb two seconds
    // later restored it perfectly and held it for five minutes - but by then the GE had
    // walked the empty slot and NACKed: fault 0x0024295d, walker=6, vmid=2, rw=write, ADDR
    // 0x023f0980. The fault register read clean before the takeover, so that walk happened
    // inside this very window. The fix was correct and simply too late.
    //
    // So the re-arm moves HERE: after the clear has drained - B reading zero is the proof
    // that it has - and before the CP fetches the draw. `rearmdrain` stays a verb so the
    // same run can still be driven and observed by hand, and it is idempotent by
    // construction: whichever caller arrives second finds slot 511 non-zero and REFUSES,
    // which is exactly how r96 established that the clear is one-shot.
    //
    // Guarded on `mapped` only because with nothing mapped nothing drained, so there is no
    // clear to repair - and the re-arm would refuse on a non-zero slot anyway.
    if (mapped && gSdmaMapNoRearm) {
        HWLOG("sdmamap: root re-arm NOT run here (drain mode, 0.0.269 ): its bounded poll must not "
              "hold Apple's submitters on the drain lock, and at arming no client root exists yet");
    } else if (mapped) {
        HWLOG("sdmamap: re-arming the root entry HERE, inside the hook, between the drain and "
              "the CP's fetch. r96 restored it correctly from userspace but two seconds "
              "too late: the GE had already walked the empty slot and NACKed at 0x023f0980.");
        (void)hw_hook_rearm_after_drain(1, nullptr, 0);
    }

    gSdmaMapStep = mapped ? kSdmaMapStepNone : lastStep;
    gSdmaMapResult = mapped ? 1u : 2u;
    if (mapped) {
        gSdmaMapArmed = 1;
        gSdmaMapDb    = gSdmaMapped[0].doorbell;
    }
    HWLOG("sdmamap: *** %u ring(s) MAPPED, %u unmapped, %u empty (skipped), %u "
          "already mapped ***. Nothing was rung except each mapped ring's own "
          "wptr x 4. Escape hatch: `accel sdmastate` reports every queue and "
          "RB_ENABLE=0 stops any of them.",
          mapped, unmapped, skippedEmpty, alreadyMapped);
    for (uint32_t k = 0; k < gSdmaMappedCount; k++) {
        const SdmaMappedRing &m = gSdmaMapped[k];
        HWLOG("sdmamap: MAP chan %u = (queue type %u, inst %u) ring %#llx -> SDMA%u "
              "QUEUE%u doorbell dword %#x, FENCE target %#llx",
              m.chanId, m.appleQueue, m.appleInst, (unsigned long long)m.ringGpu,
              m.hwInstance, m.hwQueue, m.doorbell,
              (unsigned long long)m.frameBase);
    }
    if (out) {
        out->armed     = gSdmaMapArmed;
        out->mapResult = gSdmaMapResult;
        out->failStep  = gSdmaMapStep;
        out->doorbell  = gSdmaMapDb;
        out->mappedCount   = mapped;
        out->unmappedCount = unmapped;
    }
    return mapped;
}

// ---- the ring-side (volatile) wrapper over sdma_pkt_stride ----------------
static uint32_t sdma_packet_dwords(const volatile uint32_t *d, uint32_t i,
                                   uint32_t n) {
    return sdma_pkt_stride(d[i], (i + 3 < n) ? d[i + 3] : 0u, i + 3 < n);
}

uint32_t hw_hook_sdma_state(SdmaMapInfo *out) {
    if (out) *out = SdmaMapInfo {};
    uint32_t step = 0;
    void *chan = nullptr;
    void *ring = sdma_find_apple_ring(&chan, &step);

    const uint32_t routing = navi48_sdma_q1_test_result();
    static const char *rt[] = { "never ran", "the doorbell ROUTES",
                                "MMIO only — the doorbell does NOT route",
                                "QUEUE1 did not execute" };
    HWLOG("sdmastate: takeover %s ; map result %u (0 none, 1 MAPPED, 2 refused) ; "
          "last refusal step %u ; doorbell dword %#x ; boot self-test: %s",
          gSdmaMapArmed ? "ARMED" : "not armed", gSdmaMapResult, gSdmaMapStep,
          gSdmaMapDb, routing < 4 ? rt[routing] : "?");

    // QUEUE1 registers first — they are readable whether or not Apple's channel
    // exists, and they are the thing a refusal most often needs explained. A
    // successful register read is itself a result, so this verb reports success
    // on it even when chan 14 has gone: `sdmastate` is read-only and never
    // "refuses" in the sense the other verbs do.
    // EVERY mapped queue, plus every slot the takeover could still
    // spend. The register block is readable whether or not Apple's channel
    // exists, and it is the thing a refusal most often needs explained. A
    // successful register read is itself a result, so this verb reports success
    // on it even when the channels have gone: `sdmastate` is read-only and never
    // "refuses" in the sense the other verbs do.
    bool readAnything = false;
    Navi48SdmaQ1Regs g {};
    HWLOG("sdmastate: %u hardware queue slot(s) exist; %u Apple ring(s) mapped",
          navi48_sdma_slot_count(), gSdmaMappedCount);
    for (uint32_t k = 0; k < navi48_sdma_slot_count(); k++) {
        uint32_t hi = 0, hq = 0, db = 0; bool usable = false;
        if (!navi48_sdma_slot_info(k, &hi, &hq, &db, &usable)) continue;
        const SdmaMappedRing *m = nullptr;
        for (uint32_t j = 0; j < gSdmaMappedCount; j++)
            if (gSdmaMapped[j].used && gSdmaMapped[j].slot == k) { m = &gSdmaMapped[j]; break; }
        const uint32_t t = navi48_sdma_slot_test_result(k);
        if (!usable) {
            HWLOG("sdmastate: slot %u SDMA%u QUEUE%u db %#x — instance not usable "
                  "on this boot", k, hi, hq, db);
            continue;
        }
        Navi48SdmaQ1Regs q {};
        if (!navi48_sdma_slot_read_regs(k, &q)) {
            HWLOG("sdmastate: slot %u SDMA%u QUEUE%u db %#x — registers unavailable",
                  k, hi, hq, db);
            continue;
        }
        readAnything = true;
        HWLOG("sdmastate: slot %u SDMA%u QUEUE%u db %#x [%s] selftest=%s — "
              "RB_CNTL=%#010x (RB_ENABLE=%u RB_SIZE=%u RPTR_WB=%u MCU_WPTR_POLL=%u "
              "RB_PRIV=%u) RB_BASE=%#010x:%#010x RPTR=%#010x:%#010x "
              "WPTR=%#010x:%#010x IB_CNTL=%#010x DOORBELL=%#010x (ENABLE=%u) "
              "OFF=%#010x (index %#x) RPTR_ADDR=%#010x:%#010x "
              "WPTR_POLL=%#010x:%#010x",
              k, hi, hq, db,
              m ? "MAPPED" : "free", t < 4 ? rt[t] : "?",
              q.rb_cntl, q.rb_cntl & 1u, (q.rb_cntl >> 1) & 0x1Fu,
              (q.rb_cntl >> 12) & 1u, (q.rb_cntl >> 11) & 1u,
              (q.rb_cntl >> 23) & 1u, q.rb_base_hi, q.rb_base,
              q.rb_rptr_hi, q.rb_rptr, q.rb_wptr_hi, q.rb_wptr, q.ib_cntl,
              q.doorbell, (q.doorbell >> 28) & 1u, q.doorbell_offset,
              (q.doorbell_offset & 0x0FFFFFFCu) >> 2,
              q.rb_rptr_addr_hi, q.rb_rptr_addr_lo, q.wptr_poll_hi, q.wptr_poll_lo);
        if (m) {
            uint32_t fence = 0;
            const bool okF = m->frameBase &&
                             navi48_gart_read_page(m->frameBase, &fence, sizeof(fence));
            uint64_t wb = 0;
            const bool okW = m->wptrWb &&
                             navi48_gart_read_range(m->wptrWb, &wb, sizeof(wb));
            HWLOG("sdmastate:   chan %u = (queue type %u, inst %u) ring %#llx (%u "
                  "dwords) — FENCE/completion dword @%#llx = %s%#010x%s ; wptr "
                  "write-back @%#llx = %s%#llx%s",
                  m->chanId, m->appleQueue, m->appleInst,
                  (unsigned long long)m->ringGpu, m->ringDwords,
                  (unsigned long long)m->frameBase, okF ? "" : "<unreadable ",
                  okF ? fence : 0u, okF ? "" : ">",
                  (unsigned long long)m->wptrWb, okW ? "" : "<unreadable ",
                  okW ? (unsigned long long)wb : 0ull, okW ? "" : ">");
            if (out && out->fenceValue == 0 && okF) out->fenceValue = fence;
        }
        // The chan-14 slot keeps filling the single-queue out-scalars, so the
        // existing navi48test output and every reading stay comparable.
        if (m && m->chanId == kChanIdAppleSdma && out) {
            out->regCntl = q.rb_cntl; out->regRptr = q.rb_rptr;
            out->regWptr = q.rb_wptr; out->regDoorbell = q.doorbell;
            out->regDoorbellOff = q.doorbell_offset;
        }
    }
    if (navi48_sdma_q1_read_regs(&g)) {
        readAnything = true;
        if (gSdmaMappedCount == 0 && out) {
            out->regCntl = g.rb_cntl;   out->regRptr = g.rb_rptr;
            out->regWptr = g.rb_wptr;   out->regDoorbell = g.doorbell;
            out->regDoorbellOff = g.doorbell_offset;
        }
    } else {
        HWLOG("sdmastate: SDMA0 QUEUE1 registers unavailable (SDMA0 not inited)");
    }
    if (out) { out->armed = gSdmaMapArmed; out->mapResult = gSdmaMapResult;
               out->failStep = gSdmaMapStep; out->doorbell = gSdmaMapDb;
               out->q1TestResult = routing;
               out->mappedCount = gSdmaMappedCount; }
    if (!ring) {
        HWLOG("sdmastate: no chan id 14 ring to read — the QUEUE1 register block "
              "above is all there is this time");
        return readAnything ? 1u : 0u;
    }

    SdmaRingView v {};
    sdma_read_ring(ring, chan, kChanIdAppleSdma, v);
    if (out) {
        out->ringGpu = v.gpuVa; out->ringDwords = v.dwords;
        out->ringWptr = (uint32_t)v.wptr; out->rptrReport = v.rptrReport;
        out->wptrWb = v.wptrWb; out->ringFlags = v.flags;
        out->frameBase = v.frameBase; out->oldDoorbellPtr = (uint64_t)v.doorbell;
    }

    // The three memory words that say whether anything moved. All read through
    // our GART, which refuses a non-resident page rather than guessing.
    uint64_t w = 0;
    if (v.wptrWb && navi48_gart_read_range(v.wptrWb, &w, sizeof(w)))
        HWLOG("sdmastate: wptr write-back (ring->0xd0) at %#llx = %#llx — Apple "
              "stores wptr<<%u here on every writeTail (0xbe1bbb7)",
              (unsigned long long)v.wptrWb, (unsigned long long)w, v.shift);
    else if (v.wptrWb)
        HWLOG("sdmastate: wptr write-back at %#llx is not readable through our GART",
              (unsigned long long)v.wptrWb);
    w = 0;
    if (v.rptrReport && navi48_gart_read_range(v.rptrReport, &w, sizeof(w)))
        HWLOG("sdmastate: rptr report (ring->0xb8) at %#llx = %#llx — *** THIS "
              "ADVANCING IS THE PROOF SDMA CONSUMED APPLE'S RING ***",
              (unsigned long long)v.rptrReport, (unsigned long long)w);
    else
        HWLOG("sdmastate: ring->0xb8 is %#llx — %s. The live rptr is QUEUE1's "
              "RB_RPTR above, and the writeback lands in OUR slot.",
              (unsigned long long)v.rptrReport,
              v.rptrReport ? "not readable through our GART"
                           : "zero: Apple never allocated an rptr report for this ring");
    uint32_t fence = 0;
    if (v.frameBase && navi48_gart_read_page(v.frameBase, &fence, sizeof(fence))) {
        HWLOG("sdmastate: FENCE target / completion dword at %#llx = %#010x "
              "(frame base = ring->0xd0 - 0x10; r9 measured the ring's FENCE "
              "packets expecting 1..5 here)",
              (unsigned long long)v.frameBase, fence);
        if (out) out->fenceValue = fence;
    } else if (v.frameBase) {
        HWLOG("sdmastate: FENCE target at %#llx is not readable through our GART",
              (unsigned long long)v.frameBase);
    }

    // The ring itself: min(wptr, 128) dwords, hex then decoded.
    if (!v.cpu || reinterpret_cast<uintptr_t>(v.cpu) < kKernelHalfBase) {
        HWLOG("sdmastate: ring->0x40 (%p) is not a CPU mapping we can read — no "
              "ring dump", v.cpu);
        return 1;
    }
    const uint32_t n = (v.wptr > 640) ? 640u : (uint32_t)v.wptr;   // All five blit frames (frame 5 carries the VMID-2 context writes)
    if (n == 0) {
        HWLOG("sdmastate: ring wptr is 0 — Apple has committed nothing");
        return 1;
    }
    const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(v.cpu);
    HWLOG("sdmastate: ring dwords [0, %u) of wptr %llu follow", n,
          (unsigned long long)v.wptr);
    for (uint32_t k = 0; k < n; k += 8) {
        const uint32_t m = (n - k) < 8 ? (n - k) : 8;
        uint32_t x[8] = {0,0,0,0,0,0,0,0};
        for (uint32_t j = 0; j < m; j++) x[j] = d[k + j];
        HWLOG("sdmastate: [%04x] %08x %08x %08x %08x %08x %08x %08x %08x",
              k, x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7]);
    }
    for (uint32_t i = 0; i < n; ) {
        const uint32_t h  = d[i];
        const uint32_t op = h & 0xFFu;
        const uint32_t sz = sdma_packet_dwords(d, i, n);
        if (sz == 0) {
            HWLOG("sdmastate: [%04x] header %08x (op 0x%02x %s) has no known "
                  "stride — stopping the decode rather than guessing",
                  i, h, op, sdma_opname(op));
            break;
        }
        if (op == 9 && i + 4 < n) {                    // COND_EXE
            const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            HWLOG("sdmastate: [%04x] COND_EXE gate @%#llx ref=%#x gates %u dwords "
                  "(%u dw)", i, (unsigned long long)a, d[i + 3], d[i + 4], sz);
        } else if (op == 4 && i + 3 < n) {             // INDIRECT_BUFFER
            const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            HWLOG("sdmastate: [%04x] INDIRECT_BUFFER ib=%#llx size=%#x dwords "
                  "(%u dw)", i, (unsigned long long)a, d[i + 3], sz);
        } else if (op == 5 && i + 3 < n) {             // FENCE
            const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            HWLOG("sdmastate: [%04x] FENCE @%#llx data=%#x (%u dw)",
                  i, (unsigned long long)a, d[i + 3], sz);
        } else if (op == 2 && i + 3 < n) {             // WRITE (linear)
            const uint64_t a = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            HWLOG("sdmastate: [%04x] WRITE @%#llx count=%u (%u dw)",
                  i, (unsigned long long)a, d[i + 3] + 1u, sz);
        } else if (op == 0) {
            HWLOG("sdmastate: [%04x] NOP x%u (header %08x)", i, sz, h);
        } else {
            HWLOG("sdmastate: [%04x] %-16s header %08x (%u dw)",
                  i, sdma_opname(op), h, sz);
        }
        i += sz;
    }
    return 1;
}

uint32_t hw_hook_pm4_power_up() {
    if (!gHardware)        { HWLOG("pm4-powerup: no Hardware pointer"); return 0; }
    if (!gOrigRingGetHead) { HWLOG("pm4-powerup: ring hooks not installed - no slide"); return 0; }
    const uintptr_t gh = reinterpret_cast<uintptr_t>(gOrigRingGetHead);
    if ((gh & 0xFFFULL) != (kVaRingGetHead & 0xFFFULL)) {
        HWLOG("pm4-powerup: slide source page offset wrong - REFUSING"); return 0;
    }
    const uintptr_t slide = gh - kVaRingGetHead;
    if (slide & 0xFFFULL) { HWLOG("pm4-powerup: slide not page aligned - REFUSING"); return 0; }

    static constexpr uintptr_t kVaPm4PowerUp = 0x0be24038ULL;  // GFX10PM4Engine::powerUp
    static constexpr uintptr_t kVaPm4DoStart = 0x0be24046ULL;  // GFX10PM4Engine::doStart

    char  *hw   = reinterpret_cast<char *>(gHardware);
    void **engs = reinterpret_cast<void **>(hw + kHardwareEnginesOff);
    for (unsigned e = 0; e < kHardwareEngineSlots; e++) {
        void *eng = engs[e];
        if (!eng || reinterpret_cast<uintptr_t>(eng) < kKernelHalfBase) continue;
        void **evt = *reinterpret_cast<void ***>(eng);
        if (!evt || reinterpret_cast<uintptr_t>(evt) < kKernelHalfBase) continue;
        char *pe = reinterpret_cast<char *>(eng);
        if (*reinterpret_cast<volatile uint32_t *>(pe + 0x348) != 5) continue;  // the PM4 engine

        void *fn138 = evt[0x138 / 8];
        void *fn148 = evt[0x148 / 8];
        const uintptr_t st138 = reinterpret_cast<uintptr_t>(fn138) - slide;
        const uintptr_t st148 = reinterpret_cast<uintptr_t>(fn148) - slide;
        HWLOG("pm4-powerup: engine[%u] %p  vtbl[0x138] static=0x%llx (want 0x%llx)  "
              "vtbl[0x148] static=0x%llx", e, eng,
              (unsigned long long)st138, (unsigned long long)kVaPm4PowerUp,
              (unsigned long long)st148);
        if (st138 != kVaPm4PowerUp) {
            HWLOG("pm4-powerup: slot 0x138 is NOT GFX10PM4Engine::powerUp - REFUSING"); return 0;
        }
        if (reinterpret_cast<uintptr_t>(fn148) < kKernelHalfBase) {
            HWLOG("pm4-powerup: slot 0x148 not a kernel address - REFUSING"); return 0;
        }

        // 283a: doStart opens with an UNCONDITIONAL initComputeMQD(4), whose gates
        // run in this order: iface->vtbl[0x2d8]() != NULL -> that object's
        // vtbl[0x148]() predicate -> engine+0x250[ring*32] != NULL -> a
        // vtbl[0x210](.., 0x1000, .., 0x100) alloc -> out->vtbl[0x118]() != NULL.
        // Log the inputs BEFORE calling so a failure names its own gate instead of
        // costing another boot. found a vtbl[0x148] implemented as a literal
        // "xor eax,eax; ret" stub (0xbe23938) on a CHANNEL; if the same stub sits at
        // 0x148 here, initComputeMQD can never pass and powerUp cannot help.
        {
            void *iface = *reinterpret_cast<void **>(pe + 0x18);
            if (iface && reinterpret_cast<uintptr_t>(iface) >= kKernelHalfBase) {
                void **ivt2 = *reinterpret_cast<void ***>(iface);
                if (reinterpret_cast<uintptr_t>(ivt2) >= kKernelHalfBase)
                    HWLOG("pm4-powerup: iface=%p vtbl[0x2d8] static=0x%llx "
                          "vtbl[0x380] static=0x%llx", iface,
                          (unsigned long long)(reinterpret_cast<uintptr_t>(ivt2[0x2d8 / 8]) - slide),
                          (unsigned long long)(reinterpret_cast<uintptr_t>(ivt2[0x380 / 8]) - slide));
            }
            HWLOG("pm4-powerup: gates: engine+0x70=%p +0x30=%p +0x250[r4]=%p +0x250[r5]=%p",
                  *reinterpret_cast<void **>(pe + 0x70),
                  *reinterpret_cast<void **>(pe + 0x30),
                  *reinterpret_cast<void **>(pe + 0x250 + 4 * 32),
                  *reinterpret_cast<void **>(pe + 0x250 + 5 * 32));
        }
        // 284: doStart returned false at a pre-store gate. Walk initComputeMQD(4)'s
        // first three gates ourselves and name the one that fails, BEFORE calling
        // powerUp. Gates 1 and 2 are an accessor and a predicate; gate 3 is a plain
        // field read. We deliberately do NOT call gate 4 (vtbl[0x210]) because it
        // allocates - if 1..3 all pass, the failure is gate 4 or 5 and that is still
        // a useful narrowing.
        {
            void *iface2 = *reinterpret_cast<void **>(pe + 0x18);
            void **ivt3 = (iface2 && reinterpret_cast<uintptr_t>(iface2) >= kKernelHalfBase)
                          ? *reinterpret_cast<void ***>(iface2) : nullptr;
            if (ivt3 && reinterpret_cast<uintptr_t>(ivt3) >= kKernelHalfBase) {
                typedef void *(*Get2d8Fn)(void *);
                void *g = ivt3[0x2d8 / 8];
                if (reinterpret_cast<uintptr_t>(g) >= kKernelHalfBase) {
                    void *mem = reinterpret_cast<Get2d8Fn>(g)(iface2);
                    HWLOG("pm4-powerup: gate1 iface->vtbl[0x2d8]() = %p -> %s", mem,
                          mem ? "PASS" : "*** FAIL - initComputeMQD dies at 0xbe2527b ***");
                    if (mem && reinterpret_cast<uintptr_t>(mem) >= kKernelHalfBase) {
                        void **mvt = *reinterpret_cast<void ***>(mem);
                        if (reinterpret_cast<uintptr_t>(mvt) >= kKernelHalfBase) {
                            typedef bool (*PredFn)(void *);
                            void *pred = mvt[0x148 / 8];
                            HWLOG("pm4-powerup: gate2 obj vtbl[0x148] static=0x%llx",
                                  (unsigned long long)(reinterpret_cast<uintptr_t>(pred) - slide));
                            if (reinterpret_cast<uintptr_t>(pred) >= kKernelHalfBase) {
                                const bool ok = reinterpret_cast<PredFn>(pred)(mem);
                                HWLOG("pm4-powerup: gate2 obj->vtbl[0x148]() = %s -> %s",
                                      ok ? "true" : "false",
                                      ok ? "PASS" : "*** FAIL - dies at 0xbe2528f ***");
                                // 286: the predicate at 0xbe1db36 is literally
                                //   mov al,[rdi+0x98] ; and al,1 ; ret
                                // so the ENTIRE blocker is bit 0 of AMDHWMemory+0x98.
                                // Read the input directly, not just the verdict, and
                                // dump neighbours so the field's shape is visible.
                                {
                                    volatile uint8_t *f98 =
                                        reinterpret_cast<volatile uint8_t *>(
                                            reinterpret_cast<char *>(mem) + 0x98);
                                    HWLOG("pm4-powerup: gate2 INPUT mem=%p mem+0x98 = 0x%02x "
                                          "(bit0 = %u) -> %s", mem, f98[0], f98[0] & 1u,
                                          (f98[0] & 1u) ? "set" : "*** CLEAR - this is the blocker ***");
                                    HWLOG("pm4-powerup: gate2 INPUT mem+0x90..0x9f = "
                                          "%02x %02x %02x %02x %02x %02x %02x %02x "
                                          "%02x %02x %02x %02x %02x %02x %02x %02x",
                                          f98[-8], f98[-7], f98[-6], f98[-5],
                                          f98[-4], f98[-3], f98[-2], f98[-1],
                                          f98[0], f98[1], f98[2], f98[3],
                                          f98[4], f98[5], f98[6], f98[7]);
                                    HWLOG("pm4-powerup: gate4 rebase base mem+0x50 = 0x%llx",
                                          (unsigned long long)*reinterpret_cast<volatile uint64_t *>(
                                              reinterpret_cast<char *>(mem) + 0x50));
                                    // 287: mem+0x98 measured 0. The ONLY writer is
                                    // AMDHWMemory::setVirtualSpace(IOMemoryDescriptor*)
                                    // @0xbe0ec26, which sets +0xa8 = md AND +0x98 = 1
                                    // together. Poking +0x98 alone is UNSAFE: mapOffset,
                                    // adjustVRAMAddress and programOrClearHDPRegisters all
                                    // dereference +0xa8, so a set bit with a NULL +0xa8 is
                                    // the same self-inflicted trap as the setVMRegisters
                                    // no-op behind the 0.0.74 panic.
                                    // Find which vtable slot holds it, and read the fields
                                    // it manages, so a future call has a verified target.
                                    {
                                        char *mc = reinterpret_cast<char *>(mem);
                                        HWLOG("pm4-powerup: mem+0xa8 (descriptor) = 0x%llx  "
                                              "mem+0xb0 (map) = 0x%llx  mem+0x10 = 0x%llx",
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0xa8),
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0xb0),
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x10));
                                        // 289: initVRAMInfo fills mem+0x50/0x58/0x40/0x48 and
                                        // sets mem+0x60 = 0x50 - 0x58. We measured mem+0x50 = 0,
                                        // so the manager may never have been told about VRAM at
                                        // all - which is UPSTREAM of the missing descriptor and
                                        // would make setVirtualSpace alone insufficient. Read the
                                        // whole VRAM-info block and judge afterwards.
                                        HWLOG("pm4-powerup: mem VRAMinfo +0x40=0x%llx +0x48=0x%llx "
                                              "+0x50=0x%llx +0x58=0x%llx +0x60=0x%llx",
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x40),
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x48),
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x50),
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x58),
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x60));
                                        HWLOG("pm4-powerup: mem VRAMinfo +0x20=0x%llx +0x2c=0x%x "
                                              "+0x30=0x%llx +0x1b8=0x%x +0x68=0x%llx +0x70=0x%llx",
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x20),
                                              *reinterpret_cast<volatile uint32_t *>(mc + 0x2c),
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x30),
                                              *reinterpret_cast<volatile uint32_t *>(mc + 0x1b8),
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x68),
                                              (unsigned long long)*reinterpret_cast<volatile uint64_t *>(mc + 0x70));
                                        void **mvt2 = *reinterpret_cast<void ***>(mem);
                                        unsigned found = 0;
                                        for (unsigned q = 0; q < 0x400 / 8; q++) {
                                            void *f = mvt2[q];
                                            if (reinterpret_cast<uintptr_t>(f) < kKernelHalfBase) continue;
                                            const uintptr_t st = reinterpret_cast<uintptr_t>(f) - slide;
                                            if (st == 0x0be0ec26ULL) {
                                                HWLOG("pm4-powerup: setVirtualSpace slot = %u "
                                                      "(byte 0x%x) -> %p", q, q * 8, f);
                                                found++;
                                            }
                                        }
                                        if (!found)
                                            HWLOG("pm4-powerup: setVirtualSpace slot NOT FOUND in "
                                                  "first 128 slots - widen the scan");
                                    }
                                }
                            }
                            HWLOG("pm4-powerup: gate4 obj vtbl[0x210] static=0x%llx (not called)",
                                  (unsigned long long)(reinterpret_cast<uintptr_t>(mvt[0x210 / 8]) - slide));
                        }
                    }
                }
            }
            // 292: all three MQD initialisers now return TRUE, so by elimination
            // doStart fails in the submitMapQueuesPacket accumulator. That function
            // does NOT wait: getKIQFrame -> AMDCommandRing::getRingBlock(0x20), fill
            // 32 dwords, write the MAP_QUEUES packet, then call vtbl[0x328] and
            // tail-jump to 0xbe18956 whose boolean becomes doStart's. So the failure
            // is SYNCHRONOUS - a NULL ring block or a refused submit. recorded
            // AMDHWChannel::submitCommandBuffer bailing when the ring reports not
            // enabled (ring->0xa8 & 1), and the KIQ ring was never enabled: only
            // channels 11-18 were. Dump it exactly as start-engines does.
            {
                void *kiq = *reinterpret_cast<void **>(pe + 0xe0);
                if (kiq && reinterpret_cast<uintptr_t>(kiq) >= kKernelHalfBase) {
                    char  *kc    = reinterpret_cast<char *>(kiq);
                    void **kvt   = *reinterpret_cast<void ***>(kiq);
                    void  *kring = *reinterpret_cast<void **>(kc + 0x30);
                    if (reinterpret_cast<uintptr_t>(kvt) >= kKernelHalfBase)
                        HWLOG("pm4-powerup: KIQ chan=%p id=%u vtbl[0x328] static=0x%llx",
                              kiq, *reinterpret_cast<volatile uint32_t *>(kc + kChannelIdOff),
                              (unsigned long long)(
                                  reinterpret_cast<uintptr_t>(kvt[0x328 / 8]) - slide));
                    if (kring && reinterpret_cast<uintptr_t>(kring) >= kKernelHalfBase) {
                        char *kr = reinterpret_cast<char *>(kring);
                        // 294: do NOT assume this is an AMDRTRing. getKIQFrame drives it
                        // through AMDCommandRing::getRingBlock/commitBlock, and
                        // AMDCommandRing has NO enable() at all - the nine ::enable()
                        // implementations are HWRing, RTRing, GFX10 Graphics/Compute/
                        // SDMA and four VCN rings. enable_one_ring's class guard exists
                        // precisely to stop slot 38 being called on a foreign class.
                        // Resolve the ring's vtable live (minus slide) and report it, so
                        // the class is measured before any enable is contemplated.
                        {
                            void **rvt2 = *reinterpret_cast<void ***>(kring);
                            if (reinterpret_cast<uintptr_t>(rvt2) >= kKernelHalfBase)
                                HWLOG("pm4-powerup: KIQ ring CLASS vtbl=%p static=0x%llx ; "
                                      "slot38(0x130) static=0x%llx slot0x140 static=0x%llx",
                                      rvt2,
                                      (unsigned long long)(reinterpret_cast<uintptr_t>(rvt2) - slide),
                                      (unsigned long long)(reinterpret_cast<uintptr_t>(rvt2[0x130/8]) - slide),
                                      (unsigned long long)(reinterpret_cast<uintptr_t>(rvt2[0x140/8]) - slide));
                        }
                        HWLOG("pm4-powerup: KIQ ring=%p enabled(0xa8)=%u doorbell(0xc0)=%p "
                              "cpubuf(0x40)=%p wptr(0x58)=%u size(0x30)=%u",
                              kring,
                              *reinterpret_cast<volatile uint8_t *>(kr + kRingEnabledOff),
                              *reinterpret_cast<void **>(kr + kRingDoorbellOff),
                              *reinterpret_cast<void **>(kr + kRingCpuBufOff),
                              *reinterpret_cast<volatile uint32_t *>(kr + 0x58),
                              *reinterpret_cast<volatile uint32_t *>(kr + 0x30));
                    } else {
                        HWLOG("pm4-powerup: KIQ chan+0x30 (ring) = %p - NOT a kernel pointer",
                              kring);
                    }
                } else {
                    HWLOG("pm4-powerup: engine+0xe0 (KIQ chan) = %p - NOT a kernel pointer", kiq);
                }
            }
            const uint64_t g3 = *reinterpret_cast<volatile uint64_t *>(pe + 0x250 + 4 * 32);
            HWLOG("pm4-powerup: gate3 engine+0x2d0 = 0x%llx -> %s",
                  (unsigned long long)g3,
                  g3 ? "PASS (non-zero)" : "*** FAIL - dies at 0xbe252a4 ***");
        }
        // 291: gate 2 now PASSES (setvspace set mem+0x98) yet doStart still returns
        // false, so the failure moved to gate 4/5 or past initComputeMQD(4) entirely
        // into the ring loop. doStart is opaque from outside, so call the two MQD
        // initialisers DIRECTLY - exact-address guarded - and read their booleans.
        // That converts "somewhere in doStart" into three named yes/no answers.
        {
            static constexpr uintptr_t kVaInitComputeMQD  = 0x0be25208ULL;
            static constexpr uintptr_t kVaInitGraphicsMQD = 0x0be253d0ULL;
            const uintptr_t icm = kVaInitComputeMQD + slide;
            const uintptr_t igm = kVaInitGraphicsMQD + slide;
            if ((icm & 0xFFFULL) != (kVaInitComputeMQD & 0xFFFULL) ||
                (igm & 0xFFFULL) != (kVaInitGraphicsMQD & 0xFFFULL) ||
                icm < kKernelHalfBase || igm < kKernelHalfBase) {
                HWLOG("pm4-powerup: MQD entry geometry wrong - NOT calling them");
            } else {
                typedef bool (*MqdComputeFn)(void *, uint32_t);
                typedef bool (*MqdGraphicsFn)(void *);
                const bool c4 = reinterpret_cast<MqdComputeFn>(icm)(eng, 4);
                HWLOG("pm4-powerup: initComputeMQD(4) = %s", c4
                      ? "TRUE - doStart's first gate now passes"
                      : "*** FALSE - still failing inside initComputeMQD ***");
                const bool g0 = reinterpret_cast<MqdGraphicsFn>(igm)(eng);
                HWLOG("pm4-powerup: initGraphicsMQD() = %s", g0
                      ? "TRUE" : "*** FALSE - the loop's index 0 fails ***");
                const bool c5 = reinterpret_cast<MqdComputeFn>(icm)(eng, 5);
                HWLOG("pm4-powerup: initComputeMQD(5) = %s", c5
                      ? "TRUE" : "*** FALSE - the loop's index 5 fails ***");
                HWLOG("pm4-powerup: => doStart should reach %s",
                      (c4 && g0 && c5) ? "the submitMapQueuesPacket accumulator"
                                       : "a pre-store MQD failure branch");
            }
        }
        const uint64_t before = *reinterpret_cast<volatile uint64_t *>(pe + 0x340);
        const uint64_t uqm    = *reinterpret_cast<volatile uint64_t *>(hw + 0x20820);
        HWLOG("pm4-powerup: engine+0x340 BEFORE = 0x%llx ; hw+0x20820 (manager) = 0x%llx ; "
              "calling powerUp at %p (slide %p)",
              (unsigned long long)before, (unsigned long long)uqm, fn138, (void *)slide);

        typedef bool (*PowerUpFn)(void *);
        const bool rc = reinterpret_cast<PowerUpFn>(fn138)(eng);

        const uint64_t after = *reinterpret_cast<volatile uint64_t *>(pe + 0x340);
        HWLOG("pm4-powerup: returned %s ; engine+0x340 AFTER = 0x%llx -> %s",
              rc ? "true" : "false", (unsigned long long)after,
              after ? "*** POPULATED - doStart reached its store ***"
                    : "still NULL - doStart took a pre-store failure branch");
        // 293: the KIQ ring is populated DURING doStart (startKIQ stores the
        // doorbell at ring+0xc0 and the ring is enabled there), so dumping it
        // BEFORE the call can only ever show the pre-call zeros. Read it AFTER -
        // this is the measurement that actually tests the out-param layout fix.
        {
            void *kiq2 = *reinterpret_cast<void **>(pe + 0xe0);
            if (kiq2 && reinterpret_cast<uintptr_t>(kiq2) >= kKernelHalfBase) {
                void *kr2 = *reinterpret_cast<void **>(
                    reinterpret_cast<char *>(kiq2) + 0x30);
                if (kr2 && reinterpret_cast<uintptr_t>(kr2) >= kKernelHalfBase) {
                    char *k = reinterpret_cast<char *>(kr2);
                    void *db2 = *reinterpret_cast<void **>(k + kRingDoorbellOff);
                    const uint8_t en2 = *reinterpret_cast<volatile uint8_t *>(
                        k + kRingEnabledOff);
                    HWLOG("pm4-powerup: KIQ ring AFTER = %p enabled(0xa8)=%u "
                          "doorbell(0xc0)=%p wptr(0x58)=%u -> %s", kr2, en2, db2,
                          *reinterpret_cast<volatile uint32_t *>(k + 0x58),
                          (en2 & 1) ? "*** RING ENABLED - startKIQ succeeded ***"
                                    : (db2 ? "doorbell stored but not enabled"
                                           : "still cold - startKIQ failed again"));
                }
            }
        }
        (void)kVaPm4DoStart;
        return after ? 1u : 0u;
    }
    HWLOG("pm4-powerup: no engine with +0x348 == 5 (no PM4 engine found)");
    return 0;
}

uint32_t hw_hook_run_advance() {
    if (!gHardware)        { HWLOG("run-advance: no Hardware pointer"); return 0; }
    if (!gOrigRingGetHead) { HWLOG("run-advance: ring hooks not installed - no slide"); return 0; }
    const uintptr_t gh = reinterpret_cast<uintptr_t>(gOrigRingGetHead);
    if ((gh & 0xFFFULL) != (kVaRingGetHead & 0xFFFULL)) {
        HWLOG("run-advance: slide source page offset wrong - REFUSING"); return 0;
    }
    const uintptr_t slide = gh - kVaRingGetHead;
    if (slide & 0xFFFULL) { HWLOG("run-advance: slide not page aligned - REFUSING"); return 0; }

    static constexpr uintptr_t kVaAdvance = 0x0be18314ULL;
    const uintptr_t fn = kVaAdvance + slide;
    if (fn < kKernelHalfBase ||
        (fn & 0xFFFULL) != (kVaAdvance & 0xFFFULL)) {
        HWLOG("run-advance: computed advance() %p fails geometry - REFUSING", (void *)fn);
        return 0;
    }

    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        if (*reinterpret_cast<uint32_t *>(c + kChannelIdOff) != 14) continue;

        void *iface = *reinterpret_cast<void **>(c + kChanIfaceOff);
        if (!iface || reinterpret_cast<uintptr_t>(iface) < kKernelHalfBase) {
            HWLOG("run-advance: iface not a kernel pointer - REFUSING"); return 0;
        }
        void **ivt = *reinterpret_cast<void ***>(iface);
        if (!ivt || reinterpret_cast<uintptr_t>(ivt) < kKernelHalfBase) {
            HWLOG("run-advance: iface has no vtable - REFUSING"); return 0;
        }
        typedef void *(*GetSchedFn)(void *);
        void *getSched = ivt[kIfaceSchedSlot];
        if (reinterpret_cast<uintptr_t>(getSched) < kKernelHalfBase) {
            HWLOG("run-advance: iface vtbl[0x3b0] not a kernel address - REFUSING"); return 0;
        }
        void *sched = reinterpret_cast<GetSchedFn>(getSched)(iface);
        if (!sched || reinterpret_cast<uintptr_t>(sched) < kKernelHalfBase) {
            HWLOG("run-advance: scheduler %p unusable - REFUSING", sched); return 0;
        }
        char *hwTab = *reinterpret_cast<char **>(reinterpret_cast<char *>(sched) + 0x58);
        const uint64_t maxId =
            *reinterpret_cast<uint64_t *>(reinterpret_cast<char *>(sched) + 0x60);
        if (!hwTab || reinterpret_cast<uintptr_t>(hwTab) < kKernelHalfBase || maxId > 31) {
            HWLOG("run-advance: hwTable %p maxId %llu implausible - REFUSING",
                  hwTab, (unsigned long long)maxId);
            return 0;
        }
        for (uint64_t q = 0; q <= maxId; q++) {
            char *ctx = hwTab + q * 0x98;
            HWLOG("run-advance: BEFORE slot %2llu ready(+0x71)=%u produced=%u completed=%u",
                  (unsigned long long)q,
                  *reinterpret_cast<volatile uint8_t *>(ctx + 0x71),
                  *reinterpret_cast<volatile uint32_t *>(ctx + 0x6c),
                  *reinterpret_cast<volatile uint32_t *>(ctx + 0x68));
        }
        //: advance(ctx) re-sets slot+0x71 and returns if the SCHEDULER is
        // paused (test byte ptr [rbx+0x70] at 0xbe176c1, rbx = the scheduler).
        // That would clear every ready byte and immediately restore it - exactly
        // the 23-before/23-after signature measured twice. sched+0x70 has never
        // been read; sched-state's "f70" is slot+0x70, a DIFFERENT object.
        const uint8_t pauseFlag =
            *reinterpret_cast<volatile uint8_t *>(reinterpret_cast<char *>(sched) + 0x70);
        HWLOG("run-advance: scheduler pause flag sched+0x70 = %u  -> %s",
              pauseFlag,
              (pauseFlag & 1) ? "*** PAUSED - advance(ctx) will re-set ready and dispatch NOTHING ***"
                              : "running (not the blocker)");
        HWLOG("run-advance: calling advance(%p) at %p (slide %p)",
              sched, (void *)fn, (void *)slide);
        typedef void (*AdvFn)(void *);
        reinterpret_cast<AdvFn>(fn)(sched);
        for (uint64_t q = 0; q <= maxId; q++) {
            char *ctx = hwTab + q * 0x98;
            HWLOG("run-advance: AFTER  slot %2llu ready(+0x71)=%u produced=%u completed=%u",
                  (unsigned long long)q,
                  *reinterpret_cast<volatile uint8_t *>(ctx + 0x71),
                  *reinterpret_cast<volatile uint32_t *>(ctx + 0x6c),
                  *reinterpret_cast<volatile uint32_t *>(ctx + 0x68));
        }
        return 1;
    }
    HWLOG("run-advance: no chan id 14 found");
    return 0;
}

uint32_t hw_hook_run_checktimestamps() {
    if (!gHardware)        { HWLOG("run-checkts: no Hardware pointer"); return 0; }
    if (!gOrigRingGetHead) { HWLOG("run-checkts: ring hooks not installed - no slide"); return 0; }
    const uintptr_t gh = reinterpret_cast<uintptr_t>(gOrigRingGetHead);
    if ((gh & 0xFFFULL) != (kVaRingGetHead & 0xFFFULL)) {
        HWLOG("run-checkts: slide source page offset wrong - REFUSING"); return 0;
    }
    const uintptr_t slide = gh - kVaRingGetHead;
    if (slide & 0xFFFULL) { HWLOG("run-checkts: slide not page aligned - REFUSING"); return 0; }

    static constexpr uintptr_t kVaCheckTimestamps = 0x0be18070ULL;
    const uintptr_t fn = kVaCheckTimestamps + slide;
    if (fn < kKernelHalfBase ||
        (fn & 0xFFFULL) != (kVaCheckTimestamps & 0xFFFULL)) {
        HWLOG("run-checkts: computed checkTimestamps %p fails geometry - REFUSING",
              (void *)fn);
        return 0;
    }

    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        if (*reinterpret_cast<uint32_t *>(c + kChannelIdOff) != 14) continue;

        void *iface = *reinterpret_cast<void **>(c + kChanIfaceOff);
        if (!iface || reinterpret_cast<uintptr_t>(iface) < kKernelHalfBase) {
            HWLOG("run-checkts: iface not a kernel pointer - REFUSING"); return 0;
        }
        void **ivt = *reinterpret_cast<void ***>(iface);
        if (!ivt || reinterpret_cast<uintptr_t>(ivt) < kKernelHalfBase) {
            HWLOG("run-checkts: iface has no vtable - REFUSING"); return 0;
        }
        typedef void *(*GetSchedFn)(void *);
        void *getSched = ivt[kIfaceSchedSlot];
        if (reinterpret_cast<uintptr_t>(getSched) < kKernelHalfBase) {
            HWLOG("run-checkts: iface vtbl[0x3b0] not a kernel address - REFUSING"); return 0;
        }
        void *sched = reinterpret_cast<GetSchedFn>(getSched)(iface);
        if (!sched || reinterpret_cast<uintptr_t>(sched) < kKernelHalfBase) {
            HWLOG("run-checkts: scheduler %p unusable - REFUSING", sched); return 0;
        }
        const uint32_t sub  = *reinterpret_cast<volatile uint32_t *>(c + 0x80);
        const uint32_t comp = *reinterpret_cast<volatile uint32_t *>(c + 0x84);
        void *cptr = *reinterpret_cast<void **>(c + 0xc0);
        const uint32_t cval =
            (cptr && reinterpret_cast<uintptr_t>(cptr) >= kKernelHalfBase)
                ? *reinterpret_cast<volatile uint32_t *>(cptr) : 0;
        HWLOG("run-checkts: BEFORE chan 14 submitted=%u completed=%u completionDword=%u",
              sub, comp, cval);
        if (sub == comp) {
            HWLOG("run-checkts: submitted == completed - nothing outstanding, "
                  "checkTimestamps would be a no-op. Not calling.");
            return 0;
        }
        HWLOG("run-checkts: calling checkTimestamps(%p) at %p (slide %p)",
              sched, (void *)fn, (void *)slide);
        typedef void (*CheckFn)(void *);
        reinterpret_cast<CheckFn>(fn)(sched);
        const uint32_t comp2 = *reinterpret_cast<volatile uint32_t *>(c + 0x84);
        HWLOG("run-checkts: AFTER  chan 14 completed=%u (was %u) %s",
              comp2, comp,
              (comp2 != comp) ? "*** RETIRE RAN ***" : "(unchanged)");
        return 1;
    }
    HWLOG("run-checkts: no chan id 14 found");
    return 0;
}

// 0.0.276's owner scan dereferenced every kernel-half qword in chan+0..0x2f8 to test its vtable and
// PAGE-FAULTED on one that was not a mapped object (wscap1: hw_hook_stamp_gap+0x2ff, CR2 0xffffffd234064000 = RDI). Nothing
// here dereferences a value read from the channel any more: the channel's first 0x100 bytes are printed raw, and the 2D-context
// hook (Navi48AccelPeer.cpp) searches a LIVE 2D context's own memory for these channel pointers instead.
static void stamp_gap_owner_scan(uint32_t slot, const char *c) {
    for (uint32_t off = 0; off < 0x100; off += 0x20) {
        const uint64_t *q = reinterpret_cast<const uint64_t *>(c + off);
        HWLOG("stamp-gap: [%2u]   chan+%#05x %016llx %016llx %016llx %016llx", slot, off, (unsigned long long)q[0],
              (unsigned long long)q[1], (unsigned long long)q[2], (unsigned long long)q[3]);
    }
}

uint32_t hw_hook_stamp_gap() {
    IOService *accel = OSDynamicCast(IOService, static_cast<OSObject *>(navi48_accel_object()));
    if (!accel)
    if (IORegistryIterator *ri = IORegistryIterator::iterateOver(
            gIOServicePlane, kIORegistryIterateRecursively)) {
        while (IORegistryEntry *e = ri->getNextObject()) {
            if (e->metaCast("AMDRadeonX6000_AMDGraphicsAccelerator")) {
                accel = OSDynamicCast(IOService, e);
                if (accel) break;
            }
        }
        ri->release();
    }
    if (!accel) { HWLOG("stamp-gap: no AMDGraphicsAccelerator subclass found"); return 0; }

    //: waitForStamp CLAMPS the stamp array forward itself when accel+0xdc8 != 0.
    // Whether that gate is open decides whether advancing a stamp is something
    // Apple's own code sanctions, so read it rather than infer it.
    const uint32_t ffGate = *reinterpret_cast<volatile uint32_t *>(
        reinterpret_cast<char *>(accel) + 0xdc8);
    HWLOG("stamp-gap: accel=%p  fast-forward gate accel+0xdc8 = %u (%s)", accel, ffGate,
          ffGate ? "waitForStamp WILL clamp the array forward"
                 : "gate CLOSED - waitForStamp will not clamp");

    static constexpr uintptr_t kChanArrayOff = 0x1a78;
    static constexpr uintptr_t kChanOwnerOff = 0x18;
    static constexpr uintptr_t kChanIndexOff = 0x20;
    static constexpr uintptr_t kChanStampPtr = 0x1b0;
    static constexpr uintptr_t kOwnerEmOff   = 0x380;
    static constexpr uintptr_t kEmBaseOff    = 0x20;
    static constexpr uintptr_t kEmArrayOff   = 0x28;
    static constexpr uintptr_t kEmCountOff   = 0x30;
    static constexpr uintptr_t kEmRecBase    = 0xf0;
    static constexpr uintptr_t kEmRecStride  = 24;

    char *a = reinterpret_cast<char *>(accel);
    unsigned found = 0, quiet = 0;
    for (uint32_t slot = 0; slot < 63; slot++) {
        void *chan = *reinterpret_cast<void **>(a + kChanArrayOff + (uint64_t)slot * 8);
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        const uint32_t cidx = *reinterpret_cast<uint32_t *>(c + kChanIndexOff);
        uint32_t *hwPtr = *reinterpret_cast<uint32_t **>(c + kChanStampPtr);
        void *owner = *reinterpret_cast<void **>(c + kChanOwnerOff);
        if (!owner || reinterpret_cast<uintptr_t>(owner) < kKernelHalfBase) {
            HWLOG("stamp-gap: [%2u] chan=%p owner not a kernel pointer - REFUSING", slot, chan);
            continue;
        }
        void *em = *reinterpret_cast<void **>(reinterpret_cast<char *>(owner) + kOwnerEmOff);
        if (!em || reinterpret_cast<uintptr_t>(em) < kKernelHalfBase) {
            HWLOG("stamp-gap: [%2u] chan=%p em=%p not a kernel pointer - REFUSING", slot, chan, em);
            continue;
        }
        char *m = reinterpret_cast<char *>(em);
        const int32_t count = *reinterpret_cast<int32_t *>(m + kEmCountOff);
        if (count <= 0 || count > 256) {
            HWLOG("stamp-gap: [%2u] implausible numStamps %d - REFUSING to index", slot, count);
            continue;
        }
        if ((int32_t)cidx < 0 || (int32_t)cidx >= count) {
            HWLOG("stamp-gap: [%2u] index %u outside 0..%d - REFUSING", slot, cidx, count - 1);
            continue;
        }
        char *rec = m + kEmRecBase + (uint64_t)cidx * kEmRecStride;
        const uint32_t cachedHw  = *reinterpret_cast<volatile uint32_t *>(rec + 0x08);
        const uint32_t target    = *reinterpret_cast<volatile uint32_t *>(rec + 0x0c);
        const uint32_t submitted = *reinterpret_cast<volatile uint32_t *>(rec + 0x14);
        const bool hwOk = hwPtr && reinterpret_cast<uintptr_t>(hwPtr) >= kKernelHalfBase;
        const uint32_t liveHw = hwOk ? *reinterpret_cast<volatile uint32_t *>(hwPtr) : 0;
        void **emv = *reinterpret_cast<void ***>(em);
        void *emit = (emv && reinterpret_cast<uintptr_t>(emv) >= kKernelHalfBase)
                   ? emv[0x2a0 / 8] : nullptr;
        void *base = *reinterpret_cast<void **>(m + kEmBaseOff);
        void **arr = *reinterpret_cast<void ***>(m + kEmArrayOff);
        void *arrI = (arr && reinterpret_cast<uintptr_t>(arr) >= kKernelHalfBase)
                   ? arr[cidx] : nullptr;
        void *emAccel = *reinterpret_cast<void **>(a + 0x380);
        void *emBack  = *reinterpret_cast<void **>(m + 0x10);
        //: 63 channels x 4 verbose rows is ~250 lines, which evicts its own
        // output from dmesg and exhausts the 512 KiB driver log. Only channels
        // with real demand or a latch say anything; idle slots are counted, not
        // printed. Refusal paths above stay unconditional -- "absent" and "zero"
        // must never look alike.
        const uint8_t latch0 = *reinterpret_cast<volatile uint8_t *>(c + 0x1d4);
        if (!(target || submitted || liveHw || (latch0 & 1))) { found++; quiet++; continue; }
        HWLOG("stamp-gap: [%2u] chan=%p idx=%u em=%p n=%d vt=%p emit(vtbl+0x2a0)=%p",
              slot, chan, cidx, em, count, emv, emit);
        HWLOG("stamp-gap: [%2u]   accel+0x380=%p %s ; em+0x10=%p %s",
              slot, emAccel, emAccel == em ? "(agrees)" : "(DIFFERS)", emBack,
              emBack == (void *)accel ? "(IS the accelerator - geometry proven)"
                                      : "(NOT the accelerator - geometry WRONG)");
        HWLOG("stamp-gap: [%2u]   TARGET(+0xfc)=%u submitted(+0x104)=%u cachedHW(+0xf8)=%u "
              "liveHW=%u  -> %s (need liveHW >= %u)",
              slot, target, submitted, cachedHw, liveHw,
              (hwOk && (int32_t)(liveHw - target) >= 0) ? "COMPLETE" : "STALLED", target);
        stamp_gap_owner_scan(slot, c);
        //: resetHardwareAndReplay latches chan+0x1d4 once, ever, on the
        // failure path that pauses the scheduler and returns WITHOUT resuming.
        // A set latch is the signature that the routine ran and took that exit.
        {
            const uint8_t latch = *reinterpret_cast<volatile uint8_t *>(c + 0x1d4);
            if (latch & 1)
                HWLOG("stamp-gap: [%2u]   *** chan+0x1d4 LATCH SET - resetHardwareAndReplay "
                      "took its failure exit on this channel ***", slot);
        }
        HWLOG("stamp-gap: [%2u]   stampBase=%p array[%u]=%p chan+0x1b0=%p %s",
              slot, base, cidx, arrI, hwPtr,
              (arrI && arrI == (void *)hwPtr) ? "(agree)" : "(DISAGREE - geometry wrong)");
        found++;
    }
    if (!found) HWLOG("stamp-gap: no live channel in accel+0x1a78[0..62]");
    else HWLOG("stamp-gap: %u live channel(s); %u idle (TARGET=submitted=liveHW=0, no latch) "
               "not printed", found, quiet);
    return found ? 1 : 0;
}

uint32_t hw_hook_sched_state() {
    if (!gHardware)        { HWLOG("sched-state: no Hardware pointer"); return 0; }
    if (!gOrigRingGetHead) { HWLOG("sched-state: ring hooks not installed - no slide"); return 0; }
    const uintptr_t gh = reinterpret_cast<uintptr_t>(gOrigRingGetHead);
    if ((gh & 0xFFFULL) != (kVaRingGetHead & 0xFFFULL)) {
        HWLOG("sched-state: slide source page offset wrong - REFUSING"); return 0;
    }
    const uintptr_t slide = gh - kVaRingGetHead;
    if (slide & 0xFFFULL) { HWLOG("sched-state: slide not page aligned - REFUSING"); return 0; }
    const uintptr_t statFn = kVaGetTimestampStat + slide;
    if (statFn < kKernelHalfBase ||
        (statFn & 0xFFFULL) != (kVaGetTimestampStat & 0xFFFULL)) {
        HWLOG("sched-state: computed getTimestampStat %p fails geometry - REFUSING",
              (void *)statFn);
        return 0;
    }

    char  *hw       = reinterpret_cast<char *>(gHardware);
    //: AMDHardware::enableInterrupts() sets hw+0x319 then calls
    // AMDSWScheduler::reset(). useTimestampInterrupts() gates on this same byte,
    // so 0 means the interrupt-driven retire is off by construction.
    {
        //: AMDHardware::resetHardware() exits immediately, returning FALSE,
        // when hw+0x205e4 is non-zero - before touching the GPU. Apple's
        // "Hardware could not be reset" is that boolean, so this latch would
        // explain the failure without any GPU-side cause at all.
        const uint32_t resetLatch = *reinterpret_cast<volatile uint32_t *>(hw + 0x205e4);
        HWLOG("sched-state: hw+0x205e4 (resetHardware early-exit latch) = %u -> %s",
              resetLatch,
              resetLatch ? "*** SET - resetHardware() returns FALSE immediately ***"
                         : "clear (resetHardware would proceed)");
        const uint8_t irqEnabled = *reinterpret_cast<volatile uint8_t *>(hw + 0x319);
        HWLOG("sched-state: hw+0x319 (enableInterrupts) = %u -> %s", irqEnabled,
              (irqEnabled & 1) ? "enableInterrupts() HAS run"
                               : "*** enableInterrupts() NEVER RAN - timestamp IRQs off ***");
        //: the 0x094739 panic was AMDGFX10PM4Engine::verifyThreadsActive()
        // loading engine+0x340 (the AMDGFX10UserQueueManager*) and calling
        // preempt() on it with a NULL this. GFX10Hardware::init allocates that
        // manager (0x540 bytes) and stores it at hw+0x20820 - but ONLY after its
        // super RTHardware::init returns true. These four fields separate
        // "init never ran" from "init ran and bailed at that branch":
        //   0x20554 = 2 and 0x20838 = 0 are written BEFORE the bail-out,
        //   0x2084d is the ResNoAllocPaging property result, and
        //   0x20820 is written ONLY after the super succeeded.
        const uint64_t uqm     = *reinterpret_cast<volatile uint64_t *>(hw + 0x20820);
        const uint64_t mark554 = *reinterpret_cast<volatile uint64_t *>(hw + 0x20554);
        const uint64_t mark838 = *reinterpret_cast<volatile uint64_t *>(hw + 0x20838);
        const uint8_t  paging  = *reinterpret_cast<volatile uint8_t  *>(hw + 0x2084d);
        HWLOG("sched-state: hw+0x20554=%llu hw+0x20838=%llu hw+0x2084d=%u -> %s",
              (unsigned long long)mark554, (unsigned long long)mark838, paging,
              (mark554 == 2) ? "GFX10Hardware::init DID run"
                             : "*** GFX10Hardware::init never ran (or hw is not it) ***");
        HWLOG("sched-state: hw+0x20820 (AMDGFX10UserQueueManager*) = 0x%llx -> %s",
              (unsigned long long)uqm,
              uqm ? "EXISTS - the NULL preempt() saw came from elsewhere"
                  : "*** NULL - never created; RTHardware::init returned false ***");
        // 279: the manager pointer above measured non-NULL, so the NULL preempt()
        // saw is the engine field instead. doStart fills it only after every
        // submitMapQueuesPacket succeeds; any failure skips the store. Not every
        // engine here is a PM4Engine, so read per-slot and believe the one whose
        // field equals the manager pointer (34a: print, judge afterwards).
        void **engs = reinterpret_cast<void **>(hw + kHardwareEnginesOff);
        for (unsigned e = 0; e < kHardwareEngineSlots; e++) {
            void *eng = engs[e];
            if (!eng || reinterpret_cast<uintptr_t>(eng) < kKernelHalfBase) continue;
            if (reinterpret_cast<uintptr_t>(*reinterpret_cast<void **>(eng)) < kKernelHalfBase)
                continue;
            char *ep = reinterpret_cast<char *>(eng);
            const uint64_t f340 = *reinterpret_cast<volatile uint64_t *>(ep + 0x340);
            const uint32_t f348 = *reinterpret_cast<volatile uint32_t *>(ep + 0x348);
            const uint64_t f018 = *reinterpret_cast<volatile uint64_t *>(ep + 0x18);
            HWLOG("sched-state: engine[%u] %p: +0x340=0x%llx +0x348=%u +0x18=0x%llx%s",
                  e, eng, (unsigned long long)f340, f348, (unsigned long long)f018,
                  f340 ? "" : "  <== NULL");
        }
        // 280: hardwareDidStart has NO direct callers (E8 and E9 both none), so it
        // runs only by vtable dispatch from outside X6000 and no static reading can
        // say whether it ran. It latches vtbl[0x2a8](0x1d,1,..) into hw+0x2084c, one
        // byte below the already-sampled hw+0x2084d. That latch is the only witness.
        {
            void **hvt = *reinterpret_cast<void ***>(hw);
            if (reinterpret_cast<uintptr_t>(hvt) >= kKernelHalfBase)
                HWLOG("sched-state: hw vtbl=%p slot0x608=%p static=0x%llx (want 0xbe2bcfc powerUpHWEngines)",
                      hvt, hvt[0x608 / 8],
                      (unsigned long long)(reinterpret_cast<uintptr_t>(hvt[0x608 / 8]) - slide));
            // 282: GraphicsAccelerator::powerUpHW @0xbdc132a gates the ENTIRE chain:
            //     mov rdi,[rdi+0x1a38] ; test rdi,rdi ; je bail      (the hardware)
            //     call [rax+0x3c0] ; test al, 0x40 ; je bail          <== THIS BIT
            // and 14238 records AMDNavi21Hardware's vtbl[0x3c0] as
            //     mov eax, dword ptr [rdi + 0x20548] ; ret
            // so the gate reduces to bit 6 of hw+0x20548. Read the word AND confirm
            // the slot really is that accessor (live, not assumed - 280/281).
            if (reinterpret_cast<uintptr_t>(hvt) >= kKernelHalfBase) {
                const uint32_t caps = *reinterpret_cast<volatile uint32_t *>(hw + 0x20548);
                HWLOG("sched-state: hw+0x20548 (vtbl[0x3c0] word) = 0x%08x  bit6(0x40) = %u -> %s",
                      caps, (caps >> 6) & 1u,
                      (caps & 0x40u)
                          ? "SET - powerUpHW would proceed into powerUp()"
                          : "*** CLEAR - powerUpHW bails; powerUp/doStart NEVER run ***");
                HWLOG("sched-state: hw vtbl slot0x3c0=%p static=0x%llx", hvt[0x3c0 / 8],
                      (unsigned long long)(reinterpret_cast<uintptr_t>(hvt[0x3c0 / 8]) - slide));
                // 283: BEFORE deciding whether forcing the 0x20548 gate is safe, resolve
                // every slot AMDHardware::powerUp() calls, from LIVE memory minus slide -
                // file-side scanning cannot answer it (initializeVmHardware has zero direct
                // callers; it is vtable-dispatched). the project notes record 0.0.74
                // page-faulting at CR2=0 inside GFX10Hardware::initializeVmHardware
                // (0xbe31438) reached from powerUpHW, and 1463-1481 records 0.0.52 HARD
                // HANGING the machine on Apple's GART/MMHUB path. If any slot below is
                // 0xbe31438, forcing the gate walks straight into that.
                static const struct { unsigned off; const char *what; } kPU[] = {
                    { 0x3e0, "powerUp+0x3c  (first)" }, { 0x670, "powerUp+0x48" },
                    { 0x278, "powerUp+0x54" },          { 0x608, "powerUpHWEngines" },
                    { 0x618, "powerUp+0x70" },          { 0x660, "powerUp+0x9b" },
                    { 0x3e8, "powerUp+0xac" },
                };
                for (unsigned i = 0; i < sizeof(kPU) / sizeof(kPU[0]); i++) {
                    void *fn = hvt[kPU[i].off / 8];
                    const unsigned long long st =
                        (unsigned long long)(reinterpret_cast<uintptr_t>(fn) - slide);
                    HWLOG("sched-state: powerUp slot 0x%03x -> static 0x%llx  (%s)%s",
                          kPU[i].off, st, kPU[i].what,
                          (st == 0xbe31438ULL)
                              ? "  <== initializeVmHardware - THE 0.0.74 PANIC SITE"
                              : (st == 0xbe4cf04ULL ? "  <== Navi21Hardware::powerUp" : ""));
                }
            }
            const uint8_t didStart = *reinterpret_cast<volatile uint8_t *>(hw + 0x2084c);
            HWLOG("sched-state: hw+0x2084c (hardwareDidStart latch) = %u -> %s", didStart,
                  didStart ? "hardwareDidStart RAN"
                           : "*** 0 - did not run, or its query returned nothing ***");
        }
        // doStart's loop takes per-ring channels from engine+0x50[i] and submits
        // MapQueues on the KIQ channel at engine+0xe0. A NULL among these names the
        // pre-store gate. Identify the PM4 engine by 0x348==5 (GFX10PM4Engine::init
        // writes it) rather than trusting slot 0.
        for (unsigned e = 0; e < kHardwareEngineSlots; e++) {
            void *eng = engs[e];
            if (!eng || reinterpret_cast<uintptr_t>(eng) < kKernelHalfBase) continue;
            if (reinterpret_cast<uintptr_t>(*reinterpret_cast<void **>(eng)) < kKernelHalfBase)
                continue;
            char *pe = reinterpret_cast<char *>(eng);
            if (*reinterpret_cast<volatile uint32_t *>(pe + 0x348) != 5) continue;
            for (unsigned i = 0; i <= 5; i++)
                HWLOG("sched-state: pm4 +0x50[%u] (ring chan) = %p", i,
                      *reinterpret_cast<void **>(pe + 0x50 + i * 8));
            HWLOG("sched-state: pm4 +0xe0 (KIQ chan) = %p  +0xc0 = %p  +0x30 = %p",
                  *reinterpret_cast<void **>(pe + 0xe0),
                  *reinterpret_cast<void **>(pe + 0xc0),
                  *reinterpret_cast<void **>(pe + 0x30));
            // 281: confirm the powerUp chain from LIVE memory rather than by
            // assuming vtable contents - the chained-fixup scan failed exactly here.
            // Expect slot 0x138 -> 0xbe24038 (GFX10PM4Engine::powerUp, a thunk that
            // tail-calls vtbl[0x148]) and slot 0x148 -> 0xbe55194 (the Navi21 thunk
            // that tail-calls doStart(false), which is what stores +0x340).
            {
                void **evt = *reinterpret_cast<void ***>(pe);
                if (reinterpret_cast<uintptr_t>(evt) >= kKernelHalfBase) {
                    void *s138 = evt[0x138 / 8], *s148 = evt[0x148 / 8];
                    HWLOG("sched-state: pm4 vtbl=%p slot0x138=%p static=0x%llx (want 0xbe24038)",
                          evt, s138,
                          (unsigned long long)(reinterpret_cast<uintptr_t>(s138) - slide));
                    HWLOG("sched-state: pm4 vtbl slot0x148=%p static=0x%llx (want 0xbe55194)",
                          s148,
                          (unsigned long long)(reinterpret_cast<uintptr_t>(s148) - slide));
                }
            }
            break;
        }
    }
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        const uint32_t chanId = *reinterpret_cast<uint32_t *>(c + kChannelIdOff);
        //: the question is whether ANY channel carries chan+0xe0 == 25,
        // the queue blit2 is stalled on. Apple treats this field as a signed
        // 64-bit queue id with -1 meaning 'not bound to a SW queue'.
        HWLOG("sched-state: queue-map: chan id=%2u %p queueIdx(+0xe0)=%lld",
              chanId, chan,
              (long long)*reinterpret_cast<int64_t *>(c + 0xe0));
        //: checkForTimestampUpdate gates on chan+0x80 (submitted) vs
        // chan+0x84 (completed). Equal means "nothing outstanding" and the
        // retire path returns immediately. Read both, plus the completion
        // dword the GPU is supposed to write at *(chan+0xc0).
        {
            const uint32_t sub = *reinterpret_cast<volatile uint32_t *>(c + 0x80);
            const uint32_t cmp2 = *reinterpret_cast<volatile uint32_t *>(c + 0x84);
            void *cptr = *reinterpret_cast<void **>(c + 0xc0);
            uint32_t cval = 0; bool cok = cptr &&
                reinterpret_cast<uintptr_t>(cptr) >= kKernelHalfBase;
            if (cok) cval = *reinterpret_cast<volatile uint32_t *>(cptr);
            const uint32_t wbIdx = *reinterpret_cast<uint32_t *>(c + 0xac);
            HWLOG("sched-state: writeback-frame: chan id=%2u frameIdx(+0xac)=%u "
                  "-> pool offset %#x (GPU VA = wbPoolBase + %#x)",
                  chanId, wbIdx, wbIdx * 64u, wbIdx * 64u);
            HWLOG("sched-state: submit-vs-complete: chan id=%2u submitted(+0x80)=%u "
                  "completed(+0x84)=%u %s ; completionPtr(+0xc0)=%p dword=%s%u",
                  chanId, sub, cmp2,
                  (sub != cmp2) ? "OUTSTANDING - retire path WILL run"
                                : "equal - checkForTimestampUpdate returns false",
                  cptr, cok ? "" : "(bad ptr)", cval);
        }
        if (chanId != 14) continue;

        void *iface = *reinterpret_cast<void **>(c + kChanIfaceOff);
        if (!iface || reinterpret_cast<uintptr_t>(iface) < kKernelHalfBase) {
            HWLOG("sched-state: chan+0x20 not a kernel pointer - REFUSING"); return 0;
        }
        void **ivt = *reinterpret_cast<void ***>(iface);
        if (!ivt || reinterpret_cast<uintptr_t>(ivt) < kKernelHalfBase) {
            HWLOG("sched-state: iface has no vtable - REFUSING"); return 0;
        }
        typedef void *(*GetSchedFn)(void *);
        void *getSched = ivt[kIfaceSchedSlot];
        if (!getSched || reinterpret_cast<uintptr_t>(getSched) < kKernelHalfBase) {
            HWLOG("sched-state: iface vtbl[0x3b0] not a kernel address - REFUSING"); return 0;
        }
        void *sched = reinterpret_cast<GetSchedFn>(getSched)(iface);
        if (!sched || reinterpret_cast<uintptr_t>(sched) < kKernelHalfBase) {
            HWLOG("sched-state: scheduler %p unusable - REFUSING", sched); return 0;
        }

        const uint64_t queueIdx = *reinterpret_cast<uint64_t *>(c + kChanQueueIdxOff);
        typedef void *(*StatFn)(void *, unsigned long);

        //: slot 14's loop is CLOSED (produced == completed == 5, ready set), so
        // whatever blit2 waits on is a different slot. maxId says how many exist;
        // walk them all and print the ones with work, so the stalled queue is found
        // by measurement rather than by another theory.
        const uint64_t maxId =
            *reinterpret_cast<uint64_t *>(reinterpret_cast<char *>(sched) + 0x60);
        const uint64_t lim = (maxId > 31) ? 31 : maxId;     // table is 32 slots
        for (uint64_t q = 0; q <= lim; q++) {
            void *s2 = reinterpret_cast<StatFn>(statFn)(sched, (unsigned long)q);
            if (!s2) continue;                               // unregistered slot
            char *sl = reinterpret_cast<char *>(s2) - kSlotStatOff;
            const uint32_t comp = *reinterpret_cast<uint32_t *>(sl + 0x68);
            const uint32_t prod = *reinterpret_cast<uint32_t *>(sl + 0x6c);
            HWLOG("sched-state: slot %2llu chan=%p produced=%u completed=%u "
                  "in-flight=%d ready=%u f70=%u f72=%u f73=%u%s",
                  (unsigned long long)q, *reinterpret_cast<void **>(sl + 0x08),
                  prod, comp, (int)(prod - comp),
                  *reinterpret_cast<uint8_t *>(sl + 0x71),
                  *reinterpret_cast<uint8_t *>(sl + 0x70),
                  *reinterpret_cast<uint8_t *>(sl + 0x72),
                  *reinterpret_cast<uint8_t *>(sl + 0x73),
                  (prod != comp) ? "   <<< STALLED" : "");
        }

        // SW/user-queue table: sched+0x68, stride 80, <=128. produced=+0x10,
        // completed=+0x18 (getFreeCount computes 1024 + completed - produced).
        char *swBase = *reinterpret_cast<char **>(
            reinterpret_cast<char *>(sched) + 0x68);
        if (swBase && reinterpret_cast<uintptr_t>(swBase) >= kKernelHalfBase) {
            uint32_t shown = 0;
            for (uint32_t q = 0; q < 128; q++) {
                char *ent = swBase + (uint64_t)q * 80;
                void *owner = *reinterpret_cast<void **>(ent + 0x08);
                if (!owner || reinterpret_cast<uintptr_t>(owner) < kKernelHalfBase)
                    continue;                       // unregistered entry
                const uint32_t prod = *reinterpret_cast<uint32_t *>(ent + 0x10);
                const uint32_t comp = *reinterpret_cast<uint32_t *>(ent + 0x18);
                const bool stalled = (prod != comp);
                //: never stop scanning. The previous cap ended in `break`, so
                // lowering it to 8 truncated the sweep around SWQ 9 and hid the very
                // rows it was added to expose. Suppress idle ROWS past a threshold;
                // always scan all 128 entries and always print a stalled one.
                const bool quiet = (!stalled && shown >= 8);
                if (!quiet) {
                    HWLOG("sched-state: SWQ %3u owner=%p produced=%u completed=%u "
                          "in-flight=%d free=%d%s",
                          q, owner, prod, comp, (int)(prod - comp),
                          (int)(1024 + comp - prod),
                          stalled ? "   <<< STALLED" : "");
                    //: entry+0x28 is the HwChannelCtx binding.
                    void *hwCtx = *reinterpret_cast<void **>(ent + 0x28);
                    //: ctx = hwTable + hwQid*0x98, so the index is recoverable.
                    // ctx+0x58 / ctx+0x5c are the priority pair advance() compares
                    // (cmp ctx+0x58, ctx+0x5c ; jbe -> dispatch).
                    char *hwTab = *reinterpret_cast<char **>(
                        reinterpret_cast<char *>(sched) + 0x58);
                    long long hwQid = -1;
                    uint32_t p58 = 0, p5c = 0;
                    if (hwCtx && hwTab &&
                        reinterpret_cast<uintptr_t>(hwCtx) >= kKernelHalfBase &&
                        reinterpret_cast<uintptr_t>(hwTab) >= kKernelHalfBase) {
                        const long long delta =
                            reinterpret_cast<char *>(hwCtx) - hwTab;
                        if (delta >= 0 && (delta % 0x98) == 0 && (delta / 0x98) < 32) {
                            hwQid = delta / 0x98;
                            p58 = *reinterpret_cast<volatile uint32_t *>(
                                      reinterpret_cast<char *>(hwCtx) + 0x58);
                            p5c = *reinterpret_cast<volatile uint32_t *>(
                                      reinterpret_cast<char *>(hwCtx) + 0x5c);
                        }
                    }
                    HWLOG("sched-state: swq-bind: SWQ %3u hwCtx(+0x28)=%p hwQid=%lld "
                          "ctx+0x58=%u ctx+0x5c=%u -> advance %s",
                          q, hwCtx, hwQid, p58, p5c,
                          !hwCtx ? "gets NULL (UNBOUND)"
                                 : (p58 <= p5c ? "TAKES the dispatch path"
                                               : "SKIPS dispatch (0x58 > 0x5c)"));
                }
                if (stalled) {
                    //: advance()'s dependency loop reads, per command entry:
                    //   count  = cmd+0x18      cursor = cmd+0x5c
                    //   dep i  = (qid at cmd+0x1c+i*8, requiredStamp at cmd+0x20+i*8)
                    // and bails while requiredStamp - *stampPtr > 0.
                    char *ring = *reinterpret_cast<char **>(ent + 0x20);
                    if (ring && reinterpret_cast<uintptr_t>(ring) >= kKernelHalfBase) {
                        char *cmd = ring + (uint64_t)(comp & 0x3ffu) * 0x148u;
                        const uint32_t nDeps =
                            *reinterpret_cast<volatile uint32_t *>(cmd + 0x18);
                        const uint32_t cur =
                            *reinterpret_cast<volatile uint32_t *>(cmd + 0x5c);
                        if (nDeps > 64) {
                            HWLOG("sched-state: deps: SWQ %3u implausible count %u - REFUSING",
                                  q, nDeps);
                        } else {
                            HWLOG("sched-state: deps: SWQ %3u cmd=%p count=%u cursor=%u %s",
                                  q, cmd, nDeps, cur,
                                  (cur >= nDeps) ? "(all satisfied)"
                                                 : "(BLOCKED on a dependency)");
                            for (uint32_t k = cur; k < nDeps && k < cur + 6u; k++) {
                                const int32_t depQ = *reinterpret_cast<volatile int32_t *>(
                                    cmd + 0x1c + (uint64_t)k * 8);
                                const uint32_t need = *reinterpret_cast<volatile uint32_t *>(
                                    cmd + 0x20 + (uint64_t)k * 8);
                                uint32_t have = 0; bool ok = false;
                                if (depQ >= 0 && depQ < 128) {
                                    char *dent = swBase + (uint64_t)depQ * 80;
                                    uint32_t *sp = *reinterpret_cast<uint32_t **>(dent + 0x08);
                                    if (sp && reinterpret_cast<uintptr_t>(sp) >= kKernelHalfBase) {
                                        have = *reinterpret_cast<volatile uint32_t *>(sp);
                                        ok = true;
                                    }
                                }
                                HWLOG("sched-state: deps:   [%u] needs SWQ %d stamp >= %u, "
                                      "have %s%u -> %s", k, depQ, need,
                                      ok ? "" : "(no stamp ptr) ", have,
                                      (ok && (int32_t)(need - have) <= 0)
                                          ? "MET" : "*** UNMET - advance() bails here ***");
                            }
                        }
                    }
                }
                if (!stalled && shown == 8) {
                    HWLOG("sched-state: (further IDLE rows suppressed; the scan "
                          "CONTINUES and every STALLED queue is still printed)");
                }
                if (!stalled) shown++;
            }
            if (!shown) HWLOG("sched-state: no registered SW/user queues found");
        } else {
            HWLOG("sched-state: sched+0x68 is not a kernel pointer (%p)", swBase);
        }

        void *stat = reinterpret_cast<StatFn>(statFn)(sched, (unsigned long)chanId);
        HWLOG("sched-state: chan 14 %p queueIdx(0xe0)=%#llx sched=%p "
              "getTimestampStat(%u) -> %p",
              chan, (unsigned long long)queueIdx, sched, chanId, stat);
        if (!stat) {
            HWLOG("sched-state: NULL -> slot %u is NOT registered in the HW-channel "
                  "table (slot+0x08 is null). checkTimestamps/advance skip it.", chanId);
            return 1;
        }
        char *slot = reinterpret_cast<char *>(stat) - kSlotStatOff;
        HWLOG("sched-state: slot=%p id(+0x00)=%llu chan(+0x08)=%p recRing(+0x60)=%p",
              slot, (unsigned long long)*reinterpret_cast<uint64_t *>(slot),
              *reinterpret_cast<void **>(slot + 0x08),
              *reinterpret_cast<void **>(slot + 0x60));
        HWLOG("sched-state: completed(+0x68)=%u produced(+0x6c)=%u  in-flight=%d",
              *reinterpret_cast<uint32_t *>(slot + 0x68),
              *reinterpret_cast<uint32_t *>(slot + 0x6c),
              (int)(*reinterpret_cast<uint32_t *>(slot + 0x6c) -
                    *reinterpret_cast<uint32_t *>(slot + 0x68)));
        HWLOG("sched-state: flags +0x70=%u ready+0x71=%u +0x72=%u +0x73=%u +0x75=%u "
              "+0x78=%u   (ready=1 means advance() will service it)",
              *reinterpret_cast<uint8_t *>(slot + 0x70),
              *reinterpret_cast<uint8_t *>(slot + 0x71),
              *reinterpret_cast<uint8_t *>(slot + 0x72),
              *reinterpret_cast<uint8_t *>(slot + 0x73),
              *reinterpret_cast<uint8_t *>(slot + 0x75),
              *reinterpret_cast<uint32_t *>(slot + 0x78));
        HWLOG("sched-state: sched maxId(+0x60)=%llu (advance/checkTimestamps iterate "
              "slots 0..maxId -; both start with xor eax,eax before the increment)",
              (unsigned long long)*reinterpret_cast<uint64_t *>(
                  reinterpret_cast<char *>(sched) + 0x60));
        return 1;
    }
    HWLOG("sched-state: no chan id 14 found");
    return 0;
}

uint32_t hw_hook_bind_channel() {
    if (!gHardware)        { HWLOG("bind-channel: no Hardware pointer"); return 0; }
    if (!gOrigRingGetHead) { HWLOG("bind-channel: ring hooks not installed - no slide"); return 0; }
    const uintptr_t gh = reinterpret_cast<uintptr_t>(gOrigRingGetHead);
    if ((gh & 0xFFFULL) != (kVaRingGetHead & 0xFFFULL)) {
        HWLOG("bind-channel: slide source page offset wrong - REFUSING"); return 0;
    }
    const uintptr_t slide = gh - kVaRingGetHead;
    if (slide & 0xFFFULL) { HWLOG("bind-channel: slide not page aligned - REFUSING"); return 0; }
    const uintptr_t addFn = kVaAddHWChannel + slide;
    if (addFn < kKernelHalfBase ||
        (addFn & 0xFFFULL) != (kVaAddHWChannel & 0xFFFULL)) {
        HWLOG("bind-channel: computed addHWChannel %p fails geometry - REFUSING",
              (void *)addFn);
        return 0;
    }

    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        const uint32_t chanId = *reinterpret_cast<uint32_t *>(c + kChannelIdOff);
        if (chanId != 14) continue;

        const uint64_t cur = *reinterpret_cast<uint64_t *>(c + kChanQueueIdxOff);
        HWLOG("bind-channel: chan 14 %p id=%u queueIdx(0xe0)=%#llx iface(0x20)=%p",
              chan, chanId, (unsigned long long)cur,
              *reinterpret_cast<void **>(c + kChanIfaceOff));
        if (cur != ~0ULL) {
            HWLOG("bind-channel: already bound (0xe0 = %#llx) - nothing to do",
                  (unsigned long long)cur);
            return 1;
        }

        void *iface = *reinterpret_cast<void **>(c + kChanIfaceOff);
        if (!iface || reinterpret_cast<uintptr_t>(iface) < kKernelHalfBase) {
            HWLOG("bind-channel: chan+0x20 is not a kernel pointer (%p) - REFUSING", iface);
            return 0;
        }
        void **ivt = *reinterpret_cast<void ***>(iface);
        if (!ivt || reinterpret_cast<uintptr_t>(ivt) < kKernelHalfBase) {
            HWLOG("bind-channel: iface has no vtable - REFUSING"); return 0;
        }
        void *getSched = ivt[kIfaceSchedSlot];
        if (!getSched || reinterpret_cast<uintptr_t>(getSched) < kKernelHalfBase) {
            HWLOG("bind-channel: iface vtbl[0x3b0] is not a kernel address - REFUSING");
            return 0;
        }
        typedef void *(*GetSchedFn)(void *);
        void *sched = reinterpret_cast<GetSchedFn>(getSched)(iface);
        if (!sched || reinterpret_cast<uintptr_t>(sched) < kKernelHalfBase) {
            HWLOG("bind-channel: scheduler pointer %p is not usable - REFUSING", sched);
            return 0;
        }

        HWLOG("bind-channel: sched=%p, calling addHWChannel(chan=%p, id=%u) at %p",
              sched, chan, chanId, (void *)addFn);
        typedef unsigned char (*AddFn)(void *, void *, unsigned long);
        const unsigned char ok =
            reinterpret_cast<AddFn>(addFn)(sched, chan, (unsigned long)chanId);
        HWLOG("bind-channel: addHWChannel returned %u", (unsigned)ok);
        if (!ok) {
            HWLOG("bind-channel: registration refused (NULL / id>=32 / slot already "
                  "occupied) - leaving chan+0xe0 at -1, NOT forcing it");
            return 0;
        }
        *reinterpret_cast<uint64_t *>(c + kChanQueueIdxOff) = (uint64_t)chanId;
        HWLOG("bind-channel: chan+0xe0 = %u -- timestampUpdated will now take PATH A",
              chanId);
        return 1;
    }
    HWLOG("bind-channel: no chan id 14 found");
    return 0;
}

uint32_t hw_hook_signal_completion() {
    if (!gHardware) { HWLOG("signal-completion: no Hardware pointer"); return 0; }
    if (!gOrigRingGetHead) {
        HWLOG("signal-completion: ring hooks not installed - no slide source "
              "(fire a submit first)"); return 0;
    }
    const uintptr_t gh = reinterpret_cast<uintptr_t>(gOrigRingGetHead);
    if ((gh & 0xFFFULL) != (kVaRingGetHead & 0xFFFULL)) {
        HWLOG("signal-completion: slide source page offset %#llx != %#llx - REFUSING",
              (unsigned long long)(gh & 0xFFF),
              (unsigned long long)(kVaRingGetHead & 0xFFF));
        return 0;
    }
    const uintptr_t slide = gh - kVaRingGetHead;
    if (slide & 0xFFFULL) {
        HWLOG("signal-completion: slide %#llx is not page aligned - REFUSING",
              (unsigned long long)slide);
        return 0;
    }
    const uintptr_t fn = kVaChanTimestampUpd + slide;
    if (fn < kKernelHalfBase ||
        (fn & 0xFFFULL) != (kVaChanTimestampUpd & 0xFFFULL)) {
        HWLOG("signal-completion: computed target %p fails geometry - REFUSING",
              (void *)fn);
        return 0;
    }

    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        if (*reinterpret_cast<uint32_t *>(c + kChannelIdOff) != 14) continue;

        const uint64_t wbPtr = *reinterpret_cast<uint64_t *>(c + 0xc0);
        uint32_t before = 0;
        if (wbPtr >= kKernelHalfBase)
            before = *reinterpret_cast<volatile uint32_t *>(wbPtr);

        HWLOG("signal-completion: chan 14 %p completion dword %#x, cached 0x84 %#x; "
              "calling timestampUpdated at %p (slide %#llx)",
              chan, before, *reinterpret_cast<uint32_t *>(c + 0x84),
              (void *)fn, (unsigned long long)slide);

        typedef void (*TsFn)(void *);
        reinterpret_cast<TsFn>(fn)(chan);

        uint32_t after = 0;
        if (wbPtr >= kKernelHalfBase)
            after = *reinterpret_cast<volatile uint32_t *>(wbPtr);
        HWLOG("signal-completion: RETURNED; completion dword %#x, cached 0x84 now %#x "
              "(0x84 taking the completion value means the scheduler was driven)",
              after, *reinterpret_cast<uint32_t *>(c + 0x84));
        return 1;
    }
    HWLOG("signal-completion: no chan id 14 found");
    return 0;
}

uint32_t hw_hook_install_ring_hooks() {
    if (!gHardware) { HWLOG("ring-hook: no Hardware pointer"); return 0; }
    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);

    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        if (*reinterpret_cast<uint32_t *>(c + kChannelIdOff) != 14) continue;
        void *ring = *reinterpret_cast<void **>(c + kChannelRingOff);
        if (!ring || reinterpret_cast<uintptr_t>(ring) < kKernelHalfBase) {
            HWLOG("ring-hook: chan id 14 has no ring"); return 0;
        }
        // Capture the originals BEFORE patching, gated on page offset so a second
        // install cannot overwrite them with our own hooks (instant recursion).
        void **rvt = *reinterpret_cast<void ***>(ring);
        if (reinterpret_cast<uintptr_t>(rvt) < kKernelHalfBase) return 0;
        void *sub = rvt[kRingSubmitSlot], *gh = rvt[kRingGetHeadSlot],
             *wt  = rvt[kRingWriteTailSlot];
        if ((reinterpret_cast<uintptr_t>(sub) & 0xFFF) == kRingSubmitPageOff) {
            gAppleSdmaRingVt   = rvt;    // Apple's own table, before patch_one swaps it (drain identity)
            gOrigRingSubmit    = sub;
            gOrigRingGetHead   = gh;
            gOrigRingWriteTail = wt;
        }
        if (!patch_one(ring, gRingVt, kRingVtableSlots, kRingSubmitSlot,
                       kRingGetHeadSlot, kRingSubmitMinusGetHead, kRingSubmitPageOff,
                       reinterpret_cast<void *>(&hook_ringSubmit),
                       "AMDRTRing::submit"))
            return 0;
        patch_extra(gRingVt, kRingGetHeadSlot,
                    reinterpret_cast<void *>(&hook_ringGetHead),
                    &gOrigRingGetHead, "AMDRTRing::getHead");
        patch_extra(gRingVt, kRingWriteTailSlot,
                    reinterpret_cast<void *>(&hook_ringWriteTail),
                    &gOrigRingWriteTail, "AMDRTRing::writeTail");
        HWLOG("ring-hook: installed on chan id 14 ring %p (observation only — "
              "no rptr substitution, no doorbell kick)", ring);
        return 1;
    }
    HWLOG("ring-hook: no chan id 14 found");
    return 0;
}

static bool     gEnginesStarted { false };
static bool     gRingHooksInstalled { false };
static void   **gChanVt      { nullptr };
static void    *gOrigSubmit  { nullptr };
static uint32_t gSubmitCalls { 0 };
static bool     gInSubmit    { false };

// The top of Apple's own submit path. Enable the rings, then delegate.
// Are all SDMA rings safe to hand to Apple's own start()/enable()?
//
// This matters because Apple's AMDRTRing::enable() has NO guards of its own:
//     movl 0x30(%rbx),%ecx ... divq %rcx        #DE if the ring size is 0
//     movq 0xc8(%rbx),%rax ; movq %rsi,(%rax)   NULL deref on the tail writeback
// Our own enable path refuses on both, but startHWEngines calls Apple's enable()
// directly, where we cannot intervene. At registerChannel time the sizes are
// still 0, so "is it safe yet" has to be asked, not assumed.
static bool rings_ready_for_start() {
    if (!gHardware) return false;
    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);
    unsigned seen = 0;
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        void *ring = *reinterpret_cast<void **>(reinterpret_cast<char *>(chan) + kChannelRingOff);
        if (!ring || reinterpret_cast<uintptr_t>(ring) < kKernelHalfBase) continue;
        void **rvt = *reinterpret_cast<void ***>(ring);
        if (reinterpret_cast<uintptr_t>(rvt) < kKernelHalfBase) continue;
        const uintptr_t en   = reinterpret_cast<uintptr_t>(rvt[kRingEnableSlot]);
        const uintptr_t gate = reinterpret_cast<uintptr_t>(rvt[kRingGateSlot]);
        if (en < kKernelHalfBase || gate < kKernelHalfBase) continue;
        if ((long)(gate - en) != kRingGateMinusEnable || (en & 0xFFF) != kRingEnablePageOff)
            continue;                                      // not an SDMA ring
        char *r = reinterpret_cast<char *>(ring);
        const uint32_t size = *reinterpret_cast<uint32_t *>(r + kRingSizeOff);
        void *twb = *reinterpret_cast<void **>(r + kRingTailWbOff);
        if (size == 0) return false;                        // divq would fault
        if (!twb || reinterpret_cast<uintptr_t>(twb) < kKernelHalfBase) return false;
        seen++;
    }
    return seen > 0;
}

static uint32_t gSubmitAttributed = 0;   // Lines logged by the attribution below
// The enabled-ring count the last "enabled %u ring(s)" line printed. enable_all_rings counts
// every ring that IS enabled (enable_one_ring answers true for an already-enabled ring: `if (wasOn & 1) return true;`), so its
// answer is not "newly enabled"; the line is printed for the first 4 calls and then only when that count CHANGES. Logging only.
static uint32_t gSubmitRingsLogged = 0xFFFFFFFFu;

static uint64_t hook_submitCommandBuffer(void *self, void *info) {
    gSubmitCalls++;
    n48_wc_bump(&gN48WcGen, N48_WC_B_SDMA_SUBMIT);   // (switch 98) Apple's SDMA work (its PTEPDE packets) is submitted
    // THE LATCH'S FALSIFIER, counted at the source (M4-CONTEXT-LATCH.md): a user submission while the latch is not OPEN.
    // It must stay 0 on every enforced boot. READ-ONLY: nothing is refused here.
    if (gLatch.enforced && gLatch.state != N48_LATCH_OPEN && proc_selfpid() != 0) {
        gLatchStats.userSubsBeforeOpen++;
        if (gLatchStats.userSubsBeforeOpen <= 8u) {
            char lnm[32] = { 0 };
            proc_selfname(lnm, (int)sizeof(lnm));
            const uint64_t t = latch_now_us();
            HWLOG("ctx-latch: [up %llu.%06llu s] *** USER SUBMISSION WHILE THE LATCH IS %s *** #%llu (of at most 8 lines): "
                  "channel %p from pid %d (%s) - the invariant is FALSIFIED", t / 1000000ull, t % 1000000ull,
                  n48_latch_state_name(gLatch.state), (unsigned long long)gLatchStats.userSubsBeforeOpen, self,
                  proc_selfpid(), lnm);
        }
    }
    // 0.0.268 INSTRUMENT: who submits. Logged BEFORE delegating, because the
    // call itself may block, and bounded (rule 72: the cap is printed in the line). The channel id is
    // read at the same +0x0c the ring hooks use, only from a canonical kernel pointer.
    if (gSubmitAttributed < 128u) {
        gSubmitAttributed++;
        char nm[32] = { 0 };
        proc_selfname(nm, (int)sizeof(nm));
        uint32_t chan = 0xffffffffu;
        if (self && reinterpret_cast<uintptr_t>(self) >= kKernelHalfBase)
            chan = *reinterpret_cast<uint32_t *>(reinterpret_cast<uintptr_t>(self) + kChannelIdOff);
        HWLOG("submit-attrib #%u (of at most 128 lines): AMDHWChannel::submitCommandBuffer channel %p id %u "
              "info %p from pid %d (%s)", gSubmitCalls, self, chan, info, proc_selfpid(), nm);
    }
    if (!gInSubmit) {
        gInSubmit = true;

        // Start Apple's engines HERE, immediately before its own submit.
        //
        // Measured: the one and only submitCommandBuffer arrives at t=42.70,
        // while `accel startengines` run by hand lands at t=67.70 -- 25 s too
        // late, and nothing drives the GPU afterwards (IOAccelContext2 = 0), so
        // Apple never gets the chance to fill a ring. This hook fires just
        // before the submit, which is the last moment that still counts.
        if (!gEnginesStarted) {
            if (rings_ready_for_start()) {
                gEnginesStarted = true;
                const uint32_t db = hw_hook_start_hw_engines();
                HWLOG("submitCommandBuffer HOOK #%u: started Apple's engines, "
                      "%u ring(s) have a doorbell", gSubmitCalls, db);
            } else if (gSubmitCalls <= 4) {
                // Unconditional: "not ready" and "never asked" must not look alike.
                HWLOG("submitCommandBuffer HOOK #%u: rings not ready (a size is 0 or a "
                      "tail writeback is NULL); NOT calling startHWEngines, because "
                      "Apple's enable() would divide by zero or dereference NULL",
                      gSubmitCalls);
            }
        }

        const uint32_t newly = enable_all_rings(false);

        // Install the ring hooks HERE, not from the manual action.
        //
        // Apple's one and only submit is at t~42.6; `accel ringhooks` by hand
        // lands at t~67+, so hooks installed there would never fire -- the same
        // ordering trap that already cost cycles with registerChannel
        // and startengines. This hook runs ~0.2 ms before Apple's submit,
        // and RTRing::submit/writeTail are called by commitIndirectCommandBuffer
        // DURING that same call, so hooks installed here fire on this very one.
        //
        // Safe to do on the live path: they are observation-only (each calls
        // Apple's original, substitutes nothing, rings no doorbell), and if the
        // vtable geometry does not match, patch_one refuses and logs rather than
        // corrupting anything.
        if (!gRingHooksInstalled) {
            gRingHooksInstalled = true;
            const uint32_t rh = hw_hook_install_ring_hooks();
            HWLOG("submitCommandBuffer HOOK #%u: ring hooks %s",
                  gSubmitCalls, rh ? "installed (observation only)" : "NOT installed");
        }

        gInSubmit = false;
        if (gSubmitCalls <= 4 || newly != gSubmitRingsLogged) {   // A real change only (was: every submit)
            gSubmitRingsLogged = newly;
            HWLOG("submitCommandBuffer HOOK #%u: enabled %u ring(s), now delegating to Apple",
                  gSubmitCalls, newly);
        }
    }
    if (!gOrigSubmit) return 0;
    typedef uint64_t (*Fn)(void *, void *);
    return reinterpret_cast<Fn>(gOrigSubmit)(self, info);
}

static uint32_t gRegChanCalls = 0;

static uint64_t hook_registerChannel(void *self, void *channel) {
    typedef uint64_t (*Fn)(void *, void *);
    const uint64_t rv = reinterpret_cast<Fn>(gOrigRegisterChannel)(self, channel);

    // LOG UNCONDITIONALLY for the first few calls. 0.0.87-0.0.89 logged only
    // `if (newly)`, which means "the hook never ran" and "the hook ran and
    // enabled nothing" produced identical output -- zero lines. That is the same
    // silent-zero trap as dtrace -Z and an empty printa, and it cost a build
    // cycle. Whether this hook executes is now directly observable.
    gRegChanCalls++;
    if (gRegChanCalls <= 4) {
        void *ring = (channel && reinterpret_cast<uintptr_t>(channel) >= kKernelHalfBase)
                   ? *reinterpret_cast<void **>(reinterpret_cast<char *>(channel) + kChannelRingOff)
                   : nullptr;
        const uint32_t chanId = (channel && reinterpret_cast<uintptr_t>(channel) >= kKernelHalfBase)
                   ? *reinterpret_cast<uint32_t *>(reinterpret_cast<char *>(channel) + kChannelIdOff)
                   : 0xffffffffu;
        HWLOG("registerChannel HOOK FIRED #%u: self=%p channel=%p id=%u ring=%p (orig returned %llu)",
              gRegChanCalls, self, channel, chanId, ring, (unsigned long long)rv);
    }

    // Patch THIS channel's submitCommandBuffer while we have the pointer.
    // Capture the original first, gated on its page offset so that re-patching an
    // already-hooked channel cannot overwrite gOrigSubmit with our own hook.
    if (channel && reinterpret_cast<uintptr_t>(channel) >= kKernelHalfBase) {
        void **cvt = *reinterpret_cast<void ***>(channel);
        if (cvt && reinterpret_cast<uintptr_t>(cvt) >= kKernelHalfBase) {
            void *cand = cvt[kSubmitSlot];
            if (reinterpret_cast<uintptr_t>(cand) >= kKernelHalfBase &&
                (reinterpret_cast<uintptr_t>(cand) & 0xFFF) == kSubmitPageOff)
                gOrigSubmit = cand;
        }
        patch_one(channel, gChanVt, kChanVtableSlots, kSubmitSlot, kSubmitAnchorSlot,
                  kSubmitDeltaToAnchor, kSubmitPageOff,
                  reinterpret_cast<void *>(&hook_submitCommandBuffer),
                  "AMDDMAHWChannel::submitCommandBuffer");
    }

    if (gInRegisterChannel) return rv;          // no reentrancy through enable()
    gInRegisterChannel = true;
    const uint32_t newly = enable_all_rings(false);
    gInRegisterChannel = false;
    if (newly)
        HWLOG("registerChannel: %u SDMA ring(s) enabled inside the submit window "
              "(call #%u)", newly, gRegChanCalls);
    return rv;
}

// ---------------------------------------------------------------------------
// `faultclear` (40) and `vmstate` (41).
//
// GCVM_L2_PROTECTION_FAULT_STATUS is FIRST-FAULT LATCHED: with
// GCVM_L2_PROTECTION_FAULT_CNTL.ALLOW_SUBSEQUENT_UPDATES (bit 1) clear — which
// is how gmc_set_fault_enable_default leaves it — the register keeps the FIRST
// fault since the last clear and ignores everything after. Every status word in
// was therefore read without knowing which dispatch produced it.
// `faultclear` pulses bit 0 (Linux gmc_v12_0_process_interrupt's
// WREG32_P(cntl, 1, ~1)) so the next read belongs to the next run, and prints
// what it threw away. `vmstate` reads — and only reads — Apple's CONTEXT2
// registers, the latched status, and three entries of Apple's own page-table
// arena through the MM_INDEX window, decoded.
//
// Both are read-mostly diagnostics: `faultclear` writes exactly one register
// (twice, to the same value it read plus/minus bit 0) and `vmstate` writes
// nothing at all.
// ---------------------------------------------------------------------------
static const char *walker_error_name(uint32_t status) {
    return amdgpu::gmc_walker_error_name((status >> 1) & 7u);
}

static void log_fault_status(const char *tag, uint32_t gcBase) {
    const uint32_t lo  = navi48_reg_read32(gcBase + 0x15d0);
    const uint32_t hi  = navi48_reg_read32(gcBase + 0x15d1);
    const uint32_t alo = navi48_reg_read32(gcBase + 0x15d2);
    const uint32_t ahi = navi48_reg_read32(gcBase + 0x15d3);
    HWLOG("vm-fault %s: STATUS_LO32 (dw %#x) = %#010x HI32 = %#010x | more=%u "
          "walker=%u (%s) perm=%#x mapping=%u cid=%u rw=%s vmid=%u ; ADDR %#010x:%#010x "
          "(VA %#llx)",
          tag, gcBase + 0x15d0, lo, hi, lo & 1u, (lo >> 1) & 7u,
          walker_error_name(lo), (lo >> 4) & 0xfu, (lo >> 8) & 1u,
          (lo >> 9) & 0x1ffu, ((lo >> 18) & 1u) ? "write" : "read",
          (lo >> 20) & 0xfu, ahi, alo,
          (unsigned long long)(((uint64_t)ahi << 32 | alo) << 12));
}

uint32_t hw_hook_vm_fault_clear() {
    const uint32_t gcBase = navi48_gc_base();
    if (gcBase == 0) { HWLOG("faultclear: GC base unresolved - REFUSING"); return 0; }
    log_fault_status("BEFORE (the latched first fault, about to be discarded)", gcBase);
    if (!navi48_vm_fault_clear()) {
        HWLOG("faultclear: the GMC context is not ready - REFUSING (nothing written)");
        return 0;
    }
    log_fault_status("AFTER (0 here means the next fault will be the next run's)", gcBase);
    const uint32_t lo = navi48_reg_read32(gcBase + 0x15d0);
    return (lo == 0) ? 1u : 2u;     // 1 = cleared, 2 = a fault re-latched at once
}

// One 64-bit page-table entry, decoded BOTH ways so the log says which encoding
// the arena is actually in right now.
static void log_arena_entry(const char *what, uint64_t vramOff, uint64_t e) {
    HWLOG("vmstate: %s @ vram+%#llx = %#018llx | gfx12: P=%u BFS=%u MTYPE=%u "
          "addr=%#llx valid=%u sys=%u rwx=%u%u%u frag=%u | gfx10 would read: "
          "BFS=%u TF=%u MTYPE=%u",
          what, (unsigned long long)vramOff, (unsigned long long)e,
          (unsigned)((e >> 63) & 1), (unsigned)((e >> 58) & 0x1f),
          (unsigned)((e >> 54) & 3), (unsigned long long)(e & 0x0000FFFFFFFFF000ull),
          (unsigned)(e & 1), (unsigned)((e >> 1) & 1),
          (unsigned)((e >> 4) & 1), (unsigned)((e >> 5) & 1), (unsigned)((e >> 6) & 1),
          (unsigned)((e >> 7) & 0x1f),
          (unsigned)((e >> 59) & 0x1f), (unsigned)((e >> 56) & 1),
          (unsigned)((e >> 48) & 3));
}

uint32_t hw_hook_vm_arena_state() {
    const uint32_t gcBase = navi48_gc_base();
    if (gcBase == 0) { HWLOG("vmstate: GC base unresolved - REFUSING"); return 0; }
    uint64_t fbStart = 0, vramSize = 0;
    if (!navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("vmstate: VRAM aperture unknown - REFUSING"); return 0;
    }
    const uint64_t arenaTop = vramSize - amdgpu::kVramHiTailReserve;
    const uint64_t arenaBot = arenaTop - kAppleArenaSize;

    // CONTEXT2 = VMID 2 = Apple's blit VM. CONTEXT0_CNTL is ip 0x1624 and the
    // per-context stride is 1 for CNTL, 2 for the address registers
    // (HubContext::ctx_distance / ctx_addr_distance), so CONTEXT2 is +2 / +4.
    const uint32_t cntl   = navi48_reg_read32(gcBase + 0x1626);
    const uint32_t baseLo = navi48_reg_read32(gcBase + 0x1693);
    const uint32_t baseHi = navi48_reg_read32(gcBase + 0x1694);
    const uint32_t stLo   = navi48_reg_read32(gcBase + 0x16b3);
    const uint32_t enLo   = navi48_reg_read32(gcBase + 0x16d3);
    HWLOG("vmstate: GCVM_CONTEXT2 (VMID 2, Apple's blit VM) CNTL (dw %#x) = %#010x "
          "-> enable=%u DEPTH=%u BLOCK_SIZE=%u retry=%u (Apple wants 0x03fffd73 = "
          "DEPTH 1 / BLOCK 7); BASE (dw %#x) = %#010x:%#010x (valid bit %u); "
          "START = %#010x END = %#010x",
          gcBase + 0x1626, cntl, cntl & 1u, (cntl >> 1) & 3u, (cntl >> 4) & 0xfu,
          (cntl >> 8) & 1u, gcBase + 0x1693, baseHi, baseLo, baseLo & 1u, stLo, enLo);

    // Apple's arena, read through MM_INDEX — the GPU's own view, not a CPU copy.
    // Offsets are Apple's geometry: root at +0, the L1 block at +0x1000 (entry
    // 0xa at +0x1050, the one the blit IB at VA 0x4000a0000 walks through), and
    // the 16-entry sub-tables from +0x9000 (index 0xa -> +0x9500).
    struct { const char *what; uint64_t off; } probes[] = {
        { "root PDE[0]",                     0x0000 },
        { "L1[0xa] (-> the blit IB's page)", 0x1050 },
        { "sub-table 0xa entry 0",           0x9500 },
        { "sub-table 0xa entry 1",           0x9508 },
    };
    uint32_t gfx12Looking = 0;
    for (const auto &p : probes) {
        uint32_t dw[2] = { 0, 0 };
        if (!navi48_vram_read_mm(arenaBot + p.off, dw, 2)) {
            HWLOG("vmstate: cannot read vram+%#llx",
                  (unsigned long long)(arenaBot + p.off));
            continue;
        }
        const uint64_t e = ((uint64_t)dw[1] << 32) | dw[0];
        log_arena_entry(p.what, arenaBot + p.off, e);
        // "gfx12-encoded" = a leaf with P set, the gfx12 root PDE (BFS 4 at
        // 62:58 and P clear), or a bare-VALID directory pointer.
        if ((e >> 63) & 1) gfx12Looking++;
        else if ((e & 1) && ((e >> 58) & 0x1f) == 4) gfx12Looking++;
        else if ((e & 0xFFFFFFFF00000000ull) == 0 && (e & 1)) gfx12Looking++;
    }
    log_fault_status("LATCHED", gcBase);
    HWLOG("vmstate: arena [%#llx..%#llx); %u of %u probed entries read as gfx12 "
          "encoding", (unsigned long long)arenaBot, (unsigned long long)arenaTop,
          gfx12Looking, (unsigned)(sizeof(probes) / sizeof(probes[0])));
    return gfx12Looking + 1u;   // never 0 on success: 0 means REFUSED
}


// ---------------------------------------------------------------------------
// `vmib` (42). READ-ONLY, and it writes nothing anywhere.
//
//: Apple's blit command buffer is an INDIRECT_BUFFER in frame 2 of Apple's
// GFX ring — ring dwords 0xad..0xb0 read c0023f00 000a0000 00000004 02000080,
// i.e. base VA 0x4000a0000 under VMID 2, 0x80 dwords. After our page-table
// translation the CP fetched it without faulting and parked inside it
// (CP_RB0_RPTR 0xb1). What is IN that buffer has never been read.
//
// `vmstate` (41) probes three FIXED arena offsets. `vmib` instead SOFTWARE-WALKS
// Apple's VMID-2 table for an arbitrary VA: root -> L1 -> 16-entry sub-table,
// every entry decoded, then reads the page the walk lands on and decodes it as
// PM4. When the final entry has SYSTEM set the page is HOST physical (the run-22
// walk ended at 0x8000000732be0077 -> host page 0x732be0000), so it is reached
// with an IOMemoryDescriptor over that physical address, mapped kIODirectionIn,
// both the map and the descriptor released again. When SYSTEM is clear the page
// is in VRAM and is read through the MM_INDEX window instead.
// ---------------------------------------------------------------------------
static const char *vmib_pm4_opname(uint32_t op) {
    switch (op) {
    case 0x10: return "NOP";
    case 0x11: return "SET_BASE";
    case 0x12: return "CLEAR_STATE";
    case 0x13: return "INDEX_BUFFER_SIZE";
    case 0x15: return "DISPATCH_DIRECT";
    case 0x16: return "DISPATCH_INDIRECT";
    case 0x17: return "INDIRECT_BUFFER_END";   // Mesa r600d.h:41 (the PFP's IB-end marker,)
    case 0x1E: return "SET_PREDICATION";
    case 0x22: return "COND_EXEC";
    case 0x23: return "PRED_EXEC";
    case 0x24: return "DRAW_INDIRECT";
    case 0x27: return "DRAW_INDEX_2";
    case 0x28: return "CONTEXT_CONTROL";
    case 0x2A: return "INDEX_TYPE";
    case 0x2D: return "DRAW_INDEX_AUTO";
    case 0x2F: return "NUM_INSTANCES";
    case 0x36: return "WRITE_DATA(alt)";
    case 0x37: return "WRITE_DATA";
    case 0x3C: return "WAIT_REG_MEM";
    case 0x3F: return "INDIRECT_BUFFER";
    case 0x40: return "COPY_DATA";
    case 0x42: return "PFP_SYNC_ME";
    case 0x43: return "SURFACE_SYNC";
    case 0x44: return "ME_INITIALIZE";
    case 0x45: return "COND_WRITE";
    case 0x46: return "EVENT_WRITE";
    case 0x47: return "EVENT_WRITE_EOP";
    case 0x49: return "RELEASE_MEM";
    case 0x4C: return "PREAMBLE_CNTL";
    case 0x50: return "DMA_DATA";
    case 0x58: return "ACQUIRE_MEM";
    case 0x5C: return "REWIND";
    case 0x60: return "LOAD_CONFIG_REG";
    case 0x61: return "LOAD_CONTEXT_REG";
    case 0x62: return "LOAD_SH_REG";
    case 0x63: return "LOAD_UCONFIG_REG";
    case 0x64: return "LOAD_CONTEXT_REG_INDEX";
    case 0x65: return "LOAD_SH_REG_INDEX";
    case 0x68: return "SET_CONFIG_REG";
    case 0x69: return "SET_CONTEXT_REG";
    case 0x6A: return "SET_CONTEXT_REG_INDEX";
    case 0x73: return "SET_SH_REG_INDEX";
    case 0x76: return "SET_SH_REG";
    case 0x77: return "SET_SH_REG_OFFSET";
    case 0x78: return "SET_QUEUE_REG";
    case 0x79: return "SET_UCONFIG_REG";
    case 0x7A: return "SET_UCONFIG_REG_INDEX";
    case 0xA2: return "MAP_QUEUES";
    default:   return nullptr;
    }
}

// Decode one 64-bit gfx12 page-table entry into the log. `depth` names the
// level so a three-line walk reads top to bottom.
static void vmib_log_entry(const char *level, uint64_t at, uint64_t e) {
    HWLOG("vmib: %-22s @ %#014llx = %#018llx | P=%u BFS=%u MTYPE=%u "
          "addr=%#llx V=%u SYS=%u X=%u R=%u W=%u frag=%u",
          level, (unsigned long long)at, (unsigned long long)e,
          (unsigned)((e >> 63) & 1), (unsigned)((e >> 58) & 0x1f),
          (unsigned)((e >> 54) & 3), (unsigned long long)(e & 0x0000FFFFFFFFF000ull),
          (unsigned)(e & 1), (unsigned)((e >> 1) & 1),
          (unsigned)((e >> 4) & 1), (unsigned)((e >> 5) & 1),
          (unsigned)((e >> 6) & 1), (unsigned)((e >> 7) & 0x1f));
}

// Entry address fields and the CONTEXT2 BASE register may be expressed either
// as 0-based VRAM offsets or as MC addresses inside the FB aperture. Normalise
// to the 0-based offset navi48_vram_read_mm wants, and say which it was.
static uint64_t vmib_to_vram_off(uint64_t addr, uint64_t fbStart, uint64_t vramSize,
                                 bool &okOut) {
    uint64_t off = addr;
    if (fbStart && addr >= fbStart) off = addr - fbStart;
    okOut = (off + 0x1000ull) <= vramSize;
    return off;
}

// 0x80 dwords, 8 per line, plus the PM4 walk. `src` is a CPU-readable copy.
static void vmib_dump_and_decode(const uint32_t *src, uint32_t n) {
    for (uint32_t i = 0; i < n; i += 8) {
        const uint32_t k = (n - i < 8) ? (n - i) : 8;
        uint32_t d[8] = { 0 };
        for (uint32_t j = 0; j < k; j++) d[j] = src[i + j];
        HWLOG("vmib: ib[%03x] %08x %08x %08x %08x %08x %08x %08x %08x",
              i, d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
    }
    uint32_t i = 0;
    while (i < n) {
        const uint32_t h = src[i];
        const uint32_t type = (h >> 30) & 3u;
        if (type == 2) {                      // TYPE2 = one-dword filler NOP
            HWLOG("vmib: pm4[%03x] TYPE2 filler", i);
            i++;
            continue;
        }
        if (type != 3) {
            HWLOG("vmib: pm4[%03x] header %08x is TYPE%u (not TYPE3) — stopping "
                  "the decode here", i, h, type);
            break;
        }
        const uint32_t op    = (h >> 8) & 0xffu;
        const uint32_t count = (h >> 16) & 0x3fffu;
        const uint32_t len   = count + 2u;    // header + count + 1 body dwords
        const char *nm = vmib_pm4_opname(op);
        const uint32_t b0 = (i + 1 < n) ? src[i + 1] : 0;
        const uint32_t b1 = (i + 2 < n) ? src[i + 2] : 0;
        const uint32_t b2 = (i + 3 < n) ? src[i + 3] : 0;
        if (op == 0x68 || op == 0x69 || op == 0x76 || op == 0x79) {
            // Register-write packets: body[0] bits 15:0 is the offset from the
            // block's PM4 base, and `count` registers follow. Print the ABSOLUTE
            // gfx1x register dword so the offsets can be matched against
            // gc_12_0_0_offset.h by eye.
            const uint32_t base = (op == 0x68) ? 0x2000u : (op == 0x69) ? 0xa000u
                                : (op == 0x76) ? 0x2c00u : 0xc000u;
            const uint32_t roff = b0 & 0xffffu;
            HWLOG("vmib: pm4[%03x] %-20s len=%u regs=%u first=%#x (abs %#x) "
                  "values %08x %08x",
                  i, nm ? nm : "SET_?_REG", len, count, roff, base + roff, b1, b2);
        } else if (op == 0x3f) {
            HWLOG("vmib: pm4[%03x] %-20s len=%u -> VA %#llx size=%u vmid=%u "
                  "(a NESTED IB)", i, "INDIRECT_BUFFER", len,
                  (unsigned long long)(((uint64_t)b1 << 32) | (b0 & ~3u)),
                  b2 & 0xfffffu, (b2 >> 24) & 0xfu);
        } else if (nm) {
            HWLOG("vmib: pm4[%03x] %-20s len=%u body %08x %08x %08x",
                  i, nm, len, b0, b1, b2);
        } else {
            HWLOG("vmib: pm4[%03x] opcode %#04x (UNKNOWN)  len=%u body %08x %08x %08x",
                  i, op, len, b0, b1, b2);
        }
        if (len == 0 || i + len > n) {
            HWLOG("vmib: pm4[%03x] packet runs past the %u-dword window — stopping",
                  i, n);
            break;
        }
        i += len;
    }
}

// `vmpage` (47) shares this walk. `scan` null: vmib's 0x80-dword dump from
// the VA's page offset plus the PM4 decode, exactly as before. `scan` non-null: the
// WHOLE 4 KiB page from offset 0, handed to vm_page_scan_decode instead.
struct VmPageScan { uint64_t v[13]; };
static void vm_page_scan_decode(const uint32_t *pg, uint64_t pageBase, bool isSystem,
                                VmPageScan *scan);

static uint32_t vm_ib_dump_impl(uint64_t vaIn, uint64_t *outPhys, uint32_t *outFirstDword,
                                uint32_t *outCpStat, VmPageScan *scan) {
    if (outPhys) *outPhys = 0;
    if (outFirstDword) *outFirstDword = 0;
    if (outCpStat) *outCpStat = 0;

    const uint32_t gcBase = navi48_gc_base();
    if (gcBase == 0) { HWLOG("vmib: GC base unresolved - REFUSING"); return 0; }
    uint64_t fbStart = 0, vramSize = 0;
    if (!navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("vmib: VRAM aperture unknown - REFUSING"); return 0;
    }
    const uint64_t va = vaIn ? vaIn : 0x4000a0000ull;   //'s blit IB

    // --- (3) engine state first, so it is in the log even if the walk refuses.
    // BASE_IDX 0: CP_STAT 0x0f40, GRBM_STATUS 0x0da4, CP_RB0_RPTR 0x0f60,
    // CP_IB{1,2}_BUFFER_COUNT 0x1e08/0x1e09 (gc_12_0_0_offset.h).
    const uint32_t cpStat  = navi48_reg_read32(gcBase + 0x0f40);
    const uint32_t grbm    = navi48_reg_read32(gcBase + 0x0da4);
    const uint32_t rbRptr  = navi48_reg_read32(gcBase + 0x0f60);
    const uint32_t ib1Cnt  = navi48_reg_read32(gcBase + 0x1e08);
    const uint32_t ib2Cnt  = navi48_reg_read32(gcBase + 0x1e09);
    if (outCpStat) *outCpStat = cpStat;
    HWLOG("vmib: CP_STAT (dw %#x) = %#010x ; GRBM_STATUS (dw %#x) = %#010x "
          "(GUI_ACTIVE=%u CP_BUSY=%u ME0PIPE0=%u) ; CP_RB0_RPTR (dw %#x) = %#010x ; "
          "CP_IB1/IB2_BUFFER_COUNT = %#x / %#x",
          gcBase + 0x0f40, cpStat, gcBase + 0x0da4, grbm,
          (grbm >> 31) & 1u, (grbm >> 29) & 1u, (grbm >> 27) & 1u,
          gcBase + 0x0f60, rbRptr, ib1Cnt, ib2Cnt);

    // The CP IB pointers are BASE_IDX **1**, not 0 — CP_IB1_BASE_LO is 0x20cc
    // with CP_IB1_BASE_LO_BASE_IDX 1 in gc_12_0_0_offset.h, so gcBase + 0x20cc
    // would be the wrong register entirely. gfx12 has no regCP_ME_IB* at all
    // (the header carries only CP_PFP_IB_CONTROL on the PFP side).
    const uint32_t gc1 = navi48_gc_base_seg(1);
    if (gc1 == 0) {
        HWLOG("vmib: GC BASE_IDX 1 unresolved - the CP IB registers are NOT read");
    } else {
        const uint32_t ib1Lo  = navi48_reg_read32(gc1 + 0x20cc);
        const uint32_t ib1Hi  = navi48_reg_read32(gc1 + 0x20cd);
        const uint32_t ib1Sz  = navi48_reg_read32(gc1 + 0x20ce);
        const uint32_t ib2Lo  = navi48_reg_read32(gc1 + 0x20cf);
        const uint32_t ib2Hi  = navi48_reg_read32(gc1 + 0x20d0);
        const uint32_t ib2Sz  = navi48_reg_read32(gc1 + 0x20d1);
        const uint32_t ib1Cmd = navi48_reg_read32(gc1 + 0x20c0);
        const uint32_t ib2Cmd = navi48_reg_read32(gc1 + 0x20c1);
        const uint32_t ib1Off = navi48_reg_read32(gc1 + 0x2092);
        const uint32_t ib2Off = navi48_reg_read32(gc1 + 0x2093);
        const uint32_t pfpCtl = navi48_reg_read32(gc1 + 0x208d);
        HWLOG("vmib: CP_IB1_BASE (dw %#x) = %#010x:%#010x BUFSZ=%#x CMD_BUFSZ=%#x "
              "OFFSET=%#x -> VA %#llx",
              gc1 + 0x20cc, ib1Hi, ib1Lo, ib1Sz, ib1Cmd, ib1Off,
              (unsigned long long)(((uint64_t)ib1Hi << 32) | ib1Lo));
        HWLOG("vmib: CP_IB2_BASE (dw %#x) = %#010x:%#010x BUFSZ=%#x CMD_BUFSZ=%#x "
              "OFFSET=%#x -> VA %#llx ; CP_PFP_IB_CONTROL (dw %#x) = %#010x",
              gc1 + 0x20cf, ib2Hi, ib2Lo, ib2Sz, ib2Cmd, ib2Off,
              (unsigned long long)(((uint64_t)ib2Hi << 32) | ib2Lo),
              gc1 + 0x208d, pfpCtl);
    }

    // The walk below is through CONTEXT2 - whoever holds VMID 2 (hp3: the draw client,). The same VA
    // is first resolved through WINDOWSERVER'S OWN root, selected by owner, and printed as its own line. Read-only.
    ws_vmib_line(va);

    // --- (1) the software walk of Apple's VMID-2 table (CONTEXT2: NOT necessarily WindowServer's).
    const uint32_t baseLo = navi48_reg_read32(gcBase + 0x1693);
    const uint32_t baseHi = navi48_reg_read32(gcBase + 0x1694);
    const uint32_t stLo   = navi48_reg_read32(gcBase + 0x16b3);
    const uint32_t stHi   = navi48_reg_read32(gcBase + 0x16b4);
    const uint64_t rootRaw  = ((uint64_t)baseHi << 32) | baseLo;
    const uint64_t rootAddr = rootRaw & 0x0000FFFFFFFFF000ull;
    const uint64_t startVa  = (((uint64_t)stHi << 32) | stLo) << 12;
    if (va < startVa) {
        HWLOG("vmib: VA %#llx is BELOW CONTEXT2 START %#llx - REFUSING",
              (unsigned long long)va, (unsigned long long)startVa);
        return 0;
    }
    const uint32_t rootIdx = (uint32_t)((va - startVa) >> 28);
    const uint32_t l1Idx   = (uint32_t)((va >> 16) & 0xfffu);
    const uint32_t subIdx  = (uint32_t)((va >> 12) & 0xfu);
    HWLOG("vmib: VA %#llx ; CONTEXT2 BASE (dw %#x) = %#010x:%#010x -> root %#llx ; "
          "START (dw %#x) = %#llx ; indices root[%u] L1[%#x] sub[%u]",
          (unsigned long long)va, gcBase + 0x1693, baseHi, baseLo,
          (unsigned long long)rootAddr, gcBase + 0x16b3,
          (unsigned long long)startVa, rootIdx, l1Idx, subIdx);

    bool ok = false;
    uint32_t dw[2] = { 0, 0 };

    const uint64_t rootOff = vmib_to_vram_off(rootAddr, fbStart, vramSize, ok);
    if (!ok) { HWLOG("vmib: root %#llx is outside VRAM - REFUSING",
                     (unsigned long long)rootAddr); return 0; }
    const uint64_t rootEntOff = rootOff + (uint64_t)rootIdx * 8u;
    if (!navi48_vram_read_mm(rootEntOff, dw, 2)) {
        HWLOG("vmib: cannot read root entry at vram+%#llx - REFUSING",
              (unsigned long long)rootEntOff); return 0;
    }
    const uint64_t rootEnt = ((uint64_t)dw[1] << 32) | dw[0];
    vmib_log_entry("root PDE", rootEntOff, rootEnt);
    if (!(rootEnt & 1ull)) {
        HWLOG("vmib: root entry is NOT VALID - the walk stops here"); return 1;
    }

    const uint64_t l1Base = vmib_to_vram_off(rootEnt & 0x0000FFFFFFFFF000ull,
                                             fbStart, vramSize, ok);
    if (!ok) { HWLOG("vmib: L1 block outside VRAM - REFUSING"); return 1; }
    const uint64_t l1EntOff = l1Base + (uint64_t)l1Idx * 8u;
    if (!navi48_vram_read_mm(l1EntOff, dw, 2)) {
        HWLOG("vmib: cannot read L1 entry at vram+%#llx - REFUSING",
              (unsigned long long)l1EntOff); return 1;
    }
    const uint64_t l1Ent = ((uint64_t)dw[1] << 32) | dw[0];
    vmib_log_entry("L1 entry", l1EntOff, l1Ent);
    if (!(l1Ent & 1ull)) {
        HWLOG("vmib: L1 entry is NOT VALID - the walk stops here"); return 2;
    }

    // P (bit 63) clear on a directory entry = still a pointer, so one more level
    // (Apple's 16-entry sub-table). P set = a 64 KiB leaf right here.
    uint64_t leaf = 0, leafAt = 0;
    bool viaSubTable = false;
    if ((l1Ent >> 63) & 1ull) {
        leaf = l1Ent; leafAt = l1EntOff;
        HWLOG("vmib: L1 entry has P set - it is a 64 KiB LEAF, no sub-table");
    } else {
        const uint64_t subBase = vmib_to_vram_off(l1Ent & 0x0000FFFFFFFFFF80ull   /* 0.0.195: sub-tables are 128-byte aligned (32 per page); keep bits 11:7 */,
                                                  fbStart, vramSize, ok);
        if (!ok) { HWLOG("vmib: sub-table outside VRAM - REFUSING"); return 2; }
        leafAt = subBase + (uint64_t)subIdx * 8u;
        if (!navi48_vram_read_mm(leafAt, dw, 2)) {
            HWLOG("vmib: cannot read sub-table entry at vram+%#llx - REFUSING",
                  (unsigned long long)leafAt); return 2;
        }
        leaf = ((uint64_t)dw[1] << 32) | dw[0];
        viaSubTable = true;
        vmib_log_entry("sub-table PTE", leafAt, leaf);
    }
    if (!(leaf & 1ull)) {
        HWLOG("vmib: the leaf entry is NOT VALID - nothing to read"); return 3;
    }

    const uint64_t leafAddr = leaf & 0x0000FFFFFFFFF000ull;
    const bool isSystem = ((leaf >> 1) & 1ull) != 0;
    // A 64 KiB leaf covers the low 16 bits of the VA; a 4 KiB PTE only the low 12.
    uint64_t pageBase = viaSubTable ? leafAddr
                                          : ((leafAddr + (va & 0xf000ull)) & ~0xfffull);
    const uint32_t offInPage = (uint32_t)(va & 0xfffu);
    if (outPhys) *outPhys = pageBase;
    HWLOG("vmib: VA %#llx -> %s page %#llx + %#x (leaf %#018llx, %s)",
          (unsigned long long)va, isSystem ? "HOST-PHYSICAL" : "VRAM",
          (unsigned long long)pageBase, offInPage, (unsigned long long)leaf,
          isSystem ? "SYSTEM bit SET - system memory"
                   : "SYSTEM bit CLEAR - device VRAM");

    // --- (2) read the page. vmib: 0x80 dwords from the VA's offset, clamped to the
    // end of the 4 KiB page. vmpage (0.0.206, scan): all 0x400 dwords from offset 0.
    const uint32_t startOff = scan ? 0u : offInPage;
    uint32_t want = scan ? 0x400u : 0x80u;
    if (!scan && offInPage + want * 4u > 4096u) {
        want = (4096u - offInPage) / 4u;
        HWLOG("vmib: only %u dwords fit before the page boundary - clamping", want);
    }
    static uint32_t sBuf[0x400];
    for (uint32_t i = 0; i < 0x400; i++) sBuf[i] = 0;
    bool got = false;

    static bool sVtdLogged;
    if (isSystem && vtd_refuse("vmib", sVtdLogged, pageBase)) {
        // got stays false
    } else if (isSystem) {
        IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
            (IOPhysicalAddress)pageBase, (IOByteCount)4096, kIODirectionIn);
        if (!md) {
            HWLOG("vmib: withPhysicalAddress(%#llx, 0x1000) failed",
                  (unsigned long long)pageBase);
        } else {
            if (md->prepare(kIODirectionIn) == kIOReturnSuccess) {
                IOMemoryMap *map = md->map();
                if (map) {
                    const volatile uint32_t *src = reinterpret_cast<const volatile uint32_t *>(
                        map->getVirtualAddress() + startOff);
                    if (src) {
                        for (uint32_t i = 0; i < want; i++) sBuf[i] = src[i];
                        got = true;
                    }
                    map->release();
                } else {
                    HWLOG("vmib: map() of the host page failed");
                }
                md->complete(kIODirectionIn);
            } else {
                HWLOG("vmib: prepare() of the host page failed");
            }
            md->release();
        }
    } else {
        bool inRange = false;
        const uint64_t off = vmib_to_vram_off(pageBase, fbStart, vramSize, inRange);
        if (!inRange) {
            HWLOG("vmib: VRAM page %#llx is outside the aperture",
                  (unsigned long long)pageBase);
        } else {
            got = true;
            for (uint32_t i = 0; i < want && got; i += 64) {
                const uint32_t k = (want - i < 64) ? (want - i) : 64;
                got = navi48_vram_read_mm(off + startOff + (uint64_t)i * 4, &sBuf[i], k);
            }
            if (!got) HWLOG("vmib: MM_INDEX read of the VRAM page failed");
        }
    }
    if (!got) return 4;
    if (outFirstDword) *outFirstDword = sBuf[0];
    if (scan) {
        HWLOG("vmpage: %u dwords from %s %#llx (the whole page from offset 0) — first dword %08x",
              want, isSystem ? "host page" : "vram", (unsigned long long)pageBase, sBuf[0]);
        vm_page_scan_decode(sBuf, pageBase, isSystem, scan);
        return isSystem ? 6u : 5u;
    }
    HWLOG("vmib: %u dwords from %s %#llx+%#x — first dword %08x",
          want, isSystem ? "host page" : "vram", (unsigned long long)pageBase,
          offInPage, sBuf[0]);
    vmib_dump_and_decode(sBuf, want);
    return isSystem ? 6u : 5u;
}

uint32_t hw_hook_vm_ib_dump(uint64_t vaIn, uint64_t *outPhys, uint32_t *outFirstDword,
                            uint32_t *outCpStat) {
    return vm_ib_dump_impl(vaIn, outPhys, outFirstDword, outCpStat, nullptr);
}

// ---------------------------------------------------------------------------
// `vmroots` (52). READ-ONLY; it writes nothing, in Apple's page tables
// or anywhere else.
//
// THE QUESTION (notes 388 sub-questions 1-3, and notes/M3-APPLE-MAPPED-MEMORY.md
// section 7). Giving a kext-owned GE ring region a VA the geometry engine can
// resolve means owning a MAPPING in Apple's own VMID-2 table. The minimal form is
// ONE root PDE pointing at kext-owned lower levels - and that rests on three facts
// none of which has ever been read on a live boot:
//
//   (1) WHICH root indices are valid. `xlatregs` re-encodes exactly one root PDE
//       per boot in every run measured (r72:2459, r76:2470, r78:2411). That is
//       consistent with "only root[0]" but does not prove it: it counts the entries
//       Apple WRITES through SDMA, not the entries that are VALID in the table.
//   (2) Whether that set changes across a client's life.
//   (3) Whether a SECOND client gets a SECOND root table. AMDHWVMM::createVMContext
//       takes an AMDAccelTask* and IOAccelShared2::init takes a Mach task*, so the
//       VM context is per client process; but "therefore a different CONTEXT2 BASE
//       per client" is a PREDICTION, and this verb is the read that settles it.
//
// It answers all three, plus the reserved-tail arithmetic a VRAM-backed ring region
// needs, and it does so WITHOUT depending on the takeover: Apple builds its
// VM-context register writes into its own SDMA rings whether or not our hardware
// ever executes them, so the ring scan below sees every context this boot has set
// up - including one whose frames never ran. The live registers are read too, and
// the two are printed side by side precisely because they can disagree.
//
// Nothing here writes: no PTEPDE conversion, no write-back to any IB, no
// navi48_vram_write_mm, no reservation taken. The carve it prints is PROPOSED.
// ---------------------------------------------------------------------------

// GCVM_CONTEXTn page-table registers as gfx12 absolute dwords (BASE_IDX 0).
// DERIVED, then cross-checked at compile time against the two numbers this file
// already proves on hardware: kGcvmCtx2PtBaseLo (0x1693, the register xlatregs ORs
// the VALID bit into) and section 303's CONTEXT0 BASE 0x168f. The per-context
// stride is 2 for the address registers and 1 for CNTL (HubContext::ctx_distance /
// ctx_addr_distance), so CONTEXT2 = CONTEXT0 + 2 contexts x 2 dwords.
static constexpr uint32_t kGcvmCtxCntl0    = 0x1624;   // CONTEXT0_CNTL
static constexpr uint32_t kGcvmCtxBaseLo0  = 0x168f;   // CONTEXT0_PAGE_TABLE_BASE_ADDR_LO32
static constexpr uint32_t kGcvmCtxStartLo0 = 0x16af;   // CONTEXT0_PAGE_TABLE_START_ADDR_LO32
static constexpr uint32_t kGcvmCtxEndLo0   = 0x16cf;   // CONTEXT0_PAGE_TABLE_END_ADDR_LO32
static_assert(kGcvmCtxBaseLo0 + 4u == kGcvmCtx2PtBaseLo,
              "CONTEXT2 page-table base must be CONTEXT0's + 2 contexts x 2 dwords");
static_assert(kGcvmCtxStartLo0 + 4u == 0x16b3u, "CONTEXT2 START must match vmstate's 0x16b3");
static_assert(kGcvmCtxEndLo0 + 4u == 0x16d3u,   "CONTEXT2 END must match vmstate's 0x16d3");

// Caps are part of the query (rule 72): every one of these is logged with its count.
static constexpr uint32_t kVmRootMaxEntries = 512;   // 128 GiB window / 256 MiB per root entry = one 4 KiB page
static constexpr uint32_t kVmRootPrintCap   = 32;    // valid entries printed per table
static constexpr uint32_t kVmRootMaxObs     = 192;   // CONTEXT base writes recorded
static constexpr uint32_t kVmRootObsPrint   = 48;
static constexpr uint32_t kVmRootMaxTables  = 6;     // distinct root tables dumped
static uint32_t gVmRootBuf[kVmRootMaxEntries * 2];

struct VmRootObs {
    uint64_t ib;
    uint32_t value, chan, dwIdx, ctx;
    bool     isHi, converted;
};
static VmRootObs gVmRootObs[kVmRootMaxObs];

// Dump ONE root table: `nEntries` 8-byte entries read through the MM window in
// 64-dword batches (rule 81), every VALID entry logged with the 256 MiB VA range it
// covers, and counts that add up (rule 72). Returns the number of valid entries + 1;
// 0 means the table could not be read.
static uint32_t vmroot_dump_one(uint64_t rootAddr, uint64_t startVa, uint32_t nEntries,
                                uint64_t fbStart, uint64_t vramSize, const char *why,
                                uint64_t *outMaskLo, uint32_t *outHighestFree,
                                uint32_t *outValid) {
    if (outMaskLo) *outMaskLo = 0;
    if (outHighestFree) *outHighestFree = 0;
    if (outValid) *outValid = 0;
    if (nEntries == 0 || nEntries > kVmRootMaxEntries) nEntries = kVmRootMaxEntries;
    bool ok = false;
    const uint64_t rootOff = vmib_to_vram_off(rootAddr, fbStart, vramSize, ok);
    if (!ok) {
        HWLOG("vmroots: %s root %#llx is outside VRAM - NOT dumped", why,
              (unsigned long long)rootAddr);
        return 0;
    }
    const uint32_t wantDw = nEntries * 2u;
    for (uint32_t i = 0; i < wantDw; i += 64) {
        const uint32_t k = (wantDw - i < 64u) ? (wantDw - i) : 64u;
        if (!navi48_vram_read_mm(rootOff + (uint64_t)i * 4u, &gVmRootBuf[i], k)) {
            HWLOG("vmroots: %s MM-window read of root %#llx failed at dword %u of %u - "
                  "REFUSING this table", why, (unsigned long long)rootAddr, i, wantDw);
            return 0;
        }
    }
    uint32_t valid = 0, invalid = 0, nonZeroInvalid = 0, printed = 0, highestFree = 0;
    bool haveFree = false;
    uint64_t maskLo = 0;
    for (uint32_t idx = 0; idx < nEntries; idx++) {
        const uint64_t e = ((uint64_t)gVmRootBuf[idx * 2 + 1] << 32) | gVmRootBuf[idx * 2];
        if (e & 1ull) {
            valid++;
            if (idx < 64) maskLo |= (1ull << idx);
            if (printed < kVmRootPrintCap) {
                printed++;
                HWLOG("vmroots: %s root[%3u] @ vram+%#llx = %#018llx | gfx12: P=%u BFS=%u "
                      "MTYPE=%u addr=%#llx valid=1 sys=%u -> covers VA [%#llx..%#llx)",
                      why, idx, (unsigned long long)(rootOff + (uint64_t)idx * 8u),
                      (unsigned long long)e, (unsigned)((e >> 63) & 1),
                      (unsigned)((e >> 58) & 0x1f), (unsigned)((e >> 54) & 3),
                      (unsigned long long)(e & 0x0000FFFFFFFFF000ull),
                      (unsigned)((e >> 1) & 1),
                      (unsigned long long)(startVa + ((uint64_t)idx << 28)),
                      (unsigned long long)(startVa + ((uint64_t)(idx + 1) << 28)));
            }
        } else {
            invalid++;
            if (e) {
                nonZeroInvalid++;
                if (printed < kVmRootPrintCap) {
                    printed++;
                    HWLOG("vmroots: %s root[%3u] = %#018llx - INVALID but NOT ZERO, so it is "
                          "stale or partly written and is NOT a free slot", why, idx,
                          (unsigned long long)e);
                }
            } else { highestFree = idx; haveFree = true; }
        }
    }
    if (valid + nonZeroInvalid > printed)
        HWLOG("vmroots: %s %u further notable entr(y/ies) not printed (print cap %u)",
              why, valid + nonZeroInvalid - printed, kVmRootPrintCap);
    HWLOG("vmroots: %s root table @ %#llx (vram+%#llx): %u entr(y/ies) read = %u VALID + %u "
          "invalid, of which %u are non-zero -> counts %s. Highest ALL-ZERO index %u, which "
          "would map VA [%#llx..%#llx) - the candidate slot for a kext-owned mapping",
          why, (unsigned long long)rootAddr, (unsigned long long)rootOff, nEntries, valid,
          invalid, nonZeroInvalid, (valid + invalid == nEntries) ? "add up" : "DO NOT ADD UP",
          haveFree ? highestFree : 0,
          (unsigned long long)(startVa + ((uint64_t)highestFree << 28)),
          (unsigned long long)(startVa + ((uint64_t)(highestFree + 1) << 28)));
    if (outMaskLo) *outMaskLo = maskLo;
    if (outHighestFree) *outHighestFree = haveFree ? highestFree : 0;
    if (outValid) *outValid = valid;
    return valid + 1u;
}

// THE ring region size, defined once and used by everything.
//
// It is hoisted here, above the reservation map, because that map proposes the carve
// and `ringmap` takes it, and until now each computed the size itself as "rings + one
// 4 KiB page". The moment the ring-descriptor page had to become MAPPED those two
// copies diverged by 60 KiB, with this verb proposing a carve smaller than the one
// actually reserved - the classic two-copies-of-one-number defect.
//
// The region is rounded UP to a whole 64 KiB leaf past the rings, so the descriptor
// page at +XLAT12_GE_RING_DESC_OFF (== +0xA80000) sits inside a leaf we build. 0.0.244
// reserved 0xA81000 and mapped only 168 leaves, deliberately leaving that page
// unmapped: a 169th leaf would have backed [+0xA80000, +0xA90000) and run straight over
// the L1 block at +0xA81000. Rounding instead moves the L1 block to +0xA90000, so
// the last leaf ends exactly where the block begins.'s option (b), moving the
// descriptor inside the 168, was rejected: XLAT12_GE_RING_DESC_OFF is baked into the
// translator AND the client, so it is a layout three components agree on.
static constexpr uint64_t kRingRegionBytes = ((uint64_t)XLAT12_GE_RING_TOTAL
                                              + (uint64_t)XLAT12_GE_RING_DESC_PAGE
                                              + 0xFFFFull) & ~0xFFFFull;   // 0xa90000

// The reserved-tail map, with arithmetic that adds up (rule 72). Prints where a
// VRAM-backed GE ring region COULD be carved; reserves nothing.
static void vmroot_reservation_map(uint64_t vramSize, uint64_t *outFreeLo,
                                   uint64_t *outFreeSize) {
    if (outFreeLo) *outFreeLo = 0;
    if (outFreeSize) *outFreeSize = 0;
    const uint64_t arenaTop = vramSize - amdgpu::kVramHiTailReserve;
    const uint64_t arenaBot = arenaTop - kAppleArenaSize;
    uint64_t hiBase = 0, hiSize = 0, hiUsed = 0;
    if (!navi48_vram_hi_pool(hiBase, hiSize, hiUsed)) {
        HWLOG("vmroots: the device-only hi pool is not initialised - the reservation map is "
              "NOT printed (and no carve can be proposed)");
        return;
    }
    const uint64_t hiTop  = hiBase + hiSize;
    const uint64_t freeSz = (arenaBot > hiTop) ? (arenaBot - hiTop) : 0;
    const uint64_t sum    = hiBase + hiSize + freeSz + kAppleArenaSize + amdgpu::kVramHiTailReserve;
    HWLOG("vmroots: reservation map - VRAM total %#llx (%llu MiB); vram_alloc_hi = "
          "vram+[%#llx..%#llx) %llu MiB with bytes_used %llu; FREE TAIL [%#llx..%#llx) = %#llx "
          "(%llu MiB); Apple's page-table arena [%#llx..%#llx) = %llu MiB; PSP TMR + IP "
          "discovery tail %llu MiB (kVramHiTailReserve); Apple carve headroom %llu MiB "
          "(kAppleArenaCarveReserve)",
          (unsigned long long)vramSize, (unsigned long long)(vramSize >> 20),
          (unsigned long long)hiBase, (unsigned long long)hiTop,
          (unsigned long long)(hiSize >> 20), (unsigned long long)hiUsed,
          (unsigned long long)hiTop, (unsigned long long)arenaBot, (unsigned long long)freeSz,
          (unsigned long long)(freeSz >> 20), (unsigned long long)arenaBot,
          (unsigned long long)arenaTop, (unsigned long long)(kAppleArenaSize >> 20),
          (unsigned long long)(amdgpu::kVramHiTailReserve >> 20),
          (unsigned long long)(amdgpu::kAppleArenaCarveReserve >> 20));
    HWLOG("vmroots: reservation arithmetic: hi_base %#llx + hi_size %#llx + free tail %#llx + "
          "arena %#llx + tail reserve %#llx = %#llx vs VRAM total %#llx -> %s",
          (unsigned long long)hiBase, (unsigned long long)hiSize, (unsigned long long)freeSz,
          (unsigned long long)kAppleArenaSize,
          (unsigned long long)amdgpu::kVramHiTailReserve, (unsigned long long)sum,
          (unsigned long long)vramSize, (sum == vramSize) ? "ADDS UP" : "DOES NOT ADD UP");
    // The SAME constant ringmap reserves - see the definition above. This
    // line used to recompute it as rings + 0x1000, which matched until the descriptor page
    // had to become mapped; after that the two disagreed by 60 KiB and this verb proposed a
    // carve smaller than the one actually taken.
    const uint64_t carve = kRingRegionBytes;
    if (freeSz < carve) {
        HWLOG("vmroots: the free tail %#llx is SMALLER than the %#llx a GE ring region needs - "
              "no carve is proposed", (unsigned long long)freeSz, (unsigned long long)carve);
        return;
    }
    HWLOG("vmroots: PROPOSED carve (this verb reserves NOTHING): [%#llx..%#llx) = %#llx = the "
          "%#x-byte GE rings rounded UP to a whole 64 KiB leaf so the ring-descriptor page at "
          "+0xA80000 is MAPPED, taken from the BOTTOM of the free "
          "tail so Apple's DOWNWARD arena carve keeps the whole %#llx above it; it is outside "
          "vram_alloc_hi, so bytes_used() stays %llu and navi48_vram_apple_dest_check is "
          "untouched (notes 388 blocker B)",
          (unsigned long long)hiTop, (unsigned long long)(hiTop + carve),
          (unsigned long long)carve, XLAT12_GE_RING_TOTAL,
          (unsigned long long)(freeSz - carve), (unsigned long long)hiUsed);
    if (outFreeLo) *outFreeLo = hiTop;
    if (outFreeSize) *outFreeSize = freeSz;
}

uint32_t hw_hook_vm_root_dump(uint64_t arg, uint64_t *out, unsigned outCount) {
    if (!out) outCount = 0;
    for (unsigned i = 0; i < outCount; i++) out[i] = 0;
    const uint32_t gcBase = navi48_gc_base();
    if (gcBase == 0) { HWLOG("vmroots: GC base unresolved - REFUSING"); return 0; }
    uint64_t fbStart = 0, vramSize = 0;
    if (!navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("vmroots: VRAM aperture unknown - REFUSING"); return 0;
    }
    const uint64_t arenaTop = vramSize - amdgpu::kVramHiTailReserve;
    const uint64_t arenaBot = arenaTop - kAppleArenaSize;

    // --- (1) every GCVM context register, live. These are what the walker uses NOW.
    uint32_t liveCtxs = 0;
    uint64_t liveRoot = 0, liveStart = 0, liveEnd = 0;
    for (uint32_t c = 0; c < 16; c++) {
        const uint32_t cntl = navi48_reg_read32(gcBase + kGcvmCtxCntl0 + c);
        const uint32_t bLo  = navi48_reg_read32(gcBase + kGcvmCtxBaseLo0 + 2u * c);
        const uint32_t bHi  = navi48_reg_read32(gcBase + kGcvmCtxBaseLo0 + 2u * c + 1u);
        const uint32_t sLo  = navi48_reg_read32(gcBase + kGcvmCtxStartLo0 + 2u * c);
        const uint32_t sHi  = navi48_reg_read32(gcBase + kGcvmCtxStartLo0 + 2u * c + 1u);
        const uint32_t eLo  = navi48_reg_read32(gcBase + kGcvmCtxEndLo0 + 2u * c);
        const uint64_t root = (((uint64_t)bHi << 32) | bLo) & 0x0000FFFFFFFFF000ull;
        const uint64_t sVa  = (((uint64_t)sHi << 32) | sLo) << 12;
        if (root || (cntl & 1u)) liveCtxs++;
        HWLOG("vmroots: live GCVM_CONTEXT%-2u CNTL (dw %#x) = %#010x enable=%u DEPTH=%u "
              "BLOCK=%u ; BASE = %#010x:%#010x -> root %#llx (valid bit %u)%s ; START = %#llx "
              "END_LO32 = %#010x",
              c, gcBase + kGcvmCtxCntl0 + c, cntl, cntl & 1u, (cntl >> 1) & 3u,
              (cntl >> 4) & 0xfu, bHi, bLo, (unsigned long long)root, bLo & 1u,
              (root >= arenaBot && root < arenaTop) ? " INSIDE Apple's arena" : "",
              (unsigned long long)sVa, eLo);
        if (c == 2) {
            liveRoot = root; liveStart = sVa;
            liveEnd = ((((uint64_t)navi48_reg_read32(gcBase + kGcvmCtxEndLo0 + 2u * c + 1u) << 32)
                        | eLo) << 12) | 0xfffull;
        }
    }
    HWLOG("vmroots: %u of 16 GCVM contexts have a non-zero base or the enable bit set. "
          "CONTEXT2 (Apple's VM) root %#llx START %#llx END %#llx",
          liveCtxs, (unsigned long long)liveRoot, (unsigned long long)liveStart,
          (unsigned long long)liveEnd);

    // How many root entries this window actually has. 256 MiB per entry; capped at one
    // 4 KiB page, and the cap is logged so a wider window cannot be silently truncated.
    // liveStart must be non-zero too: before Apple programs CONTEXT2 the registers read
    // 0, END_LO32 included, and `liveEnd > liveStart` would still be true by the 0xfff
    // low bits - narrowing the dump to ONE entry in exactly the read (before any client)
    // where a table named only by the SDMA scan has to be dumped in full.
    uint32_t nEntries = kVmRootMaxEntries;
    if (liveStart && liveEnd > liveStart) {
        const uint64_t want = ((liveEnd - liveStart) >> 28) + 1u;
        nEntries = (want > kVmRootMaxEntries) ? kVmRootMaxEntries : (uint32_t)want;
        HWLOG("vmroots: CONTEXT2 VA window [%#llx..%#llx) is %llu MiB = %llu root entr(y/ies) "
              "at 256 MiB each; dumping %u (cap %u = one 4 KiB root page)",
              (unsigned long long)liveStart, (unsigned long long)(liveEnd + 1),
              (unsigned long long)((liveEnd - liveStart + 1) >> 20),
              (unsigned long long)want, nEntries, kVmRootMaxEntries);
    } else {
        HWLOG("vmroots: CONTEXT2 START/END are not programmed yet (START %#llx END %#llx) - "
              "dumping the full %u-entry root page and taking START as %#llx",
              (unsigned long long)liveStart, (unsigned long long)liveEnd, nEntries,
              (unsigned long long)(liveStart ? liveStart : 0x400000000ull));
    }

    // --- (2) every CONTEXTn page-table BASE write Apple has queued in its own SDMA
    // rings this boot. This is the per-context evidence, and it does NOT need the
    // takeover: the writes are in ring memory whether or not any engine ran them.
    uint32_t nObs = 0, obsDropped = 0, ringsWalked = 0, ibsRead = 0, ibsSeen = 0;
    uint32_t ibsOverCap = 0, ibsUnreadable = 0, ibsRefused = 0;
    AppleSdmaChan rings[8] {};
    const uint32_t nRings = sdma_enumerate_apple_rings(rings, 8, "vmroots");
    for (uint32_t ri = 0; ri < nRings; ri++) {
        char *r = reinterpret_cast<char *>(rings[ri].ring);
        if (!r || reinterpret_cast<uintptr_t>(r) < kKernelHalfBase) continue;
        const uint64_t wptr = *reinterpret_cast<volatile uint64_t *>(r + 0x58);
        void *cpu = *reinterpret_cast<void *volatile *>(r + kRingCpuBufOff);
        if (!wptr || !cpu || reinterpret_cast<uintptr_t>(cpu) < kKernelHalfBase) continue;
        ringsWalked++;
        const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(cpu);
        bool ringShort = false;
        const uint32_t n = apple_ring_scan_len(r, wptr, "vmroots", rings[ri].chanId, ringShort);
        for (uint32_t i = 0; i + 3 < n; i++) {
            if ((d[i] & 0xFF) != 4) continue;                    // INDIRECT
            const uint64_t ib = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            const uint32_t szDw = d[i + 3];
            if (ib == 0 || szDw == 0) continue;
            ibsSeen++;
            if (szDw > kSdmaIbMaxDwords) { ibsOverCap++; continue; }
            uint32_t *buf = sdma_ib_scratch(kIbSlotRoots);
            if (!buf) { HWLOG("vmroots: IOMalloc of the IB buffer failed - REFUSING"); return 0; }
            if (!navi48_gart_read_range(ib, buf, szDw * 4u)) { ibsUnreadable++; continue; }
            ibsRead++;
            for (uint32_t k = 0; k < szDw; ) {
                const uint32_t op = buf[k] & 0xFF;
                const SdmaStride *st = sdma_stride_for(op);
                if (!st || k + st->dwords > szDw) { ibsRefused++; break; }
                if (op == 14) {
                    // Both forms reduce to the gfx12 absolute dword the write MEANS:
                    // Apple's form carries the gfx10 number (0x28 low) as a dword index;
                    // the form xlatregs converts it to carries the gfx12 number << 2.
                    const bool conv = (buf[k] == 0x0000000eu);
                    const uint32_t absDw = conv ? (buf[k + 1] >> 2) : (buf[k + 1] + kGcvmShift);
                    if (absDw > gcBase) {
                        const uint32_t ip = absDw - gcBase;
                        if (ip >= kGcvmCtxBaseLo0 && ip < kGcvmCtxBaseLo0 + 32u) {
                            const uint32_t rel = ip - kGcvmCtxBaseLo0;
                            if (nObs < kVmRootMaxObs) {
                                VmRootObs &o = gVmRootObs[nObs++];
                                o.ib = ib; o.value = buf[k + 2]; o.chan = rings[ri].chanId;
                                o.dwIdx = k; o.ctx = rel >> 1; o.isHi = (rel & 1u) != 0;
                                o.converted = conv;
                            } else obsDropped++;
                        }
                    }
                }
                k += st->dwords;
            }
        }
    }
    HWLOG("vmroots: SDMA scan - %u Apple ring(s) walked, %u INDIRECT(s) seen = %u read + %u "
          "unreadable + %u over the %u-dword cap (%u IB(s) stopped on an unknown opcode); %u "
          "CONTEXT page-table BASE write(s) recorded, %u dropped at the %u-observation cap",
          ringsWalked, ibsSeen, ibsRead, ibsUnreadable, ibsOverCap, kSdmaIbMaxDwords,
          ibsRefused, nObs, obsDropped, kVmRootMaxObs);

    // Fold the lo/hi writes into the distinct root tables Apple has NAMED this boot.
    uint64_t distRoot[kVmRootMaxTables] = { 0 };
    uint32_t distCtx[kVmRootMaxTables] = { 0 };
    uint32_t nDist = 0, distDropped = 0;
    uint32_t curLo[16] = { 0 }, curHi[16] = { 0 };
    bool haveLo[16] = { false }, haveHi[16] = { false };
    for (uint32_t i = 0; i < nObs; i++) {
        const VmRootObs &o = gVmRootObs[i];
        if (i < kVmRootObsPrint)
            HWLOG("vmroots: base write %3u: chan %u IB %#llx dw %u -> CONTEXT%u BASE_%s32 = "
                  "%#010x (%s form)", i, o.chan, (unsigned long long)o.ib, o.dwIdx, o.ctx,
                  o.isHi ? "HI" : "LO", o.value, o.converted ? "converted" : "Apple");
        if (o.ctx >= 16) continue;
        if (o.isHi) { curHi[o.ctx] = o.value; haveHi[o.ctx] = true; }
        else        { curLo[o.ctx] = o.value; haveLo[o.ctx] = true; }
        if (!haveLo[o.ctx] || !haveHi[o.ctx]) continue;
        const uint64_t root = ((((uint64_t)curHi[o.ctx]) << 32) | curLo[o.ctx])
                              & 0x0000FFFFFFFFF000ull;
        if (!root) continue;
        bool seen = false;
        for (uint32_t j = 0; j < nDist; j++)
            if (distRoot[j] == root && distCtx[j] == o.ctx) { seen = true; break; }
        if (seen) continue;
        if (nDist < kVmRootMaxTables) { distRoot[nDist] = root; distCtx[nDist] = o.ctx; nDist++; }
        else distDropped++;
    }
    if (nObs > kVmRootObsPrint)
        HWLOG("vmroots: %u further base write(s) not printed (print cap %u)",
              nObs - kVmRootObsPrint, kVmRootObsPrint);
    for (uint32_t j = 0; j < nDist; j++)
        HWLOG("vmroots: distinct root %u: CONTEXT%u -> %#llx%s", j, distCtx[j],
              (unsigned long long)distRoot[j],
              (distRoot[j] >= arenaBot && distRoot[j] < arenaTop)
                  ? " (inside Apple's page-table arena)" : " (OUTSIDE Apple's arena)");
    // What the number MEANS, stated before the number is known (rule 23): this is a
    // decode legend, not a verdict on the run.
    HWLOG("vmroots: %u distinct (context, root table) pair(s) named by Apple this boot, %u "
          "dropped at the %u-table cap. More than one root for the SAME context means the VM "
          "table is per client process and a kext-owned mapping must be established per context; "
          "exactly one means every client this boot shared one table.",
          nDist, distDropped, kVmRootMaxTables);

    // --- (3) dump the root page of the live CONTEXT2 base, of every distinct root the
    // scan found, and of an explicit address if one was passed.
    uint64_t dumped[kVmRootMaxTables + 2] = { 0 };
    uint32_t nDumped = 0, primaryValid = 0, primaryFree = 0;
    uint64_t primaryMask = 0;
    const uint64_t startVa = liveStart ? liveStart : 0x400000000ull;
    struct { uint64_t addr; const char *why; } todo[kVmRootMaxTables + 2];
    uint32_t nTodo = 0;
    if (liveRoot) { todo[nTodo].addr = liveRoot; todo[nTodo].why = "live CONTEXT2"; nTodo++; }
    for (uint32_t j = 0; j < nDist && nTodo < kVmRootMaxTables + 2; j++) {
        todo[nTodo].addr = distRoot[j]; todo[nTodo].why = "SDMA-named"; nTodo++;
    }
    if (arg && nTodo < kVmRootMaxTables + 2) {
        todo[nTodo].addr = arg; todo[nTodo].why = "argument"; nTodo++;
    }
    if (nTodo == 0)
        HWLOG("vmroots: no root table to dump - CONTEXT2 BASE reads 0 and Apple has queued no "
              "page-table base write. That is the expected state before any Metal client runs.");
    for (uint32_t t = 0; t < nTodo; t++) {
        bool already = false;
        for (uint32_t j = 0; j < nDumped; j++) if (dumped[j] == todo[t].addr) { already = true; break; }
        if (already) continue;
        dumped[nDumped++] = todo[t].addr;
        uint64_t mask = 0; uint32_t free = 0, valid = 0;
        vmroot_dump_one(todo[t].addr, startVa, nEntries, fbStart, vramSize, todo[t].why,
                        &mask, &free, &valid);
        if (nDumped == 1) { primaryMask = mask; primaryFree = free; primaryValid = valid; }
    }

    // --- (4) the reserved-tail map for a VRAM-backed ring region.
    uint64_t freeLo = 0, freeSz = 0;
    vmroot_reservation_map(vramSize, &freeLo, &freeSz);

    if (outCount > 0)  out[0] = 1u + nDist;
    if (outCount > 1)  out[1] = liveRoot;
    if (outCount > 2)  out[2] = primaryValid;
    if (outCount > 3)  out[3] = primaryMask;
    if (outCount > 4)  out[4] = primaryFree;
    if (outCount > 5)  out[5] = nDist;
    if (outCount > 6)  out[6] = distRoot[0];
    if (outCount > 7)  out[7] = (nDist > 1) ? distRoot[1] : 0;
    if (outCount > 8)  out[8] = arenaBot;
    if (outCount > 9)  out[9] = arenaTop;
    if (outCount > 10) out[10] = freeLo;
    if (outCount > 11) out[11] = freeSz;
    if (outCount > 12) out[12] = ((uint64_t)nObs << 32) | nDumped;
    return 1u + nDist;
}

// ---------------------------------------------------------------------------
// `ringmap` (53). MILESTONE 3 step 4, increments (i) and (ii) of notes
//: reserve the VRAM tail region r80 measured free, build the kext-owned
// page-directory block and its 64 KiB leaf entries over that region, and verify
// the result with OUR OWN walker — all while NOTHING IS LIVE.
//
// *** THIS VERB DOES NOT WRITE INTO APPLE'S PAGE TABLE. ***
//
// It writes exactly one object: our own L1 block, in VRAM carved out of the free
// tail ABOVE vram_alloc_hi and BELOW Apple's page-table arena. Apple's root page
// is READ-ONLY here; the one slot the design wants (511) is read back and printed
// so that "nothing of ours is live" is a measurement rather than a promise. The
// single 8-byte root PDE that would make this mapping live is increment (iii),
// and it is HELD behind the adversarial review asks for: r80 found that Apple
// RECYCLES a dead client's root page as an ordinary PTE page, so a write into it
// can silently corrupt another process's live mapping.
//
// Geometry ( and notes/M3-APPLE-MAPPED-MEMORY.md):
//   root index = (va - CONTEXT2 START) >> 28   512 entries x 256 MiB = one 4 KiB page
//   L1 index   = (va >> 16) & 0xfff            4096 entries x 64 KiB = 256 MiB = 0x8000 B
//   a 64 KiB leaf is an L1 entry with P (bit 63) SET — there are no sub-tables at all.
// Root slot 511 is VA 0x23F0000000, whose L1 index is 0, so the ring region maps
// through L1[0..167] of our block and the walker arithmetic below is Apple's own.
// ---------------------------------------------------------------------------

// The carve, exactly where r80's read-only reservation map proposed it:
// the GE rings plus one ring-descriptor page, from the BOTTOM of the free tail,
// with our own L1 block immediately above them.
// kRingRegionBytes (0xa90000) is defined ABOVE vmroot_reservation_map, so the verb that
// PROPOSES the carve and the verb that TAKES it share one definition.
static constexpr uint64_t kRingL1Bytes     = 0x8000ull;   // 4096 entries x 8 B = 256 MiB of VA
static constexpr uint32_t kRingL1Entries   = 4096u;
static constexpr uint64_t kRingLeafBytes   = 0x10000ull;  // one 64 KiB leaf
// The leaf count now covers the WHOLE region (rings + the descriptor page's
// leaf), not just the rings - 169 where it was 168.
static constexpr uint32_t kRingLeafCount   = (uint32_t)(kRingRegionBytes / 0x10000ull); // 169
// kRingRootSlot (511) is hoisted to the AMDHWVMContext constants block near the top
// of this file: the pageOffPD withdrawal needs it and is defined long before here.
static constexpr uint64_t kRingFrag64K     = (4ull << 7); // PTE FRAG 4 = 64 KiB (gmc_v12_0.cpp kVMFragFrag64K)
static constexpr uint32_t kRingProbeDwords = 64u;         // dwords sampled per content observation (rule 81)
// The carve must clear Apple's DOWNWARD arena carve by this much as well
// as not overlapping it. Apple's whole observed arena is 68 MiB (isInVMReservedPool tests
// base + 0x4400000), so 64 MiB of clearance means even a doubled carve would not reach us.
static constexpr uint64_t kRingArenaMargin = 64ull << 20;
static_assert(kRingLeafCount == 169u,
              "the GE ring region is 169 64 KiB leaves: 168 of rings plus the leaf holding "
              "the ring-offsets descriptor page at XLAT12_GE_RING_DESC_OFF");
static_assert(kRingRegionBytes == 0xa90000ull, "the rounded ring region is 0xa90000");
// The descriptor page must land inside the LAST leaf, and that leaf must end exactly where
// the L1 block begins - if it overran, our own block would be mapped into our own VA window.
static_assert((uint64_t)XLAT12_GE_RING_DESC_OFF + XLAT12_GE_RING_DESC_PAGE <= kRingRegionBytes,
              "the ring-descriptor page must lie inside the mapped region");
static_assert((uint64_t)XLAT12_GE_RING_DESC_OFF >= kRingRegionBytes - 0x10000ull,
              "the ring-descriptor page is expected in the final leaf");
static_assert(kRingL1Entries * 8u == kRingL1Bytes,
              "the L1 block must be exactly 4096 8-byte entries, so the walker cannot index past it");

// The 64 KiB leaf encoding, byte for byte the one gmc_v12_0.cpp's vmfrag_leaf()
// writes and's boot self-test PROVED on this silicon ("64K leaf ok (0 dw wrong)").
static inline uint64_t ringmap_leaf(uint64_t pa) {
    return pa | amdgpu::PTEFlags::IS_PTE | amdgpu::PTEFlags::MTYPE_GFX12_UC | kRingFrag64K |
           amdgpu::PTEFlags::EXECUTABLE | amdgpu::PTEFlags::READABLE |
           amdgpu::PTEFlags::WRITEABLE | amdgpu::PTEFlags::VALID;
}

struct RingMapState {
    bool     reserved, built;
    uint64_t base, bytes, l1Off, vaBase;
    uint32_t leaves, entries, mismatched, probes, probeBad;
    // The ring-offsets descriptor the kext now writes into its OWN page.
    // descOk is what the render path checks INSTEAD of hunting for the table among the
    // pages Apple happens to have pending - because with the rings in our mapping, Apple
    // has no such page and the old check could only ever refuse.
    uint32_t descOk, descBad;
};
static RingMapState gRingMap {};

// THE FENCE828 OWNED-SLOT EPOCH. Stamp it once per boot when the ring
// map is built, so every fence this boot writes carries the SAME nonzero high 16 bits and a value left in the fence page
// by a PREVIOUS boot (VRAM survives a warm reboot,) can never match. The fence page itself is zeroed on the same
// build path, so this is belt-and-suspenders; `n48_f828_owned_gate` refuses (EPOCH) when it is zero.
static uint32_t gFenceEpoch { 0u };
