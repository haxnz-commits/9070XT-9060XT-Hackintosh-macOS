// ahh_carve_fill.inc — part of AppleHardwareHook.cpp: the pre-arm carve fill (switch 23) and the GFX neuter helpers that follow it.
// Included in place by AppleHardwareHook.cpp (one translation unit: the statics and the order are those of the
// original single file). Not compiled on its own.

// =====================================================================================================================
// (a) THE PRE-ARM CARVE FILL. `accel gfxneuter 23 | 1 << 8`, OFF BY DEFAULT AND OFF AT BOOT.
// =====================================================================================================================
// WHAT IT WRITES, AND WHOSE MEMORY IT IS. It writes VRAM WE OWN: the GE ring carve [ringBase, +XLAT12_GE_RING_TOTAL),
// the region `ringmap` reserves and proves ours STRUCTURALLY on every call — above vram_hi_base + vram_hi_size where no
// allocator of ours can reach it, with vram_alloc_hi holding nothing at all (guard 2), navi48_vram_apple_dest_check
// answering 3 = outside the hi pool (guard 7), and kRingArenaMargin of clearance below Apple's downward arena carve
// (guard 8). It runs INSIDE ringmap's build path, AFTER all eight of those guards have passed and after the L1 block
// read back clean, and BEFORE the descriptor page is written. NOTHING OF APPLE'S IS TOUCHED. No register is written.
//
// WHY. VRAM IS NOT ZEROED AT BOOT: today only the 4 KiB descriptor page is zeroed (step 4b) and the other
// 10.5 MiB keep whatever stale image-like content the card was left with — a different image every boot. ruled out
// everything in the frame and every input for class A, and one of the three surviving sources is exactly that: a walker
// reading a base out of our own uninitialised carve would produce a boot-random base with a regular walk, which is the
// fingerprint we have. The fill replaces that garbage with a value ONLY WE WRITE, one constant dword per 4 KiB page
// (0x5A5A0000 | page index), so the next fault VA either carries the pattern or does not.
//
// IT IS NOT FREE: 2688 pages x 1024 dwords through the MM_INDEX window at three MMIO writes per dword. The elapsed
// time is measured and logged rather than assumed, and the fill runs on the caller's thread (the `ringmap` verb's, or
// the boot chain's step [8]) with no lock of ours held but the MM window's own per-batch mutex.
static uint32_t gCaFillOn { 0 };                 // the switch. 0 = OFF = 0.0.384's ringmap, line for line.
static struct {
    uint32_t ran, pages, ok;                     // ran: the fill was attempted; ok: it completed
    uint32_t why;                                // 0 none, 1 page-count guard, 2 the MM window refused a batch, 3 readback
    uint64_t at, bytes, vaBase;                  // where it landed, in VRAM offsets and in the GPU VA it is mapped at
    uint64_t dwords, us;                         // dwords written, microseconds elapsed
    uint32_t firstWant, firstGot, lastWant, lastGot;
} gCaFill {};

// Two lines, deliberately: n48log caps a line at 512 bytes and a verdict that lost half its numbers to
// truncation would be worse than no verdict.
static void ca_fill_line(const char *how) {
    HWLOG("classa-fill: the pre-arm carve fill is %s%s%s. ON, `ringmap 1` pattern-fills the GE ring carve with "
          "0x5A5A0000 | page index through the MM window BEFORE anything is armed - VRAM WE OWN, proved by ringmap's "
          "own eight guards; nothing of Apple's and no register is written.",
          gCaFillOn ? "ON" : "OFF (default)", how ? " - " : "", how ? how : "");
    HWLOG("classa-fill:   THIS BOOT: ran %u, [vram+%#llx..+%#llx) = %#llx byte(s), %u page(s), %llu dword(s), %llu us, "
          "COMPLETED %u (why %u: 0 none, 1 page-count guard, 2 the MM window refused a batch, 3 read-back); first "
          "page want %08x got %08x, last page want %08x got %08x; carve VA %#llx",
          gCaFill.ran, (unsigned long long)gCaFill.at, (unsigned long long)(gCaFill.at + gCaFill.bytes),
          (unsigned long long)gCaFill.bytes, gCaFill.pages, (unsigned long long)gCaFill.dwords,
          (unsigned long long)gCaFill.us, gCaFill.ok, gCaFill.why, gCaFill.firstWant, gCaFill.firstGot,
          gCaFill.lastWant, gCaFill.lastGot, (unsigned long long)gCaFill.vaBase);
}

// THE ARENA CENSUS. READ-ONLY, and it writes nothing anywhere.
//
// r93 found a stale entry of ours in an arena page and G4 refused, correctly. Before any
// decision depends on that, this turns "is a stale entry present?" from an inference into
// a measurement: read slot 511 of every 4 KiB page of Apple's 68 MiB arena and classify
// what is there. An entry whose address lands inside OUR reservation cannot be Apple's
// (M3-ENTRY-LIFETIME) and is a candidate for re-adoption; one landing anywhere else is
// reported separately and is NOT ours to touch.
//
// Counts add up by construction (rule 72): pages = ours + foreign + zero, and the caller
// logs all four. 17,408 two-dword MM-window reads on the same path ringmap already uses;
// its cost is reported rather than assumed.
// The census now keeps WITNESSES, not just counts.
//
// r94 reported "1 OURS + 17 foreign" and that was all it could say: no address, no
// value, no page. A count is not a finding - it cannot distinguish stale bytes from a
// structure, and it left the one question the run turned on unanswerable without
// another boot. Every classification now carries samples.
static constexpr unsigned kCensusSamples = 8;
struct ArenaCensus {
    uint32_t pages;     // arena pages examined
    uint32_t zero;      // slot 511 reads exactly zero
    uint32_t ours;      // a directory PDE naming a page inside our reservation
    uint32_t foreign;   // non-zero, but not ours - reported, never touched
    uint32_t unread;    // the MM window refused
    uint64_t firstOurs; // the first such entry, and the page it sat in
    uint64_t firstOursPage;
    // Witnesses for the foreign class: the page each sat in and the raw entry, so the
    // next reader can decode them without spending a boot.
    uint32_t nSamples;
    uint64_t sampPage[kCensusSamples];
    uint64_t sampEnt[kCensusSamples];
};

static void ringmap_arena_census(uint64_t arenaBot, uint64_t arenaTop,
                                 uint64_t resLo, uint64_t resHi, ArenaCensus &c) {
    memset(&c, 0, sizeof(c));
    for (uint64_t p = arenaBot; p + 0x1000ull <= arenaTop; p += 0x1000ull) {
        uint32_t d[2] = { 0, 0 };
        if (!navi48_vram_read_mm(p + (uint64_t)kRingRootSlot * 8u, d, 2)) { c.unread++; continue; }
        c.pages++;
        const uint64_t e = ((uint64_t)d[1] << 32) | d[0];
        if (e == 0) { c.zero++; continue; }
        const uint64_t t = e & N48_PTE_ADDR_MASK;
        const bool dir = (e & N48_PTE_VALID_BIT) && !(e & N48_PTE_P_BIT) &&
                         !(e & N48_PTE_SYSTEM_BIT) && (((e >> 58) & 0x1full) == 4ull);
        if (dir && resHi > resLo && t >= resLo && t < resHi) {
            if (!c.ours) { c.firstOurs = e; c.firstOursPage = p; }
            c.ours++;
        } else {
            if (c.nSamples < kCensusSamples) {
                c.sampPage[c.nSamples] = p;
                c.sampEnt[c.nSamples]  = e;
                c.nSamples++;
            }
            c.foreign++;
        }
    }
}

// Log the foreign witnesses, decoded, so "foreign" is a finding and not a number.
static void ringmap_census_log_foreign(const ArenaCensus &c) {
    if (!c.foreign) return;
    HWLOG("ringmap: census FOREIGN detail - %u entr(y/ies) not ours, %u sampled below. These are "
          "REPORTED AND NEVER TOUCHED. A non-zero count is not by itself a fault: VRAM is not zeroed "
          "at boot and Apple's arena pages carry whatever they last held, so stale bytes can "
          "set bit 0. What would make it a fault is STRUCTURE - an address landing in a live pool, or "
          "the same value repeating.", c.foreign, c.nSamples);
    for (uint32_t i = 0; i < c.nSamples; i++) {
        const uint64_t e = c.sampEnt[i];
        HWLOG("ringmap: census foreign[%u] page %#llx slot511 = %#018llx | V=%u P=%u SYS=%u BFS=%u "
              "MTYPE=%u addr=%#llx", i, (unsigned long long)c.sampPage[i],
              (unsigned long long)e, (unsigned)(e & 1ull), (unsigned)((e >> 63) & 1ull),
              (unsigned)((e >> 1) & 1ull), (unsigned)((e >> 58) & 0x1full),
              (unsigned)((e >> 54) & 3ull),
              (unsigned long long)(e & N48_PTE_ADDR_MASK));
    }
}

// Read the root slot the design wants in whatever root Apple's CONTEXT2 names right now,
// and LOG it. READ-ONLY - `ringmap` never writes Apple's table. BOTH the read-only path
// and the build path call this, so `ringmapread` reports a real measurement rather than a
// defaulted zero. r82 showed why that matters: the two exit paths set different subsets of
// the out-scalars, so the read-only call printed "root slot 0" and an Apple-root value it
// had never read, which reads exactly like a measurement.
static bool ringmap_log_apple_slot(uint32_t gcBase, uint64_t fbStart, uint64_t vramSize,
                                   uint64_t &rootOut, uint64_t &slotOut) {
    rootOut = 0; slotOut = 0;
    const uint32_t bLo = navi48_reg_read32(gcBase + 0x1693);
    const uint32_t bHi = navi48_reg_read32(gcBase + 0x1694);
    rootOut = ((((uint64_t)bHi << 32) | bLo)) & 0x0000FFFFFFFFF000ull;
    bool ok = false;
    if (rootOut) {
        bool rok = false;
        const uint64_t ro = vmib_to_vram_off(rootOut, fbStart, vramSize, rok);
        uint32_t d2[2] = { 0, 0 };
        if (rok && navi48_vram_read_mm(ro + (uint64_t)kRingRootSlot * 8u, d2, 2)) {
            slotOut = ((uint64_t)d2[1] << 32) | d2[0];
            ok = true;
        }
    }
    if (!rootOut)
        HWLOG("ringmap: Apple's CONTEXT2 BASE reads 0 - no client VM context exists yet, so there "
              "is no root page to point at and nothing of ours can be live. That is the expected "
              "state before any Metal client runs.");
    else if (!ok)
        HWLOG("ringmap: Apple's CONTEXT2 root %#llx could not be read - the live-slot check is "
              "MISSING, not passed", (unsigned long long)rootOut);
    else
        HWLOG("ringmap: Apple's live CONTEXT2 root %#llx slot %u reads %#018llx (valid=%u). THIS "
              "VERB DID NOT WRITE IT and will not. The single 8-byte root PDE that would make our "
              "mapping live is increment (iii), held behind the adversarial review of notes 397: "
              "r80 found Apple RECYCLES a dead client's root page as an ordinary PTE page, so a "
              "write into it can corrupt another process's live mapping.",
              (unsigned long long)rootOut, kRingRootSlot, (unsigned long long)slotOut,
              (unsigned)(slotOut & 1ull));
    return ok;
}

uint32_t hw_hook_ring_map(uint64_t arg, uint64_t *out, unsigned count) {
    if (!out) count = 0;
    for (unsigned i = 0; i < count; i++) out[i] = 0;
    const uint32_t mode = (uint32_t)(arg & 0xffull);

    const uint32_t gcBase = navi48_gc_base();
    if (gcBase == 0) { HWLOG("ringmap: GC base unresolved - REFUSING"); return 0; }
    uint64_t fbStart = 0, vramSize = 0;
    if (!navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("ringmap: VRAM aperture unknown - REFUSING"); return 0;
    }
    uint64_t hiBase = 0, hiSize = 0, hiUsed = 0;
    if (!navi48_vram_hi_pool(hiBase, hiSize, hiUsed)) {
        HWLOG("ringmap: the device-only hi pool is not initialised - REFUSING"); return 0;
    }
    const uint64_t arenaTop = vramSize - amdgpu::kVramHiTailReserve;
    const uint64_t arenaBot = arenaTop - kAppleArenaSize;
    const uint64_t hiTop    = hiBase + hiSize;
    const uint64_t freeSz   = (arenaBot > hiTop) ? (arenaBot - hiTop) : 0;
    const uint64_t ringBase = hiTop;                        // bottom of the free tail
    const uint64_t l1Off    = ringBase + kRingRegionBytes;  // our L1 block, immediately above
    const uint64_t total    = kRingRegionBytes + kRingL1Bytes;

    // The VA this region is designed for. START comes from the live CONTEXT2 register
    // when a client has programmed it, and from the value four runs measured otherwise.
    const uint32_t stLo = navi48_reg_read32(gcBase + 0x16b3);
    const uint32_t stHi = navi48_reg_read32(gcBase + 0x16b4);
    const uint64_t liveStart = (((uint64_t)stHi << 32) | stLo) << 12;
    const uint64_t startVa   = liveStart ? liveStart : 0x400000000ull;
    const uint64_t vaBase    = startVa + ((uint64_t)kRingRootSlot << 28);

    // --- (1) the reservation, stated with arithmetic that adds up (rule 72).
    const uint64_t sum = hiBase + hiSize + freeSz + kAppleArenaSize + amdgpu::kVramHiTailReserve;
    HWLOG("ringmap: reservation map - VRAM total %#llx (%llu MiB); vram_alloc_hi = vram+[%#llx.."
          "%#llx) %llu MiB with bytes_used %llu; FREE TAIL [%#llx..%#llx) = %#llx (%llu MiB); "
          "Apple's page-table arena [%#llx..%#llx) = %llu MiB; PSP TMR + IP discovery tail %llu MiB",
          (unsigned long long)vramSize, (unsigned long long)(vramSize >> 20),
          (unsigned long long)hiBase, (unsigned long long)hiTop,
          (unsigned long long)(hiSize >> 20), (unsigned long long)hiUsed,
          (unsigned long long)hiTop, (unsigned long long)arenaBot,
          (unsigned long long)freeSz, (unsigned long long)(freeSz >> 20),
          (unsigned long long)arenaBot, (unsigned long long)arenaTop,
          (unsigned long long)(kAppleArenaSize >> 20),
          (unsigned long long)(amdgpu::kVramHiTailReserve >> 20));
    HWLOG("ringmap: whole-VRAM arithmetic: hi_base %#llx + hi_size %#llx + free tail %#llx + arena "
          "%#llx + tail reserve %#llx = %#llx vs VRAM total %#llx -> %s",
          (unsigned long long)hiBase, (unsigned long long)hiSize, (unsigned long long)freeSz,
          (unsigned long long)kAppleArenaSize,
          (unsigned long long)amdgpu::kVramHiTailReserve, (unsigned long long)sum,
          (unsigned long long)vramSize, (sum == vramSize) ? "ADDS UP" : "DOES NOT ADD UP");
    HWLOG("ringmap: CARVE - ring region [%#llx..%#llx) = %#llx (the %#x-byte GE rings + one 4 KiB "
          "ring-descriptor page) and the kext-owned L1 block [%#llx..%#llx) = %#llx. Carve "
          "arithmetic: %#llx + %#llx = %#llx of a %#llx free tail, leaving %#llx (%llu MiB) above "
          "it for Apple's DOWNWARD arena carve -> %s",
          (unsigned long long)ringBase, (unsigned long long)(ringBase + kRingRegionBytes),
          (unsigned long long)kRingRegionBytes, XLAT12_GE_RING_TOTAL,
          (unsigned long long)l1Off, (unsigned long long)(l1Off + kRingL1Bytes),
          (unsigned long long)kRingL1Bytes,
          (unsigned long long)kRingRegionBytes, (unsigned long long)kRingL1Bytes,
          (unsigned long long)total, (unsigned long long)freeSz,
          (unsigned long long)(freeSz > total ? freeSz - total : 0),
          (unsigned long long)((freeSz > total ? freeSz - total : 0) >> 20),
          (freeSz >= total) ? "FITS" : "DOES NOT FIT");
    HWLOG("ringmap: the VA this region is designed for is %#llx = CONTEXT2 START %#llx + root slot "
          "%u x 256 MiB; L1 index of that VA is %#x, so the rings map through L1[0..%u] of our own "
          "block. %u leaf entr(y/ies) x %#llx = %#llx of the %#llx ring region; the ring-descriptor "
          "page at +%#x falls in leaf %u, which this increment does NOT build - see the walk below",
          (unsigned long long)vaBase, (unsigned long long)startVa, kRingRootSlot,
          (unsigned)((vaBase >> 16) & 0xfffu), kRingLeafCount - 1u,
          kRingLeafCount, (unsigned long long)kRingLeafBytes,
          (unsigned long long)((uint64_t)kRingLeafCount * kRingLeafBytes),
          (unsigned long long)kRingRegionBytes, XLAT12_GE_RING_DESC_OFF, kRingLeafCount);

    // --- (2) the guards. Every one REFUSES rather than proceeds.
    uint32_t why = 0;
    if (freeSz < total)                                why = 1;
    else if (hiUsed != 0)                              why = 2;
    else if (l1Off + kRingL1Bytes > arenaBot)          why = 3;
    else if (ringBase < hiTop)                         why = 4;
    else if ((ringBase & (kRingLeafBytes - 1)) != 0)   why = 5;
    else if ((l1Off & 0xfffull) != 0)                  why = 6;
    else if (l1Off + kRingL1Bytes + kRingArenaMargin > arenaBot) why = 8;
    // The POSITIVE proof that the residency-copy destination guard is untouched:
    // navi48_vram_apple_dest_check must say 3 = OUTSIDE the hi pool. A 0 here would mean
    // the carve is INSIDE it, which is exactly the collision called blocker B.
    const uint32_t destCheck = navi48_vram_apple_dest_check(ringBase, total);
    if (!why && destCheck != 3) why = 7;
    if (why) {
        HWLOG("ringmap: REFUSING the reservation - reason %u (1 the free tail is too small, 2 the "
              "hi pool has live allocations, 3 the carve would reach Apple's arena, 4 it would "
              "reach into vram_alloc_hi, 5 the ring base is not 64 KiB aligned, 6 the L1 block is "
              "not page aligned, 7 navi48_vram_apple_dest_check returned %u rather than 3 = outside "
              "the hi pool, 8 the carve does not clear Apple's downward arena carve by the %llu MiB "
              "margin). NOTHING was reserved and NOTHING was written.", why, destCheck,
              (unsigned long long)(kRingArenaMargin >> 20));
        if (count > 0) out[0] = 0;
        if (count > 1) out[1] = why;
        return 0;
    }
    HWLOG("ringmap: the residency-copy destination guard is UNTOUCHED - "
          "navi48_vram_apple_dest_check(%#llx, %#llx) = 3 (outside the hi pool) and vram_alloc_hi "
          "bytes_used stays %llu, so milestone 1, the draw suite and the residency copy are "
          "unaffected by this carve (notes 388 blocker B, measured closed in 396)",
          (unsigned long long)ringBase, (unsigned long long)total, (unsigned long long)hiUsed);

    // --- (3) WHY THIS REGION IS OURS TO TAKE, and why the test that used to stand here
    // was wrong. 0.0.244 sampled every page of the carve and REFUSED on the first nonzero
    // dword, reasoning that since nothing hands out this tail it should still read as it
    // was left. r81 refused with 10816 of 10816 probed dword(s) nonzero, and a
    // 4 KiB dump at the carve base showed smoothly varying image-like data repeating every
    // 64 bytes - stale content, with no owner. NOTHING ZEROES VRAM AT BOOT, so "reads
    // zero" was never a property of unallocated memory and that guard could never have
    // passed on any boot. Worse, it was a guard that FAILS CLOSED in a way that looks like
    // a real finding, which is the most expensive kind of wrong.
    //
    // The reservation is proved STRUCTURALLY instead - by which allocator can reach the
    // region, which is the thing that actually decides ownership, and all of it is already
    // established above:
    //   * it lies ABOVE vram_hi_base + vram_hi_size, and gmc_v12_0.cpp sizes that pool as
    //     vramSizeBytes - kVramHiTotalReserve - vram_hi_base exactly so this tail stays
    //     unmanaged. No allocator of ours can hand out a byte of it.
    //   * vram_alloc_hi has handed out nothing at all (guard 2, bytes_used == 0).
    //   * navi48_vram_apple_dest_check returned 3 = OUTSIDE the hi pool, so the residency
    //     copy's destination guard can never target it.
    //   * Apple carves its arena DOWNWARD from arenaTop and the whole arena is 68 MiB; the
    //     carve ends a further kRingArenaMargin below arenaBot (guard 8).
    //
    // The bytes are still read and REPORTED, because what is in memory we are about to
    // overwrite is worth knowing - but they are an OBSERVATION, never a refusal. Only a
    // failure of the MM window itself refuses here.
    uint64_t probedDw = 0, nonzero = 0, pages = 0;
    uint32_t firstVal = 0;
    bool readOk = true;
    for (uint64_t o = 0; o < total && readOk; o += kRingLeafBytes) {
        uint32_t w[kRingProbeDwords] = { 0 };
        const uint64_t at = ringBase + o;
        if (!navi48_vram_read_mm(at, w, kRingProbeDwords)) { readOk = false; break; }
        if (!pages) firstVal = w[0];
        pages++; probedDw += kRingProbeDwords;
        for (uint32_t i = 0; i < kRingProbeDwords; i++) if (w[i]) nonzero++;
    }
    if (!readOk) {
        HWLOG("ringmap: the MM window refused a content sample - REFUSING. Nothing reserved, "
              "nothing written.");
        if (count > 1) out[1] = 9;
        return 0;
    }
    HWLOG("ringmap: content observation (NOT a freeness test) - %llu dword(s) sampled over %llu "
          "page(s) across [%#llx..%#llx) on a %#llx stride: %llu nonzero, first dword %08x. VRAM is "
          "not zeroed at boot, so stale content here means nothing about ownership; dumped this "
          "region and found image-like data with no structure of a page table. The reservation "
          "rests on the STRUCTURAL guards above - above our hi pool, bytes_used 0, dest_check 3, "
          "and %llu MiB of clearance below Apple's downward arena carve - not on these bytes.",
          (unsigned long long)probedDw, (unsigned long long)pages, (unsigned long long)ringBase,
          (unsigned long long)(ringBase + total), (unsigned long long)kRingLeafBytes,
          (unsigned long long)nonzero, firstVal,
          (unsigned long long)((arenaBot - (l1Off + kRingL1Bytes)) >> 20));
    HWLOG("ringmap: the carve [%#llx..%#llx) is RESERVED for this boot - a kext-owned region; no "
          "allocator node is created and nothing frees it.",
          (unsigned long long)ringBase, (unsigned long long)(ringBase + total));

    gRingMap.reserved = true;
    gRingMap.base = ringBase; gRingMap.bytes = kRingRegionBytes;
    gRingMap.l1Off = l1Off;   gRingMap.vaBase = vaBase;

    // The census, in BOTH modes, before anything depends on it.
    ArenaCensus cen;
    ringmap_arena_census(arenaBot, arenaTop, ringBase, ringBase + total, cen);
    HWLOG("ringmap: ARENA CENSUS (read-only, nothing written) - %u page(s) of Apple's arena "
          "[%#llx..%#llx) examined, slot %u of each: %u zero + %u OURS + %u foreign = %u %s; %u "
          "unread. 'OURS' means a directory PDE (VALID, P clear, SYS clear, BFS 4) whose address "
          "lands inside our reservation [%#llx..%#llx) - which Apple cannot have written, since its "
          "page tables come only from this arena and its client pages only from vram_alloc_hi. "
          "First such entry %#018llx in page %#llx. Foreign entries are REPORTED AND NEVER TOUCHED.",
          cen.pages, (unsigned long long)arenaBot, (unsigned long long)arenaTop, kRingRootSlot,
          cen.zero, cen.ours, cen.foreign, cen.zero + cen.ours + cen.foreign,
          (cen.zero + cen.ours + cen.foreign == cen.pages) ? "= pages, ADD UP" : "!= pages, DO NOT ADD UP",
          cen.unread, (unsigned long long)ringBase, (unsigned long long)(ringBase + total),
          (unsigned long long)cen.firstOurs, (unsigned long long)cen.firstOursPage);
    // Print the WITNESSES. r94 reported "1 OURS + 17 foreign" and could
    // say nothing more - no address, no value, no page - which left the one question the
    // run turned on unanswerable without another boot. A logger that is defined but never
    // called is the same defect as a guard that is enforced-looking and enforces nothing.
    ringmap_census_log_foreign(cen);

    if (mode != 1) {
        HWLOG("ringmap: mode %u is READ-ONLY - the reservation above is reported and verified, the "
              "L1 block is NOT written. Pass `ringmap 1` to build it.", mode);
        uint64_t roRoot = 0, roSlot = 0;
        (void)ringmap_log_apple_slot(gcBase, fbStart, vramSize, roRoot, roSlot);
        if (count > 0)  out[0] = 1;
        if (count > 2)  out[2] = ringBase;
        if (count > 3)  out[3] = kRingRegionBytes;
        if (count > 4)  out[4] = l1Off;
        if (count > 9)  out[9] = vaBase;
        if (count > 10) out[10] = kRingRootSlot;
        if (count > 11) out[11] = roSlot;
        // The SAME packing as the build exit below. r94's read-only line
        // set out[12] to an unpacked freeSz while the build exit packed it, so the CLI -
        // which can only decode one layout - printed "197132288 page(s) = 0xbc00000000
        // bytes" and "0 OURS, 0 foreign" for a call whose own log line said 1 and 17. Two
        // exits must never hand userspace two layouts of the same scalar.
        if (count > 12) out[12] = ((uint64_t)cen.ours << 48) | ((uint64_t)cen.foreign << 32) |
                                  (freeSz >> 12);
        return 1;
    }

    // --- (4) build the kext-owned L1 block: kRingLeafCount 64 KiB leaf PTEs at
    // L1[0..167] covering the ring region, and zero for every entry above them.
    // Written through the MM window 64 dwords at a time (rule 81) and READ BACK,
    // every batch, exactly as the residency copy does.
    uint32_t written = 0, bad = 0;
    bool wok = true;
    for (uint32_t e = 0; e < kRingL1Entries && wok; e += 32) {   // 32 entries = 64 dwords
        uint32_t w[64] = { 0 }, b[64] = { 0 };
        for (uint32_t k = 0; k < 32; k++) {
            const uint32_t idx = e + k;
            uint64_t ent = 0;
            if (idx < kRingLeafCount)
                ent = ringmap_leaf(ringBase + (uint64_t)idx * kRingLeafBytes);
            w[k * 2]     = (uint32_t)(ent & 0xffffffffull);
            w[k * 2 + 1] = (uint32_t)(ent >> 32);
        }
        const uint64_t at = l1Off + (uint64_t)e * 8u;
        wok = navi48_vram_write_mm(at, w, 64) && navi48_vram_read_mm(at, b, 64);
        if (wok) {
            written += 32;
            for (uint32_t i = 0; i < 64; i++) if (b[i] != w[i]) bad++;
        }
    }
    if (!wok) {
        HWLOG("ringmap: the MM window refused a batch while writing our L1 block at vram+%#llx - "
              "PARTIAL WRITE of %u of %u entr(y/ies). Nothing in APPLE's table was touched, and "
              "nothing points at this block, so the partial write is inert.",
              (unsigned long long)l1Off, written, kRingL1Entries);
        if (count > 1) out[1] = 10;
        if (count > 6) out[6] = written;
        return 0;
    }
    // Rule 39: Apple HDP-flushes after writing memory the GPU reads. Nothing walks this
    // block yet; flush anyway so it is coherent the moment increment (iii) points at it.
    // navi48_hdp_flush_now() already existed and is already used from this file - notes
    // and the root-write review both claim this layer has no HDP accessor, and both
    // are wrong. It also does the sysmem_wmb() ahead of the flush.
    (void)navi48_hdp_flush_now();
    gRingMap.built = true; gRingMap.leaves = kRingLeafCount;
    gRingMap.entries = written; gRingMap.mismatched = bad;
    HWLOG("ringmap: L1 BLOCK BUILT at vram+%#llx - %u of %u entr(y/ies) written (%u leaf PTE(s) at "
          "L1[0..%u] covering [%#llx..%#llx), %u zero above them), read-back MISMATCHED %u. Leaf "
          "encoding pa | IS_PTE | MTYPE_GFX12_UC | FRAG 4 (64 KiB) | X | R | W | VALID - the "
          "encoding gmc_v12_0.cpp's vmfrag self-test proved on this silicon (notes 308, \"64K leaf "
          "ok (0 dw wrong)\"). Sample: L1[0] = %#018llx, L1[%u] = %#018llx, L1[%u] = %#018llx",
          (unsigned long long)l1Off, written, kRingL1Entries, kRingLeafCount, kRingLeafCount - 1u,
          (unsigned long long)ringBase,
          (unsigned long long)(ringBase + (uint64_t)kRingLeafCount * kRingLeafBytes),
          kRingL1Entries - kRingLeafCount, bad,
          (unsigned long long)ringmap_leaf(ringBase),
          kRingLeafCount - 1u,
          (unsigned long long)ringmap_leaf(ringBase + (uint64_t)(kRingLeafCount - 1) * kRingLeafBytes),
          kRingLeafCount, 0ull);

    // --- (4a') 0.0.385 — THE PRE-ARM CARVE FILL, BEHIND `gfxneuter 23 | 1 << 8`, OFF BY DEFAULT.
    //
    // THIS WRITES VRAM WE OWN. The destination is [ringBase, ringBase + XLAT12_GE_RING_TOTAL) - the GE rings of the
    // carve this very function has just proved ours through all eight of its guards (the free tail above
    // vram_hi_base + vram_hi_size, bytes_used 0, dest_check 3 = outside the hi pool, 64 MiB of clearance below
    // Apple's arena). It is the SAME navi48_vram_write_mm path step (4) and step (4b) already use. Nothing of
    // Apple's is touched, no register is written, and with the switch off not one byte of this block runs.
    //
    // It is placed HERE - after the L1 block, before the descriptor page - on purpose: the descriptor page lies at
    // ringBase + XLAT12_GE_RING_DESC_OFF, which is exactly ringBase + XLAT12_GE_RING_TOTAL, i.e. immediately ABOVE
    // the filled range, so the two never overlap; and writing the descriptor last means a descriptor read-back
    // failure can never be caused by the fill.
    if (gCaFillOn) {
        uint32_t nPages = 0;
        gCaFill.ran = 1u; gCaFill.at = ringBase; gCaFill.bytes = (uint64_t)XLAT12_GE_RING_TOTAL;
        gCaFill.vaBase = vaBase; gCaFill.ok = 0u; gCaFill.why = 0u;
        gCaFill.pages = 0u; gCaFill.dwords = 0u; gCaFill.us = 0u;
        gCaFill.firstWant = gCaFill.firstGot = gCaFill.lastWant = gCaFill.lastGot = 0u;
        if (!n48_ca_fill_pages_ok((uint64_t)XLAT12_GE_RING_TOTAL, &nPages)) {
            gCaFill.why = 1u;                    // the carve is not a whole number of pages the 16-bit tag can index
        } else {
            const uint64_t t0 = latch_now_us();
            uint32_t fbuf[64];
            bool fok = true;
            uint32_t fp = 0;
            for (; fp < nPages && fok; fp++) {
                const uint32_t dw = n48_ca_fill_dw(fp);
                for (uint32_t k = 0; k < 64u; k++) fbuf[k] = dw;
                const uint64_t pageAt = ringBase + (uint64_t)fp * N48_CA_PAGE_BYTES;
                for (uint32_t o = 0; o < N48_CA_PAGE_BYTES && fok; o += 256u) {   // 64 dwords = 256 B per call
                    fok = navi48_vram_write_mm(pageAt + o, fbuf, 64);
                    if (fok) gCaFill.dwords += 64u;
                }
            }
            gCaFill.pages = fok ? nPages : (fp ? fp - 1u : 0u);
            gCaFill.us = latch_now_us() - t0;
            if (!fok) gCaFill.why = 2u;
            else {
                // Rule 39: HDP-flush before reading back through the same window, exactly as (4) and (4b) do.
                (void)navi48_hdp_flush_now();
                // PROOF OF LANDING: read the FIRST and LAST page back and print both, so a run can say the fill
                // landed rather than assume it. One dword each - the whole page is the same dword by construction.
                uint32_t b0 = 0, bN = 0;
                const bool r0 = navi48_vram_read_mm(ringBase, &b0, 1);
                const bool rN = navi48_vram_read_mm(ringBase + (uint64_t)(nPages - 1u) * N48_CA_PAGE_BYTES, &bN, 1);
                gCaFill.firstWant = n48_ca_fill_dw(0u);        gCaFill.firstGot = r0 ? b0 : 0xFFFFFFFFu;
                gCaFill.lastWant  = n48_ca_fill_dw(nPages - 1u); gCaFill.lastGot = rN ? bN : 0xFFFFFFFFu;
                gCaFill.ok = (r0 && rN && b0 == gCaFill.firstWant && bN == gCaFill.lastWant) ? 1u : 0u;
                if (!gCaFill.ok) gCaFill.why = 3u;
            }
        }
        ca_fill_line("ringmap 1");
    }

    // --- (4b) 0.0.255: WRITE THE RING-OFFSETS DESCRIPTOR INTO OUR OWN PAGE.
    //
    // The merged NGG vertex stage loads the attribute-ring descriptor through s0:s1 from a
    // table one page past the rings (XLAT12_GE_RING_DESC_OFF;). Until now the
    // CLIENT wrote that table into its own Metal buffer and the kext only checked it. With
    // the rings coming from our own mapping there is no client buffer, so we write it —
    // using the SAME pure function the client used (xlat12_attr_ring_descriptor, already
    // compiled into this kext), and with OUR VA as the base, never a physical address: the
    // stage dereferences this through the GPU's page tables, so a physical address here
    // would be a silently wrong pointer.
    //
    // The whole 4 KiB page is zeroed first. VRAM IS NOT ZEROED AT BOOT (and r89 read
    // uninitialised garbage out of a freshly allocated arena page), so every dword we do
    // not write would otherwise be whatever this region happened to hold — and the identity
    // check this replaces required every dword outside the record to be zero.
    uint32_t descBad = 0;
    bool descOk = false;
    {
        const uint64_t descOff = ringBase + (uint64_t)XLAT12_GE_RING_DESC_OFF;
        const uint32_t zero[64] = { 0 };
        bool ok = true;
        for (uint32_t i = 0; i < 1024u && ok; i += 64u)
            ok = navi48_vram_write_mm(descOff + (uint64_t)i * 4u, zero, 64);
        uint32_t desc[4] = { 0, 0, 0, 0 }, back[4] = { 0, 0, 0, 0 };
        xlat12_attr_ring_descriptor(vaBase, XLAT12_GE_RING_TOTAL, desc);
        const uint64_t at = descOff + (uint64_t)XLAT12_RING_PS_ATTR_OFF;
        if (ok) ok = navi48_vram_write_mm(at, desc, 4);
        if (ok) ok = navi48_vram_read_mm(at, back, 4);
        if (ok) for (uint32_t k = 0; k < 4u; k++) if (back[k] != desc[k]) descBad++;
        descOk = ok && descBad == 0;
        (void)navi48_hdp_flush_now();
        HWLOG("ringmap: ring-offsets descriptor WRITTEN into OUR OWN page - table VA %#llx "
              "(vram+%#llx), record at +%#x = %08x %08x %08x %08x, reads back %08x %08x %08x "
              "%08x -> %s (%u mismatch(es)). The rest of the 4 KiB page was zeroed first "
              "because VRAM is not zeroed at boot. This is the table the merged NGG "
              "stage loads through s0:s1, and it now names OUR ring VA %#llx rather than a "
              "client buffer - which is what lets the render path stop needing a cooperating "
              "client.",
              (unsigned long long)(vaBase + XLAT12_GE_RING_DESC_OFF),
              (unsigned long long)at, XLAT12_RING_PS_ATTR_OFF,
              desc[0], desc[1], desc[2], desc[3], back[0], back[1], back[2], back[3],
              descOk ? "ok" : (ok ? "MISMATCH" : "the MM window REFUSED"), descBad,
              (unsigned long long)vaBase);
    }
    gRingMap.descOk = descOk ? 1u : 0u;
    gRingMap.descBad = descBad;

    // --- (4c) 0.0.413 — ZERO THE FENCE828 OWNED SLOT PAGE, AND STAMP THE
    // PER-BOOT EPOCH. The page is the LAST 4 KiB of the relocation arena, [ringBase + XLAT12_FENCE_PAGE_OFF,
    // +0x1000), immediately above the shortened arena and below the L1 block. VRAM IS NOT ZEROED AT BOOT and
    // it SURVIVES a warm reboot, so a stale value from a previous boot could otherwise sit in a slot: zeroing
    // here is what makes the per-boot epoch a second, independent guarantee rather than the only one. The same MM window
    // step (4b) uses. NOTE the arena SHRANK from 0xF000 to 0xE000 for exactly this page (XLAT12_RELOC_ARENA_BYTES), so
    // it neither overlaps a placement nor moves the descriptor page or the L1 block.
    {
        const uint64_t fenceOff = ringBase + (uint64_t)XLAT12_FENCE_PAGE_OFF;
        const uint32_t zero[64] = { 0 };
        bool fok = true;
        for (uint32_t i = 0; i < 1024u && fok; i += 64u)
            fok = navi48_vram_write_mm(fenceOff + (uint64_t)i * 4u, zero, 64);
        (void)navi48_hdp_flush_now();
        uint32_t fb0 = 0xFFFFFFFFu, fb1 = 0xFFFFFFFFu;
        const bool fr0 = fok && navi48_vram_read_mm(fenceOff, &fb0, 1);
        const bool fr1 = fok && navi48_vram_read_mm(fenceOff + 0xFFCu, &fb1, 1);
        // Stamp the epoch from the millisecond uptime, masked to 16 bits and never zero. A ring map built in the first
        // millisecond of a boot is not a real case, but if the stamp is 0 the gate refuses (EPOCH) rather than arm.
        gFenceEpoch = (uint32_t)((latch_now_us() / 1000ull) & 0xFFFFu);
        if (gFenceEpoch == 0u) gFenceEpoch = 1u;
        HWLOG("ringmap: fence828 owned slot page ZEROED at vram+%#llx (VA %#llx) = %#x bytes = %u slot(s) x 4 B; "
              "first %08x last %08x -> %s; epoch %#x; arena now +%#x..+%#x (%#x B), no overlap.",
              (unsigned long long)fenceOff, (unsigned long long)(vaBase + XLAT12_FENCE_PAGE_OFF),
              (unsigned)XLAT12_FENCE_PAGE_BYTES, 1024u, fb0, fb1,
              (fok && fr0 && fr1 && fb0 == 0u && fb1 == 0u) ? "ZERO" : "NOT ZERO (stale)",
              gFenceEpoch, (unsigned)XLAT12_RELOC_ARENA_OFF,
              (unsigned)(XLAT12_RELOC_ARENA_OFF + XLAT12_RELOC_ARENA_BYTES), (unsigned)XLAT12_RELOC_ARENA_BYTES);
    }

    // --- (5) VERIFY WITH OUR OWN WALKER. This is the same arithmetic vmib runs against
    // Apple's table (root index, L1 index, P bit, 64 KiB leaf), run against OUR block.
    // It deliberately starts at our L1 block rather than at a root PDE, because NOTHING
    // in Apple's table points here — which is the entire point of this increment.
    struct { uint64_t va; bool mapped; const char *what; } probe[6];
    probe[0].va = vaBase;                                    probe[0].mapped = true;
    probe[0].what = "the first 64 KiB page (the attribute ring base)";
    probe[1].va = vaBase + kRingLeafBytes;                   probe[1].mapped = true;
    probe[1].what = "the second page";
    probe[2].va = vaBase + XLAT12_GE_RING_POS_OFF;           probe[2].mapped = true;
    probe[2].what = "the position ring";
    probe[3].va = vaBase + XLAT12_GE_RING_PRIM_OFF + 0x1234; probe[3].mapped = true;
    probe[3].what = "the primitive ring, mid-page";
    probe[4].va = vaBase + (uint64_t)(kRingLeafCount - 1) * kRingLeafBytes + 0xfffc;
    probe[4].mapped = true; probe[4].what = "the last mapped page, last dword";
    // THIS EXPECTATION IS DELIBERATELY INVERTED. Every boot from r82 to
    // r90 required this page NOT to resolve, because the region stopped one leaf short of
    // it. The region now includes it, so it MUST resolve - and the probe is kept rather
    // than deleted precisely so the inversion is measured instead of assumed. A 5/6 here,
    // with this the failing probe, means the new geometry is wrong.
    probe[5].va = vaBase + XLAT12_GE_RING_DESC_OFF;          probe[5].mapped = true;
    probe[5].what = "the ring-descriptor page, now INSIDE the mapping (0.0.255) - must resolve";

    uint32_t probes = 0, probeBad = 0;
    for (uint32_t p = 0; p < 6; p++) {
        const uint64_t va = probe[p].va;
        const uint32_t rIdx = (uint32_t)((va - startVa) >> 28);
        const uint32_t lIdx = (uint32_t)((va >> 16) & 0xfffu);
        probes++;
        if (rIdx != kRingRootSlot) {
            probeBad++;
            HWLOG("ringmap: walk VA %#llx (%s) - root index %u is NOT the slot this region is "
                  "designed for (%u) - MISMATCH", (unsigned long long)va, probe[p].what,
                  rIdx, kRingRootSlot);
            continue;
        }
        uint32_t dw[2] = { 0, 0 };
        const uint64_t entOff = l1Off + (uint64_t)lIdx * 8u;
        if (!navi48_vram_read_mm(entOff, dw, 2)) {
            probeBad++;
            HWLOG("ringmap: walk VA %#llx (%s) - cannot read our L1 entry at vram+%#llx - MISMATCH",
                  (unsigned long long)va, probe[p].what, (unsigned long long)entOff);
            continue;
        }
        const uint64_t ent = ((uint64_t)dw[1] << 32) | dw[0];
        const bool valid  = (ent & 1ull) != 0;
        const bool isLeaf = ((ent >> 63) & 1ull) != 0;
        if (!probe[p].mapped) {
            if (valid) probeBad++;
            HWLOG("ringmap: walk VA %#llx (%s) -> root[%u] L1[%#x] @ vram+%#llx = %#018llx : %s",
                  (unsigned long long)va, probe[p].what, rIdx, lIdx,
                  (unsigned long long)entOff, (unsigned long long)ent,
                  valid ? "VALID, which it must NOT be - MISMATCH"
                        : "NOT VALID, as designed - the walk stops here");
            continue;
        }
        const uint64_t want = ringBase + (va - vaBase);
        const uint64_t got  = (ent & 0x0000FFFFFFFFF000ull) + (va & (kRingLeafBytes - 1));
        const bool okWalk = valid && isLeaf && (got == want);
        if (!okWalk) probeBad++;
        HWLOG("ringmap: walk VA %#llx (%s) -> root[%u] L1[%#x] @ vram+%#llx = %#018llx | P=%u "
              "valid=%u sys=%u FRAG=%u MTYPE=%u -> VRAM %#llx ; expected VRAM %#llx -> %s",
              (unsigned long long)va, probe[p].what, rIdx, lIdx, (unsigned long long)entOff,
              (unsigned long long)ent, (unsigned)((ent >> 63) & 1ull),
              (unsigned)(ent & 1ull), (unsigned)((ent >> 1) & 1ull),
              (unsigned)((ent >> 7) & 0x1full), (unsigned)((ent >> 54) & 3ull),
              (unsigned long long)got, (unsigned long long)want,
              okWalk ? "RESOLVES CORRECTLY" : "MISMATCH");
    }
    gRingMap.probes = probes; gRingMap.probeBad = probeBad;
    HWLOG("ringmap: our own walk resolved %u of %u probe(s) exactly as designed (%u mismatch(es)). "
          "This proves the L1 block and its leaves are RIGHT while nothing is live - the walk runs "
          "on our block because Apple's table does not point at it and this verb will not make it.",
          probes - probeBad, probes, probeBad);

    // --- (6) the "nothing is live" measurement. Read the slot the design wants in
    // whatever root Apple's CONTEXT2 names right now, and REPORT it. Read-only.
    uint64_t appleRoot = 0, appleSlot = 0;
    (void)ringmap_log_apple_slot(gcBase, fbStart, vramSize, appleRoot, appleSlot);

    const uint32_t status = (bad == 0 && probeBad == 0) ? 2u : 3u;
    HWLOG("ringmap: DONE - status %u (%s). Reserved [%#llx..%#llx) = %#llx; L1 block vram+%#llx; "
          "%u leaf entr(y/ies); %u L1 entr(y/ies) written with %u read-back mismatch(es); %u walk "
          "probe(s) with %u mismatch(es). Counts: %u leaf + %u zero = %u = the %u entries of a "
          "%#llx-byte block -> %s. NOTHING was written into Apple's page table.",
          status, status == 2 ? "built and verified" : "built, but a check MISMATCHED",
          (unsigned long long)ringBase, (unsigned long long)(ringBase + total),
          (unsigned long long)total, (unsigned long long)l1Off, kRingLeafCount,
          written, bad, probes, probeBad,
          kRingLeafCount, kRingL1Entries - kRingLeafCount, kRingL1Entries, kRingL1Entries,
          (unsigned long long)kRingL1Bytes,
          (kRingLeafCount + (kRingL1Entries - kRingLeafCount) == kRingL1Entries) ? "ADD UP"
                                                                                : "DO NOT ADD UP");

    if (count > 0)  out[0] = status;
    if (count > 1)  out[1] = 0;
    if (count > 2)  out[2] = ringBase;
    if (count > 3)  out[3] = kRingRegionBytes;
    if (count > 4)  out[4] = l1Off;
    if (count > 5)  out[5] = kRingLeafCount;
    if (count > 6)  out[6] = written;
    if (count > 7)  out[7] = bad;
    if (count > 8)  out[8] = ((uint64_t)probes << 32) | probeBad;
    if (count > 9)  out[9] = vaBase;
    if (count > 10) out[10] = kRingRootSlot;
    if (count > 11) out[11] = appleSlot;
    // The census rides PACKED WITH freeSz, because ringmap has no free
    // out-scalar and kAccelExtraScalars is a hard ceiling (a 14th is dropped silently).
    //
    // An earlier version of this line wrote the census into out[11] two lines above the
    // existing appleSlot assignment, so the later line simply won and the census was
    // silently discarded - the same class of defect as's never-set scalars and
    //'s early-return zeros, and one no compiler can catch. freeSz is a byte count
    // of the free tail (188 MiB measured) and fits in 32 bits with room to spare, so the
    // two share one scalar honestly rather than overwriting each other.
    if (count > 12) out[12] = ((uint64_t)cen.ours << 48) | ((uint64_t)cen.foreign << 32) |
                              (freeSz >> 12);   // freeSz in 4 KiB pages
    return status;
}

// ---------------------------------------------------------------------------
// `vmctx` (54). MILESTONE 3 step 4, the OBSERVE BOOT of
// notes/an internal review note.1. READ-ONLY in the strongest sense: it
// writes nothing into Apple's page tables, nothing into Apple's objects, no
// register and no VRAM. Everything it reports it read.
//
// It is the on-demand half of the slot-40/41 instrument above. Run it WHILE A
// METAL CLIENT IS ALIVE and it answers the four questions.1 asks:
//
//   1. does slot 40 fire at all, and for how many contexts (if it never fires,
//      Apple reaches the VMM by a path that does not go through Hardware slot 93
//      on this boot, and the hook point has to move to AMDAccelTask::init);
//   2. does ctx+0x98+0x20, read while the context is live, agree with the root
//      `vmroots` derives from Apple's SDMA CONTEXT2 BASE write - the cross-check
//      that turns the review's.2 disassembly into a measurement;
//   3. is that root inside Apple's arena and 4 KiB aligned, and what do root[0]
//      and root[511] read (the preconditions of review guards G2, G3 and G4);
//   4. do GFXHUB engine 17's invalidation range registers still read
//      0xFFFFFFFF / 0x1F, so that a VMID-2 request there is a FULL-RANGE
//      invalidate and no encodeInvalidationRange is needed (review.2).
//
// out[0]=state bits (1 observe pair installed, 2 geometry refused, 4 the VMM was
// hooked at all), [1]=creates, [2]=releases, [3]=live contexts, [4]/[5]=the root
// NOW of the first two live contexts, [6]=Apple's live CONTEXT2-derived root,
// [7]=how many live roots equal it, [8]=(ENG17 ADDR_RANGE_LO32 << 32) | HI32,
// [9]=root[511] of the first live context (READ, never written), [10]=(contexts
// whose root was NON-ZERO at create << 32) | the first context's root at create,
// [11]=the most recent root at release, [12]=(table overflow << 32) | entries used.
// Returns 1 when it reported, 0 when it refused.
uint32_t hw_hook_vm_context_observe(uint64_t arg, uint64_t *out, unsigned count) {
    (void)arg;
    if (!out) count = 0;
    for (unsigned i = 0; i < count; i++) out[i] = 0;

    const uint32_t gcBase = navi48_gc_base();
    if (gcBase == 0) { HWLOG("vmctx: GC base unresolved - REFUSING"); return 0; }
    uint64_t fbStart = 0, vramSize = 0;
    if (!navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("vmctx: VRAM aperture unknown - REFUSING"); return 0;
    }
    const uint64_t arenaTop = vramSize - amdgpu::kVramHiTailReserve;
    const uint64_t arenaBot = arenaTop - kAppleArenaSize;

    HWLOG("vmctx: OBSERVE ONLY - this verb and the slot-40/41 hooks write NOTHING into Apple's "
          "page tables, Apple's objects, any register or VRAM. The single 8-byte root PDE write "
          "is increment (iii) and is NOT in this build.");
    HWLOG("vmctx: hook state - observe pair %s%s, VMM vtable %s. Apple's page-table arena "
          "[%#llx..%#llx) = %llu MiB (isInVMReservedPool @0xbe149c2 tests base + %#llx).",
          gVmCtxHooked ? "INSTALLED" : "NOT installed",
          gVmCtxGeomBad ? " (geometry check REFUSED slots 40/41)" : "",
          gVmmVt ? "hooked" : "never hooked - hook_getVmm has not seen a VM manager this boot",
          (unsigned long long)arenaBot, (unsigned long long)arenaTop,
          (unsigned long long)(kAppleArenaSize >> 20), (unsigned long long)kAppleArenaSize);

    // Apple's live CONTEXT2 root, the SDMA-derived value this cross-checks against.
    const uint32_t bLo = navi48_reg_read32(gcBase + 0x1693);
    const uint32_t bHi = navi48_reg_read32(gcBase + 0x1694);
    const uint64_t appleRoot = ((((uint64_t)bHi << 32) | bLo)) & 0x0000FFFFFFFFF000ull;
    HWLOG("vmctx: Apple's live GCVM_CONTEXT2 PAGE_TABLE_BASE (dw %#x/%#x) = %08x:%08x -> root "
          "%#llx%s", gcBase + 0x1693, gcBase + 0x1694, bHi, bLo,
          (unsigned long long)appleRoot,
          appleRoot ? ((appleRoot >= arenaBot && appleRoot < arenaTop)
                       ? " (inside Apple's arena)" : " (OUTSIDE Apple's arena)")
                    : " - no client VM context is programmed right now");

    // Review.2's cheap settling read: engine 17's invalidation range.
    // GFXHUB GCVM_INVALIDATE_ENG0_ADDR_RANGE_LO32 is dword 0x166b with
    // eng_addr_distance 2 (gmc_v12_0.cpp gfxhub init), so engine 17 is
    // 0x166b + 17*2 = 0x168d, and its HI32 is 0x168e. BASE_IDX 0, hence
    // navi48_gc_base(). Rule 66: these are ABSOLUTE dwords.
    const uint32_t eng17Lo = navi48_reg_read32(gcBase + 0x168d);
    const uint32_t eng17Hi = navi48_reg_read32(gcBase + 0x168e);
    HWLOG("vmctx: GCVM_INVALIDATE_ENG17_ADDR_RANGE_LO32 (dw %#x) = %#010x, HI32 (dw %#x) = %#010x "
          "-> %s. hub_program_invalidation arms all 18 engines over the whole address space, so a "
          "VMID-2 request on engine 17 is a FULL-RANGE L2_PTES + L2_PDE0/1/2 + L1_PTES invalidate "
          "and review.2's encodeInvalidationRange question does not arise.",
          gcBase + 0x168d, eng17Lo, gcBase + 0x168e, eng17Hi,
          (eng17Lo == 0xFFFFFFFFu && eng17Hi == 0x1Fu)
              ? "0xFFFFFFFF / 0x1F as hub_program_invalidation left them - FULL RANGE"
              : "NOT the full range this boot - review.2's assumption does NOT hold");

    // The table. Every live context is re-read NOW, behind the identity check.
    uint32_t used = 0, liveN = 0, matches = 0;
    uint32_t releasedN = 0, releasedWithRoot = 0;   // 0.0.248, the two-client boot
    uint64_t liveRoot[2] = { 0, 0 };
    uint64_t firstLive511 = 0, lastRelease = 0, firstCreateRoot = 0;
    bool haveFirstCreate = false;
    for (unsigned i = 0; i < kVmCtxSlots; i++) {
        const VmCtxObs &e = gVmCtx[i];
        if (e.state == 0) continue;
        used++;
        if (!haveFirstCreate) { firstCreateRoot = e.rootAtCreate; haveFirstCreate = true; }
        if (e.state == 2) {
            lastRelease = e.rootAtRelease;
            releasedN++;
            if (e.rootAtRelease) releasedWithRoot++;
            HWLOG("vmctx: entry %u - create #%u ctx %p task %p: RELEASED as release #%u, with %u "
                  "createVMContext call(s) having happened by then. root at create %#018llx, "
                  "root at release %#018llx. Apple has recycled this root page back into the arena "
                  "allocator, so it is NOT a write target (review.1, r80).",
                  i, e.seq, e.ctx, e.task, e.relSeq, e.createsAtRelease,
                  (unsigned long long)e.rootAtCreate,
                  (unsigned long long)e.rootAtRelease);
            // Vmctx-recycle-check. r80/ found Apple reallocating a dead
            // client's root page as an ordinary PTE page inside one boot, but that was
            // read through vmroots, which can only see the page the SDMA stream names.
            // Here we know the exact page a released context USED to own, so read it
            // directly: a root table reads 1 VALID + 511 zero, a recycled PTE page reads
            // VALID entries with sys=1 at index 511 too. READ-ONLY, through the MM window,
            // and only for an address we already proved is inside Apple's arena.
            if (e.rootAtRelease && (e.rootAtRelease & 0xFFFull) == 0 &&
                e.rootAtRelease >= arenaBot && e.rootAtRelease < arenaTop) {
                bool rrok = false;
                const uint64_t oldOff = vmib_to_vram_off(e.rootAtRelease, fbStart, vramSize, rrok);
                if (rrok) {
                    uint32_t o0[2] = { 0, 0 }, o511[2] = { 0, 0 };
                    const bool q0 = navi48_vram_read_mm(oldOff, o0, 2);
                    const bool q5 = navi48_vram_read_mm(oldOff + 511ull * 8ull, o511, 2);
                    const uint64_t v0   = q0 ? (((uint64_t)o0[1] << 32) | o0[0]) : 0;
                    const uint64_t v511 = q5 ? (((uint64_t)o511[1] << 32) | o511[0]) : 0;
                    HWLOG("vmctx: entry %u - RECYCLE CHECK on the page this released context "
                          "owned, vram+%#llx: [0] = %#018llx (valid=%u sys=%u), [511] = %#018llx "
                          "(valid=%u sys=%u) -> %s. This is the r80/ hazard read directly "
                          "instead of through vmroots. NOTHING was written.",
                          i, (unsigned long long)oldOff, (unsigned long long)v0,
                          (unsigned)(v0 & 1ull), (unsigned)((v0 >> 1) & 1ull),
                          (unsigned long long)v511, (unsigned)(v511 & 1ull),
                          (unsigned)((v511 >> 1) & 1ull),
                          (v511 & 1ull)
                              ? "index 511 is VALID - the page is NO LONGER a root table with a "
                                "free slot 511; on this page guard G4 would REFUSE, which is the "
                                "correct outcome"
                              : "index 511 still reads invalid");
                }
            }
            continue;
        }
        uint64_t rootNow = 0;
        const char *why = "ok";
        const bool ok = vmctx_read_root(e, rootNow, &why);
        if (liveN < 2) liveRoot[liveN] = rootNow;
        liveN++;
        const bool inArena = rootNow >= arenaBot && rootNow < arenaTop;
        const bool aligned = (rootNow & 0xFFFull) == 0;
        if (rootNow && appleRoot && rootNow == appleRoot) matches++;
        HWLOG("vmctx: entry %u - create #%u ctx %p task %p: LIVE. root at create %#018llx; ROOT NOW "
              "(ctx+0x98+0x20) = %#018llx (%s) - %s, %s; vs Apple's CONTEXT2 root %#llx -> %s",
              i, e.seq, e.ctx, e.task, (unsigned long long)e.rootAtCreate,
              (unsigned long long)rootNow, ok ? "identity check passed" : why,
              inArena ? "inside Apple's arena" : "NOT inside Apple's arena",
              aligned ? "4 KiB aligned" : "NOT 4 KiB aligned",
              (unsigned long long)appleRoot,
              (rootNow && appleRoot && rootNow == appleRoot)
                  ? "AGREES - the object's own root is the one Apple programmed"
                  : (rootNow == 0 ? "no root allocated yet (no mapVA has run for this context)"
                                  : "DISAGREES"));
        if (!ok || !rootNow || !inArena || !aligned) continue;
        // root[0] and root[511], read through the MM window. root[0] is review
        // guard G3's content test; root[511] is G4's precondition. READ ONLY.
        bool rok = false;
        const uint64_t rootOff = vmib_to_vram_off(rootNow, fbStart, vramSize, rok);
        if (!rok) { HWLOG("vmctx: entry %u - root %#llx is outside VRAM, not read",
                          i, (unsigned long long)rootNow); continue; }
        uint32_t d0[2] = { 0, 0 }, d511[2] = { 0, 0 };
        const bool g0 = navi48_vram_read_mm(rootOff, d0, 2);
        const bool g5 = navi48_vram_read_mm(rootOff + 511ull * 8ull, d511, 2);
        const uint64_t e0 = g0 ? (((uint64_t)d0[1] << 32) | d0[0]) : 0;
        const uint64_t e511 = g5 ? (((uint64_t)d511[1] << 32) | d511[0]) : 0;
        if (liveN == 1) firstLive511 = e511;
        HWLOG("vmctx: entry %u - root[0] @ vram+%#llx = %#018llx | valid=%u P=%u sys=%u target "
              "%#llx (%s); hi&0xFF000000 = %#010x (%s). Review guard G3 wants VALID, P=0, sys=0 and "
              "a target INSIDE the arena -: on stale VRAM the VALID bit alone is worthless, so "
              "the arena-range clause is what carries G3.",
              i, (unsigned long long)rootOff, (unsigned long long)e0,
              (unsigned)(e0 & 1ull), (unsigned)((e0 >> 63) & 1ull), (unsigned)((e0 >> 1) & 1ull),
              (unsigned long long)(e0 & 0x0000FFFFFFFFF000ull),
              ((e0 & 0x0000FFFFFFFFF000ull) >= arenaBot && (e0 & 0x0000FFFFFFFFF000ull) < arenaTop)
                  ? "inside the arena" : "NOT inside the arena",
              (unsigned)((e0 >> 32) & 0xFF000000u),
              (((e0 >> 32) & 0xFF000000u) == 0x10000000u) ? "converted gfx12 form"
              : (((e0 >> 32) & 0xFF000000u) == 0x20000000u) ? "Apple's untranslated gfx10 form"
              : "NEITHER of the two forms this project has measured");
        HWLOG("vmctx: entry %u - root[511] @ vram+%#llx = %#018llx (valid=%u). This is the slot "
              "increment (iii) would write and review guard G4 demands read EXACTLY zero. THIS "
              "VERB DID NOT WRITE IT and will not.",
              i, (unsigned long long)(rootOff + 511ull * 8ull), (unsigned long long)e511,
              (unsigned)(e511 & 1ull));
    }

    HWLOG("vmctx: DONE - %u createVMContext call(s), %u releaseVMContext call(s), %u table "
          "entr(y/ies) used (%u live, %u RELEASED of which %u had a NON-ZERO root at release, "
          "%u overflowed the %u-entry table), %u live root(s) AGREE with "
          "Apple's CONTEXT2 root. Context pointer REUSE event(s): %u. "
          "Contexts whose root was NON-ZERO at create: %u of %u - %s. "
          "NOTHING was written anywhere.",
          gVmCtxCreates, gVmCtxReleases, used, liveN, releasedN, releasedWithRoot,
          gVmCtxOverflow, kVmCtxSlots, matches, gVmCtxPtrReuse,
          gVmCtxNonZeroAtCreate, gVmCtxCreates,
          gVmCtxNonZeroAtCreate == 0
              ? "0 is the PREDICTION: AMDHWVMContext::init zeroes the AMD_VMPT_CTL and the root "
                "block is allocated lazily at the first mapVA"
              : "NON-ZERO, which falsifies the lazy-allocation reading of AMDHWVMContext::init");

    if (count > 0)  out[0] = (gVmCtxHooked ? 1u : 0u) | (gVmCtxGeomBad ? 2u : 0u) |
                             (gVmmVt ? 4u : 0u);
    if (count > 1)  out[1] = gVmCtxCreates;
    if (count > 2)  out[2] = gVmCtxReleases;
    if (count > 3)  out[3] = liveN;
    if (count > 4)  out[4] = liveRoot[0];
    if (count > 5)  out[5] = liveRoot[1];
    if (count > 6)  out[6] = appleRoot;
    if (count > 7)  out[7] = matches;
    if (count > 8)  out[8] = ((uint64_t)eng17Lo << 32) | eng17Hi;
    if (count > 9)  out[9] = firstLive511;
    if (count > 10) out[10] = ((uint64_t)gVmCtxNonZeroAtCreate << 32) | (firstCreateRoot & 0xFFFFFFFFull);
    if (count > 11) out[11] = lastRelease;
    if (count > 12) out[12] = ((uint64_t)gVmCtxOverflow << 32) | used;
    return 1;
}

// ---------------------------------------------------------------------------
// `rootwrite` (55). MILESTONE 3 step 4 increment (iii): THE SINGLE
// 8-BYTE ROOT PDE WRITE, the first write this project has ever made into a live
// Apple VM page table.
//
// Guard G5's input, measured rather than assumed.
//
// Review.2 G5 is "no pending PTEPDE in any Apple SDMA IB has a destination in
// [root, root + 0x1000)". Passing the predicate a hardcoded 0 would make G5
// decorative - the guard would read as enforced while enforcing nothing - so this
// walks Apple's rings read-only and COUNTS. It is the same traversal xlat-regs
// does (enumerate rings, find INDIRECT packets, read each IB, decode by stride),
// with every buffer ours and nothing written back anywhere.
//
// A PTEPDE writes `count` 8-byte entries from `dst`, so the range it dirties is
// [dst, dst + count*8) and the test is an overlap, not equality.
static uint32_t rootwrite_pending_ptepde(uint64_t rootPage, uint32_t &ibsOverCapOut,
                                         uint32_t &ringsWalkedOut, uint32_t &pageWideOut) {
    ibsOverCapOut = 0; ringsWalkedOut = 0; pageWideOut = 0;
    if (!rootPage) return 0;
    // R88 refused here, and the refusal was our defect, not Apple's doing.
    //
    // The original test was the whole 4 KiB page, which is what review.2 literally
    // specifies. It hit on a PTEPDE writing ONE entry at [root, root+8) - that is
    // root[0], the write that CREATED the root, and it had demonstrably already
    // executed, because root[0] reads back 0x10000003d6c01001. A ring buffer holds what
    // was WRITTEN, not what is OUTSTANDING, so "present in the ring" is not "pending",
    // and a page-wide test over ring contents refuses for as long as any client lives -
    // which would make the write permanently unreachable.
    //
    // The hazard the guard actually exists for is "Apple's queued PTEPDE lands after us
    // and REVERTS THE SLOT" - our 8 bytes at index 511. The refusal is keyed on those,
    // and the page-wide count is still measured and REPORTED, because Apple being active
    // anywhere in this page is worth knowing even when it cannot touch our entry.
    const uint64_t slotLo = rootPage + (uint64_t)kRingRootSlot * 8ull;
    const uint64_t slotHi = slotLo + 8ull;
    const uint64_t lo = rootPage, hi = rootPage + 0x1000ull;

    AppleSdmaChan rings[8] {};
    const uint32_t nRings = sdma_enumerate_apple_rings(rings, 8, "rootwrite");
    if (nRings == 0) return 0;

    uint32_t hits = 0;
    for (uint32_t ri = 0; ri < nRings; ri++) {
        char *r = reinterpret_cast<char *>(rings[ri].ring);
        if (!r) continue;
        const uint64_t wptr = *reinterpret_cast<volatile uint64_t *>(r + 0x58);
        void *cpu = *reinterpret_cast<void *volatile *>(r + kRingCpuBufOff);
        if (!wptr || !cpu || reinterpret_cast<uintptr_t>(cpu) < kKernelHalfBase) continue;
        ringsWalkedOut++;
        const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(cpu);
        bool ringShort = false;
        const uint32_t n = apple_ring_scan_len(r, wptr, "rootwrite", rings[ri].chanId,
                                               ringShort);
        for (uint32_t i = 0; i + 3 < n; i++) {
            if ((d[i] & 0xFF) != 4) continue;                  // INDIRECT
            const uint64_t ib = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            const uint32_t szDw = d[i + 3];
            if (ib == 0 || szDw == 0) continue;
            if (szDw > kSdmaIbMaxDwords) {
                // Rule 72: log every skip with its size; a silent cap once hid a
                // 2240-dword IB from every takeover verb for three runs.
                ibsOverCapOut++;
                HWLOG("rootwrite: chan %u IB %#llx is %u dwords, over the %u-dword cap "
                      "- NOT scanned for guard G5", rings[ri].chanId,
                      (unsigned long long)ib, szDw, kSdmaIbMaxDwords);
                continue;
            }
            uint32_t *buf = sdma_ib_scratch(kIbSlotRootWrite);
            if (!buf) continue;
            if (!navi48_gart_read_range(ib, buf, szDw * 4u)) continue;
            for (uint32_t k = 0; k < szDw; ) {
                const uint32_t op = buf[k] & 0xFF;
                const SdmaStride *st = sdma_stride_for(op);
                if (!st || k + st->dwords > szDw) break;   // unknown stride: stop THIS IB
                if (op == 12) {                            // PTEPDE
                    const uint64_t dst = ((uint64_t)buf[k + 2] << 32) | buf[k + 1];
                    const uint64_t cnt = (uint64_t)buf[k + 9] + 1ull;
                    const uint64_t end = dst + cnt * 8ull;
                    if (dst < hi && end > lo) {
                        pageWideOut++;
                        const bool ours = (dst < slotHi && end > slotLo);
                        if (ours) hits++;
                        HWLOG("rootwrite: G5 %s - chan %u IB %#llx dw %u writes %llu "
                              "entr(y/ies) at %#llx..%#llx, inside the root page "
                              "[%#llx..%#llx). Our slot 511 is [%#llx..%#llx).%s",
                              ours ? "HIT - this one can REVERT OUR ENTRY"
                                   : "observation (in the page, NOT our slot)",
                              rings[ri].chanId, (unsigned long long)ib, k,
                              (unsigned long long)cnt, (unsigned long long)dst,
                              (unsigned long long)end, (unsigned long long)lo,
                              (unsigned long long)hi, (unsigned long long)slotLo,
                              (unsigned long long)slotHi,
                              ours ? "" : " A ring holds what was written, not what is "
                                          "outstanding, so this may be long since executed "
                                          ".");
                    }
                }
                k += st->dwords;
            }
        }
    }
    return hits;
}

// THE ARM, defined ONCE and called by both the `rootwrite` verb and
// the mapVA hook. Everything from "read the two entries the guards judge" to the
// two-call write lives here, so there is exactly one piece of code in this project
// that writes into a live Apple page table.
//
// `perform` false evaluates every guard and writes nothing (the verb's report-only
// mode). Returns kRootWriteOk when permitted, else the first guard that refused; the
// detail both callers report is left in gLastArm.
// 0.0.261 instrument D's per-scan counts. MOVED here in 0.0.356 so that the
// arm itself can use the same full-vocabulary walk for G5 (review change 3), with the
// slot-511 classification below added. D's own output is unchanged.
struct RootPageScan {
    uint32_t rings, ibs, ibsOverCap;
    uint32_t pkts, overlap, elsewhereAddr, noAddr, unknownStride;
    uint32_t ctrlRoot0;     // POSITIVE CONTROL: PTEPDEs landing exactly at root[0]
    // Of the packets touching the page, which can reach OUR slot 511.
    uint32_t slotDecoded;   // WRITE/COPY/PTEPDE whose DECODED range covers [slot, slot+8) - G5 refuses
    uint32_t slotFill;      // CONST_FILL starting at or below the slot inside the page; its length
                            // unit is NOT established, so it MAY reach the slot. Reported:
                            // this is the block-clear, and the G5 witness is what decides it.
    uint32_t slotOther;     // an 8-byte-destination packet (FENCE, memory POLL) aimed AT the slot
};
static void rootpage_packet_scan(uint64_t rootPage, RootPageScan &s);

// What only the owner-selected verb mode supplies. Every other caller
// passes nullptr and gets the pre-0.0.356 inputs for these clauses (neutral).
struct RootArmExtra {
    uint32_t ownerRequired, ownerOk;   // G1 owner clause
    uint32_t ctx2Required, ctx2Agrees; // G1 VMID-2 clause
    uint32_t measurePower;             // G8: read RLC_GPM_STAT / RLC_PG_CNTL at the write
    // WHOSE TLB the post-write invalidate is for. ZERO means NOT SUPPLIED, and the
    // write path then issues exactly the call it has issued since 0.0.244 - navi48_gmc_flush_tlb_vmid(2, 0).
    // Every caller that passes nullptr (hook_mapVA, `rearmdrain`, render_drain_keystone) and the `rootwrite`
    // verb (whose `ex` is memset to 0 and which sets only the four fields above) are therefore bit-for-bit
    // unchanged: same VMID, same flush type, same position in the sequence. ONLY commit_keystone_arm sets it,
    // to the VMID gfx_keystone.h's clauses 3/6/7 have already bound, re-read and proven in hardware. Zero is
    // never a legal value to want here - the keystone refuses now_vmid == 0 at clause 7 - so the sentinel
    // cannot collide with a VMID any caller could mean.
    uint32_t tlbVmid;
};
// What the write path invalidates when nobody says otherwise. This IS the historical hard-coded 2.
static constexpr uint32_t kRootArmDefaultTlbVmid = 2u;
// hook_unmapVA's withdraw/re-arm sit ~9600 lines ABOVE this declaration and so spell the
// fallback as the literal 2u. This pins the pair: if the default ever moves, that literal stops matching here.
static_assert(kRootArmDefaultTlbVmid == 2u,
              "hook_unmapVA's withdraw/re-arm fallback is spelled 2u and must equal this default");

struct RootArmResult {
    uint32_t guard;   // kRootWriteOk, or the first refusing guard
    uint32_t status;  // 0 refused, 1 permitted but not performed, 2 written+verified, 3 mismatch
    uint64_t root, ent0, ent511, want, back, at;
    uint32_t hdp, tlb, fault, pending, ringsWalked, overCap, pageWide;
    uint32_t tlbVmid;                  // The VMID the post-write invalidate was issued for
    // The new evidence, kept in the result so the verb can return it.
    uint32_t idNow;                    // G1 identity RE-READ at the write (vtable, task, root)
    uint32_t witness;                  // G5 block-clear witness known for THIS root
    uint64_t xEnt0;                    // root[0] as read at the transition
    uint32_t slotDecoded, slotFill, slotOther, scanStops, scanOverCap, scanIbs, scanCtrl;
    uint32_t powerMeasured, gpmBefore, pgCntl, gpmAfter, powerOn;
    uint32_t faultBefore;              // GCVM_L2_PROTECTION_FAULT_STATUS_LO32 just before the write
};
static RootArmResult gLastArm {};

// (review change 4) read-only RLC power status, GC BASE_IDX 1 (in-tree
// ref/linux-asic-reg/gc_12_0_0_offset.h: regRLC_GPM_STAT 0x4e6c, regRLC_PG_CNTL 0x4c43).
// Returns false when the segment is unresolved. NOTHING is written.
static bool rootwrite_read_rlc_power(uint32_t &gpm, uint32_t &pg) {
    gpm = 0xFFFFFFFFu; pg = 0xFFFFFFFFu;
    const uint32_t gc1 = navi48_gc_base_seg(1);
    if (!gc1) return false;
    gpm = navi48_reg_read32(gc1 + 0x4e6c);
    pg  = navi48_reg_read32(gc1 + 0x4c43);
    return true;
}

// `fromHook` carries the ONE piece of identity evidence the verb does not have
// (M3-ENTRY-LIFETIME.5): the mapVA arm fires on the zero -> non-zero transition, so
// Apple's lazy allocator handed this page to this context inside that very call, which
// makes it provably a freshly allocated root block rather than another client's live
// leaf page. Only that path may re-adopt a stale entry; the verb passes false and can
// never reach the adoption branch, no matter what root[511] happens to hold.
static uint32_t rootwrite_arm_context(VmCtxObs *target, uint64_t targetRoot, bool perform,
                                      bool fromHook, const RootArmExtra *extra) {
    RootArmResult r;
    memset(&r, 0, sizeof(r));
    r.guard = kRootWriteG1;
    r.root  = targetRoot;
    if (!target || !targetRoot) { gLastArm = r; return kRootWriteG1; }

    const uint32_t gcBase = navi48_gc_base();
    uint64_t fbStart = 0, vramSize = 0;
    if (gcBase == 0 || !navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("rootwrite-arm: GC base or VRAM aperture unresolved - REFUSING (nothing written)");
        r.guard = kRootWriteG2; gLastArm = r; return kRootWriteG2;
    }
    const uint64_t arenaTop = vramSize - amdgpu::kVramHiTailReserve;
    const uint64_t arenaBot = arenaTop - kAppleArenaSize;

    bool offOk = false;
    const uint64_t rootOff = vmib_to_vram_off(targetRoot, fbStart, vramSize, offOk);
    uint64_t ent0 = 0, ent511 = 0;
    bool read0 = false, read511 = false;
    if (offOk) {
        uint32_t d0[2] = { 0, 0 }, d5[2] = { 0, 0 };
        read0   = navi48_vram_read_mm(rootOff, d0, 2);
        read511 = navi48_vram_read_mm(rootOff + (uint64_t)kRingRootSlot * 8u, d5, 2);
        if (read0)   ent0   = ((uint64_t)d0[1] << 32) | d0[0];
        if (read511) ent511 = ((uint64_t)d5[1] << 32) | d5[0];
    }
    if (!offOk || !read0 || !read511) {
        HWLOG("rootwrite-arm: REFUSING - could not read the root page (root %#llx, offset "
              "resolved %s, root[0] %s, root[511] %s). A guard cannot judge what it could "
              "not read.", (unsigned long long)targetRoot, offOk ? "yes" : "no",
              read0 ? "read" : "UNREAD", read511 ? "read" : "UNREAD");
        r.guard = kRootWriteG2; gLastArm = r; return kRootWriteG2;
    }
    r.ent0 = ent0; r.ent511 = ent511;

    // Guard G5's input, MEASURED - unchanged, and bounded by the fact that the hook
    // reaches here only on the single zero -> non-zero transition, once per context.
    uint32_t overCap = 0, ringsWalked = 0, pageWide = 0;
    const uint32_t pending = rootwrite_pending_ptepde(targetRoot, overCap, ringsWalked, pageWide);
    r.pending = pending; r.ringsWalked = ringsWalked; r.overCap = overCap; r.pageWide = pageWide;
    HWLOG("rootwrite-arm: guard G5 scan - %u Apple SDMA ring(s) walked, %u IB(s) over the scan "
          "cap; %u PTEPDE(s) anywhere in the root page, of which %u can reach OUR SLOT 511 and "
          "therefore refuse. %s", ringsWalked, overCap, pageWide, pending,
          overCap ? "An over-cap IB was NOT scanned, so these counts are a LOWER BOUND."
                  : "Every IB in range was scanned.");

    // (review change 3) the SAME full-vocabulary walk instrument D uses
    // (sdma_pkt_stride / sdma_pkt_dest - it sees past NOP padding and the opcodes the
    // narrow table stops on), now also classifying what can reach OUR slot. It ADDS to the
    // narrow scan above; the narrow scan's refusals are kept, so nothing is relaxed.
    RootPageScan ps;
    rootpage_packet_scan(targetRoot, ps);
    r.slotDecoded = ps.slotDecoded; r.slotFill = ps.slotFill; r.slotOther = ps.slotOther;
    r.scanStops = ps.unknownStride; r.scanOverCap = ps.ibsOverCap; r.scanIbs = ps.ibs;
    r.scanCtrl = ps.ctrlRoot0;

    // (review change 1) G1's identity clause is EVALUATED here, at the write,
    // instead of being asserted. Until 0.0.355 this line read `in.ctxIdentityOk = 1; //
    // vmctx_read_root already passed for this record` - true of every caller at the moment it
    // selected the record, never re-checked here, and so inert in the tested predicate.
    uint64_t rootReRead = 0;
    const char *idWhy = "not read";
    const bool idNow = vmctx_read_root(*target, rootReRead, &idWhy) && rootReRead == targetRoot;
    r.idNow = idNow ? 1u : 0u;

    // The block-clear witness, from the mapVA hook's record of THIS context.
    const bool witness = target->xSeen && target->xEnt0Read;
    r.witness = witness ? 1u : 0u; r.xEnt0 = target->xEnt0;

    // (review change 4) gfx power, read at the write, when the caller asks.
    if (extra && extra->measurePower) {
        uint32_t gpm = 0, pg = 0;
        const bool okp = rootwrite_read_rlc_power(gpm, pg);
        r.powerMeasured = okp ? 1u : 0u; r.gpmBefore = gpm; r.pgCntl = pg;
        r.powerOn = okp ? rootwrite_gfx_power_on(gpm, pg) : 0u;
    }

    RootWriteInputs in;
    memset(&in, 0, sizeof(in));
    in.ctxState        = target->state;
    in.ctxIdentityOk   = idNow ? 1u : 0u;   // RE-READ above, no longer asserted
    in.ctxSeq          = target->seq;
    in.alreadyWrote    = target->wrote;
    in.root            = targetRoot;
    in.arenaBot        = arenaBot;
    in.arenaTop        = arenaTop;
    in.rootEnt0        = ent0;
    in.rootEnt511      = ent511;
    in.pendingPtepdeHits = pending;
    in.ringMapBuilt      = gRingMap.built ? 1u : 0u;
    in.ringMapMismatched = gRingMap.mismatched;
    in.ringMapProbes     = gRingMap.probes;
    in.ringMapProbeBad   = gRingMap.probeBad;
    in.l1Off             = gRingMap.l1Off;
    // 0.0.356
    in.slotWriteHits     = ps.slotDecoded;
    in.clearWitnessKnown = witness ? 1u : 0u;
    in.rootAtTransition  = target->xRoot;
    in.ent0AtTransition  = target->xEnt0;
    if (extra) {
        in.ownerRequired = extra->ownerRequired; in.ownerOk    = extra->ownerOk;
        in.ctx2Required  = extra->ctx2Required;  in.ctx2Agrees = extra->ctx2Agrees;
        in.gfxPowerChecked = extra->measurePower; in.gfxPowerOn = r.powerOn;
    }

    const uint32_t guard = rootwrite_guard_check(&in);
    const uint64_t want  = rootwrite_root_pde(gRingMap.l1Off);
    r.guard = guard; r.want = want;
    r.at = rootOff + (uint64_t)kRingRootSlot * 8u;

    HWLOG("rootwrite-arm: TARGET ctx %p (create #%u), root %#llx; root[0] = %#018llx; "
          "root[511] = %#018llx; our L1 block vram+%#llx; the entry we would write is "
          "%#018llx (address | BFS 4 | VALID, P CLEAR so the walker descends into our block "
          "instead of treating it as a 64 KiB leaf).",
          target->ctx, target->seq, (unsigned long long)targetRoot,
          (unsigned long long)ent0, (unsigned long long)ent511,
          (unsigned long long)gRingMap.l1Off, (unsigned long long)want);
    HWLOG("rootwrite-arm: GUARD VERDICT = %u (%s). G1 identity: state %u seq %u already-wrote "
          "%u. G2 range: root %#llx in [%#llx..%#llx) aligned %u. G3 root[0] valid %u P %u sys "
          "%u target %#llx in-arena %u. G4 slot511 %#llx. G5 pending %u. G6 built %u mismatched "
          "%u probes %u probeBad %u l1 %#llx.",
          guard, guard == 0 ? "every guard passed" : "REFUSED - nothing will be written",
          in.ctxState, in.ctxSeq, in.alreadyWrote,
          (unsigned long long)in.root, (unsigned long long)in.arenaBot,
          (unsigned long long)in.arenaTop, (unsigned)((in.root & 0xFFFull) == 0),
          (unsigned)(in.rootEnt0 & 1ull), (unsigned)((in.rootEnt0 >> 63) & 1ull),
          (unsigned)((in.rootEnt0 >> 1) & 1ull),
          (unsigned long long)(in.rootEnt0 & 0x0000FFFFFFFFF000ull),
          (unsigned)(((in.rootEnt0 & 0x0000FFFFFFFFF000ull) >= arenaBot) &&
                     ((in.rootEnt0 & 0x0000FFFFFFFFF000ull) < arenaTop)),
          (unsigned long long)in.rootEnt511, in.pendingPtepdeHits,
          in.ringMapBuilt, in.ringMapMismatched, in.ringMapProbes, in.ringMapProbeBad,
          (unsigned long long)in.l1Off);
    // The evidence behind the four review changes, one line each, every call.
    HWLOG("rootwrite-arm: G1 IDENTITY RE-READ AT THE WRITE (review change 1) - vmctx_read_root: %s; "
          "ctx+0x98+0x20 now %#llx vs target %#llx -> ctxIdentityOk %u. Owner clause: required %u, "
          "evidence %u. VMID-2 clause: required %u, CONTEXT2 agrees %u. Record: pid %d (%s), create "
          "#%u, ctx %p, task %p.",
          idWhy, (unsigned long long)rootReRead, (unsigned long long)targetRoot, in.ctxIdentityOk,
          in.ownerRequired, in.ownerOk, in.ctx2Required, in.ctx2Agrees, target->pid, target->pname,
          target->seq, target->ctx, target->task);
    HWLOG("rootwrite-arm: G5 BLOCK-CLEAR WITNESS (review change 3) - transition %s for this record: root "
          "then %#llx (now %#llx), root[0] then %#018llx, root[0] now %#018llx -> %s. Full-vocabulary "
          "scan: %u IB(s), %u over cap, %u stopped on an unknown stride, positive control (PTEPDE at "
          "root[0]) %u; slot 511: %u decoded write(s) (refuse), %u CONST_FILL(s) that MAY reach it "
          "(the witness decides), %u memory poll(s).",
          witness ? "SEEN" : "NOT seen (or root[0] unread)", (unsigned long long)target->xRoot,
          (unsigned long long)targetRoot, (unsigned long long)target->xEnt0,
          (unsigned long long)ent0,
          !witness ? "NO WITNESS - G5 refuses"
          : (target->xRoot != targetRoot ? "the witness is for ANOTHER page - G5 refuses"
          : (target->xEnt0 != 0 ? "root[0] was NOT zero at allocation (stale or raced) - G5 refuses"
          : "zero then; live now iff G3 passed - the clear is behind us")),
          ps.ibs, ps.ibsOverCap, ps.unknownStride, ps.ctrlRoot0, ps.slotDecoded, ps.slotFill,
          ps.slotOther);
    if (extra && extra->measurePower)
        HWLOG("rootwrite-arm: G8 GFX POWER AT THE WRITE (review change 4) - %s: RLC_GPM_STAT %#010x "
              "(GFX_POWER_STATUS %u, GFX_CLOCK_STATUS %u), RLC_PG_CNTL %#010x (GFX_POWER_GATING_ENABLE "
              "%u) -> %s. Our kext never sends the SMU AllowGfxOff message and answers Apple's GFXOFF "
              "request (SpecialAMDKey 0x12) 'unsupported'; upstream gmc_v12_0_flush_gpu_tlb returns "
              "early when gfx is not powered on (ref/linux-amdgpu/gmc_v12_0.c:308) - the ACK of the "
              "invalidate below is the functional check.",
              r.powerMeasured ? "measured" : "NOT measured (GC segment 1 unresolved)", r.gpmBefore,
              (r.gpmBefore >> 1) & 1u, (r.gpmBefore >> 2) & 1u, r.pgCntl, r.pgCntl & 1u,
              r.powerOn ? "ON (or RLC power gating disabled)" : "OFF or unknown - G8 refuses");

    // RE-ADOPTION, and ONLY where G4 was the objection.
    //
    // r93 refused because root[511] already held our own PDE from r92, which no teardown
    // withdrew and which survived the reboot. G4's default is unchanged - "must read
    // exactly zero" - and every other guard's refusal is untouched. This is a separate,
    // separately-named, separately-counted verdict that asks a different question: does
    // this entry's ADDRESS name a page inside the region THIS boot reserved? Apple's
    // page-table blocks come only from its arena and its client pages only from
    // vram_alloc_hi, and our carve sits in the gap between them with 64 MiB of clearance,
    // so an entry naming our tail cannot be Apple's - it is ours or stale bytes, and both
    // are safe to overwrite (M3-ENTRY-LIFETIME). Value equality is deliberately NOT the
    // test: our L1 address is stable across boots, so that value is predictable.
    bool adopted = false;
    // Adoption used to bypass everything AFTER G4 - G5 (pending PTEPDE, and
    // now the block-clear witness), G6's probe clauses and G8 were never evaluated on the
    // adoption path. It now requires the whole predicate to pass with slot 511 read as the
    // zero it must be for an ordinary arm. REFUSE-ONLY: it can only remove adoptions.
    uint32_t restGuard = kRootWriteOk;
    if (guard == kRootWriteG4) {
        RootWriteInputs rest = in; rest.rootEnt511 = 0;
        restGuard = rootwrite_guard_check(&rest);
    }
    if (guard == kRootWriteG4 && restGuard != kRootWriteOk) {
        gAdoptRefused++;
        HWLOG("rootwrite-arm: adoption NOT CONSIDERED - with slot 511 read as zero the predicate still "
              "refuses at G%u, so there is no ordinary arm to adopt into (0.0.356,). G4 stands.",
              restGuard);
    } else if (guard == kRootWriteG4) {
        RootAdoptInputs ai;
        memset(&ai, 0, sizeof(ai));
        ai.slot511       = ent511;
        ai.reservedLo    = gRingMap.base;
        ai.reservedHi    = gRingMap.base ? gRingMap.base + kRingRegionBytes + kRingL1Bytes : 0ull;
        ai.ringMapBuilt  = gRingMap.built ? 1u : 0u;
        ai.armTransition = fromHook ? 1u : 0u;
        const uint32_t av = rootwrite_adopt_check(&ai);
        if (av == kAdoptStaleOurs) {
            adopted = true;
            gAdopted++;
            HWLOG("rootwrite-arm: *** ADOPTED *** root[511] already held %#018llx, whose address "
                  "%#llx lies inside THIS boot's reservation [%#llx..%#llx) - so it cannot be an "
                  "Apple entry (Apple's page tables come only from its arena, its client pages only "
                  "from vram_alloc_hi, and our carve sits in the gap with %llu MiB of clearance). It "
                  "is ours, from this boot or a previous one, or stale bytes; both are safe to "
                  "overwrite. G4's default is UNCHANGED - this is a separate verdict, and the entry "
                  "is re-written below so the withdrawal arms on a value WE wrote this boot. "
                  "Adoptions so far %u.",
                  (unsigned long long)ent511,
                  (unsigned long long)(ent511 & N48_PTE_ADDR_MASK),
                  (unsigned long long)ai.reservedLo, (unsigned long long)ai.reservedHi,
                  (unsigned long long)(kRingArenaMargin >> 20), gAdopted);
        } else {
            gAdoptRefused++;
            HWLOG("rootwrite-arm: adoption REFUSED - root[511] = %#018llx (address %#llx) is not a "
                  "directory PDE naming a page inside [%#llx..%#llx); hook path %s, ringmap built "
                  "%u. G4 stands. Adoption refusals %u.",
                  (unsigned long long)ent511,
                  (unsigned long long)(ent511 & N48_PTE_ADDR_MASK),
                  (unsigned long long)ai.reservedLo, (unsigned long long)ai.reservedHi,
                  fromHook ? "yes" : "NO - the verb can never adopt", ai.ringMapBuilt,
                  gAdoptRefused);
        }
    }

    if (guard != kRootWriteOk && !adopted) {
        HWLOG("rootwrite-arm: REFUSED at guard G%u. NOTHING was written into Apple's page table.",
              guard);
        r.status = 0; gLastArm = r; return guard;
    }
    if (!perform) {
        HWLOG("rootwrite-arm: every guard passed and the write WOULD have landed %#018llx at "
              "vram+%#llx. NOTHING was written.", (unsigned long long)want,
              (unsigned long long)r.at);
        r.status = 1; gLastArm = r; return kRootWriteOk;
    }

    // ---- THE WRITE. Two separate calls, HIGH dword first: navi48_vram_write_mm writes
    // ASCENDING and VALID is bit 0 of the LOW dword (review.3), so a single 2-dword
    // call would briefly arm a VALID PDE whose upper address bits are still whatever the
    // page held - a wrong mapping, live, in another process's table.
    const uint32_t hiDw = (uint32_t)(want >> 32);
    const uint32_t loDw = (uint32_t)(want & 0xffffffffull);
    r.faultBefore = navi48_reg_read32(gcBase + 0x15d0);   // The before-half of "no new fault"
    // RECORD FIRST. Until 0.0.355 the record was set only after the write, the
    // read-back, the HDP flush and the invalidate - a window in which the entry was LIVE in the
    // page but unknown to the withdrawal, so an unmapVA arriving on the client's own thread in
    // that window could free the root with our entry in it (a dangling PDE). Recorded before the
    // write, the worst case is the harmless one: a withdrawal that finds the slot not yet ours
    // (G7 "not ours") and refuses, leaving the page untouched.
    target->wrote           = 1;
    target->rootWritten     = want;
    target->rootPageAtWrite = targetRoot;
    // The invalidate has NOT happened yet, so what the TLB knows about this entry is NOT
    // KNOWN until it does. Clearing here rather than leaving the previous arm's values is what makes a write that
    // faults between this line and the invalidate refuse later instead of inheriting an older acknowledgement.
    target->tlbVmidAtWrite  = 0;
    target->tlbAckAtWrite   = 0;
    n48_wc_bump(&gN48WcGen, N48_WC_B_KS_ARM);   // (switch 98) the keystone's root[511] write (every caller)
    const bool wHi = navi48_vram_write_mm(r.at + 4, &hiDw, 1);
    const bool wLo = navi48_vram_write_mm(r.at,     &loDw, 1);

    uint32_t b[2] = { 0, 0 };
    const bool rb = navi48_vram_read_mm(r.at, b, 2);
    r.back = rb ? (((uint64_t)b[1] << 32) | b[0]) : 0;

    const bool hdp = navi48_hdp_flush_now();
    // The VMID comes from the caller when the caller knows it. Both `extra == nullptr`
    // and `extra->tlbVmid == 0` evaluate to the literal 2 this line has always passed, so the four callers that
    // do not supply it are unchanged in VMID, in flush type and in where this call sits. Out-of-range values
    // cannot get here: gfx_keystone.h clause 8 refuses vmid > N48_KS_MAX_INVALIDATE_VMID before the write, and
    // navi48_gmc_flush_tlb_vmid itself refuses `vmid > 15` without touching a register - belt and braces.
    const uint32_t tlbVmid = (extra && extra->tlbVmid) ? extra->tlbVmid : kRootArmDefaultTlbVmid;
    const bool tlb = navi48_gmc_flush_tlb_vmid(tlbVmid, 0);
    r.hdp = hdp ? 1u : 0u; r.tlb = tlb ? 1u : 0u; r.tlbVmid = tlbVmid;
    // RECORD IT ON THE ENTRY, not only in gLastArm. gLastArm is one global holding the LAST
    // arm by ANY caller, so a later reader asking "was THIS entry's invalidate acknowledged" would be reading
    // another context's, or another VMID's, answer. The pair below is per-entry and is the only thing the
    // keystone's idempotent path and hook_unmapVA's re-arm are allowed to believe.
    target->tlbVmidAtWrite = tlbVmid;
    target->tlbAckAtWrite  = tlb ? 1u : 0u;
    // (review change 4) the power state AFTER the invalidate as well, so the
    // write is bracketed. The invalidate's own ACK (tlb above: engine 17, the tlbVmid bit, 100 ms
    // bound) is the functional evidence that the GFXHUB processed it. 0.0.374: that bracket is
    // the SAME length and in the SAME place - one call, one flush type, one 100 ms bound; only which
    // VMID's bit is set in PER_VMID_INVALIDATE_REQ has stopped being a compile-time constant.
    if (extra && extra->measurePower) {
        uint32_t pgAfter = 0;
        (void)rootwrite_read_rlc_power(r.gpmAfter, pgAfter);
        HWLOG("rootwrite: G8 GFX POWER BRACKET - before the write RLC_GPM_STAT %#010x, after the "
              "invalidate %#010x (GFX_POWER_STATUS %u -> %u, GFX_CLOCK_STATUS %u -> %u); RLC_PG_CNTL "
              "%#010x -> %#010x; GFXHUB engine-17 VMID-%u invalidate ACK %s.",
              r.gpmBefore, r.gpmAfter, (r.gpmBefore >> 1) & 1u, (r.gpmAfter >> 1) & 1u,
              (r.gpmBefore >> 2) & 1u, (r.gpmAfter >> 2) & 1u, r.pgCntl, pgAfter, r.tlbVmid,
              tlb ? "RECEIVED" : "NOT received within 100 ms - the TLB may hold a stale PDE");
    }

    // (0.0.356: the record is now set BEFORE the write, above.)

    r.fault  = navi48_reg_read32(gcBase + 0x15d0);   // GCVM_L2_PROTECTION_FAULT_STATUS_LO32
    r.status = (rb && r.back == want) ? 2u : 3u;

    HWLOG("rootwrite: WRITTEN. root[511] @ vram+%#llx <- %#018llx (high dword %s, then low "
          "dword %s); reads back %#018llx -> %s. hdp flush %s; GFXHUB vmid-%u TLB invalidate %s. "
          "GCVM_L2_PROTECTION_FAULT_STATUS_LO32 = %#010x (%s; %#010x before the write). Our GE "
          "ring mapping at VA %#llx is now LIVE in Apple's table, and the withdrawal is armed on "
          "this context's unmapVA.",
          (unsigned long long)r.at, (unsigned long long)want, wHi ? "ok" : "FAILED",
          wLo ? "ok" : "FAILED", (unsigned long long)r.back,
          r.status == 2 ? "MATCHES what we wrote" : "MISMATCH - treat this boot as void",
          hdp ? "ok" : "FAILED", r.tlbVmid, tlb ? "ok" : "FAILED", r.fault,
          r.fault ? "A FAULT IS LATCHED" : "clean", r.faultBefore,
          (unsigned long long)gRingMap.vaBase);

    gLastArm = r;
    return kRootWriteOk;
}

// ---------------------------------------------------------------------------
// INSTRUMENT D: every pending packet whose destination touches the
// root page, with NO opcode filter.
//
// G5 could never see the packet that wipes our entry. `rootwrite_pending_ptepde` walks
// every IB but acts only inside `if (op == 12)`, and `kSdmaStrides` carries no COPY (1)
// or WRITE (2) - so an unknown opcode hit `break; // unknown stride: stop THIS IB` and
// the scan ended SILENTLY, mid-buffer. That is rule 72's failure mode and the third
// instance tonight of "counting is not witnessing": the guard reconciled perfectly while
// measuring the wrong opcode.
//
// DELIBERATE DEVIATION from the brief, endorsed: the brief said to add COPY and WRITE to
// kSdmaStrides as read-only entries. We do NOT. That table is deliberately narrow because
// it is what the WRITERS walk with (xlat-regs, ib-rebase, poll-neuter), and "an opcode
// missing from it refuses the buffer rather than guessing a stride" is a property three
// write paths depend on; widening it to make a diagnostic convenient would relax exactly
// the wrong thing. D instead uses the READER vocabulary that already exists for this -
// sdma_opname() and sdma_pkt_stride(), built from the reference emitters - and turns the
// silent break into a NAMED, LOGGED stop.
//
// Addresses are decoded per opcode and NEVER synthesised. Two traps are honoured: op 14
// REG_WRITE carries a register DWORD INDEX in [1] and DATA in [2] (Apple writes
// 0x3d6c00000 there as a lo/hi pair -), and op 8 POLL_REGMEM carries a memory
// address only in its MEM_POLL form. Both are reported as decoded-but-not-an-address.
// INSTRUMENTS A and B: what root[511] reads either side of the whole
// sdmamap pass. Declared far above, at hw_hook_sdma_map; defined here because it reads
// gRingMap, which does not exist yet at that point in the file.
//
// HONEST BRACKETING, deliberately coarser than the brief asked for. The brief said to read
// "before sdmamap arms" and "after". `hw_hook_sdma_map` HAS NO SINGLE ARMING INSTANT: it
// enumerates the rings, orders them chan 14 -> 13 -> rest, maps them one at a time in a
// loop, and only sets gSdmaMapArmed AFTER the loop has finished. Any single "at the arming
// write" read would be a fiction. So A and B bracket the ENTIRE pass, and the log says so.
// If the clear lands between two rings, A/B still catch it - they just cannot say which
// ring's doorbell did it, and they do not pretend to.
static void sdmamap_root_slot_probe(const char *when) {
    uint64_t fbStart = 0, vramSize = 0;
    if (!navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("sdmamap: root[511] %s - VRAM aperture unresolved, NOT READ", when); return;
    }
    VmCtxObs *e = nullptr;
    for (unsigned i = 0; i < kVmCtxSlots; i++)
        if (gVmCtx[i].state == 1 && gVmCtx[i].wrote && gVmCtx[i].rootPageAtWrite) { e = &gVmCtx[i]; break; }
    if (!e) {
        HWLOG("sdmamap: root[511] %s - no live context that this boot's mapVA hook armed, so "
              "there is no entry of ours to observe. NOT READ (this is a fact about the query, "
              "not about the slot).", when);
        return;
    }
    bool offOk = false;
    const uint64_t rootOff = vmib_to_vram_off(e->rootPageAtWrite, fbStart, vramSize, offOk);
    uint32_t d[2] = { 0, 0 };
    if (!offOk || !navi48_vram_read_mm(rootOff + (uint64_t)kRingRootSlot * 8u, d, 2)) {
        HWLOG("sdmamap: root[511] %s - root %#llx is %s, NOT READ", when,
              (unsigned long long)e->rootPageAtWrite,
              offOk ? "unreadable through the MM window" : "outside the VRAM aperture");
        return;
    }
    const uint64_t slot = ((uint64_t)d[1] << 32) | d[0];
    const uint64_t want = rootwrite_root_pde(gRingMap.l1Off);
    HWLOG("sdmamap: *** ROOT[511] %s *** = %#018llx at root %#llx (ctx %p, create #%u). We wrote "
          "%#018llx, so this is %s. A is BEFORE the whole mapping pass and B is AFTER it - this "
          "hook maps ring by ring in a loop with no single arming instant, so the bracket is the "
          "pass, not one doorbell.",
          when, (unsigned long long)slot, (unsigned long long)e->rootPageAtWrite, e->ctx, e->seq,
          (unsigned long long)want,
          slot == want ? "OUR ENTRY, INTACT" : slot == 0 ? "ZERO - the entry is GONE" : "SOMEONE ELSE'S");
}

// (struct RootPageScan moved above rootwrite_arm_context in 0.0.356,.)

// Decode one packet's destination. Returns false when this opcode has no memory
// destination at all (which is a fact about the opcode, not a failure).
static bool sdma_pkt_dest(const uint32_t *b, uint32_t k, uint32_t szDw,
                          uint64_t &dstOut, uint64_t &bytesOut, bool &lenKnownOut) {
    const uint32_t op = b[k] & 0xFFu;
    dstOut = 0; bytesOut = 0; lenKnownOut = false;
    switch (op) {
    case 12:                                   // PTEPDE: [1][2] dst, [9] count-1, 8 B each
        if (k + 9 >= szDw) return false;
        dstOut = ((uint64_t)b[k + 2] << 32) | b[k + 1];
        bytesOut = ((uint64_t)b[k + 9] + 1ull) * 8ull; lenKnownOut = true;
        return true;
    case 2:                                    // WRITE(LINEAR): [1][2] dst, [3] dwords-1
        if (k + 3 >= szDw) return false;
        dstOut = ((uint64_t)b[k + 2] << 32) | b[k + 1];
        bytesOut = ((uint64_t)b[k + 3] + 1ull) * 4ull; lenKnownOut = true;
        return true;
    case 1:                                    // COPY(LINEAR): [5][6] dst, [1] bytes-1
        if (k + 6 >= szDw) return false;
        dstOut = ((uint64_t)b[k + 6] << 32) | b[k + 5];
        bytesOut = (uint64_t)b[k + 1] + 1ull; lenKnownOut = true;
        return true;
    case 11:                                   // CONST_FILL: [1][2] dst; length units not
        if (k + 2 >= szDw) return false;       // established here - do NOT assert one
        dstOut = ((uint64_t)b[k + 2] << 32) | b[k + 1];
        bytesOut = 8ull; lenKnownOut = false;
        return true;
    case 5:                                    // FENCE: [1][2] addr, 8 bytes
        if (k + 2 >= szDw) return false;
        dstOut = ((uint64_t)b[k + 2] << 32) | b[k + 1];
        bytesOut = 8ull; lenKnownOut = true;
        return true;
    case 8:                                    // POLL_REGMEM: memory form ONLY
        if (!sdma_poll_is_memory(b[k]) || k + 2 >= szDw) return false;
        dstOut = ((uint64_t)b[k + 2] << 32) | b[k + 1];
        bytesOut = 8ull; lenKnownOut = true;
        return true;
    default:                                   // 14 REG_WRITE and everything else: no
        return false;                          // memory destination. Never synthesise one.
    }
}

static void rootpage_packet_scan(uint64_t rootPage, RootPageScan &s) {
    memset(&s, 0, sizeof(s));
    const uint64_t lo = rootPage, hi = rootPage + 0x1000ull;

    AppleSdmaChan rings[8] {};
    const uint32_t nRings = sdma_enumerate_apple_rings(rings, 8, "rootscan");
    for (uint32_t ri = 0; ri < nRings; ri++) {
        char *r = reinterpret_cast<char *>(rings[ri].ring);
        if (!r) continue;
        const uint64_t wptr = *reinterpret_cast<volatile uint64_t *>(r + 0x58);
        void *cpu = *reinterpret_cast<void *volatile *>(r + kRingCpuBufOff);
        if (!wptr || !cpu || reinterpret_cast<uintptr_t>(cpu) < kKernelHalfBase) continue;
        s.rings++;
        const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(cpu);
        bool ringShort = false;
        const uint32_t n = apple_ring_scan_len(r, wptr, "rootscan", rings[ri].chanId, ringShort);
        for (uint32_t i = 0; i + 3 < n; i++) {
            if ((d[i] & 0xFF) != 4) continue;              // INDIRECT
            const uint64_t ib = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            const uint32_t szDw = d[i + 3];
            if (ib == 0 || szDw == 0) continue;
            if (szDw > kSdmaIbMaxDwords) {
                s.ibsOverCap++;
                HWLOG("rootscan: chan %u IB %#llx is %u dwords, over the %u-dword cap - NOT "
                      "scanned (rule 72: the skip is logged with its size)",
                      rings[ri].chanId, (unsigned long long)ib, szDw, kSdmaIbMaxDwords);
                continue;
            }
            uint32_t *buf = sdma_ib_scratch(kIbSlotRootWrite);
            if (!buf) continue;
            if (!navi48_gart_read_range(ib, buf, szDw * 4u)) continue;
            s.ibs++;
            for (uint32_t k = 0; k < szDw; ) {
                const uint32_t op = buf[k] & 0xFFu;
                const uint32_t stride = sdma_pkt_stride_buf(buf, k, szDw);
                if (stride == 0 || k + stride > szDw) {
                    // THE LINE THAT HID THE CLEAR. It used to be a bare `break`.
                    s.unknownStride++;
                    HWLOG("rootscan: chan %u IB %#llx dword %u: opcode %u (%s) header %#010x has "
                          "NO KNOWN STRIDE (or runs past the %u-dword buffer) - STOPPING THIS IB "
                          "HERE. Everything after this point in this IB is UNSCANNED, and that is "
                          "reported rather than silent.",
                          rings[ri].chanId, (unsigned long long)ib, k, op, sdma_opname(op),
                          buf[k], szDw);
                    break;
                }
                s.pkts++;
                uint64_t dst = 0, bytes = 0; bool lenKnown = false;
                if (!sdma_pkt_dest(buf, k, szDw, dst, bytes, lenKnown)) {
                    s.noAddr++;
                } else {
                    const uint64_t end = dst + (bytes ? bytes : 8ull);
                    if (dst < hi && end > lo) {
                        s.overlap++;
                        if (op == 12 && dst == rootPage) s.ctrlRoot0++;   // positive control
                        // Can it reach OUR slot? Decoded writers by their
                        // decoded range; a CONST_FILL by position alone (length unit not
                        // established,); a memory POLL only reads.
                        {
                            const uint64_t sLo = lo + kRingRootSlot * 8ull, sHi = sLo + 8ull;
                            if (op == 11) { if (dst < sHi) s.slotFill++; }
                            else if (op == 8) { if (dst < sHi && end > sLo) s.slotOther++; }
                            else if (lenKnown && dst < sHi && end > sLo) s.slotDecoded++;
                        }
                        HWLOG("rootscan: *** TOUCHES THE ROOT PAGE *** chan %u IB %#llx dword %u: "
                              "opcode %u (%s) header %#010x -> dst %#llx..%#llx (%llu byte(s), "
                              "length %s) overlaps [%#llx..%#llx). Our slot 511 is "
                              "[%#llx..%#llx)%s.",
                              rings[ri].chanId, (unsigned long long)ib, k, op, sdma_opname(op),
                              buf[k], (unsigned long long)dst, (unsigned long long)end,
                              (unsigned long long)bytes, lenKnown ? "decoded" : "NOT established",
                              (unsigned long long)lo, (unsigned long long)hi,
                              (unsigned long long)(lo + kRingRootSlot * 8ull),
                              (unsigned long long)(lo + kRingRootSlot * 8ull + 8ull),
                              (dst < lo + kRingRootSlot * 8ull + 8ull &&
                               end > lo + kRingRootSlot * 8ull)
                                  ? " *** AND IT COVERS OUR SLOT ***" : "");
                        // READ the packet's own dwords instead of assuming
                        // its layout. r96 left the CONST_FILL's span SUSPECTED because D
                        // refuses to assert a length for opcode 11: the units of its count
                        // dword are not established in our code and guessing them is the exact
                        // error this instrument exists to prevent. Printing them verbatim is a
                        // different act from assuming them - the decode happens in the notes,
                        // against the reference emitter, not here.
                        uint32_t rw[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
                        const uint32_t avail = szDw - k;
                        for (uint32_t z = 0; z < 8 && z < avail; z++) rw[z] = buf[k + z];
                        HWLOG("rootscan: RAW DWORDS of the packet above, verbatim and NOT "
                              "interpreted (stride %u, %u dword(s) left in this IB): [0]=%#010x "
                              "[1]=%#010x [2]=%#010x [3]=%#010x [4]=%#010x [5]=%#010x [6]=%#010x "
                              "[7]=%#010x. D still asserts NO length for CONST_FILL; the count "
                              "dword is here to be read.",
                              stride, avail, rw[0], rw[1], rw[2], rw[3], rw[4], rw[5], rw[6],
                              rw[7]);
                    } else {
                        s.elsewhereAddr++;
                    }
                }
                k += stride;
            }
        }
    }
    HWLOG("rootscan: DONE (READ-ONLY, nothing written) - %u ring(s), %u IB(s) scanned, %u over the "
          "cap; %u packet(s) = %u touching the root page + %u addressed elsewhere + %u with no "
          "memory destination; %u IB(s) stopped on an unknown stride. POSITIVE CONTROL: %u PTEPDE(s) "
          "landing exactly at root[0] %#llx - if this is ZERO the scan proved nothing about the "
          "ring, only about the query. SLOT 511 (0.0.356): %u decoded write(s) covering it (G5 "
          "refuses), %u CONST_FILL(s) that MAY reach it (the block-clear; the G5 witness decides), %u "
          "memory poll(s) reading it. Strides 0.0.357: GPUVM_INV 4 and Apple's TIMESTAMP 3, from the drain's table.",
          s.rings, s.ibs, s.ibsOverCap, s.pkts, s.overlap, s.elsewhereAddr, s.noAddr,
          s.unknownStride, s.ctrlRoot0, (unsigned long long)rootPage, s.slotDecoded, s.slotFill,
          s.slotOther);
}

// ---------------------------------------------------------------------------
// D runs on EVERY exit - refusal, report-only and write alike - so a refusal is still
// diagnosable. 0.0.262 moves it AFTER the write: the scan walks thousands of
// packets, and in the hook path every microsecond before the write is a microsecond the
// GE might spend walking an empty slot. Its result is unchanged by the write (r96's
// post-write scan at 03:43 found the same three packets as its pre-write scan at 03:38).
static void rootpage_scan_and_report(uint64_t rootPage, uint64_t *out, unsigned count) {
    RootPageScan sc;
    rootpage_packet_scan(rootPage, sc);
    if (count > 5) out[5] = ((uint64_t)sc.overlap << 32) | sc.ctrlRoot0;
    if (count > 6) out[6] = ((uint64_t)sc.pkts << 32) | sc.unknownStride;
    if (count > 7) out[7] = ((uint64_t)sc.noAddr << 32) | sc.elsewhereAddr;
}

// ---------------------------------------------------------------------------
// `rearmdrain` (56): RE-ARM AFTER APPLE'S DEFERRED CLEAR HAS RUN.
//
// notes/re/review-vmid2-teardown.md: prepareVmBlockForUpdate @0xbe11e5a queues a
// clearWithDMA of the freshly allocated root block, inside the very mapVA call our arm
// writes in - and OUR sdmamap drain is what finally executes it. Our entry is wiped by a
// packet Apple queued before we armed. The four-run control is clean: queue unarmed in
// r92/r93 and the entry survived; armed in r94/r95 and it was gone.
//
// So the arm is re-asserted AFTER the drain. It cannot live inside sdmamap: the clear
// lands during the drain, so re-arming at the arming write would simply be wiped again.
//
// NO NEW WRITE MACHINERY: this goes through the single existing rootwrite_arm_context
// path with all six guards. Identity comes from OUR HOOK RECORD only, never the verb's
// CONTEXT2-agreement target selection (M3-ENTRY-LIFETIME.5).
uint32_t hw_hook_rearm_after_drain(uint64_t arg, uint64_t *out, unsigned count) {
    if (!out) count = 0;
    for (unsigned i = 0; i < count; i++) out[i] = 0;
    const uint32_t mode = (uint32_t)(arg & 0xffull);   // 0 report only, 1 perform

    const uint32_t gcBase = navi48_gc_base();
    uint64_t fbStart = 0, vramSize = 0;
    if (gcBase == 0 || !navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("rearmdrain: GC base or VRAM aperture unresolved - REFUSING"); return 0;
    }

    // The context WE armed through the hook. Never a fresh CONTEXT2-agreement selection.
    VmCtxObs *e = nullptr;
    for (unsigned i = 0; i < kVmCtxSlots; i++)
        if (gVmCtx[i].state == 1 && gVmCtx[i].wrote && gVmCtx[i].rootPageAtWrite) { e = &gVmCtx[i]; break; }
    if (!e) {
        HWLOG("rearmdrain: REFUSING - no live context that THIS BOOT's mapVA hook armed. The "
              "re-arm takes its identity from our own record, never from a fresh selection "
              "(M3-ENTRY-LIFETIME.5).");
        if (count > 1) out[1] = 1;
        return 0;
    }

    const uint32_t bLo = navi48_reg_read32(gcBase + 0x1693);
    const uint32_t bHi = navi48_reg_read32(gcBase + 0x1694);
    const uint64_t appleRoot = ((((uint64_t)bHi << 32) | bLo)) & 0x0000FFFFFFFFF000ull;
    uint64_t rootNow = 0; const char *why = "ok";
    const bool idOk = vmctx_read_root(*e, rootNow, &why);

    // C: what slot 511 reads NOW, after the drain.
    bool offOk = false;
    const uint64_t rootOff = vmib_to_vram_off(e->rootPageAtWrite, fbStart, vramSize, offOk);
    uint64_t slot = 0; bool slotRead = false;
    if (offOk) {
        uint32_t d[2] = { 0, 0 };
        if (navi48_vram_read_mm(rootOff + (uint64_t)kRingRootSlot * 8u, d, 2)) {
            slot = ((uint64_t)d[1] << 32) | d[0]; slotRead = true;
        }
    }
    const uint64_t want = rootwrite_root_pde(gRingMap.l1Off);
    const uint64_t resLo = gRingMap.base;
    const uint64_t resHi = gRingMap.base ? gRingMap.base + kRingRegionBytes + kRingL1Bytes : 0ull;
    const bool regionOk = resHi > resLo && (want & N48_PTE_ADDR_MASK) >= resLo &&
                          (want & N48_PTE_ADDR_MASK) < resHi;

    HWLOG("rearmdrain: reading C (after the drain) - ctx %p (create #%u), armed root %#llx, root "
          "now %#018llx (%s), CONTEXT2 root %#llx; root[511] = %#018llx (%s); we would write "
          "%#018llx, whose target %#llx is %s our reservation [%#llx..%#llx).",
          e->ctx, e->seq, (unsigned long long)e->rootPageAtWrite,
          (unsigned long long)rootNow, idOk ? "identity ok" : why,
          (unsigned long long)appleRoot, (unsigned long long)slot,
          slotRead ? "read" : "UNREAD", (unsigned long long)want,
          (unsigned long long)(want & N48_PTE_ADDR_MASK), regionOk ? "INSIDE" : "OUTSIDE",
          (unsigned long long)resLo, (unsigned long long)resHi);

    // THE BOUNDED POLL. One refusal becomes a bounded wait; nothing else
    // moves. No new hook, no new write path, no new guard.
    //
    // notes/M3-REARM-SITE.md settles that `programAndInvalidateVM` is a DEAD site: our own
    // hook_programAndInvalidateVM returns 0 and never calls Apple's original, and patch_vmm
    // keeps no gOrig for slot 71 - so "after it" is after nothing. That CORRECTS, which
    // named it as the next candidate. What the review measured instead is a ~2.0 s window in
    // which our kext runs NO CODE AT ALL: within the one chan-14 drain, Apple's clear is the
    // FIRST IB, Apple's CONTEXT2 write is the EIGHTEENTH and LAST, and the GE walks after
    // that. The fix is to make our kext run some code in that window.
    //
    // This REPLACES a wait rather than adding one: step 27 of the step list is already
    // `sleep2`, sitting in exactly this gap. The wait now ends on an OBSERVED EVENT instead of
    // a fixed duration. Blocking here is precedented on this very path, which is reached from
    // the user client on the caller's thread and already blocks far longer elsewhere.
    //
    // CRUCIALLY: every other condition is RE-EVALUATED after the wait against freshly read
    // state. State observed BEFORE a wait is not evidence about the state AFTER it. The poll
    // strictly INCREASES the evidence the write stands on; it relaxes nothing.
    constexpr uint32_t kCtx2PollMaxMs  = 1500;
    constexpr uint32_t kCtx2PollStepMs = 5;
    uint64_t ctx2Root = appleRoot;
    uint64_t rootLive = rootNow;
    bool     idLive   = idOk;
    uint32_t waitMs   = 0;
    bool     polled   = false;
    if (ctx2Root == 0) {
        polled = true;
        for (; waitMs < kCtx2PollMaxMs; waitMs += kCtx2PollStepMs) {
            IOSleep(kCtx2PollStepMs);
            const uint32_t pLo = navi48_reg_read32(gcBase + 0x1693);
            const uint32_t pHi = navi48_reg_read32(gcBase + 0x1694);
            ctx2Root = ((((uint64_t)pHi << 32) | pLo)) & 0x0000FFFFFFFFF000ull;
            if (ctx2Root) { waitMs += kCtx2PollStepMs; break; }
        }
        idLive = vmctx_read_root(*e, rootLive, &why);
        if (offOk) {
            uint32_t d2[2] = { 0, 0 };
            slotRead = navi48_vram_read_mm(rootOff + (uint64_t)kRingRootSlot * 8u, d2, 2);
            slot = slotRead ? ((((uint64_t)d2[1] << 32) | d2[0])) : 0ull;
        }
        HWLOG("rearmdrain: BOUNDED POLL for GCVM_CONTEXT2 %s after %u ms (bound %u ms) - "
              "CONTEXT2 now %#llx; root[511] now %#018llx (%s); identity %s. This REPLACES the "
              "step-27 sleep2 that already sat in this gap, ending on the event instead of a "
              "fixed duration. Every other condition is re-checked below against THESE reads, "
              "not the ones taken before the wait.",
              ctx2Root ? "*** WENT NON-ZERO ***" : "TIMED OUT",
              waitMs, kCtx2PollMaxMs, (unsigned long long)ctx2Root,
              (unsigned long long)slot, slotRead ? "read" : "UNREAD", idLive ? "ok" : why);
    }

    if (count > 2) out[2] = slot;
    if (count > 3) out[3] = e->rootPageAtWrite;
    if (count > 4) out[4] = ctx2Root;
    // gMapFires and gUnmapFires SURFACED as totals.
    //
    // The review could not say whether mapVA fires in the window, because gMapFires was
    // incremented but never packed into any out-param while its log lines were capped at
    // exactly 12 - a lower bound standing where a total was needed. That is the same
    // "counting is not witnessing" shape that has now bitten this project repeatedly. If
    // mapVA DOES fire in the window it is a strictly better site than this poll, needing no
    // wait at all, so this is not a side errand.
    if (count > 10) out[10] = ((uint64_t)gMapFires << 32) | gUnmapFires;
    if (count > 11) out[11] = ((uint64_t)waitMs << 32) | (polled ? 1u : 0u);

    // The conditions, all required, ALL re-evaluated after the poll. Any one failing REFUSES
    // and writes nothing.
    uint32_t why2 = 0;
    if (!idLive)                               why2 = 2;   // identity lost
    else if (!ctx2Root)                        why2 = 3;   // VMID 2 not programmed (poll timed out)
    else if (rootLive != e->rootPageAtWrite)   why2 = 4;   // the context's root moved
    else if (ctx2Root != e->rootPageAtWrite)   why2 = 5;   // CONTEXT2 names a different root
    else if (!slotRead)                        why2 = 6;   // could not read the slot
    else if (slot != 0)                        why2 = 7;   // NOT the clear we expect
    else if (!regionOk)                        why2 = 8;   // our own value is out of region
    if (why2) {
        HWLOG("rearmdrain: REFUSING (reason %u: 2 identity lost, 3 VMID 2 not programmed - the "
              "bounded poll TIMED OUT after %u ms, so the register is programmed later than the "
              "bound and a LONGER poll is not the answer (the staged doorbell is), 4 the "
              "context's root moved, 5 CONTEXT2 names a different root, 6 slot unread, 7 slot "
              "511 is NOT zero - it holds %#018llx and is NOT ours to overwrite, 8 our value is "
              "outside our reservation). NOTHING was written.",
              why2, waitMs, (unsigned long long)slot);
        if (count > 1) out[1] = why2;
        rootpage_scan_and_report(e->rootPageAtWrite, out, count);   // D still runs on a refusal
        return 0;
    }
    if (mode != 1) {
        HWLOG("rearmdrain: REPORT ONLY - every condition holds and the re-arm WOULD write "
              "%#018llx. Pass `rearmdrain 1` to perform it. NOTHING was written.",
              (unsigned long long)want);
        if (count > 0) out[0] = 1;
        rootpage_scan_and_report(e->rootPageAtWrite, out, count);
        return 1;
    }

    // G1's alreadyWrote would refuse, because this context WAS armed at mapVA and Apple's
    // deferred clear removed the entry behind our back. Clearing the flag is therefore a
    // DELIBERATE, GUARDED state change, reachable only behind every condition above -
    // stated plainly so it is a design decision and not a quiet relaxation.
    e->wrote = 0; e->withdrawn = 0;
    // LATENT DEFECT, recorded not fixed (M3-REARM-SITE defect 1,). `fromHook=true`
    // sets armTransition and so nominally makes rootwrite_adopt_check reachable - but
    // M3-ENTRY-LIFETIME.5 justifies adoption by the mapVA zero -> non-zero transition,
    // which happened long before this call. Here the flag means "the hook path", not "Apple
    // just allocated this page", and those are not the same warrant. It is HARMLESS TODAY and
    // the reason is structural, not luck: reason 7 above refuses whenever slot != 0, so
    // rootwrite_arm_context is only ever reached here with the slot at zero, G4 passes, and
    // the adoption branch (`if (guard == kRootWriteG4)`) is unreachable from this caller. The
    // poll does not change that. Fixing it means a third value for that argument, which is a
    // design change and is NOT part of this ordering increment.
    const uint32_t g = rootwrite_arm_context(e, e->rootPageAtWrite, /*perform=*/true,
                                             /*fromHook=*/true);
    const RootArmResult ar = gLastArm;
    HWLOG("rearmdrain: %s - guard verdict %u; wrote %#018llx, read back %#018llx; fault status "
          "%#010x. This is the re-arm AFTER Apple's deferred clearWithDMA drained through our own "
          "sdmamap takeover.",
          g == kRootWriteOk ? "*** RE-ARMED AFTER THE DRAIN ***" : "REFUSED by a guard",
          g, (unsigned long long)ar.want, (unsigned long long)ar.back, ar.fault);
    if (count > 0)  out[0] = (g == kRootWriteOk) ? ar.status : 0;
    if (count > 1)  out[1] = g;
    if (count > 8)  out[8] = ar.back;
    if (count > 9)  out[9] = ar.fault;
    rootpage_scan_and_report(e->rootPageAtWrite, out, count);   // D, AFTER the write
    return (g == kRootWriteOk) ? ar.status : 0;
}

// Walk the ring VA and the ring-descriptor page through ONE given root (not through
// whatever CONTEXT2 names), with CONTEXT2's START as the VA base the selected root is bound to. READ-ONLY.
// Returns bit 0 = ring VA resolves to our region, bit 1 = descriptor page resolves.
// ONE VA, walked through ONE root, LIFTED VERBATIM out of rootwrite_walk_selected so that the
// COMMIT-time keystone (commit_keystone_arm) and the `rootwritews` verb share ONE walk instead of growing two that can
// drift. The log line is byte-for-byte the one the verb has printed since 0.0.356; the only addition is the
// caller-supplied `label`, which names WHAT the VA is (the attribute ring base, the GE position ring base, ...) and is
// printed on its own line by the caller that has a name for it. READ-ONLY: three VRAM reads and nothing else.
// build 0.0.473 item 2: `log` false (the keystone's walks past a continuous arm's first K commits) skips this
// function's own line and nothing else; the walk and its answer are unchanged, and the caller counts the line.
static bool rootwrite_walk_one(uint64_t targetRoot, uint64_t va, uint64_t startVa, uint64_t fbStart,
                               uint64_t vramSize, const char *when, bool log = true) {
    if (!gRingMap.vaBase || va < startVa) {
        if (log)
        HWLOG("rootwrite: WALK (%s) VA %#llx through root %#llx - START %#llx: not walkable", when,
              (unsigned long long)va, (unsigned long long)targetRoot, (unsigned long long)startVa);
        return false;
    }
    const uint32_t rIdx = (uint32_t)((va - startVa) >> 28), lIdx = (uint32_t)((va >> 16) & 0xfffu);
    bool ok1 = false;
    const uint64_t ro = vmib_to_vram_off(targetRoot, fbStart, vramSize, ok1);
    uint32_t d[2] = { 0, 0 };
    uint64_t pde = 0, leaf = 0, got = 0;
    const char *stop = nullptr;
    if (!ok1 || !navi48_vram_read_mm(ro + (uint64_t)rIdx * 8u, d, 2)) stop = "root entry UNREADABLE";
    else {
        pde = ((uint64_t)d[1] << 32) | d[0];
        if (!(pde & 1ull)) stop = "root entry NOT VALID - the walk stops at the root";
        else if (pde & N48_PTE_P_BIT) stop = "root entry has P set - not a directory";
        else {
            bool ok2 = false;
            const uint64_t l1 = vmib_to_vram_off(pde & N48_PTE_ADDR_MASK, fbStart, vramSize, ok2);
            if (!ok2 || !navi48_vram_read_mm(l1 + (uint64_t)lIdx * 8u, d, 2)) stop = "L1 entry UNREADABLE";
            else {
                leaf = ((uint64_t)d[1] << 32) | d[0];
                if (!(leaf & 1ull)) stop = "L1 entry NOT VALID";
                else if (!(leaf & N48_PTE_P_BIT)) stop = "L1 entry is not a 64 KiB leaf (P clear)";
                else got = (leaf & N48_PTE_ADDR_MASK) + (va & 0xFFFFull);
            }
        }
    }
    const uint64_t wantPa = gRingMap.base + (va - gRingMap.vaBase);
    const bool res = !stop && got == wantPa;
    if (log)
    HWLOG("rootwrite: WALK (%s) VA %#llx through the SELECTED root %#llx (START %#llx): root[%u] = %#018llx, "
          "L1[%#x] = %#018llx -> %s%s VRAM %#llx, want %#llx -> %s", when,
          (unsigned long long)va, (unsigned long long)targetRoot, (unsigned long long)startVa, rIdx,
          (unsigned long long)pde, lIdx, (unsigned long long)leaf, stop ? stop : "resolves to",
          stop ? "; nothing" : "", (unsigned long long)got, (unsigned long long)wantPa,
          res ? "RESOLVES CORRECTLY" : (stop ? "DOES NOT RESOLVE" : "MISMATCH"));
    return res;
}

static uint32_t rootwrite_walk_selected(uint64_t targetRoot, uint64_t fbStart, uint64_t vramSize,
                                        uint32_t gcBase, const char *when) {
    uint32_t walkBits = 0;
    const uint32_t stLo = navi48_reg_read32(gcBase + 0x16b3), stHi = navi48_reg_read32(gcBase + 0x16b4);
    const uint64_t startVa = ((((uint64_t)stHi << 32) | stLo)) << 12;
    const uint64_t vas[2] = { gRingMap.vaBase, gRingMap.vaBase + (uint64_t)XLAT12_GE_RING_DESC_OFF };
    for (uint32_t w = 0; w < 2u; w++)
        if (rootwrite_walk_one(targetRoot, vas[w], startVa, fbStart, vramSize, when)) walkBits |= (1u << w);
    return walkBits;
}

uint32_t hw_hook_root_write(uint64_t arg, uint64_t *out, unsigned count) {
    if (!out) count = 0;
    for (unsigned i = 0; i < count; i++) out[i] = 0;

    // Pack the counters HERE, before any early return can skip them.
    //
    // r90 printed "withdrawals / re-arms : 0 / 0 (balanced)" for two calls made after
    // the client exited, because those take an early return that sets only out[0] and
    // out[1]; the true values were 6 and 5. A scalar that reads zero because nobody
    // set it, presented as a measurement, is the defect-2 class and rule 23
    // forbids it. These are globals and are valid at every instant, so the only right
    // place to pack them is where no return path can miss them.
    //
    // Four CLAMPED 16-bit fields: 13 extras is a hard ceiling (Navi48Bringup.hpp) and
    // all thirteen are spoken for, so a 14th would be dropped silently.
    {
        const uint64_t wd = gWithdrawals      > 0xFFFFu ? 0xFFFFu : gWithdrawals;
        const uint64_t ra = gRearms           > 0xFFFFu ? 0xFFFFu : gRearms;
        const uint64_t wr = gWithdrawRefusals > 0xFFFFu ? 0xFFFFu : gWithdrawRefusals;
        const uint64_t rr = gRearmRefusals    > 0xFFFFu ? 0xFFFFu : gRearmRefusals;
        const uint64_t f  = gUnmapFires           > 0xFFFFu ? 0xFFFFu : gUnmapFires;
        const uint64_t fr = gUnmapRootFreed       > 0xFFFFu ? 0xFFFFu : gUnmapRootFreed;
        const uint64_t sv = gUnmapRootSurvived    > 0xFFFFu ? 0xFFFFu : gUnmapRootSurvived;
        const uint64_t z  = gUnmapRootZeroAtEntry > 0xFFFFu ? 0xFFFFu : gUnmapRootZeroAtEntry;
        if (count > 10) out[10] = (wd << 48) | (ra << 32) | (wr << 16) | rr;
        if (count > 11) out[11] = ((uint64_t)gVmCtxPatched << 32) | gVmCtxPatchFail;
        if (count > 12) out[12] = (f << 48) | (fr << 32) | (sv << 16) | z;
    }

    // 0 report only, 1 perform - target: the live context whose root equals CONTEXT2.
    // (review change 1) 2 report only, 3 perform - target: WINDOWSERVER'S context,
    // selected BY OWNER (the creator pid/name recorded at createVMContext, alive now under that
    // name, the ONLY such live context with a root). CONTEXT2 agreement is then a VETO for the
    // VMID-2 invalidate, never the selector. Modes 2/3 also measure gfx power at the write (G8)
    // and walk VA 0x23f0000000 through the SELECTED root, not through whatever CONTEXT2 names.
    const uint32_t mode = (uint32_t)(arg & 0xffull);
    const bool byOwner = (mode == 2u || mode == 3u);
    const bool perform = (mode == 1u || mode == 3u);

    const uint32_t gcBase = navi48_gc_base();
    if (gcBase == 0) { HWLOG("rootwrite: GC base unresolved - REFUSING"); return 0; }
    uint64_t fbStart = 0, vramSize = 0;
    if (!navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("rootwrite: VRAM aperture unknown - REFUSING"); return 0;
    }
    const uint64_t arenaTop = vramSize - amdgpu::kVramHiTailReserve;
    const uint64_t arenaBot = arenaTop - kAppleArenaSize;

    HWLOG("rootwrite: mode %u (%s; target %s). Apple's page-table arena [%#llx..%#llx). This "
          "verb writes EIGHT BYTES and only if every guard passes; the withdrawal is not "
          "here, it runs on AMDHWVMContext::unmapVA (slot 37).",
          mode, perform ? "PERFORM the write" : "REPORT ONLY - nothing will be written",
          byOwner ? "WindowServer's context BY OWNER (0.0.356)" : "the live root CONTEXT2 names",
          (unsigned long long)arenaBot, (unsigned long long)arenaTop);

    // Mode 1 is available again, because the withdrawal now EXISTS.
    //
    // 0.0.252 refused it outright: it hooked slot 37 only to measure, and arming an
    // entry we had no code to take back is the one outcome this design must never
    // produce. r89 then confirmed the window is real - the client's root read
    // live at slot-37 entry and zero at that same call's return - so this build
    // implements the withdrawal and the re-arm, and the refusal is lifted. The guards
    // below still decide; nothing here assumes the arm is appropriate.

    // The withdrawal hook must be live before any write, or an entry could outlive its
    // page. This is a PRECONDITION, not one of the six guards.
    if (!gVmCtxHooked || !gOrigUnmapVA || gVmCtxPatched == 0) {
        HWLOG("rootwrite: REFUSING - the withdrawal path is not live (observe pair %s, "
              "unmapVA original %p, contexts patched %u, patch refusals %u). Writing an "
              "entry we could not withdraw is the one thing this design must never do.",
              gVmCtxHooked ? "installed" : "NOT installed", gOrigUnmapVA,
              gVmCtxPatched, gVmCtxPatchFail);
        if (count > 0) out[0] = 0;
        if (count > 1) out[1] = 0xFFull;   // defect 2: refused BEFORE the guards ran
        return 0;
    }

    // Our own mapping, from the ringmap state this boot (guard G6's inputs).
    if (!gRingMap.built)
        HWLOG("rootwrite: ringmap reports NOT BUILT this boot - guard G6 will refuse. "
              "Run `accel ringmap 1` first.");

    // Apple's live CONTEXT2 root: the client currently programmed into VMID 2.
    const uint32_t bLo = navi48_reg_read32(gcBase + 0x1693);
    const uint32_t bHi = navi48_reg_read32(gcBase + 0x1694);
    const uint64_t appleRoot = ((((uint64_t)bHi << 32) | bLo)) & 0x0000FFFFFFFFF000ull;

    // Pick the target: a LIVE context whose own root agrees with what Apple has
    // programmed. Agreement is what ties the object we guard to the table the GPU
    // is actually walking ('s measurement, now used rather than just reported).
    VmCtxObs *target = nullptr;
    uint64_t  targetRoot = 0;
    RootArmExtra ex;
    memset(&ex, 0, sizeof(ex));
    if (!byOwner) {
    for (unsigned i = 0; i < kVmCtxSlots; i++) {
        VmCtxObs &e = gVmCtx[i];
        if (e.state != 1) continue;
        uint64_t rootNow = 0;
        const char *why = "ok";
        if (!vmctx_read_root(e, rootNow, &why)) continue;
        if (!rootNow || !appleRoot || rootNow != appleRoot) continue;
        target = &e; targetRoot = rootNow; break;
    }
    } else {
        // (review change 1) BY OWNER. Every live record is listed, so the log
        // shows the whole field the selection was made from, not just the winner.
        static const char kOwner[] = "WindowServer";
        uint32_t nLive = 0, nNamed = 0, nNamedDead = 0, nCand = 0;
        for (unsigned i = 0; i < kVmCtxSlots; i++) {
            VmCtxObs &e = gVmCtx[i];
            if (e.state != 1) continue;
            nLive++;
            uint64_t rootNow = 0;
            const char *why = "ok";
            const bool idok = vmctx_read_root(e, rootNow, &why);
            char nowName[32];
            memset(nowName, 0, sizeof(nowName));
            if (e.pid > 0) proc_name(e.pid, nowName, (int)sizeof(nowName));
            const bool named = strncmp(e.pname, kOwner, sizeof(kOwner)) == 0;
            const bool alive = named && strncmp(nowName, kOwner, sizeof(kOwner)) == 0;
            if (named) { nNamed++; if (!alive) nNamedDead++; }
            const bool cand = alive && idok && rootNow != 0;
            if (cand) { nCand++; if (!target) { target = &e; targetRoot = rootNow; } }
            HWLOG("rootwrite: by-owner field - create #%u ctx %p task %p: creator pid %d '%s' (recorded "
                  "at createVMContext), pid %d is NOW '%s'; root %#llx (%s)%s -> %s",
                  e.seq, e.ctx, e.task, e.pid, e.pname, e.pid, nowName[0] ? nowName : "(no such process)",
                  (unsigned long long)rootNow, idok ? "identity check passed" : why,
                  (rootNow && rootNow == appleRoot) ? ", = CONTEXT2" : "",
                  cand ? "CANDIDATE" : (named ? (alive ? "WindowServer but NO ROOT yet" : "WindowServer's "
                  "creator pid is GONE or renamed - an old WindowServer's record") : "not WindowServer"));
        }
        ex.ownerRequired = 1;
        ex.ownerOk       = (nCand == 1u) ? 1u : 0u;
        ex.ctx2Required  = 1;
        ex.ctx2Agrees    = (target && appleRoot && targetRoot == appleRoot) ? 1u : 0u;
        ex.measurePower  = 1;
        // Which VMIDs name the selected root right now - READ-ONLY, 16 register pairs
        // (GCVM_CONTEXTn_PAGE_TABLE_BASE_ADDR_LO32/HI32 = 0x168f + 2n / +1, BASE_IDX 0).
        uint32_t vmidMask = 0;
        for (uint32_t v = 0; v < 16u && target; v++) {
            const uint32_t lo = navi48_reg_read32(gcBase + 0x168f + 2u * v);
            const uint32_t hi = navi48_reg_read32(gcBase + 0x1690 + 2u * v);
            const uint64_t b = ((((uint64_t)hi << 32) | lo)) & 0x0000FFFFFFFFF000ull;
            if (b && b == targetRoot) vmidMask |= (1u << v);
        }
        HWLOG("rootwrite: BY OWNER - %u live record(s), %u created by '%s' (%u of them with the creator "
              "pid gone or renamed), %u CANDIDATE(s) -> owner evidence %s. Selected create #%u pid %d root "
              "%#llx; CONTEXT2 names %#llx -> %s; VMIDs whose page-table base names the selected root now: "
              "mask %#06x%s.",
              nLive, nNamed, kOwner, nNamedDead, nCand,
              ex.ownerOk ? "HOLDS (exactly one)" : (nCand ? "FAILS - AMBIGUOUS" : "FAILS - NONE"),
              target ? target->seq : 0u, target ? target->pid : 0, (unsigned long long)targetRoot,
              (unsigned long long)appleRoot, ex.ctx2Agrees ? "AGREES" : "DOES NOT AGREE",
              vmidMask, (vmidMask & ~(1u << 2)) ? " - ALSO named by a VMID other than 2, which this write "
              "does NOT invalidate" : "");
    }
    if (!target) {
        if (byOwner)
            HWLOG("rootwrite: REFUSING (by owner) - no live context created by a process that is "
                  "WindowServer NOW has a root yet (CONTEXT2 names %#llx). Run it after WindowServer's "
                  "first mapVA - on this recipe, after `wskill` and its first composited frames.",
                  (unsigned long long)appleRoot);
        else
        HWLOG("rootwrite: REFUSING - no LIVE context's own root agrees with Apple's "
              "CONTEXT2 root %#llx. Run this WHILE A METAL CLIENT IS ALIVE: the root is "
              "allocated lazily at the client's first mapVA.",
              (unsigned long long)appleRoot);
        if (count > 0) out[0] = 0;
        if (count > 1) out[1] = 0xFFull;   // defect 2: refused BEFORE the guards ran
        return 0;
    }

    // The guards and the write now live in rootwrite_arm_context, which
    // the mapVA hook calls too - one implementation, so the two callers cannot drift.
    // fromHook=false, deliberately and explicitly: the verb's target selection only picks
    // a live context whose root agrees with CONTEXT2, which is NOT evidence that Apple
    // just allocated that page. Re-adoption requires the mapVA transition, so the verb can
    // never adopt a stale entry no matter what root[511] holds (M3-ENTRY-LIFETIME.5).
    uint32_t walkBefore = 0;
    if (byOwner && target)   // The same-boot NEGATIVE control - must NOT resolve yet
        walkBefore = rootwrite_walk_selected(targetRoot, fbStart, vramSize, gcBase, "BEFORE the arm");
    const uint32_t guard = rootwrite_arm_context(target, targetRoot, perform,
                                                 /*fromHook=*/false, byOwner ? &ex : nullptr);
    const RootArmResult ar = gLastArm;
    const uint64_t want = ar.want;

    // In the by-owner modes, walk the ring VA through the SELECTED root AFTER the
    // arm (report mode included). The BEFORE walk ran above - the same-boot negative control. READ-ONLY.
    // `accel vmib` is the independent witness, and it walks through whatever CONTEXT2 names.
    uint32_t walkBits = 0;
    if (byOwner && target)
        walkBits = rootwrite_walk_selected(targetRoot, fbStart, vramSize, gcBase,
                                           perform ? "AFTER the write" : "report mode, nothing written");
    if (byOwner && target)
        HWLOG("rootwrite: by-owner walk bits BEFORE %#x AFTER %#x (bit 0 ring VA, bit 1 descriptor page)",
              walkBefore, walkBits);
    if (count > 1)  out[1] = guard;
    if (count > 2)  out[2] = targetRoot;
    if (count > 3)  out[3] = want;
    if (count > 4)  out[4] = ar.back;
    if (count > 5)  out[5] = ar.ent511;
    if (count > 6)  out[6] = gRingMap.l1Off;
    if (count > 7)  out[7] = gRingMap.vaBase;
    if (count > 8)  out[8] = (uint64_t)((ar.hdp ? 2u : 0u) | (ar.tlb ? 1u : 0u));
    if (count > 9)  out[9] = ar.fault;
    // The by-owner evidence rides in the spare high bits (13 extras is a hard
    // ceiling and all are taken): out[7] |= owner pid << 40; out[8] |= walk bits << 4 | walk-before bits << 6 |
    // witness << 8 | identity re-read << 9 | owner evidence << 10 | CONTEXT2 agrees << 11 |
    // power measured << 12 | power on << 13 | RLC_GPM_STAT before << 32; out[9] |= RLC_GPM_STAT
    // after << 32.
    if (byOwner && target) {
        if (count > 7) out[7] |= ((uint64_t)(uint32_t)target->pid & 0xFFFFFFull) << 40;
        if (count > 8) out[8] |= ((uint64_t)walkBits << 4) | ((uint64_t)walkBefore << 6) | ((uint64_t)ar.witness << 8) |
                                 ((uint64_t)ar.idNow << 9) | ((uint64_t)ex.ownerOk << 10) |
                                 ((uint64_t)ex.ctx2Agrees << 11) | ((uint64_t)ar.powerMeasured << 12) |
                                 ((uint64_t)ar.powerOn << 13) | ((uint64_t)ar.gpmBefore << 32);
        if (count > 9) out[9] |= (uint64_t)ar.gpmAfter << 32;
    }
    if (count > 0)  out[0] = ar.status;
    HWLOG("rootwrite: slot-37 traffic so far this boot - unmapVA fires %u, root freed %u, survived %u; "
          "withdrawals %u, re-arms %u, withdraw refusals %u, re-arm refusals %u, re-arm skipped (freed) %u; "
          "withdraw/re-arm invalidates with NO ACK %u.",
          gUnmapFires, gUnmapRootFreed, gUnmapRootSurvived, gWithdrawals, gRearms, gWithdrawRefusals,
          gRearmRefusals, gRearmSkippedFreed, gSlotTlbNoAck);
    ks_defer_line("rootwrite report");   // Read-only, beside the counters it belongs with
    if (guard != kRootWriteOk)
        HWLOG("rootwrite: REFUSED at guard G%u. NOTHING was written into Apple's page table.",
              guard);
    else if (!perform)
        HWLOG("rootwrite: REPORT ONLY - pass `rootwrite %u` to perform it. NOTHING was written.",
              byOwner ? 3u : 1u);
    return ar.status;
}


// ---------------------------------------------------------------------------
// `vmpage` (47). READ-ONLY. The decode of blit_diag_gfx1201's records
// . The diagnostic kernel stores 16-byte records
// {d0, d1, d2, d3} whose d3 is a sentinel: 0x600d600d (record A: ttmp9, s8, v0)
// or 0x600d0b0b (record B: ttmp7, ttmp8, v0). The decoder does NOT assume the
// record size: it finds every sentinel dword anywhere in the page, takes the three
// dwords before it as d0..d2, counts how many sit at a 16-byte record's d3 slot
// (index 3 mod 4), and reports the gcd of the gaps between hits (4 dwords for
// 16-byte records, 16 for 64-byte). A planted buffer is decoded first so a zero
// hit count is a statement about the page, not about the decoder (rule 25).
// ---------------------------------------------------------------------------
static constexpr uint32_t kDiagSentinelA = 0x600d600du;
static constexpr uint32_t kDiagSentinelB = 0x600d0b0bu;

static uint32_t vm_gcd32(uint32_t a, uint32_t b) {
    while (b) { const uint32_t t = a % b; a = b; b = t; }
    return a;
}

// Fills s->v[3..12] as documented at hw_hook_vm_page_scan; logs nothing when quiet.
static void vm_page_scan_count(const uint32_t *pg, VmPageScan *s, bool quiet) {
    uint64_t nonzero = 0, hitsA = 0, hitsB = 0, grid = 0, d0Set = 0;
    uint32_t first = 0xffffffffu, prev = 0xffffffffu, pitch = 0;
    uint32_t d0Min = 0xffffffffu, d0Max = 0, d2Max = 0, logged = 0;
    for (uint32_t i = 0; i < 0x400; i++) {
        const uint32_t w = pg[i];
        if (w) nonzero++;
        if (w != kDiagSentinelA && w != kDiagSentinelB) continue;
        const bool isA = (w == kDiagSentinelA);
        if (isA) hitsA++; else hitsB++;
        if ((i & 3u) == 3u) grid++;
        if (first == 0xffffffffu) first = i;
        if (prev != 0xffffffffu) pitch = vm_gcd32(pitch, i - prev);
        prev = i;
        if (i < 3) continue;                       // no room for d0..d2 before it
        const uint32_t d0 = pg[i - 3], d1 = pg[i - 2], d2 = pg[i - 1];
        if (d2 > d2Max) d2Max = d2;
        if (isA) {
            if (d0 < d0Min) d0Min = d0;
            if (d0 > d0Max) d0Max = d0;
            d0Set |= 1ull << (d0 < 63u ? d0 : 63u);
        }
        if (!quiet && logged < 72) {
            logged++;
            HWLOG("vmpage: rec %s d3 @dw %#05x (byte %#06x)%s d0=%08x d1=%08x d2=%08x",
                  isA ? "A{ttmp9,s8,v0}  " : "B{ttmp7,ttmp8,v0}", i, i * 4u,
                  ((i & 3u) == 3u) ? "" : " OFF-GRID", d0, d1, d2);
        }
    }
    s->v[3]  = nonzero;
    s->v[4]  = hitsA;
    s->v[5]  = hitsB;
    s->v[6]  = grid;
    s->v[7]  = first;
    s->v[8]  = pitch;
    s->v[9]  = (d0Min == 0xffffffffu) ? 0 : d0Min;
    s->v[10] = d0Max;
    s->v[11] = d0Set;
    s->v[12] = d2Max;
}

static void vm_page_scan_decode(const uint32_t *pg, uint64_t pageBase, bool isSystem,
                                VmPageScan *scan) {
    // Positive control: two planted A records at the 16-byte slots of indices 1 and
    // 2 (d0 = 2 and 3) and one B record at index 5. Expect A 2, B 1, grid 3, first
    // dword 7, pitch 4, d0 2..3, d0 set 0xc, d2 max 0x25.
    static uint32_t plant[0x400];
    for (uint32_t i = 0; i < 0x400; i++) plant[i] = 0;
    plant[4]  = 2; plant[5]  = 0xabcd; plant[6]  = 0x21; plant[7]  = kDiagSentinelA;
    plant[8]  = 3; plant[9]  = 0xabcd; plant[10] = 0x22; plant[11] = kDiagSentinelA;
    plant[20] = 7; plant[21] = 0x1234; plant[22] = 0x25; plant[23] = kDiagSentinelB;
    VmPageScan t {};
    vm_page_scan_count(plant, &t, true);
    const bool selfOk = t.v[4] == 2 && t.v[5] == 1 && t.v[6] == 3 && t.v[7] == 7 &&
                        t.v[8] == 4 && t.v[9] == 2 && t.v[10] == 3 && t.v[11] == 0xcull &&
                        t.v[12] == 0x25;
    HWLOG("vmpage: decoder self-test on a planted page: A %llu B %llu grid %llu first %llu "
          "pitch %llu d0 %llu..%llu set %#llx d2max %#llx -> %s",
          (unsigned long long)t.v[4], (unsigned long long)t.v[5], (unsigned long long)t.v[6],
          (unsigned long long)t.v[7], (unsigned long long)t.v[8], (unsigned long long)t.v[9],
          (unsigned long long)t.v[10], (unsigned long long)t.v[11], (unsigned long long)t.v[12],
          selfOk ? "ok" : "FAILED");

    // The page itself: every nonzero 8-dword line (a 128-line page at most), then
    // one line per decoded record, then the counts.
    uint32_t zeroLines = 0, shown = 0;
    for (uint32_t i = 0; i < 0x400; i += 8) {
        bool any = false;
        for (uint32_t j = 0; j < 8; j++) if (pg[i + j]) { any = true; break; }
        if (!any) { zeroLines++; continue; }
        shown++;
        HWLOG("vmpage: pg[%03x] %08x %08x %08x %08x %08x %08x %08x %08x", i,
              pg[i], pg[i + 1], pg[i + 2], pg[i + 3], pg[i + 4], pg[i + 5], pg[i + 6], pg[i + 7]);
    }
    scan->v[0] = isSystem ? 6u : 5u;
    scan->v[1] = pageBase;
    scan->v[2] = selfOk ? 1u : 0u;
    vm_page_scan_count(pg, scan, false);
    HWLOG("vmpage: %#llx: %u nonzero line(s) shown, %u all-zero line(s) skipped (of 128); "
          "%llu nonzero dwords; sentinel A %llu B %llu, %llu at d3 slots; first hit dword %#llx; "
          "pitch %llu dwords; A d0 %#llx..%#llx set %#llx; d2 max %#llx; self-test %s",
          (unsigned long long)pageBase, shown, zeroLines, (unsigned long long)scan->v[3],
          (unsigned long long)scan->v[4], (unsigned long long)scan->v[5],
          (unsigned long long)scan->v[6], (unsigned long long)scan->v[7],
          (unsigned long long)scan->v[8], (unsigned long long)scan->v[9],
          (unsigned long long)scan->v[10], (unsigned long long)scan->v[11],
          (unsigned long long)scan->v[12], selfOk ? "ok" : "FAILED");
}

uint32_t hw_hook_vm_page_scan(uint64_t va, uint64_t *out, unsigned count) {
    VmPageScan s {};
    s.v[7] = 0xffffffffull;
    uint64_t phys = 0;
    uint32_t first = 0, cpStat = 0;
    const uint32_t n = vm_ib_dump_impl(va ? va : 0x400004000ull, &phys, &first, &cpStat, &s);
    s.v[0] = n;
    s.v[1] = phys;
    if (out)
        for (unsigned i = 0; i < count && i < 13; i++) out[i] = s.v[i];
    return n;
}

// ---------------------------------------------------------------------------
// `flushdrop` (action 45). AN INSTRUMENT, labelled as one (rule 43): it
// must not survive into a real driver.
//
//: the ME executes Apple's VMID-2 blit IB through DISPATCH_DIRECT and then
// waits for ever in the EVENT_WRITE CS_PARTIAL_FLUSH (0x407) right after it,
// because the waves Apple's Navi21 kernel launched on gfx1201 never drain (one SQ
// interrupt per SE, SPI_BUSY on all four). This verb rewrites exactly that
// EVENT_WRITE into two one-dword NOPs (0xFFFF1000, the NOP form proven on this
// silicon) so the ME can finish the IB, and the rest of Apple's frame (the
// ACQUIRE_MEM after the dispatch, the frame's tail, Apple's completion) becomes
// measurable while the waves stay stuck. It says NOTHING about whether the
// compute finished: SPI_BUSY and the SQ entries remain the compute-unit signal.
//
// Order: AFTER `xlatregs` (it reads the gfx12-converted REG_WRITE and PTEPDE
// packets) and BEFORE `sdmamap`. Until Apple's SDMA frames run, VMID 2 has no
// page-table base and no leaves, so the CP cannot have fetched a dword of the IB
// yet and the rewrite is in place before the first fetch.
//
// Finding the IB's host page with no live table: the IB VA and length come from
// Apple's GFX ring (the first INDIRECT_BUFFER whose control dword carries VMID 2);
// CONTEXT2 BASE/START from the converted REG_WRITEs pending in Apple's SDMA IBs;
// root PDE -> L1 -> sub-table -> leaf from the PTEPDE entries pending in the same
// IBs, with vmib's index arithmetic. Only a SYSTEM leaf (a host page) is handled; a
// slot covered by two different pending entries is refused.
//
// Identity before any write: the IB fits in its page, its first dword is
// CONTEXT_CONTROL 0xC0012800, the whole IB walks as well-formed PM4 to exactly its
// length, and the two dwords after the first compute-typed DISPATCH_DIRECT (count
// 3) are exactly C0004600 00000407. Returns 0 refused (nothing written),
// 1 rewritten and read back, 2 already rewritten, 3 written but the read-back
// mismatched. out[] (up to nOut): [0] status, [1] IB VA, [2] IB dwords, [3] host
// page, [4] DISPATCH_DIRECT dword, [5] rewritten dword, [6] PTEPDE entries
// collected, [7] SDMA IBs read, [8] read-back mismatches.
// ---------------------------------------------------------------------------
struct FlushDropPte {
    uint64_t dst   { 0 };
    uint64_t value { 0 };
    uint32_t lo { 0 }, hi { 0 }, incr { 0 }, count { 0 };
};
static constexpr uint32_t kFlushDropMaxPte      = 8192;   // Was 2048, 512 before (review report 7)
static constexpr uint32_t kFlushDropNop         = 0xFFFF1000u;  // PACKET3(NOP, 0x3FFF): one dword
static constexpr uint32_t kFlushDropCtxControl  = 0xC0012800u;  // CONTEXT_CONTROL, count 1
static constexpr uint32_t kFlushDropEventWrite  = 0xC0004600u;  // EVENT_WRITE, count 0
static constexpr uint32_t kFlushDropCsFlush     = 0x00000407u;  // CS_PARTIAL_FLUSH, index 4
static constexpr uint32_t kFlushDropCtx2StartLo = 0x16b3;       // gc_12_0_0_offset.h:3178
static FlushDropPte gFlushDropPte[kFlushDropMaxPte];

// 1 = one value for `slot` (or several identical ones), 0 = none, 2 = ambiguous.
static uint32_t flushdrop_lookup(uint32_t n, uint64_t slot, uint64_t &value,
                                 uint32_t &lo, uint32_t &hi) {
    uint32_t hits = 0;
    for (uint32_t i = 0; i < n; i++) {
        const FlushDropPte &e = gFlushDropPte[i];
        if (slot < e.dst) continue;
        const uint64_t off = slot - e.dst;
        if (off & 7ull) continue;
        const uint64_t idx = off >> 3;
        if (idx >= e.count) continue;
        const uint64_t v = e.value + (uint64_t)e.incr * idx;
        if (hits && (v != value || e.lo != lo || e.hi != hi)) return 2;
        value = v; lo = e.lo; hi = e.hi; hits++;
    }
    return hits ? 1u : 0u;
}

// Classify a CPU copy `c` of a candidate IB. 0 = not Apple's blit IB shape,
// 1 = the flush after the dispatch is present, 2 = already rewritten. With exactLen the
// walk must end exactly at `len` (the ring told us the IB's size); without it (a whole
// host page whose IB length is unknown) the walk stops right after the packet that
// follows the dispatch. Either way: dword 0 is CONTEXT_CONTROL, every packet up to that
// point is a well-formed TYPE3 inside the window, a compute-typed SET_SH_REG of
// COMPUTE_PGM_LO (0x20c) precedes the first compute-typed DISPATCH_DIRECT (count 3).
static uint32_t flushdrop_match(const uint32_t *c, uint32_t len, bool exactLen,
                                uint32_t &disp, uint32_t &next, uint32_t &packets) {
    disp = 0xFFFFFFFFu; next = 0xFFFFFFFFu; packets = 0;
    if (len < 8u || c[0] != kFlushDropCtxControl) return 0;
    bool pgm = false;
    uint32_t i = 0;
    while (i < len) {
        const uint32_t h = c[i];
        if (h == kFlushDropNop) { i++; packets++; }
        else {
            const uint32_t type = h >> 30;
            if (type == 2) { i++; continue; }
            if (type != 3) return 0;
            const uint32_t cnt = (h >> 16) & 0x3FFFu, op = (h >> 8) & 0xFFu;
            const uint32_t plen = cnt + 2u;
            if (i + plen > len) return 0;
            if (op == 0x76 && (h & 2u) && c[i + 1] == 0x20cu) pgm = true;
            if (disp == 0xFFFFFFFFu && op == 0x15 && (h & 2u) && cnt == 3) {
                disp = i; next = i + plen;
            }
            packets++;
            i += plen;
        }
        if (!exactLen && disp != 0xFFFFFFFFu && i > next + 1) break;
    }
    if (exactLen && i != len) return 0;
    if (!pgm || disp == 0xFFFFFFFFu || next + 1 >= len) return 0;
    if (c[next] == kFlushDropNop && c[next + 1] == kFlushDropNop) return 2;
    if (c[next] == kFlushDropEventWrite && c[next + 1] == kFlushDropCsFlush) return 1;
    return 0;
}

// Map one host page, copy `len` dwords from `off`, classify, and with doWrite and a
// class-1 match rewrite the two dwords and read every dword back. Returns the class,
// or 0xFF when the page could not be mapped. `bad` = read-back mismatches (0 unless
// a write happened). head[0..3] = the first four dwords.
static uint32_t flushdrop_page(uint64_t page, uint32_t off, uint32_t len, bool exactLen,
                               bool doWrite, uint32_t &disp, uint32_t &next,
                               uint32_t &packets, uint32_t *head, uint32_t &bad) {
    bad = 0;
    for (uint32_t k = 0; k < 4; k++) head[k] = 0;
    static bool sVtdLogged;
    if (vtd_refuse("flushdrop_page", sVtdLogged, page)) return 0xFFu;
    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
        (IOPhysicalAddress)page, (IOByteCount)4096,
        doWrite ? kIODirectionInOut : kIODirectionIn);
    if (!md) return 0xFFu;
    if (md->prepare(doWrite ? kIODirectionInOut : kIODirectionIn) != kIOReturnSuccess) {
        md->release();
        return 0xFFu;
    }
    uint32_t cls = 0xFFu;
    IOMemoryMap *map = md->map();
    if (map) {
        volatile uint32_t *p = reinterpret_cast<volatile uint32_t *>(
            map->getVirtualAddress() + off);
        static uint32_t cpy[1024];
        for (uint32_t k = 0; k < len; k++) cpy[k] = p[k];
        for (uint32_t k = 0; k < 4 && k < len; k++) head[k] = cpy[k];
        cls = flushdrop_match(cpy, len, exactLen, disp, next, packets);
        if (doWrite && cls == 1u) {
            p[next]     = kFlushDropNop;
            p[next + 1] = kFlushDropNop;
            const uint32_t upto = exactLen ? len : next + 2u;
            for (uint32_t k = 0; k < upto; k++) {
                const uint32_t want = (k == next || k == next + 1) ? kFlushDropNop : cpy[k];
                if (p[k] != want) bad++;
            }
            HWLOG("flushdrop: REWROTE IB dwords %#x-%#x %08x %08x -> FFFF1000 FFFF1000 in host "
                  "page %#llx (INSTRUMENT: the ME no longer waits for the waves); read-back of "
                  "%u dword(s): %u mismatch(es); they now read %08x %08x", next, next + 1,
                  kFlushDropEventWrite, kFlushDropCsFlush, (unsigned long long)page, upto, bad,
                  (uint32_t)p[next], (uint32_t)p[next + 1]);
        }
        map->release();
    }
    md->complete(doWrite ? kIODirectionInOut : kIODirectionIn);
    md->release();
    return cls;
}

// The VA a pending 4 KiB leaf slot maps, reversed through the pending tree (bare L1
// pointer whose sub-table holds the slot, root PDE whose L1 block holds that pointer).
// 0 when the chain is not among the pending entries.
static uint64_t flushdrop_va_of_leaf(uint32_t n, uint64_t leafSlot, uint64_t rootTable,
                                     uint64_t startVa) {
    const uint64_t subBase = leafSlot & ~0x7Full;
    const uint64_t subIdx  = (leafSlot - subBase) >> 3;
    for (uint32_t i = 0; i < n; i++) {
        const FlushDropPte &p = gFlushDropPte[i];
        if (p.lo != 1u || p.hi != 0u) continue;                       // a bare L1 pointer
        for (uint32_t k = 0; k < p.count && k < 4096u; k++) {
            if (((p.value + (uint64_t)p.incr * k) & ~0x7Full) != subBase) continue;
            const uint64_t l1Slot = p.dst + 8ull * k;
            for (uint32_t j = 0; j < n; j++) {
                const FlushDropPte &r = gFlushDropPte[j];
                if (r.hi != kPteHiRootG12 || r.count != 1u) continue;
                const uint64_t l1Base = r.value & 0x0000FFFFFFFFF000ull;
                if (l1Slot < l1Base || l1Slot >= l1Base + 0x8000ull) continue;
                if (r.dst < rootTable || ((r.dst - rootTable) & 7ull)) continue;
                const uint64_t rootIdx = (r.dst - rootTable) >> 3;
                const uint64_t l1Idx   = (l1Slot - l1Base) >> 3;
                return (((startVa >> 28) + rootIdx) << 28) | (l1Idx << 16) | (subIdx << 12);
            }
        }
    }
    return 0;
}

uint32_t hw_hook_blit_flush_drop(uint64_t *out, uint32_t nOut) {
    uint64_t res[11] = { 0 };
    auto finish = [&](uint32_t st) -> uint32_t {
        res[0] = st;
        if (out) for (uint32_t i = 0; i < nOut && i < 11; i++) out[i] = res[i];
        return st;
    };
    if (!gHardware) { HWLOG("flushdrop: no Hardware pointer - REFUSING"); return finish(0); }
    const uint32_t gcBase = navi48_gc_base();
    if (gcBase == 0) { HWLOG("flushdrop: GC base unresolved - REFUSING"); return finish(0); }

    // --- (1) Apple's GFX ring: a VMID-2 IB if the blit's frame is already there.
    // r31: at the xlatregs -> sdmamap point it is NOT - the blit's GFX frame is
    // written only after the SDMA takeover lets chan 14 retire - so the ring is only
    // consulted, and the page is otherwise found by content among pending leaves.
    uint64_t ibVa = 0;
    uint32_t ibLen = 0, ibAt = 0, vmid2Ibs = 0;
    void *eng = gGfxEngine;
    if (!eng) { KiqStampInfo ki {}; (void)kiq_locate_channel(&ki, "flushdrop", &eng); }
    if (eng && reinterpret_cast<uintptr_t>(eng) >= kKernelHalfBase) {
        void *ring = *reinterpret_cast<void **>(reinterpret_cast<char *>(eng) + kEngineRing0Off);
        if (ring && reinterpret_cast<uintptr_t>(ring) >= kKernelHalfBase) {
            char *rp = reinterpret_cast<char *>(ring);
            void *gcpu = *reinterpret_cast<void **>(rp + kRingCpuBufOff);
            const uint32_t gwptr = *reinterpret_cast<volatile uint32_t *>(rp + 0x58);
            if (gcpu && reinterpret_cast<uintptr_t>(gcpu) >= kKernelHalfBase && gwptr) {
                const volatile uint32_t *g = reinterpret_cast<const volatile uint32_t *>(gcpu);
                const uint32_t gn = gwptr > 1024u ? 1024u : gwptr;
                for (uint32_t i = 0; i < gn; ) {
                    const uint32_t h = g[i];
                    if (h == kFlushDropNop) { i++; continue; }
                    const uint32_t type = h >> 30;
                    if (type == 2) { i++; continue; }
                    if (type != 3) break;
                    const uint32_t cnt = (h >> 16) & 0x3FFFu, op = (h >> 8) & 0xFFu;
                    if (op == 0x3F && cnt == 2 && i + 3 < gn) {
                        const uint32_t ctl = g[i + 3];
                        const uint32_t vmid = (ctl >> 24) & 0xFu, len = ctl & 0xFFFFFu;
                        const uint64_t va = ((uint64_t)g[i + 2] << 32) | (g[i + 1] & ~3u);
                        HWLOG("flushdrop: GFX ring [%04x] INDIRECT_BUFFER VA %#llx len %u vmid %u "
                              "(control %08x)", i, (unsigned long long)va, len, vmid, ctl);
                        if (vmid == 2) {
                            vmid2Ibs++;
                            if (!ibVa) { ibVa = va; ibLen = len; ibAt = i; }
                        }
                    }
                    i += cnt + 2u;
                }
                HWLOG("flushdrop: Apple's GFX ring wptr %u: %u VMID-2 INDIRECT_BUFFER(s)%s",
                      gwptr, vmid2Ibs, vmid2Ibs ? "" : " - the blit's frame is not written yet; "
                      "the IB page is found by content among the pending leaves");
            }
        }
    }

    // --- (2) CONTEXT2 BASE/START and the PTEPDE entries pending in Apple's SDMA IBs.
    uint64_t fbStart = 0, vramSize = 0;
    if (!navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("flushdrop: VRAM aperture unknown - REFUSING"); return finish(0);
    }
    const uint64_t arenaTop = vramSize - amdgpu::kVramHiTailReserve;
    const uint64_t arenaBot = arenaTop - kAppleArenaSize;
    AppleSdmaChan rings[8] {};
    const uint32_t nRings = sdma_enumerate_apple_rings(rings, 8, "flushdrop");
    if (nRings == 0) { HWLOG("flushdrop: no Apple SDMA ring - REFUSING"); return finish(0); }
    uint32_t nPte = 0, ibsRead = 0, regHits = 0, unconverted = 0, ibsSeen = 0, ibsOverCap = 0, ibsUnreadable = 0;
    bool hBaseLo = false, hBaseHi = false, hStLo = false, hStHi = false;
    uint32_t baseLo = 0, baseHi = 0, stLo = 0, stHi = 0;
    for (uint32_t ri = 0; ri < nRings; ri++) {
        char *r = reinterpret_cast<char *>(rings[ri].ring);
        if (!r || reinterpret_cast<uintptr_t>(r) < kKernelHalfBase) continue;
        const uint64_t wptr = *reinterpret_cast<volatile uint64_t *>(r + 0x58);
        void *scpu = *reinterpret_cast<void **>(r + kRingCpuBufOff);
        if (!wptr || !scpu || reinterpret_cast<uintptr_t>(scpu) < kKernelHalfBase) continue;
        const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(scpu);
        const uint32_t n = (wptr > kRingScanDwords) ? kRingScanDwords : (uint32_t)wptr;
        for (uint32_t i = 0; i + 3 < n; i++) {
            if ((d[i] & 0xFF) != 4) continue;                    // INDIRECT
            const uint64_t ib = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            const uint32_t szDw = d[i + 3];
            if (ib == 0 || szDw == 0) continue;
            ibsSeen++;
            if (szDw > kSdmaIbMaxDwords) {
                ibsOverCap++;
                HWLOG("flushdrop: Apple SDMA IB %#llx is %u dwords, over the %u-dword IB cap - NOT collected",
                      (unsigned long long)ib, szDw, kSdmaIbMaxDwords);
                continue;
            }
            uint32_t *buf = sdma_ib_scratch(kIbSlotCollect);
            if (!buf) { HWLOG("flushdrop: IOMalloc of the IB buffer failed - REFUSING"); return finish(0); }
            if (!navi48_gart_read_range(ib, buf, szDw * 4u)) { ibsUnreadable++; continue; }
            ibsRead++;
            for (uint32_t k = 0; k < szDw; ) {
                const uint32_t op = buf[k] & 0xFF;
                const SdmaStride *st = sdma_stride_for(op);
                if (!st || k + st->dwords > szDw) break;
                if (op == 14 && buf[k] == 0x0000000eu) {       // converted REG_WRITE
                    const uint32_t tAbs = buf[k + 1] >> 2;
                    if (tAbs == gcBase + kGcvmCtx2PtBaseLo)          { baseLo = buf[k + 2]; hBaseLo = true; regHits++; }
                    else if (tAbs == gcBase + kGcvmCtx2PtBaseLo + 1) { baseHi = buf[k + 2]; hBaseHi = true; regHits++; }
                    else if (tAbs == gcBase + kFlushDropCtx2StartLo) { stLo   = buf[k + 2]; hStLo   = true; regHits++; }
                    else if (tAbs == gcBase + kFlushDropCtx2StartLo + 1) { stHi = buf[k + 2]; hStHi = true; regHits++; }
                } else if (op == 12) {
                    const uint64_t dst = ((uint64_t)buf[k + 2] << 32) | buf[k + 1];
                    if (dst >= arenaBot && dst < arenaTop) {
                        if (buf[k + 4] == kPteHiRootG10 || buf[k + 4] == kPteHiTfG10) unconverted++;
                        if (nPte >= kFlushDropMaxPte) {
                            HWLOG("flushdrop: more than %u pending PTEPDE entries - REFUSING",
                                  kFlushDropMaxPte);
                            return finish(0);
                        }
                        FlushDropPte &e = gFlushDropPte[nPte++];
                        e.dst = dst; e.lo = buf[k + 3]; e.hi = buf[k + 4];
                        e.value = ((uint64_t)buf[k + 6] << 32) | buf[k + 5];
                        e.incr = buf[k + 7]; e.count = buf[k + 9] + 1u;
                    }
                }
                k += st->dwords;
            }
        }
    }
    res[6] = nPte; res[7] = ibsRead;
    HWLOG("flushdrop: %u Apple SDMA IB(s) read over %u ring(s); %u PTEPDE entr(y/ies) in the "
          "arena [%#llx..%#llx) collected; %u converted CONTEXT2 BASE/START write(s)",
          ibsRead, nRings, nPte, (unsigned long long)arenaBot, (unsigned long long)arenaTop,
          regHits);
    HWLOG("flushdrop: IB count check (0.0.212): %u INDIRECT(s) seen = %u read + %u unreadable + %u over the %u-dword cap",
          ibsSeen, ibsRead, ibsUnreadable, ibsOverCap, kSdmaIbMaxDwords);
    if (unconverted) {
        HWLOG("flushdrop: %u pending PTEPDE entr(y/ies) still carry gfx10 flags - run "
              "xlatregs first - REFUSING", unconverted);
        return finish(0);
    }
    if (!hBaseLo || !hBaseHi || !hStLo || !hStHi) {
        HWLOG("flushdrop: converted CONTEXT2 writes missing (BASE lo %d hi %d, START lo %d hi "
              "%d) - run xlatregs first - REFUSING", hBaseLo, hBaseHi, hStLo, hStHi);
        return finish(0);
    }
    const uint64_t rootTable = (((uint64_t)baseHi << 32) | baseLo) & 0x0000FFFFFFFFF000ull;
    const uint64_t startVa   = (((uint64_t)stHi << 32) | stLo) << 12;

    uint64_t page = 0, pageVa = 0;
    uint32_t pageOff = 0, pageLen = 1024, disp = 0, next = 0, packets = 0, bad = 0;
    uint32_t head[4] = { 0, 0, 0, 0 };
    bool exactLen = false;

    if (ibVa) {
        // --- (3a) the ring named the IB: resolve its page with vmib's arithmetic.
        res[1] = ibVa; res[2] = ibLen;
        pageOff = (uint32_t)(ibVa & 0xFFFull);
        if (ibLen < 8u || ibLen > 1024u || pageOff + ibLen * 4u > 4096u || ibVa < startVa) {
            HWLOG("flushdrop: blit IB %#llx (%u dwords) is below START or does not fit one "
                  "4 KiB page - REFUSING", (unsigned long long)ibVa, ibLen);
            return finish(0);
        }
        const uint32_t rootIdx = (uint32_t)((ibVa - startVa) >> 28);
        const uint32_t l1Idx   = (uint32_t)((ibVa >> 16) & 0xfffu);
        const uint32_t subIdx  = (uint32_t)((ibVa >> 12) & 0xfu);
        uint64_t v = 0; uint32_t lo = 0, hi = 0;
        uint32_t lk = flushdrop_lookup(nPte, rootTable + (uint64_t)rootIdx * 8u, v, lo, hi);
        if (lk != 1 || (lo & 1u) == 0 || hi != kPteHiRootG12) {
            HWLOG("flushdrop: ring IB %#llx: root slot missing/ambiguous/not gfx12 (lookup %u) "
                  "- REFUSING", (unsigned long long)ibVa, lk);
            return finish(0);
        }
        lk = flushdrop_lookup(nPte, (v & 0x0000FFFFFFFFF000ull) + (uint64_t)l1Idx * 8u, v, lo, hi);
        if (lk != 1 || (lo & 1u) == 0 || (hi & kPteHiIsPte) || hi != 0) {
            HWLOG("flushdrop: ring IB %#llx: L1 slot missing/ambiguous/not a pointer (lookup "
                  "%u, flags %08x:%08x) - REFUSING", (unsigned long long)ibVa, lk, hi, lo);
            return finish(0);
        }
        lk = flushdrop_lookup(nPte, (v & 0x0000FFFFFFFFFF80ull) + (uint64_t)subIdx * 8u, v, lo, hi);
        if (lk != 1 || (lo & 3u) != 3u || !(hi & kPteHiIsPte)) {
            HWLOG("flushdrop: ring IB %#llx: leaf missing/ambiguous/not a host page (lookup %u, "
                  "flags %08x:%08x) - REFUSING", (unsigned long long)ibVa, lk, hi, lo);
            return finish(0);
        }
        page = v & 0x0000FFFFFFFFF000ull; pageVa = ibVa; pageLen = ibLen; exactLen = true;
        HWLOG("flushdrop: ring IB VA %#llx (ring [%04x], %u dwords) -> host page %#llx + %#x",
              (unsigned long long)ibVa, ibAt, ibLen, (unsigned long long)page, pageOff);
    } else {
        // --- (3b) no ring IB yet: every pending 4 KiB host-page leaf, classified by content.
        uint32_t scanned = 0, matches = 0, unmapped = 0;
        uint64_t mPage = 0, mSlot = 0;
        for (uint32_t i = 0; i < nPte; i++) {
            const FlushDropPte &e = gFlushDropPte[i];
            if (!(e.hi & kPteHiIsPte) || (e.lo & 3u) != 3u) continue;   // valid host-page leaf
            if (e.count > 1u && e.incr != 0x1000u) continue;           // 4 KiB pages only
            for (uint32_t k = 0; k < e.count; k++) {
                if (scanned >= 1024u) break;
                const uint64_t pg = (e.value + (uint64_t)e.incr * k) & 0x0000FFFFFFFFF000ull;
                const uint64_t slot = e.dst + 8ull * k;
                if (pg == 0) continue;
                uint32_t d = 0, nx = 0, pk = 0, bd = 0, hd[4] = { 0, 0, 0, 0 };
                const uint32_t cls = flushdrop_page(pg, 0, 1024, false, false, d, nx, pk, hd, bd);
                scanned++;
                if (cls == 0xFFu) { unmapped++; continue; }
                if (scanned <= 12u)
                    HWLOG("flushdrop: candidate %u: leaf slot %#llx -> host page %#llx head %08x "
                          "%08x %08x %08x class %u", scanned, (unsigned long long)slot,
                          (unsigned long long)pg, hd[0], hd[1], hd[2], hd[3], cls);
                if (cls == 1u || cls == 2u) {
                    matches++;
                    if (matches == 1u) { mPage = pg; mSlot = slot; }
                    HWLOG("flushdrop: MATCH #%u: host page %#llx (leaf slot %#llx) class %u, "
                          "dispatch at %#x, flush at %#x, %u packet(s)", matches,
                          (unsigned long long)pg, (unsigned long long)slot, cls, d, nx, pk);
                }
            }
        }
        res[9] = scanned; res[10] = matches;
        HWLOG("flushdrop: %u pending host page(s) scanned (%u could not be mapped), %u match(es) "
              "for the blit IB shape", scanned, unmapped, matches);
        if (matches != 1u) {
            HWLOG("flushdrop: %s - REFUSING (nothing written)",
                  matches ? "more than one page matches, which one is the blit is not known"
                          : "no pending host page holds the blit IB yet");
            return finish(0);
        }
        page = mPage;
        pageVa = flushdrop_va_of_leaf(nPte, mSlot, rootTable, startVa);
        res[1] = pageVa;
        HWLOG("flushdrop: the one matching page %#llx is pending leaf slot %#llx, which the "
              "pending tree resolves to VA %#llx", (unsigned long long)page,
              (unsigned long long)mSlot, (unsigned long long)pageVa);
    }
    res[3] = page;

    // --- (4) re-read, re-classify and rewrite.
    const uint32_t cls = flushdrop_page(page, pageOff, pageLen, exactLen, true, disp, next,
                                        packets, head, bad);
    res[4] = disp; res[5] = next; res[8] = bad;
    HWLOG("flushdrop: page %#llx head %08x %08x %08x %08x; class %u (%u packet(s), dispatch at "
          "%#x, flush at %#x)", (unsigned long long)page, head[0], head[1], head[2], head[3],
          cls, packets, disp, next);
    if (cls == 0xFFu) {
        HWLOG("flushdrop: host page %#llx could not be mapped for writing - REFUSING",
              (unsigned long long)page);
        return finish(0);
    }
    if (cls == 2u) {
        HWLOG("flushdrop: the flush after the dispatch already reads FFFF1000 FFFF1000 - "
              "already rewritten, nothing to do");
        return finish(2);
    }
    if (cls != 1u) {
        HWLOG("flushdrop: the page is not the blit IB shape (CONTEXT_CONTROL, compute "
              "SET_SH_REG 0x20c, compute DISPATCH_DIRECT, then C0004600 00000407) - REFUSING "
              "(nothing written)");
        return finish(0);
    }
    return finish(bad ? 3u : 1u);
}
