// ahh_renderxlat.inc — part of AppleHardwareHook.cpp: renderxlat (action 48).
// Included in place by AppleHardwareHook.cpp (one translation unit: the statics and the order are those of the
// original single file). Not compiled on its own.

// ===========================================================================
// — `renderxlat` (action 48), 0.0.209. REWORKED from 0.0.208, whose version found the
// render IB through Apple's GFX ring and repointed it to a GART buffer under VMID 0. Both were
// wrong: the ring frame exists only after `sdmamap`, when the CP fetches it at once (rule 65),
// and VMID 0 is the wrong execution context for an IB full of Apple's VMID-2 addresses.
//
// Now it works like `flushdrop`: run AFTER `xlatregs` and BEFORE `sdmamap`. It collects
// the PTEPDE entries still pending in Apple's SDMA IBs, maps every pending 4 KiB host-page leaf,
// and classifies each page with the xlat12_ib census. An IB-shaped page (CONTEXT_CONTROL first,
// well-formed PM4) is a candidate; each candidate is logged with its full census and dumped
// (`renderib: pg[...]`, decodable offline by tools/pm4-xlat-decode.py). Nothing has executed yet:
// until `sdmamap` Apple's SDMA frames do not run, VMID 2 has no page table and the GFX frame that
// names the IB is not written.
//   mode 0  census + dump only (read-only).
//   mode 3  BLANK (INSTRUMENT): keep only the packets milestone 1's blit IB proved on this silicon,
//           NOP every other packet, SAME LENGTH, in place, read back.
//   mode 1  TRANSLATE in place: xlat12_ib_translate, then NOP-pad to the original length; refused
//           if the translation is longer, on the memory-loaded class, on an unknown register, on an
//           unlisted opcode or on a register operand it cannot translate.
//   mode 2  refused (the retired VMID-0 repoint).   bit 0x100: seed the NGG vertex mode.
// Writes need exactly one candidate, walking to a 128-dword boundary right after a NOP with no
// earlier such boundary (one Apple IB, padded, inside the page). One write mode per boot.
// out[] (13): 0 status (0 refused, 1 written + read back, 2 already written, 3 read-back mismatch,
// 5 census only); 1 mode | selftest<<8 | ngg<<9 | boot write mode<<16; 2 candidate VA; 3 host page;
// 4 walk | end-nop-128<<16 | early<<20 | ctxctl-first<<24; 5 candidates | other PM4 pages<<8 |
// scanned<<16 | pending entries<<32; 6 packets | set_ctx<<16 | set_sh_gfx<<24 | set_sh_cs<<32 |
// set_ucfg<<40 | set_index<<48; 7 regs identical | moved<<16 | repack<<32 | absent<<48;
// 8 legacy_vs | unknown<<16 | cs_proven<<32; 9 CLEAR_STATE | LOAD_*<<8 | ctxctl other<<16 |
// ctxctl proven<<24 | COND_EXEC<<32 | nested IB<<40 | DMA_DATA<<48 | bad reg operand<<56;
// 10 draws | dispatches<<16 | unlisted<<32 | first unlisted op<<48; 11 write status | out len<<16 |
// err op<<32 | read-back mismatches<<40; 12 first unknown reg | first memloaded op<<32.
// ===========================================================================
static volatile uint32_t gRenderWriteMode   { 0 };
static uint64_t          gRenderWrittenPage { 0 };
static xlat12_ctx        gRenderXlatCtx     { };
static xlat12_draw_extra gRenderExtra       { };   // The ring/CU block render_draw_write emits (set per call)

// Positive control (rule 25): xlat12_ib_selftest(), host-tested in tests/test_xlat12_ib.c (it must return
// XLAT12_IB_SELFTEST_ALL there), so the control itself is right. r40 lost its census to a
// malformed control written only here: its SET_CONTEXT_REG header had count 0.
static bool renderxlat_selftest() {
    const uint32_t bits = xlat12_ib_selftest();
    const bool ok = bits == XLAT12_IB_SELFTEST_ALL;
    HWLOG("render-xlat: self-test bits %#x of %#x (identical, moved, repack, memory-loaded refusal, r30 census, "
          "r30 blank, r30 translate) -> %s", bits, XLAT12_IB_SELFTEST_ALL, ok ? "ok" : "FAILED");
    return ok;
}

// flushdrop's section (2), copied so flushdrop stays byte-identical: the converted CONTEXT2 BASE/START
// writes and the PTEPDE entries pending in Apple's SDMA IBs, collected into gFlushDropPte.
static bool render_collect_pending(uint32_t &nPte, uint64_t &rootTable, uint64_t &startVa) {
    nPte = 0; rootTable = 0; startVa = 0;
    const uint32_t gcBase = navi48_gc_base();
    uint64_t fbStart = 0, vramSize = 0;
    if (gcBase == 0 || !navi48_vram_aperture(fbStart, vramSize)) {
        HWLOG("renderib: GC base or VRAM aperture unknown - REFUSING"); return false;
    }
    const uint64_t arenaTop = vramSize - amdgpu::kVramHiTailReserve;
    const uint64_t arenaBot = arenaTop - kAppleArenaSize;
    AppleSdmaChan rings[8] {};
    const uint32_t nRings = sdma_enumerate_apple_rings(rings, 8, "renderib");
    if (nRings == 0) { HWLOG("renderib: no Apple SDMA ring - REFUSING"); return false; }
    uint32_t ringsShort = 0;   // Rings whose scan stopped before wptr (rule 72)
    uint32_t ibsRead = 0, regHits = 0, unconverted = 0, ibsSeen = 0, ibsOverCap = 0, ibsUnreadable = 0;
    bool hBaseLo = false, hBaseHi = false, hStLo = false, hStHi = false;
    uint32_t baseLo = 0, baseHi = 0, stLo = 0, stHi = 0;
    for (uint32_t ri = 0; ri < nRings; ri++) {
        char *r = reinterpret_cast<char *>(rings[ri].ring);
        if (!r || reinterpret_cast<uintptr_t>(r) < kKernelHalfBase) continue;
        const uint64_t wptr = *reinterpret_cast<volatile uint64_t *>(r + 0x58);
        void *scpu = *reinterpret_cast<void **>(r + kRingCpuBufOff);
        if (!wptr || !scpu || reinterpret_cast<uintptr_t>(scpu) < kKernelHalfBase) continue;
        const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(scpu);
        bool ringShort = false;
        const uint32_t nd = apple_ring_scan_len(r, wptr, "renderib", rings[ri].chanId, ringShort);
        if (ringShort) ringsShort++;
        for (uint32_t i = 0; i + 3 < nd; i++) {
            if ((d[i] & 0xFF) != 4) continue;
            const uint64_t ib = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            const uint32_t szDw = d[i + 3];
            if (ib == 0 || szDw == 0) continue;
            ibsSeen++;
            if (szDw > kSdmaIbMaxDwords) {
                ibsOverCap++;
                HWLOG("renderib: Apple SDMA IB %#llx is %u dwords, over the %u-dword IB cap - NOT collected",
                      (unsigned long long)ib, szDw, kSdmaIbMaxDwords);
                continue;
            }
            uint32_t *buf = sdma_ib_scratch(kIbSlotCollect);
            if (!buf) { HWLOG("renderib: IOMalloc of the IB buffer failed - REFUSING"); return false; }
            if (!navi48_gart_read_range(ib, buf, szDw * 4u)) { ibsUnreadable++; continue; }
            ibsRead++;
            for (uint32_t k = 0; k < szDw; ) {
                const uint32_t op = buf[k] & 0xFF;
                const SdmaStride *sd = sdma_stride_for(op);
                if (!sd || k + sd->dwords > szDw) break;
                if (op == 14 && buf[k] == 0x0000000eu) {
                    const uint32_t tAbs = buf[k + 1] >> 2;
                    if (tAbs == gcBase + kGcvmCtx2PtBaseLo)              { baseLo = buf[k + 2]; hBaseLo = true; regHits++; }
                    else if (tAbs == gcBase + kGcvmCtx2PtBaseLo + 1)     { baseHi = buf[k + 2]; hBaseHi = true; regHits++; }
                    else if (tAbs == gcBase + kFlushDropCtx2StartLo)     { stLo   = buf[k + 2]; hStLo   = true; regHits++; }
                    else if (tAbs == gcBase + kFlushDropCtx2StartLo + 1) { stHi   = buf[k + 2]; hStHi   = true; regHits++; }
                } else if (op == 12) {
                    const uint64_t dst = ((uint64_t)buf[k + 2] << 32) | buf[k + 1];
                    if (dst >= arenaBot && dst < arenaTop) {
                        if (buf[k + 4] == kPteHiRootG10 || buf[k + 4] == kPteHiTfG10) unconverted++;
                        if (nPte >= kFlushDropMaxPte) {
                            HWLOG("renderib: more than %u pending PTEPDE entries - REFUSING", kFlushDropMaxPte);
                            return false;
                        }
                        FlushDropPte &e = gFlushDropPte[nPte++];
                        e.dst = dst; e.lo = buf[k + 3]; e.hi = buf[k + 4];
                        e.value = ((uint64_t)buf[k + 6] << 32) | buf[k + 5];
                        e.incr = buf[k + 7]; e.count = buf[k + 9] + 1u;
                    }
                }
                k += sd->dwords;
            }
        }
    }
    HWLOG("renderib: %u Apple SDMA IB(s) read over %u ring(s); %u pending PTEPDE entr(y/ies); %u converted "
          "CONTEXT2 BASE/START write(s)", ibsRead, nRings, nPte, regHits);
    HWLOG("renderib: IB count check (0.0.212): %u INDIRECT(s) seen = %u read + %u unreadable + %u over the %u-dword cap",
          ibsSeen, ibsRead, ibsUnreadable, ibsOverCap, kSdmaIbMaxDwords);
    HWLOG("renderib: ring scan check (0.0.217): %u of %u ring(s) scanned short; pending PTEPDE table %u of %u entries",
          ringsShort, nRings, nPte, kFlushDropMaxPte);
    if (ibsOverCap || ibsUnreadable || ringsShort) {
        HWLOG("renderib: %u IB(s) over the cap, %u unreadable, %u ring(s) scanned short - their page-table entries were "
              "neither translated by xlatregs nor collected, and would run after sdmamap - REFUSING", ibsOverCap,
              ibsUnreadable, ringsShort);
        return false;
    }
    if (unconverted) { HWLOG("renderib: %u pending entr(y/ies) still carry gfx10 flags - run xlatregs first - REFUSING", unconverted); return false; }
    if (!hBaseLo || !hBaseHi || !hStLo || !hStHi) {
        HWLOG("renderib: converted CONTEXT2 writes missing (BASE %d/%d START %d/%d) - run xlatregs first, and "
              "before sdmamap - REFUSING", hBaseLo, hBaseHi, hStLo, hStHi);
        return false;
    }
    rootTable = (((uint64_t)baseHi << 32) | baseLo) & 0x0000FFFFFFFFF000ull;
    startVa   = (((uint64_t)stHi << 32) | stLo) << 12;
    return true;
}

// One host page: copy its 1024 dwords into `copy`; with `src`, write src[0..len) at dword `off` and read the
// written range back (`bad` = mismatches). false = the page could not be mapped.
static bool render_page_io(uint64_t page, uint32_t *copy, uint32_t off, const uint32_t *src, uint32_t len, uint32_t &bad) {
    bad = 0;
    if (off > 1024u || len > 1024u - off) return false;
    static bool sVtdLogged;
    if (vtd_refuse("render_page_io", sVtdLogged, page)) return false;
    const IODirection dir = src ? kIODirectionInOut : kIODirectionIn;
    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)page, (IOByteCount)4096, dir);
    if (!md) return false;
    if (md->prepare(dir) != kIOReturnSuccess) { md->release(); return false; }
    bool ok = false;
    IOMemoryMap *map = md->map();
    if (map) {
        volatile uint32_t *p = reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
        if (copy) for (uint32_t k = 0; k < 1024u; k++) copy[k] = p[k];
        if (src) {
            for (uint32_t k = 0; k < len; k++) p[off + k] = src[k];
            for (uint32_t k = 0; k < len; k++) if (p[off + k] != src[k]) bad++;
        }
        ok = true;
        map->release();
    }
    md->complete(dir);
    md->release();
    return ok;
}

//: every page the pending leaves map, host or VRAM, 4 KiB or inside a 64 KiB L1 leaf, with its VA.
struct RenderPage { uint64_t va; uint64_t phys; uint8_t sys; };
static constexpr uint32_t kRenderMaxPages = 8192;   // Was 1024; the GE ring alone is 2688 pages
static RenderPage gRenderPages[kRenderMaxPages];
static uint32_t   gRenderPagesDropped;   // Pages a pending leaf maps beyond kRenderMaxPages (logged, rule 25)

static uint32_t render_collect_pages(uint32_t nPte, uint64_t rootTable, uint64_t startVa,
                                     uint32_t &l1Leaves, uint32_t &subLeaves, uint32_t &unresolved) {
    uint32_t n = 0;
    l1Leaves = subLeaves = unresolved = 0;
    gRenderPagesDropped = 0;
    for (uint32_t i = 0; i < nPte; i++) {
        const FlushDropPte &e = gFlushDropPte[i];
        if (!(e.hi & kPteHiIsPte) || !(e.lo & 1u)) continue;              // a valid leaf only
        const uint8_t sys = (e.lo & 2u) ? 1 : 0;
        for (uint32_t k = 0; k < e.count && k < 4096u; k++) {
            const uint64_t slot = e.dst + 8ull * k;
            const uint64_t phys = (e.value + (uint64_t)e.incr * k) & 0x0000FFFFFFFFF000ull;
            bool l1 = false;
            for (uint32_t j = 0; j < nPte && !l1; j++) {                   // is the slot inside a pending L1 block?
                const FlushDropPte &r = gFlushDropPte[j];
                if (r.hi != kPteHiRootG12 || r.count != 1u) continue;
                const uint64_t l1Base = r.value & 0x0000FFFFFFFFF000ull;
                if (slot < l1Base || slot >= l1Base + 0x8000ull) continue;
                if (r.dst < rootTable || ((r.dst - rootTable) & 7ull)) continue;
                const uint64_t rootIdx = (r.dst - rootTable) >> 3, l1Idx = (slot - l1Base) >> 3;
                const uint64_t va = (((startVa >> 28) + rootIdx) << 28) | (l1Idx << 16);
                l1 = true; l1Leaves++;
                for (uint32_t q = 0; q < 16u; q++) {
                    if (n < kRenderMaxPages) gRenderPages[n++] = RenderPage { va + 0x1000ull * q, phys + 0x1000ull * q, sys };
                    else gRenderPagesDropped++;
                }
            }
            if (l1) continue;
            const uint64_t va = flushdrop_va_of_leaf(nPte, slot, rootTable, startVa);
            if (!va) { unresolved++; continue; }
            subLeaves++;
            if (n < kRenderMaxPages) gRenderPages[n++] = RenderPage { va, phys, sys };
            else gRenderPagesDropped++;
        }
    }
    for (uint32_t i = 1; i < n; i++) {                                    // sort by VA (n <= 1024)
        RenderPage x = gRenderPages[i]; uint32_t j = i;
        while (j > 0 && gRenderPages[j - 1].va > x.va) { gRenderPages[j] = gRenderPages[j - 1]; j--; }
        gRenderPages[j] = x;
    }
    return n;
}

// A dword that could start an Apple PM4 stream (known opcode, sane count).
static bool render_plausible_header(uint32_t h) {
    if ((h >> 30) != 3u) return false;
    const uint32_t cnt = (h >> 16) & 0x3FFFu, op = (h >> 8) & 0xFFu;
    switch (op) {
    case 0x28: return cnt == 1u;                                          // CONTEXT_CONTROL
    case 0x69: case 0x76: case 0x79: return cnt >= 1u && cnt <= 0x100u;   // SET_CONTEXT/SH/UCONFIG_REG
    case 0x9B: case 0x7A: return cnt >= 1u && cnt <= 0x40u;               // SET_*_INDEX
    case 0x12: return cnt <= 1u;                                          // CLEAR_STATE
    case 0x5E: case 0x5F: case 0x61: case 0x63: case 0x9F: return cnt >= 2u && cnt <= 0x100u;  // LOAD_*
    case 0x22: return cnt == 3u;                                          // COND_EXEC
    case 0x2D: case 0x27: case 0x35: return cnt >= 1u && cnt <= 8u;       // draws
    case 0x15: return cnt == 3u;                                          // DISPATCH_DIRECT
    case 0x37: return cnt >= 2u && cnt <= 0x100u;                         // WRITE_DATA
    case 0x49: case 0x58: return cnt == 6u;                               // RELEASE_MEM / ACQUIRE_MEM
    default:   return false;
    }
}

struct RenderCand { uint64_t va; uint64_t page; uint32_t run, off, walk; uint8_t sys; xlat12_ib_census c; };

// Read `n` dwords at a VMID-2 VA through the pending pages renderib collected (host pages via an
// IOMemoryDescriptor, VRAM pages through the MM window). false = the page is not pending or could not be read.
static bool render_read_va(uint32_t nPages, uint64_t va, uint64_t fbStart, uint64_t vramSize, uint32_t *dst, uint32_t n,
                           uint8_t &sysOut) {
    if (va & 3ull || !dst || n == 0u) return false;
    const uint64_t pva = va & ~0xFFFull;
    const uint32_t off = (uint32_t)((va & 0xFFFull) >> 2);
    if (n > 1024u) return false;
    // A program may start near the end of its page - SimpleVertex at VA 0x400028f00 is 81 dwords from page
    // offset 960, and r67 refused the whole draw because this read stopped at the page end. Read the tail from the next pending
    // page (they are consecutive VAs) and zero dst first, so a refused read can never leave a previous program's bytes to be
    // logged as if they were this one's (r67's line printed m2_tri_vs's head for a read that returned false).
    for (uint32_t k = 0; k < n; k++) dst[k] = 0;
    if (off + n > 1024u) {
        const uint32_t head = 1024u - off;
        uint8_t s1 = 0, s2 = 0;
        if (!render_read_va(nPages, va, fbStart, vramSize, dst, head, s1)) return false;
        if (!render_read_va(nPages, pva + 0x1000ull, fbStart, vramSize, &dst[head], n - head, s2)) return false;
        sysOut = s1;
        return s1 == s2;
    }
    for (uint32_t i = 0; i < nPages; i++) {
        const RenderPage &pg = gRenderPages[i];
        if (pg.va != pva) continue;
        sysOut = pg.sys;
        if (pg.sys) {
            static uint32_t page[1024];
            uint32_t bad = 0;
            if (!render_page_io(pg.phys, page, 0, nullptr, 0, bad)) return false;
            for (uint32_t k = 0; k < n; k++) dst[k] = page[off + k];
            return true;
        }
        bool inRange = false;
        const uint64_t voff = vmib_to_vram_off(pg.phys, fbStart, vramSize, inRange);
        // Navi48_vram_read_mm refuses more than 64 dwords per call (Navi48Bringup.cpp); r61 asked for 81 at
        // once and read nothing, so the MM window is read in chunks of at most 64.
        bool ok = inRange;
        for (uint32_t k = 0; ok && k < n; k += 64u)
            ok = navi48_vram_read_mm(voff + ((uint64_t)off + k) * 4u, &dst[k], (n - k) < 64u ? (n - k) : 64u);
        return ok;
    }
    return false;
}

// Renderxlat mode 4 (DRAW translate in place) / mode 5 (the same, read-only). The milestone-2
// draw policy of xlat12_ib (host-tested on r44's stream, which r45's renderib read byte-identical in the kernel):
// Apple's legacy-VS pipeline re-homed onto gfx12's NGG slot, our packed records' resource words, radeonsi's gfx12 NGG
// state synthesized, the shader prefetches and the overridden CONTEXT_CONTROL NOPed, zero writes to unnamed addresses
// dropped, the draw and its tail kept at their offsets, the output re-verified. Guards, each a named REFUSAL:
// both self-tests; exactly one PM4 stream; a HOST page; the stream at dword 2 behind Apple's EVENT_WRITE 0x16 segment
// head and running to the page end; census draws 1, no CLEAR_STATE/LOAD_*/COND_EXEC/nested IB/dispatch/unlisted; the
// translation OK; and BOTH shader programs the stream names read back, at their VMID-2 VAs through the pending pages,
// with the first four dwords of OUR packed records' ISA (not Apple's shaders). Mode 5 writes nothing.
template <typename Fin>
static uint32_t render_draw_write(uint32_t mode, uint64_t va, uint64_t page, uint32_t off, uint32_t walk, uint8_t sys,
                                  const xlat12_ib_census &cc, uint32_t nC, uint32_t nPages, uint64_t fbStart,
                                  uint64_t vramSize, uint64_t *v, Fin finish) {
    const bool wr = mode == 4u;
    const uint32_t dst = xlat12_ib_draw_selftest();
    HWLOG("render-draw: draw-policy self-test bits %#x of %#x (translate r44, tail kept, verify, re-homed values, prefetch/"
          "ctxctl gone, refusal controls) -> %s", dst, XLAT12_IB_DRAW_SELFTEST_ALL,
          dst == XLAT12_IB_DRAW_SELFTEST_ALL ? "ok" : "FAILED");
    if (dst != XLAT12_IB_DRAW_SELFTEST_ALL) { HWLOG("render-draw: draw self-test FAILED - REFUSING"); return finish(0); }
    {   // 0.0.215 (review report 8, ) and 0.0.216: the profile words r48/r49 attribute, printed from
        // the linked profile
        const xlat12_draw_profile *pp = xlat12_ib_m2tri_profile();
        HWLOG("render-draw: profile 0.0.223 VGT_SHADER_STAGES_EN %#x (NO_MSG %u GS_W32 %u) VGT_GS_OUT_PRIM_TYPE %u "
              "SPI_SHADER_IDX_FORMAT %u; RSRC1_GS %#x (WGP_MODE %u, CU mode as Mesa)", pp->vs_stages_en,
              (pp->vs_stages_en >> 26) & 1u, (pp->vs_stages_en >> 22) & 1u, pp->gs_out_prim_type, pp->spi_shader_idx_format,
              pp->vs_rsrc1_gs, (pp->vs_rsrc1_gs >> 27) & 1u);
    }
    static uint32_t cur[1024], out[1024];
    uint32_t bad = 0;
    const bool shapeOk = nC == 1u && sys && off == 2u && walk == 1022u && cc.draws == 1u && cc.clear_state == 0u &&
                         cc.load_reg == 0u && cc.cond_exec == 0u && cc.nested_ib == 0u && cc.dispatches == 0u &&
                         cc.unlisted == 0u;
    if (!shapeOk) {
        HWLOG("render-draw: stream shape not the milestone-2 draw (streams %u host %u page offset %#x walk %u draws %u "
              "CLEAR_STATE %u LOAD %u COND_EXEC %u nested %u dispatch %u unlisted %u) - REFUSING (nothing written)", nC, sys,
              off, walk, cc.draws, cc.clear_state, cc.load_reg, cc.cond_exec, cc.nested_ib, cc.dispatches, cc.unlisted);
        return finish(0);
    }
    if (!render_page_io(page, cur, 0, nullptr, 0, bad) || cur[0] != 0xC0004600u || cur[1] != 0x00000016u ||
        xlat12_ib_walk(&cur[2], 1022u) != 1022u) {
        HWLOG("render-draw: host page %#llx does not read as Apple's segment (head %08x %08x) or changed - REFUSING",
              (unsigned long long)page, cur[0], cur[1]);
        return finish(0);
    }
    xlat12_draw_stats ds;
    const xlat12_draw_profile *pf = xlat12_ib_m2tri_profile();
    uint32_t olen = 0;
    // (review report 9) the gfx12 NGG rings + RSRC3_GS CU mask, when renderxlat's scalar carried them
    const xlat12_draw_extra *ex = (gRenderExtra.ring_va || gRenderExtra.rsrc3_gs || gRenderExtra.flags) ? &gRenderExtra : nullptr;
    const uint32_t st = xlat12_ib_translate_draw_ex(pf, ex, &cur[2], 1022u, out, &olen, &ds);
    if (ex)
        HWLOG("render-draw: GE rings (0.0.217): attr %#llx pos %#llx prim %#llx (SIZE 0x00020015 / 0x00002000 / 0x0C6E07FE, "
              "throttle 0x12355123 / 0x0001544D), RSRC3_GS %#x; ring/CU block %u dw before a %u-dw NOP pad (status %s)",
              (unsigned long long)gRenderExtra.ring_va, (unsigned long long)(gRenderExtra.ring_va ? gRenderExtra.ring_va + XLAT12_GE_RING_POS_OFF : 0),
              (unsigned long long)(gRenderExtra.ring_va ? gRenderExtra.ring_va + XLAT12_GE_RING_PRIM_OFF : 0), gRenderExtra.rsrc3_gs,
              ds.ring_dwords, ds.pad_dwords, xlat12_ib_status_name(st));
    if (ex && ex->flags)
        HWLOG("render-draw: gfx12 preamble delta (0.0.218): %s, %u dw (REQ_CTRL_PS 0x7, USER_ACCUM_PS/ESGS/LSHS_0-3 0, PRIM_FILTER 0, "
              "GE_SE/IA/WD_ENHANCE 0, BINNER_CNTL_2 0x00800000, GE_GS_THROTTLE 0x7F9A80E1, GE_USER_VGPR_EN 0, LAUNCH_GUARANTEE "
              "0x8A4D/0x00401123)",
              (ex->flags & XLAT12_EXTRA_PREAMBLE) ? "WRITTEN" : "not requested", ds.preamble_dwords);
    if (ex)   // review report 10
        HWLOG("render-draw: merged GS stage (0.0.219): SPI_SHADER_PGM_LO/HI_GS 0xb210/0xb214 = 0 (s0:s1) %s, %u dw; VS USER_SGPR "
              "Apple's %u kept (USER_DATA_GS_0-7 -> s8-s15); VS ISA guard %08x %08x %08x %08x",
              ds.gs_sgpr0_dwords ? "WRITTEN" : "not written (no ring base)", ds.gs_sgpr0_dwords, ds.vs_user_sgpr,
              pf->vs_isa_head[0], pf->vs_isa_head[1], pf->vs_isa_head[2], pf->vs_isa_head[3]);
    if (ex)   // notes 819: which of RADV's THREE gfx12 ring-offsets destinations this translation reached
        HWLOG("render-draw: ringptr819 stages %#x - GS 0xb210 %s (appended), HS 0xb410 %s (in place over the stream's own "
              "write), PS 0xb030 NOT WRITTEN BY DESIGN (Apple's fragment ABI keeps its descriptor table there; overwriting "
              "it breaks the captured textured segments). Nothing is appended for PS or HS: real compositor segments "
              "translate with ONE spare pad dword, so the extra block cannot grow.",
              ds.ring_ptr_stages, (ds.ring_ptr_stages & 4u) ? "WRITTEN" : "not written",
              (ds.ring_ptr_stages & 2u) ? "WRITTEN" : "NOT WRITTEN (the stream never wrote that pair)");
    if (ex && (ex->flags & XLAT12_EXTRA_RASTER))
        HWLOG("render-draw: raster/CB delta (0.0.220): %u dw in the extra block + %u follow-on write(s): CB_COLOR0_VIEW2 = Apple's VIEW "
              "MIP_LEVEL, CB_COLOR0_FDCC_CONTROL 0x10000004, PA_SC_VRS_OVERRIDE_CNTL 0, PA_SC_VRS_INFO 0, PA_SC_HISZ_RENDER_OVERRIDE 0, "
              "CB_MEM0_INFO 0x24 (translate status %s)", ds.raster_dwords, ds.raster_follow, xlat12_ib_status_name(st));
    HWLOG("render-draw: DRAW translate of VA %#llx (%u dw): %s (op %#x reg %#x at dword %u); regs in %u emitted %u absent %u "
          "unknown-zero %u legacy CU_EN %u re-homed %u overridden %u; NGG blocks %u; prefetch NOPed %u; CONTEXT_CONTROL "
          "dropped %u; draw at %#x, translated %u dw + %u NOP pad", (unsigned long long)va, walk, xlat12_ib_status_name(st),
          ds.err_op, ds.err_reg, ds.err_in_dword, ds.regs_in, ds.regs_emitted, ds.dropped_absent, ds.dropped_unknown_zero,
          ds.dropped_legacy, ds.rehomed, ds.overridden, ds.synth_blocks, ds.prefetch_nopped, ds.ctxctl_dropped,
          ds.draw_in_at, ds.draw_out_len, ds.pad_dwords);
    v[11] = (st & 0xFFFFu) | ((uint64_t)(olen & 0xFFFFu) << 16) | ((uint64_t)(ds.err_op & 0xFFu) << 32);
    if (st != 0u) { HWLOG("render-draw: translation refused - REFUSING (nothing written)"); return finish(0); }
    // shader identity: the programs the stream names must be OUR packed records' ISA
    const uint64_t vsVa = ((uint64_t)(ds.vs_pgm_hi & 0xFFu) << 40) | ((uint64_t)ds.vs_pgm_lo << 8);
    const uint64_t psVa = ((uint64_t)(ds.ps_pgm_hi & 0xFFu) << 40) | ((uint64_t)ds.ps_pgm_lo << 8);
    uint32_t vsHead[8] = { 0 }, psHead[8] = { 0 };
    uint8_t vsSys = 0, psSys = 0;
    const bool vsRead = render_read_va(nPages, vsVa, fbStart, vramSize, vsHead, 8u, vsSys);
    const bool psRead = render_read_va(nPages, psVa, fbStart, vramSize, psHead, 8u, psSys);
    const bool vsMain = vsRead && vsHead[0] == pf->vs_isa_head[0] && vsHead[1] == pf->vs_isa_head[1] &&
                        vsHead[2] == pf->vs_isa_head[2] && vsHead[3] == pf->vs_isa_head[3];
    // The recording variant of m2_tri_vs has LLVM's own head; a second exact identity, logged as such.
    // Both heads open with the EXEC = ~0 prologue (s_mov_b32 exec_lo, -1), xlat12_ib.c m2tri profile.
    const bool vsRec = vsRead && vsHead[0] == pf->vs_isa_head_rec[0] && vsHead[1] == pf->vs_isa_head_rec[1] &&
                       vsHead[2] == pf->vs_isa_head_rec[2] && vsHead[3] == pf->vs_isa_head_rec[3];
    const bool vsOk = vsMain || vsRec;
    const bool psOk = psRead && psHead[0] == pf->ps_isa_head[0] && psHead[1] == pf->ps_isa_head[1] &&
                      psHead[2] == pf->ps_isa_head[2] && psHead[3] == pf->ps_isa_head[3];
    HWLOG("render-draw: VS program VA %#llx (%s, read %u): %08x %08x %08x %08x %08x %08x %08x %08x -> %s our m2_tri_vs",
          (unsigned long long)vsVa, vsSys ? "HOST" : "VRAM", vsRead, vsHead[0], vsHead[1], vsHead[2], vsHead[3], vsHead[4],
          vsHead[5], vsHead[6], vsHead[7], vsMain ? "IS (EXEC prologue, 0.0.223)" : vsRec ? "IS the recording variant (EXEC prologue, 0.0.223) of" : "is NOT");
    HWLOG("render-draw: PS program VA %#llx (%s, read %u): %08x %08x %08x %08x %08x %08x %08x %08x -> %s our m2_tri_fs",
          (unsigned long long)psVa, psSys ? "HOST" : "VRAM", psRead, psHead[0], psHead[1], psHead[2], psHead[3], psHead[4],
          psHead[5], psHead[6], psHead[7], psOk ? "IS" : "is NOT");
    v[12] = ds.err_reg | ((uint64_t)((vsOk ? 1u : 0u) | (psOk ? 2u : 0u)) << 32) | ((uint64_t)(ds.pad_dwords & 0xFFFFu) << 40) |
            ((uint64_t)(ds.ring_dwords & 0xFFu) << 56);
    {
        xlat12_ib_census oc; xlat12_ib_census_run(out, 1022u, &oc);
        HWLOG("render-draw: translated stream census: walk %u packets %u; SET ctx %u sh %u ucfg %u index %u; regs %u; "
              "CLEAR_STATE %u LOAD %u CTXCTL proven %u other %u; DMA_DATA %u COND_EXEC %u nested %u; draws %u unlisted %u",
              oc.walk_len, oc.packets, oc.set_ctx, oc.set_sh_gfx, oc.set_ucfg, oc.set_index, oc.regs, oc.clear_state,
              oc.load_reg, oc.ctxctl_proven, oc.ctxctl_other, oc.dma_data, oc.cond_exec, oc.nested_ib, oc.draws, oc.unlisted);
        for (uint32_t q = 0; q < 1022u; q += 8) {
            uint32_t d8[8] = { 0 };
            for (uint32_t z = 0; z < 8 && q + z < 1022u; z++) d8[z] = out[q + z];
            HWLOG("render-draw: xlat pg[%03x] %08x %08x %08x %08x %08x %08x %08x %08x", q, d8[0], d8[1], d8[2], d8[3],
                  d8[4], d8[5], d8[6], d8[7]);
        }
    }
    if (!vsOk || !psOk) {
        HWLOG("render-draw: the stream's shader programs are not our packed records (VS %u PS %u) - REFUSING (nothing "
              "written)", vsOk, psOk);
        return finish(0);
    }
    if (!wr) { HWLOG("render-draw: mode 5 (read-only): translation, verification and shader identity all OK; nothing written"); return finish(5); }
    if (gRenderWrittenPage == page) {
        HWLOG("render-draw: host page %#llx was already written this boot - nothing to do", (unsigned long long)page);
        return finish(2);
    }
    if (!render_page_io(page, nullptr, 2u, out, 1022u, bad)) {
        HWLOG("render-draw: host page %#llx could not be mapped for writing - REFUSING", (unsigned long long)page);
        return finish(0);
    }
    v[11] |= (uint64_t)bad << 40;
    gRenderWriteMode = mode;
    gRenderWrittenPage = page;
    HWLOG("render-draw: WROTE the TRANSLATED DRAW at VA %#llx (host page %#llx +2 dw), 1022 dwords, read-back %u "
          "mismatch(es); the draw stays at segment dword %#x", (unsigned long long)va, (unsigned long long)page, bad,
          ds.draw_in_at + 2u);
    return finish(bad ? 3u : 1u);
}
static constexpr uint32_t kRenderMaxCands = 8;

// Renderxlat mode 6 (write) / 7 (read-only), the pass count in bits 4-7 of the mode byte: several draws in ONE
// command buffer (`tri suite`). census1 measured Apple's layout: one segment per render encoder, end to end in the command buffer's
// host pages and not page-aligned, each re-emitting its own pipeline state and holding exactly one draw (xlat12_ib_segments).
// Guards, each a named REFUSAL with nothing written: the draw self-test (0x7FF, incl. the segment and ablation controls); every PM4
// stream the scan found is a HOST stream whose two preceding dwords in its page are a segment head; its pages are all pending HOST
// pages, at most kSuiteMaxPages in all, no page shared by two streams; the segments across all streams == the passes tri encoded, each
// with exactly one draw; each segment's VS and PS programs read back at their VMID-2 VAs and identified by their whole code
// (xlat12_shader_id_match over the table tools/gfx-shader-ids.py generates from our packed records); each segment translated with its
// pair's profile (xlat12_ib_profile_for) and verified, in place, same length; every page re-read unchanged before the first write;
// then only each page's changed dword range written and read back. All or nothing up to the writes.
// out[11] = the refusing translate status | segments found << 16 | refused segment << 24 | err op << 32 (0xFF = none);
// out[12] = segments identified | pages written << 16 | smallest NOP pad left << 32.
static constexpr uint32_t kSuiteMaxPages = 16, kSuiteMaxSeg = 8;
static uint64_t gRenderSuitePageVa[kSuiteMaxPages];
static uint32_t gRenderSuitePagesWritten;
// Every image/sampler record already rewritten in gfx12 form this boot. A descriptor translated twice
// would be translated from its own output, so a record is written at most once per boot.
static uint64_t gRenderDescVa[2u * kSuiteMaxSeg];
static uint32_t gRenderDescCount;
// Set only around the render drain's own call, so the verb keeps its client cross-check.
static bool gSuiteCountAuto { false };
template <typename Fin>
static uint32_t render_suite_write(uint32_t mlo, uint32_t count, const RenderCand *cands, uint32_t nC, uint32_t nPages,
                                   uint64_t fbStart, uint64_t vramSize, uint64_t *v, Fin finish) {
    const bool wr = (mlo == 6u || mlo == 8u);
    const bool dsc = (mlo >= 8u);   // Also translate the sampling descriptors of every segment that samples
    v[11] = 0xFFull << 32;
    v[12] = 0;   // The scan left its census in out[12]; a refusal must not report it as suite fields
    const uint32_t dst = xlat12_ib_draw_selftest();
    HWLOG("render-suite: draw-policy self-test bits %#x of %#x (r44 translate, tail, verify, re-homed values, prefetch/ctxctl, refusal "
          "controls, rings, preamble, raster, segments, ablation) -> %s", dst, XLAT12_IB_DRAW_SELFTEST_ALL,
          dst == XLAT12_IB_DRAW_SELFTEST_ALL ? "ok" : "FAILED");
    if (dst != XLAT12_IB_DRAW_SELFTEST_ALL) { HWLOG("render-suite: draw self-test FAILED - REFUSING"); return finish(0); }
    const xlat12_draw_extra *ex = (gRenderExtra.ring_va || gRenderExtra.rsrc3_gs || gRenderExtra.flags) ? &gRenderExtra : nullptr;
    HWLOG("render-suite: profile 0.0.226: %u shader identities (whole-code match), %u pass(es) expected, mode %u (%s); s0:s1 table %#llx; "
          "extra: ring %#llx RSRC3_GS %#x flags %#x (preamble %u, raster/CB %u, Apple's IDX_FORMAT %u, Apple's GS_OUT_PRIM_TYPE %u)",
          xlat12_shader_id_count(), count, mlo, wr ? "write" : "read-only", (unsigned long long)gRenderExtra.gs_sgpr0_va,
          (unsigned long long)gRenderExtra.ring_va,
          gRenderExtra.rsrc3_gs, gRenderExtra.flags, (gRenderExtra.flags & XLAT12_EXTRA_PREAMBLE) ? 1u : 0u,
          (gRenderExtra.flags & XLAT12_EXTRA_RASTER) ? 1u : 0u, (gRenderExtra.flags & XLAT12_EXTRA_APPLE_IDXFMT) ? 1u : 0u,
          (gRenderExtra.flags & XLAT12_EXTRA_APPLE_OUTPRIM) ? 1u : 0u);
    if (nC == 0u || nC > kRenderMaxCands) {
        HWLOG("render-suite: %u PM4 stream(s) found (1..%u handled) - REFUSING (nothing written)", nC, kRenderMaxCands);
        return finish(0);
    }
    // R69 proved Apple keeps these records in VRAM, not in a host page, so a HOST-only write path
    // could never rewrite one. vram/voff carry the MM-window offset for the VRAM case (kernsub's pattern, Navi48AccelPeer.cpp).
    struct DescPlan { uint64_t va, phys, voff; uint32_t off, n, vram, val[8]; };
    struct SuitePage { uint64_t va, phys; };
    struct SuiteSeg { uint32_t stream, abs, start, end, drawAt, outLen, ringDw, pad; int vs, ps; };
    static SuitePage pg[kSuiteMaxPages];
    static uint32_t orig[kSuiteMaxPages * 1024u], neu[kSuiteMaxPages * 1024u], tmp[kSuiteMaxPages * 1024u];
    static SuiteSeg seg[kSuiteMaxSeg];
    static DescPlan dplan[2u * kSuiteMaxSeg];
    uint32_t npg = 0, nseg = 0, total = 0, ndp = 0;
    for (uint32_t k = 0; k < nC; k++) {
        const RenderCand &c = cands[k];
        if (!c.sys || c.off < 2u) {
            HWLOG("render-suite: stream %u at VA %#llx is %s at page offset %#x - a suite stream is a HOST stream behind a segment head in "
                  "its own page - REFUSING (nothing written)", k, (unsigned long long)c.va, c.sys ? "HOST" : "VRAM", c.off);
            return finish(0);
        }
        const uint64_t pva = c.va - (uint64_t)c.off * 4u;
        const uint32_t pages = (c.off + c.walk + 1023u) / 1024u;
        if (npg + pages > kSuiteMaxPages) {
            HWLOG("render-suite: stream %u needs %u page(s), %u already taken, over %u - REFUSING (nothing written)", k, pages, npg,
                  kSuiteMaxPages);
            return finish(0);
        }
        const uint32_t base = npg;
        for (uint32_t q = 0; q < pages; q++) {
            const uint64_t want = pva + 0x1000ull * q;
            for (uint32_t j = 0; j < npg; j++)
                if (pg[j].va == want) {
                    HWLOG("render-suite: page VA %#llx belongs to two streams - REFUSING (nothing written)", (unsigned long long)want);
                    return finish(0);
                }
            uint64_t phys = 0;
            bool host = false, pending = false;
            for (uint32_t i = 0; i < nPages && !pending; i++)
                if (gRenderPages[i].va == want) { pending = true; host = gRenderPages[i].sys != 0; phys = gRenderPages[i].phys; }
            uint32_t bad = 0;
            if (!pending || !host || !render_page_io(phys, &orig[npg * 1024u], 0, nullptr, 0, bad)) {
                HWLOG("render-suite: page VA %#llx of stream %u is %s - REFUSING (nothing written)", (unsigned long long)want, k,
                      !pending ? "not a pending page" : !host ? "a VRAM page" : "unreadable");
                return finish(0);
            }
            pg[npg].va = want; pg[npg].phys = phys; npg++;
        }
        const uint32_t *st = &orig[base * 1024u + c.off - 2u];
        if (st[0] != XLAT12_SEG_HEAD0 || st[1] != XLAT12_SEG_HEAD1 || xlat12_ib_walk(&st[2], c.walk) != c.walk) {
            HWLOG("render-suite: stream %u at VA %#llx: head %08x %08x (a segment head is C0004600 00000016) or its walk changed since "
                  "the scan - REFUSING (nothing written)", k, (unsigned long long)c.va, st[0], st[1]);
            return finish(0);
        }
        xlat12_ib_segment sg[kSuiteMaxSeg];
        uint32_t tot = 0;
        const uint32_t ns = xlat12_ib_segments(st, c.walk + 2u, sg, kSuiteMaxSeg, &tot);
        HWLOG("render-suite: stream %u at VA %#llx (HOST page %#llx +%#x): %u dw over %u page(s), %u segment start(s)", k,
              (unsigned long long)c.va, (unsigned long long)c.page, c.off, c.walk, pages, tot);
        total += tot;
        for (uint32_t q = 0; q < ns; q++) {
            if (nseg >= kSuiteMaxSeg) break;
            SuiteSeg &e = seg[nseg++];
            e.stream = k; e.abs = base * 1024u + c.off - 2u; e.start = sg[q].start; e.end = sg[q].end; e.drawAt = sg[q].draw_at;
            e.outLen = 0; e.ringDw = 0; e.pad = 0; e.vs = -1; e.ps = -1;
            HWLOG("render-suite: segment %u: stream %u dwords [%#x, %#x) = %u dw, VA %#llx, draws %u (last at %#x)", nseg - 1u, k,
                  sg[q].start, sg[q].end, sg[q].end - sg[q].start, (unsigned long long)(pva + ((uint64_t)c.off - 2u + sg[q].start) * 4u),
                  sg[q].draws, sg[q].draw_at);
            if (sg[q].draws != 1u) {
                v[11] = ((uint64_t)(nseg - 1u) << 24) | (0xFFull << 32);
                HWLOG("render-suite: segment %u holds %u draws, not exactly one - REFUSING (nothing written)", nseg - 1u, sg[q].draws);
                return finish(0);
            }
        }
    }
    v[11] = (0xFFull << 32) | ((uint64_t)(total & 0xFFu) << 16);
    if (gSuiteCountAuto && total == nseg && nseg >= 1u && nseg <= kSuiteMaxSeg) {
        // The render drain has no client stdout to read a pass count from. It takes the count
        // from the stream (every segment kept, each already checked above to hold exactly one draw) and SAYS so, because
        // this drops the cross-check against what the client declared.
        HWLOG("render-suite: AUTO (0.0.270 render drain): %u segment(s) found and all kept - no client-declared pass count "
              "to cross-check, using the stream's own", nseg);
        count = nseg;
    } else if (total != count || nseg != count) {
        HWLOG("render-suite: %u segment(s) found (%u kept), tri encoded %u pass(es) - REFUSING (nothing written)", total, nseg, count);
        return finish(0);
    }
    for (uint32_t q = 0; q < npg * 1024u; q++) neu[q] = orig[q];
    // The identity read is capped by OUR BUFFER, per program, and what the cap cannot reach is
    // NAMED. Before this the code took the table's GLOBAL maximum and wrote `idN <= 256u &&` in front of both reads, so a
    // table containing ONE program longer than 256 dwords stopped matching EVERY program - silently, with no error, and
    // the suite would have reported all of them "NOT ours". Our SecurityAgent vertex programs are up to 448 dwords, so
    // adding them would have done exactly that to the programs that already work.
    // 512, raised from 256 in the SAME change that added SecurityAgent's 31 identities, whose
    // longest program is 403 dwords. Shipping identities the reader cannot reach would be worse than not shipping them -
    // loudly unreachable is still unreachable - so the two go together. 512 dwords is 2 KiB; from a 256-byte-aligned
    // program address it spans at most one 4 KiB page boundary, which render_read_va handles (one recursion).
    static constexpr uint32_t kIdCapDwords = 512u;          // the size of vc/pc below; the ONLY cap that exists now
    const uint32_t idN = kIdCapDwords;
    {
        const char *onm = nullptr; uint32_t ondw = 0;
        const uint32_t over = xlat12_shader_id_over_cap(kIdCapDwords, 0, &onm, &ondw);
        if (over) {
            HWLOG("render-suite: %u shader identit(y/ies) are longer than this reader's %u-dword window and CANNOT be "
                  "matched here - the first is '%s' at %u dwords. Every OTHER identity still matches; nothing is disabled "
                  "globally. Raise kIdCapDwords (and vc/pc) to reach them.", over, kIdCapDwords, onm ? onm : "?", ondw);
            for (uint32_t oi = 1; oi < over && oi < 8u; oi++) {
                const char *n2 = nullptr; uint32_t d2 = 0;
                (void)xlat12_shader_id_over_cap(kIdCapDwords, oi, &n2, &d2);
                HWLOG("render-suite:   also over the window: '%s' at %u dwords", n2 ? n2 : "?", d2);
            }
        }
    }
    uint32_t idOk = 0, minPad = 0xFFFFFFFFu;
    for (uint32_t j = 0; j < nseg; j++) {
        SuiteSeg &e = seg[j];
        const uint32_t *in = &orig[e.abs + e.start];
        const uint32_t sn = e.end - e.start;
        xlat12_draw_stats ds;
        uint32_t olen = 0;
        uint32_t stt = xlat12_ib_translate_draw_ex(xlat12_ib_m2tri_profile(), ex, in, sn, tmp, &olen, &ds);   // pass 1: the program VAs
        if (stt == 0u) {
            const uint64_t vsVa = ((uint64_t)(ds.vs_pgm_hi & 0xFFu) << 40) | ((uint64_t)ds.vs_pgm_lo << 8);
            const uint64_t psVa = ((uint64_t)(ds.ps_pgm_hi & 0xFFu) << 40) | ((uint64_t)ds.ps_pgm_lo << 8);
            static uint32_t vc[kIdCapDwords], pc[kIdCapDwords];
            uint8_t vsSys = 0, psSys = 0;
            const bool vr = render_read_va(nPages, vsVa, fbStart, vramSize, vc, idN, vsSys);
            const bool pr = render_read_va(nPages, psVa, fbStart, vramSize, pc, idN, psSys);
            e.vs = vr ? xlat12_shader_id_match(1u, vc, idN) : -1;
            e.ps = pr ? xlat12_shader_id_match(0u, pc, idN) : -1;
            HWLOG("render-suite: segment %u: VS VA %#llx (%s, read %u) %08x %08x %08x %08x -> %s; PS VA %#llx (%s, read %u) %08x %08x %08x "
                  "%08x -> %s", j, (unsigned long long)vsVa, vsSys ? "HOST" : "VRAM", vr, vc[0], vc[1], vc[2], vc[3],
                  e.vs >= 0 ? xlat12_shader_id_name(e.vs) : "NOT ours", (unsigned long long)psVa, psSys ? "HOST" : "VRAM", pr, pc[0], pc[1],
                  pc[2], pc[3], e.ps >= 0 ? xlat12_shader_id_name(e.ps) : "NOT ours");
            // A failed match has two very different causes and they are now distinguished by name. If the bytes we read
            // contain no gfx12 s_endpgm anywhere in the window, the program is LONGER than the window and we cannot
            // decide what it is; that is our limit, not the client's program being foreign.
            for (unsigned w = 0; w < 2u; w++) {
                const uint32_t *code = w ? pc : vc;
                const bool got = w ? pr : vr;
                if (!got || (w ? e.ps : e.vs) >= 0) continue;
                bool ended = false;
                for (uint32_t q = 0; q < idN; q++) if (code[q] == 0xBFB00000u) { ended = true; break; }
                if (!ended)
                    HWLOG("render-suite: segment %u %s program at VA %#llx has no gfx12 s_endpgm within this reader's "
                          "%u-dword window, so it is LONGER than the window and was not identified - that is OUR limit, "
                          "not evidence the program is foreign", j, w ? "PS" : "VS",
                          (unsigned long long)(w ? psVa : vsVa), idN);
            }
            if (e.vs < 0 || e.ps < 0) {
                v[11] = ((uint64_t)(total & 0xFFu) << 16) | ((uint64_t)j << 24) | (0xFFull << 32);
                HWLOG("render-suite: segment %u's programs are not all among our %u identities - REFUSING (nothing written)", j,
                      xlat12_shader_id_count());
                return finish(0);
            }
            idOk++;
            xlat12_draw_profile prof;
            stt = xlat12_ib_profile_for(e.vs, e.ps, &prof);
            if (stt == 0u) stt = xlat12_ib_translate_draw_ex(&prof, ex, in, sn, tmp, &olen, &ds);
            if (stt == 0u)
                HWLOG("render-suite: segment %u profile: RSRC1_GS %#x RSRC2_GS %#x | RSRC1_PS %#x RSRC2_PS %#x SPI_PS_INPUT_ENA %#x "
                      "SPI_PS_INPUT_ADDR %#x | SPI_SHADER_GS_OUT_CONFIG_PS %#x", j, prof.vs_rsrc1_gs, prof.vs_rsrc2_gs, prof.ps_rsrc1,
                      prof.ps_rsrc2, prof.ps_input_ena, prof.ps_input_addr, prof.gs_out_config_ps);
        }
        HWLOG("render-suite: segment %u DRAW translate (%u dw): %s (op %#x reg %#x at dword %u); regs in %u emitted %u absent %u "
              "unknown-zero %u re-homed %u overridden %u; VS USER_SGPR %u (Apple's), PS USER_SGPR %u; extra block %u dw (preamble %u, "
              "raster %u + %u follow-on, s0:s1 %u) + %u-dw NOP pad; draw at %#x", j, sn, xlat12_ib_status_name(stt), ds.err_op, ds.err_reg,
              ds.err_in_dword, ds.regs_in, ds.regs_emitted, ds.dropped_absent, ds.dropped_unknown_zero, ds.rehomed, ds.overridden,
              ds.vs_user_sgpr, ds.ps_user_sgpr, ds.ring_dwords, ds.preamble_dwords, ds.raster_dwords, ds.raster_follow,
              ds.gs_sgpr0_dwords, ds.pad_dwords, ds.draw_in_at);
        if (stt != 0u || olen != sn) {
            v[11] = (stt & 0xFFFFu) | ((uint64_t)(total & 0xFFu) << 16) | ((uint64_t)j << 24) | ((uint64_t)(ds.err_op & 0xFFu) << 32);
            HWLOG("render-suite: segment %u translation refused - REFUSING (nothing written)", j);
            return finish(0);
        }
        e.outLen = ds.draw_out_len; e.ringDw = ds.ring_dwords; e.pad = ds.pad_dwords;
        if (ds.pad_dwords < minPad) minPad = ds.pad_dwords;
        for (uint32_t q = 0; q < sn; q++) neu[e.abs + e.start + q] = tmp[q];
        // evidence: segment 0 whole; the others from 8 dwords before their extra block through the draw's trailer
        const uint32_t d0 = j == 0u ? 0u : (e.outLen > e.ringDw + 8u ? e.outLen - e.ringDw - 8u : 0u);
        const uint32_t d1 = j == 0u ? sn : (e.drawAt - e.start + 16u < sn ? e.drawAt - e.start + 16u : sn);
        for (uint32_t q = d0; q < d1; q += 8u) {
            uint32_t d8[8] = { 0 };
            for (uint32_t z = 0; z < 8u && q + z < d1; z++) d8[z] = tmp[q + z];
            HWLOG("render-suite: seg%u xlat pg[%03x] %08x %08x %08x %08x %08x %08x %08x %08x", j, q, d8[0], d8[1], d8[2], d8[3], d8[4],
                  d8[5], d8[6], d8[7]);
        }
        // Apple builds image and sampler records in the GFX10 SQ_IMG_RSRC / SQ_IMG_SAMP layouts, which gfx12
        // renumbers and re-packs (r68). Read this segment's sampling records through the pending pages and rewrite them in gfx12
        // form. Read-only in modes 7/9; nothing here writes until every segment has translated. 0.0.233: the records live in
        // VRAM (r69), so the write goes through the MM window; a HOST record still goes through its pending page.
        if (!dsc) continue;
        uint32_t dslot = 0, tslot = 0, sslot = 0;
        if (!xlat12_shader_id_sampling(e.ps, &dslot, &tslot, &sslot)) {
            HWLOG("render-suite: segment %u: %s samples nothing - no descriptors to translate", j, xlat12_shader_id_name(e.ps));
            continue;
        }
        uint32_t uv[XLAT12_PS_USER_DATA_SLOTS], um = 0;
        const uint32_t nu = xlat12_ib_ps_user_data(in, sn, uv, &um);
        const uint32_t need = (dslot + 1u < XLAT12_PS_USER_DATA_SLOTS)
                                  ? ((1u << dslot) | (1u << (dslot + 1u)) | (1u << tslot) | (1u << sslot)) : 0u;
        HWLOG("render-suite: segment %u: %s samples; %u PS user-data slot(s) set (mask %#x); table slots %u/%u, texture slot %u, "
              "sampler slot %u", j, xlat12_shader_id_name(e.ps), nu, um, dslot, dslot + 1u, tslot, sslot);
        if (!need || (um & need) != need) {
            v[11] = ((uint64_t)(total & 0xFFu) << 16) | ((uint64_t)j << 24) | (0xFFull << 32);
            HWLOG("render-suite: segment %u does not set all four sampling user-data slots - REFUSING (nothing written)", j);
            return finish(0);
        }
        const uint64_t tableVa = (uint64_t)uv[dslot] | ((uint64_t)uv[dslot + 1u] << 32);
        const uint32_t texIdx = uv[tslot], sampIdx = uv[sslot];
        uint32_t tbl[8] = { 0 };
        uint8_t tsys = 0;
        if ((tableVa & 0xFull) || !render_read_va(nPages, tableVa, fbStart, vramSize, tbl, 8u, tsys)) {
            v[11] = ((uint64_t)(total & 0xFFu) << 16) | ((uint64_t)j << 24) | (0xFFull << 32);
            HWLOG("render-suite: segment %u: class-19 table VA %#llx is misaligned or unreadable - REFUSING (nothing written)", j,
                  (unsigned long long)tableVa);
            return finish(0);
        }
        const uint64_t imgTab = (uint64_t)tbl[0] | ((uint64_t)tbl[1] << 32);
        const uint64_t sampTab = (uint64_t)tbl[4] | ((uint64_t)tbl[5] << 32);
        const uint64_t imgVa = imgTab + (uint64_t)texIdx * 32ull, sampVa = sampTab + (uint64_t)sampIdx * 16ull;
        HWLOG("render-suite: segment %u: class-19 table VA %#llx (%s) %08x %08x %08x %08x %08x %08x %08x %08x -> image table %#llx "
              "(index %u -> %#llx), sampler table %#llx (index %u -> %#llx)", j, (unsigned long long)tableVa, tsys ? "HOST" : "VRAM",
              tbl[0], tbl[1], tbl[2], tbl[3], tbl[4], tbl[5], tbl[6], tbl[7], (unsigned long long)imgTab, texIdx,
              (unsigned long long)imgVa, (unsigned long long)sampTab, sampIdx, (unsigned long long)sampVa);
        uint32_t img[8] = { 0 }, smp[4] = { 0 }, img12[8] = { 0 }, smp12[4] = { 0 };
        uint8_t isys = 0, ssys = 0;
        if ((imgVa & 0x1Full) || (sampVa & 0xFull) ||
            !render_read_va(nPages, imgVa, fbStart, vramSize, img, 8u, isys) ||
            !render_read_va(nPages, sampVa, fbStart, vramSize, smp, 4u, ssys)) {
            v[11] = ((uint64_t)(total & 0xFFu) << 16) | ((uint64_t)j << 24) | (0xFFull << 32);
            HWLOG("render-suite: segment %u: image %#llx or sampler %#llx record is misaligned or unreadable - REFUSING (nothing "
                  "written)", j, (unsigned long long)imgVa, (unsigned long long)sampVa);
            return finish(0);
        }
        // R69 refused here because Apple's real record has RESOURCE_LEVEL = 1 (gfx10 word 2 bit 31).
        // Mesa annotates that field "must be 1" and gfx12 removed it, so it is a constant carrying no information and is now
        // dropped instead of refusing. Every other dropped field still refuses when set.
        // SW_MODE is no longer passed through. gfx10's AddrSwizzleMode and gfx12's Addr3SwizzleMode are
        // different enums in the same descriptor field, so the generated header now maps it BY NAME from addrlib's own flag
        // tables (same block size, same dimensionality) and refuses a mode with no gfx12 counterpart. r70 faulted 12 KiB below
        // the surface reading Apple's 22 (ADDR_SW_4KB_D_X) as a gfx12 mode, which it is not.
        HWLOG("render-suite: segment %u: desc policy 0.0.234 (RESOURCE_LEVEL dropped as a gfx10.3 constant; SW_MODE mapped by name "
              "from addrlib, gfx10 22 ADDR_SW_4KB_D_X -> gfx12 2 ADDR3_4KB_2D; an unmapped swizzle refuses)", j);
        const uint32_t ist = xlat12_img_desc_g10_to_g12(img, img12);
        const uint32_t sst = xlat12_samp_desc_g10_to_g12(smp, smp12);
        HWLOG("render-suite: segment %u: image record (%s) gfx10 %08x %08x %08x %08x %08x %08x %08x %08x -> gfx12 %08x %08x %08x %08x "
              "%08x %08x %08x %08x (status %u)", j, isys ? "HOST" : "VRAM", img[0], img[1], img[2], img[3], img[4], img[5], img[6],
              img[7], img12[0], img12[1], img12[2], img12[3], img12[4], img12[5], img12[6], img12[7], ist);
        HWLOG("render-suite: segment %u: sampler record (%s) gfx10 %08x %08x %08x %08x -> gfx12 %08x %08x %08x %08x (status %u)", j,
              ssys ? "HOST" : "VRAM", smp[0], smp[1], smp[2], smp[3], smp12[0], smp12[1], smp12[2], smp12[3], sst);
        if (ist != XLAT12_DESC_OK || sst != XLAT12_DESC_OK) {
            v[11] = (uint64_t)(ist ? ist : sst) | ((uint64_t)(total & 0xFFu) << 16) | ((uint64_t)j << 24) | (0xFFull << 32);
            HWLOG("render-suite: segment %u descriptor translation refused (image %u, sampler %u: 1 = a format with no gfx12 name, "
                  "2 = a dropped field that is set, 4 = a field gfx12 narrows, 5 = a swizzle mode with no gfx12 counterpart) - "
                  "REFUSING (nothing written)", j, ist, sst);
            return finish(0);
        }
        if (wr) {   // plan the write; a record must sit whole in one pending HOST page and may be translated only once per boot
            const uint64_t rva[2] = { imgVa, sampVa };
            const uint32_t *rv[2] = { img12, smp12 };
            const uint32_t rn[2] = { 8u, 4u };
            for (uint32_t r = 0; r < 2u; r++) {
                const uint64_t pva = rva[r] & ~0xFFFull;
                const uint32_t off = (uint32_t)((rva[r] & 0xFFFull) >> 2);
                uint64_t phys = 0;
                bool host = false, found = false, twice = false;
                for (uint32_t i2 = 0; i2 < nPages && !found; i2++)
                    if (gRenderPages[i2].va == pva) { found = true; host = gRenderPages[i2].sys != 0; phys = gRenderPages[i2].phys; }
                for (uint32_t q2 = 0; q2 < gRenderDescCount; q2++) if (gRenderDescVa[q2] == rva[r]) twice = true;
                for (uint32_t q2 = 0; q2 < ndp; q2++) if (dplan[q2].va == rva[r]) twice = true;
                // A VRAM record is written through the MM window at its aperture offset; a HOST record through its
                // pending page. Either way the record must sit whole in one page and may be translated only once per boot.
                bool inRange = false;
                uint64_t voff = 0;
                if (found && !host) voff = vmib_to_vram_off(phys, fbStart, vramSize, inRange) + (uint64_t)off * 4u;
                const bool placeOk = found && (host || inRange);
                if (off + rn[r] > 1024u || !placeOk || twice || ndp >= 2u * kSuiteMaxSeg) {
                    v[11] = ((uint64_t)(total & 0xFFu) << 16) | ((uint64_t)j << 24) | (0xFFull << 32);
                    HWLOG("render-suite: segment %u: %s record VA %#llx is %s - REFUSING (nothing written)", j, r ? "sampler" : "image",
                          (unsigned long long)rva[r], off + rn[r] > 1024u ? "split across two pages" : !found ? "not a pending page"
                          : !placeOk ? "outside the VRAM aperture" : twice
                          ? "already translated this boot" : "over the descriptor cap");
                    return finish(0);
                }
                DescPlan &d = dplan[ndp++];
                d.va = rva[r]; d.phys = phys; d.off = off; d.n = rn[r];
                d.vram = host ? 0u : 1u; d.voff = voff;
                for (uint32_t q2 = 0; q2 < rn[r]; q2++) d.val[q2] = rv[r][q2];
            }
        }
    }
    for (uint32_t k = 0; k < nC; k++) {   // the translated streams walk as before and hold the same draws
        const RenderCand &c = cands[k];
        uint32_t base = 0;
        for (uint32_t q = 0; q < npg; q++) if (pg[q].va == c.va - (uint64_t)c.off * 4u) { base = q; break; }
        xlat12_ib_census oc;
        const uint32_t w = xlat12_ib_walk(&neu[base * 1024u + c.off], c.walk);
        xlat12_ib_census_run(&neu[base * 1024u + c.off], w, &oc);
        HWLOG("render-suite: translated stream %u census: walk %u of %u; packets %u; SET ctx %u sh %u ucfg %u index %u; CLEAR_STATE %u LOAD %u "
              "CTXCTL other %u DMA_DATA %u COND_EXEC %u nested %u; draws %u unlisted %u", k, w, c.walk, oc.packets, oc.set_ctx,
              oc.set_sh_gfx, oc.set_ucfg, oc.set_index, oc.clear_state, oc.load_reg, oc.ctxctl_other, oc.dma_data, oc.cond_exec,
              oc.nested_ib, oc.draws, oc.unlisted);
        if (w != c.walk || oc.load_reg || oc.clear_state || oc.dma_data || oc.cond_exec || oc.nested_ib || oc.unlisted) {
            HWLOG("render-suite: translated stream %u does not walk or census clean - REFUSING (nothing written)", k);
            return finish(0);
        }
    }
    v[12] = idOk | ((uint64_t)minPad << 32);
    if (!wr) {
        HWLOG("render-suite: mode %u (read-only): %u segment(s) translated, verified and identified%s; nothing written", mlo, nseg,
              dsc ? ", descriptors read and translated in memory" : "");
        return finish(5);
    }
    // The descriptors first. If one fails, Apple's own untranslated draw is still what the IB holds.
    uint32_t dwr = 0, dmis = 0;
    for (uint32_t q = 0; q < ndp; q++) {
        uint32_t bad = 0;
        bool ok;
        if (dplan[q].vram) {   // VRAM through the MM window, then read back (kernsub's discipline)
            uint32_t back[XLAT12_IMG_DESC_DWORDS] = { 0 };
            ok = navi48_vram_write_mm(dplan[q].voff, dplan[q].val, dplan[q].n) &&
                 navi48_vram_read_mm(dplan[q].voff, back, dplan[q].n);
            if (ok) for (uint32_t z = 0; z < dplan[q].n; z++) if (back[z] != dplan[q].val[z]) bad++;
        } else {
            ok = render_page_io(dplan[q].phys, nullptr, dplan[q].off, dplan[q].val, dplan[q].n, bad);
        }
        if (!ok) {
            HWLOG("render-suite: descriptor at VA %#llx could not be written after %u descriptor(s) - REFUSING (no IB page written)",
                  (unsigned long long)dplan[q].va, dwr);
            return finish(0);
        }
        dmis += bad;
        dwr++;
        if (gRenderDescCount < 2u * kSuiteMaxSeg) gRenderDescVa[gRenderDescCount++] = dplan[q].va;
        HWLOG("render-suite: WROTE the gfx12 %s descriptor at VA %#llx in %s (phys %#llx +%#x, VRAM offset %#llx, %u dw), "
              "read-back %u mismatch(es)", dplan[q].n == 8u ? "image" : "sampler", (unsigned long long)dplan[q].va,
              dplan[q].vram ? "VRAM through the MM window" : "a HOST page", (unsigned long long)dplan[q].phys, dplan[q].off * 4u,
              (unsigned long long)dplan[q].voff, dplan[q].n, bad);
    }
    for (uint32_t q = 0; q < npg; q++)
        for (uint32_t j = 0; j < gRenderSuitePagesWritten; j++)
            if (gRenderSuitePageVa[j] == pg[q].va) {
                HWLOG("render-suite: page VA %#llx was already written this boot - nothing to do", (unsigned long long)pg[q].va);
                return finish(2);
            }
    static uint32_t again[1024];
    for (uint32_t q = 0; q < npg; q++) {   // all re-reads before the first write
        uint32_t bad = 0, diff = 0;
        if (!render_page_io(pg[q].phys, again, 0, nullptr, 0, bad)) {
            HWLOG("render-suite: page VA %#llx could not be re-read - REFUSING (nothing written)", (unsigned long long)pg[q].va);
            return finish(0);
        }
        for (uint32_t k = 0; k < 1024u; k++) if (again[k] != orig[q * 1024u + k]) diff++;
        if (diff) {
            HWLOG("render-suite: page VA %#llx changed since it was read (%u dword(s)) - REFUSING (nothing written)",
                  (unsigned long long)pg[q].va, diff);
            return finish(0);
        }
    }
    uint32_t written = 0, mism = 0;
    for (uint32_t q = 0; q < npg; q++) {
        uint32_t lo = 1024u, hi = 0;
        for (uint32_t k = 0; k < 1024u; k++) if (neu[q * 1024u + k] != orig[q * 1024u + k]) { if (k < lo) lo = k; hi = k + 1u; }
        if (lo >= hi) continue;
        uint32_t bad = 0;
        if (!render_page_io(pg[q].phys, nullptr, lo, &neu[q * 1024u + lo], hi - lo, bad)) {
            HWLOG("render-suite: page VA %#llx could not be mapped for writing after %u page(s) were written - PARTIAL WRITE, status 3",
                  (unsigned long long)pg[q].va, written);
            mism += 1u;
            break;
        }
        mism += bad;
        written++;
        if (gRenderSuitePagesWritten < kSuiteMaxPages) gRenderSuitePageVa[gRenderSuitePagesWritten++] = pg[q].va;
        HWLOG("render-suite: WROTE page VA %#llx (phys %#llx) dwords [%#x, %#x), read-back %u mismatch(es)", (unsigned long long)pg[q].va,
              (unsigned long long)pg[q].phys, lo, hi, bad);
    }
    v[12] |= (uint64_t)written << 16;
    gRenderWriteMode = mlo | (count << 4);
    HWLOG("render-suite: WROTE the TRANSLATED DRAWS of %u segment(s) in %u stream(s): %u page(s) written, %u read-back mismatch(es), "
          "%u descriptor(s) rewritten (%u mismatch(es)); each draw keeps its offset", nseg, nC, written, mism, dwr, dmis);
    return finish((mism || dmis) ? 3u : 1u);
}

uint32_t hw_hook_render_xlat(uint64_t arg, uint64_t *out, uint32_t nOut) {
    uint64_t v[13] = { 0 };
    const uint32_t mode = (uint32_t)(arg & 0xFFu);
    // Modes 6/7 carry the pass count in bits 4-7 of the mode byte (render_suite_write)
    const uint32_t mlo = mode & 0xFu, suiteCount = mode >> 4;
    // 8/9 are 6/7 plus the gfx10 -> gfx12 image and sampler descriptor translation (8 writes, 9 reads)
    const bool suite = (mlo >= 6u && mlo <= 9u) && suiteCount >= 1u && suiteCount <= kSuiteMaxSeg;
    const bool seedNgg = (arg & 0x100u) != 0;
    auto finish = [&](uint32_t st) -> uint32_t {
        v[0] = st;
        v[1] |= (uint64_t)mode | ((uint64_t)gRenderWriteMode << 16);
        if (out) for (uint32_t i = 0; i < nOut && i < 13; i++) out[i] = v[i];
        return st;
    };
    if (!suite && mode != 0u && mode != 1u && mode != 3u && mode != 4u && mode != 5u) {
        HWLOG("render-xlat: mode %u REFUSED - mode 2 (0.0.208's GFX-ring repoint to VMID 0) is retired: it lands "
              "after the CP fetched the frame (rule 65) and VMID 0 is the wrong context for Apple's VMID-2 IB", mode);
        return finish(0);
    }
    // Bits 16-63 of the scalar = the GE ring base (64 KiB aligned by construction), bit 9 = write
    // SPI_SHADER_PGM_RSRC3_GS 0xfffffdfd. Only the draw modes carry them.
    //
    // Bit 8 (0x100) = USE OUR OWN MAPPING. The rings then come from the kext-owned region `ringmap`
    // built and increment (iii) pointed Apple's root at, at VA gRingMap.vaBase - not from a buffer a client allocated
    // and printed. This is what lets the render path stop needing a cooperating client. The base bits must be ZERO
    // with it: two sources for one address is exactly the ambiguity to refuse rather than resolve.
    const bool useOwn = (arg & 0x100u) != 0;
    const uint64_t argRingVa = arg & ~0xFFFFull;
    const uint64_t ringVa = useOwn ? gRingMap.vaBase : argRingVa;
    const bool wantCu = (arg & 0x200u) != 0;
    // Bit 15 (0x8000) = the ring-offsets table tri wrote one page past the rings (XLAT12_GE_RING_DESC_OFF) goes
    // into SPI_SHADER_PGM_LO/HI_GS; only with a ring base, only in the suite modes, and only after its descriptor record reads back
    const bool wantDesc = (arg & 0x8000u) != 0;
    // Bit 10 = the gfx12 preamble delta (review report 9 experiment B); bit 11 retired in 0.0.219 (below)
    // Bit 12 (0x1000) = the gfx12 raster/CB delta (CB_COLOR0_VIEW2, FDCC_CONTROL, VRS, HISZ, CB_MEM0_INFO)
    // Bit 13 (0x2000) = Apple's own SPI_SHADER_IDX_FORMAT, bit 14 (0x4000) = Apple's own VGT_GS_OUT_PRIM_TYPE (ablation)
    const uint32_t xflags = ((arg & 0x400u) ? XLAT12_EXTRA_PREAMBLE : 0u) | ((arg & 0x1000u) ? XLAT12_EXTRA_RASTER : 0u) |
                            ((arg & 0x2000u) ? XLAT12_EXTRA_APPLE_IDXFMT : 0u) | ((arg & 0x4000u) ? XLAT12_EXTRA_APPLE_OUTPRIM : 0u);
    gRenderExtra.ring_va = 0; gRenderExtra.rsrc3_gs = 0; gRenderExtra.flags = xflags; gRenderExtra.gs_sgpr0_va = 0;
    v[1] |= ((uint64_t)(wantCu ? 1u : 0u) << 41) | ((uint64_t)((ringVa || wantCu) ? 1u : 0u) << 42) |
            ((uint64_t)((xflags & XLAT12_EXTRA_PREAMBLE) ? 1u : 0u) << 43) | ((uint64_t)((arg & 0x800u) ? 1u : 0u) << 44) |
            ((uint64_t)((xflags & XLAT12_EXTRA_RASTER) ? 1u : 0u) << 45);
    // (review report 10) bit 11 (0.0.218's RSRC2_GS USER_SGPR 6 from the VS record) is RETIRED - the merged
    // GS stage has eight system SGPRs in front of its user data, so Apple's USER_SGPR 8 is right; out bit 44 = it was given
    if (arg & 0x800u) {
        HWLOG("render-xlat: scalar bit 0x800 (0.0.218 VS USER_SGPR 6) is RETIRED (0.0.219, ): the merged GS stage keeps "
              "Apple's USER_SGPR 8 - REFUSING");
        return finish(0);
    }
    // The own-mapping bit's own refusals, before anything is read or written.
    if (useOwn && argRingVa) {
        HWLOG("render-xlat: bit 0x100 (use our own mapping) was given WITH a ring base %#llx - two sources for one "
              "address - REFUSING", (unsigned long long)argRingVa);
        return finish(0);
    }
    if (useOwn && !suite && mode != 4u && mode != 5u) {
        HWLOG("render-xlat: bit 0x100 (use our own mapping) needs a draw or suite mode, got mode %u - REFUSING", mode);
        return finish(0);
    }
    if (useOwn && !gRingMap.vaBase) {
        HWLOG("render-xlat: bit 0x100 (use our own mapping) but `ringmap` has reserved nothing this boot (vaBase 0) - "
              "REFUSING. Run `accel ringmap 1` first.");
        return finish(0);
    }
    // OUR ENTRY MUST ACTUALLY BE LIVE IN APPLE'S TABLE.
    //
    // r91 translated happily with bit 0x100 while increment (iii) had never armed, because this
    // path only checked that OUR block was built - not that anything pointed at it. The rings were
    // duly programmed at a VA with no valid root PDE, the geometry engine fetched nothing, and all
    // three draw cases came back drawn=0. A mapping we built is not a mapping the GPU can reach.
    //
    // This is deliberately an OBSERVATION, not a bookkeeping flag: read the root Apple's CONTEXT2
    // register names right now, and require root[511] to hold exactly the PDE we would write. That
    // is the same table the hardware walks, so it cannot be out of date the way a stored bool can.
    // The evidence this guard asks for is the ARMED CONTEXT'S OWN ROOT,
    // not the CONTEXT2 register.
    //
    // 0.0.256 asked for agreement with CONTEXT2, and r92 proved that unsatisfiable by
    // construction: the guard refuses while CONTEXT2 is zero, so rendergate never opens,
    // so the draw is never translated, so the client's submission never runs, so Apple
    // never programs CONTEXT2 - which read 0x0 at every sample of r92, including five
    // minutes after triwait. The intent was right (it caught r91's silent drawn=0); the
    // evidence was circular.
    //
    // The right evidence is the root page WE ARMED, recorded at arm time. measured
    // that a context's own root equals the root Apple's SDMA later programs into
    // CONTEXT2, so proving our entry live in that page proves it live in the table VMID 2
    // will use. CONTEXT2 is still consulted when it happens to be programmed: if it names
    // a DIFFERENT root, something else owns VMID 2 and we refuse.
    if (useOwn) {
        const uint32_t gcb = navi48_gc_base();
        uint64_t fbS = 0, vrS = 0;
        const uint64_t appleRoot = gcb ? ((((uint64_t)navi48_reg_read32(gcb + 0x1694) << 32) |
                                           navi48_reg_read32(gcb + 0x1693)) & 0x0000FFFFFFFFF000ull) : 0ull;
        // The context we armed: live, written, and not currently withdrawn.
        VmCtxObs *armed = nullptr;
        for (unsigned i = 0; i < kVmCtxSlots; i++) {
            VmCtxObs &c = gVmCtx[i];
            if (c.state == 1 && c.wrote && !c.withdrawn && c.rootPageAtWrite) { armed = &c; break; }
        }
        const uint64_t armedRoot = armed ? armed->rootPageAtWrite : 0ull;
        uint64_t slot = 0;
        bool rok = false;
        if (armedRoot && navi48_vram_aperture(fbS, vrS)) {
            bool offOk = false;
            const uint64_t ro = vmib_to_vram_off(armedRoot, fbS, vrS, offOk);
            uint32_t d[2] = { 0, 0 };
            if (offOk && navi48_vram_read_mm(ro + (uint64_t)kRingRootSlot * 8u, d, 2)) {
                slot = ((uint64_t)d[1] << 32) | d[0];
                rok = true;
            }
        }
        const uint64_t want = rootwrite_root_pde(gRingMap.l1Off);
        const bool ctx2Conflict = (appleRoot != 0ull && armedRoot != 0ull && appleRoot != armedRoot);
        if (!armedRoot || !rok || slot != want || ctx2Conflict) {
            HWLOG("render-xlat: bit 0x100 (use our own mapping) but OUR ENTRY IS NOT LIVE in the table this "
                  "draw will use - armed root %#llx (%s), root[511] there %#018llx, expected %#018llx; "
                  "CONTEXT2 root %#llx (%s)%s - REFUSING (nothing written). %sTranslating without a live "
                  "entry points the GE rings at a VA that does not resolve, which is r91's drawn=0.",
                  (unsigned long long)armedRoot,
                  armedRoot ? "recorded at arm time" : "NO CONTEXT IS ARMED - the mapVA hook never armed one",
                  (unsigned long long)slot, (unsigned long long)want,
                  (unsigned long long)appleRoot,
                  appleRoot ? "programmed" : "not programmed yet, which is EXPECTED at this point",
                  ctx2Conflict ? " *** CONTEXT2 NAMES A DIFFERENT ROOT - something else owns VMID 2 ***" : "",
                  rok ? "" : "The root slot could not be read. ");
            return finish(0);
        }
        HWLOG("render-xlat: our own mapping is LIVE in the armed context's root %#llx - root[511] = %#018llx "
              "matches the entry the mapVA arm wrote, so VA %#llx resolves through our L1 block. CONTEXT2 "
              "reads %#llx (%s). Driving the GE rings from our own mapping.",
              (unsigned long long)armedRoot, (unsigned long long)slot,
              (unsigned long long)gRingMap.vaBase, (unsigned long long)appleRoot,
              appleRoot == armedRoot ? "agrees" : appleRoot ? "differs - refused above"
                                                            : "not programmed yet, expected");
    }
    if (wantDesc && (!suite || !ringVa)) {
        HWLOG("render-xlat: descriptor table bit 0x8000 needs a suite mode (6/7/8/9) and a ring base (mode %u, ring %#llx) - REFUSING", mode,
              (unsigned long long)ringVa);
        return finish(0);
    }
    if ((ringVa || wantCu || xflags) && mode != 4u && mode != 5u && !suite) {
        HWLOG("render-xlat: ring base %#llx / CU mask %u given with mode %u - only the draw modes 4/5 take them - REFUSING",
              (unsigned long long)ringVa, wantCu, mode);
        return finish(0);
    }
    if (!gHardware) { HWLOG("render-xlat: no Hardware pointer - REFUSING"); return finish(0); }
    const bool stOk = renderxlat_selftest();
    v[1] |= (uint64_t)(stOk ? 1u : 0u) << 8;
    if (!stOk) { HWLOG("render-xlat: self-test FAILED - the linked translator disagrees with its tests, REFUSING"); return finish(0); }
    if (seedNgg) { gRenderXlatCtx.vs_mode = XLAT12_VS_NGG; v[1] |= 1ull << 9; }
    if (mode != 0u && mode != 5u && !(suite && (mlo == 7u || mlo == 9u)) && gRenderWriteMode && gRenderWriteMode != mode) {
        HWLOG("render-xlat: write mode %u REFUSED - mode %u already wrote this boot", mode, gRenderWriteMode);
        return finish(0);
    }
    uint64_t fbStart = 0, vramSize = 0;
    if (!navi48_vram_aperture(fbStart, vramSize)) { HWLOG("render-xlat: VRAM aperture unknown - REFUSING"); return finish(0); }

    uint32_t nPte = 0; uint64_t rootTable = 0, startVa = 0;
    if (!render_collect_pending(nPte, rootTable, startVa)) return finish(0);
    uint32_t l1Leaves = 0, subLeaves = 0, unresolved = 0;
    const uint32_t nPages = render_collect_pages(nPte, rootTable, startVa, l1Leaves, subLeaves, unresolved);
    HWLOG("renderib: %u pending page(s) with a VA (%u from %u 64 KiB L1 leaves, %u 4 KiB leaves, %u leaf entr(y/ies) "
          "unresolvable); scanning every offset of every VA-contiguous run, host and VRAM", nPages,
          l1Leaves * 16u, l1Leaves, subLeaves, unresolved);
    HWLOG("renderib: page table cap (0.0.212): %u page(s) kept, %u dropped beyond the %u-page table", nPages,
          gRenderPagesDropped, kRenderMaxPages);

    // Identity of the object the geometry engine will write. Every page of [base, base + 0xA80000)
    // must be mapped by the pending leaves (host or VRAM) inside Apple's VA window, or nothing is written.
    //
    // The walk below is a proof that APPLE has the ring memory mapped, and it can only ever pass while a
    // cooperating client owns the rings. With bit 0x100 the rings are at OUR VA, backed by OUR leaves in VRAM, which
    // Apple has never mapped and never will - so this walk would refuse by construction. The check is NOT dropped: it is
    // replaced by the equivalent proof about the new owner - our block built and read back clean this boot, our own
    // walker resolving every probe, and our root entry live in Apple's table, verified end to end by vmib. That
    // is strictly stronger evidence, because it is the mapping the GPU itself walks.
    const uint64_t ringEnd = ringVa ? ringVa + XLAT12_GE_RING_TOTAL + (wantDesc ? (uint64_t)XLAT12_GE_RING_DESC_PAGE : 0ull) : 0;
    if (ringVa && useOwn) {
        const bool ok = gRingMap.built && gRingMap.mismatched == 0u && gRingMap.probes != 0u &&
                        gRingMap.probeBad == 0u && gRingMap.l1Off != 0ull;
        HWLOG("renderib: GE ring pages (0.0.255, KEXT-OWNED): base %#llx..%#llx from OUR OWN mapping - L1 block "
              "vram+%#llx, %u leaf/leaves, %u of %u L1 entr(y/ies) written with %u read-back mismatch(es), %u walker "
              "probe(s) with %u bad. Apple's pending-page list is deliberately NOT consulted: it never mapped these "
              "pages and never will. -> %s",
              (unsigned long long)ringVa, (unsigned long long)ringEnd, (unsigned long long)gRingMap.l1Off,
              gRingMap.leaves, gRingMap.entries, kRingL1Entries, gRingMap.mismatched, gRingMap.probes,
              gRingMap.probeBad, ok ? "ok" : "NOT VERIFIED");
        v[1] |= (uint64_t)(ok ? 1u : 0u) << 40;
        if (!ok) {
            HWLOG("render-draw: our own GE ring mapping is not built and verified this boot - REFUSING (nothing "
                  "written). Run `accel ringmap 1` first.");
            return finish(0);
        }
        gRenderExtra.ring_va = ringVa;
        if (wantDesc) {
            // Our own descriptor page, read back through the MM window at the moment its VA is about to go into a
            // register - the same bytes `ringmap` wrote, checked again here rather than trusted from a flag.
            const uint64_t tva = ringVa + XLAT12_GE_RING_DESC_OFF;
            const uint64_t at  = gRingMap.base + (uint64_t)XLAT12_GE_RING_DESC_OFF + (uint64_t)XLAT12_RING_PS_ATTR_OFF;
            uint32_t want4[4] = { 0 }, got4[4] = { 0 };
            xlat12_attr_ring_descriptor(ringVa, XLAT12_GE_RING_TOTAL, want4);
            const bool read = gRingMap.base != 0ull && navi48_vram_read_mm(at, got4, 4);
            bool match = read && gRingMap.descOk != 0u && gRingMap.descBad == 0u;
            for (uint32_t k = 0; match && k < 4u; k++) match = got4[k] == want4[k];
            HWLOG("renderib: ring-offsets table (0.0.255, KEXT-OWNED): VA %#llx (vram+%#llx), record at +0xa0 "
                  "%08x %08x %08x %08x, want %08x %08x %08x %08x (ac_build_attr_ring_descriptor over OUR ring VA); "
                  "ringmap wrote it %s with %u mismatch(es) -> %s",
                  (unsigned long long)tva, (unsigned long long)at, got4[0], got4[1], got4[2], got4[3],
                  want4[0], want4[1], want4[2], want4[3], gRingMap.descOk ? "ok" : "NOT ok", gRingMap.descBad,
                  match ? "ok" : "MISMATCH");
            if (!match) {
                HWLOG("render-draw: our own ring-offsets table does not hold exactly the attribute-ring descriptor - "
                      "REFUSING (nothing written)");
                return finish(0);
            }
            gRenderExtra.gs_sgpr0_va = tva;
        }
    } else if (ringVa) {
        const uint32_t want = (uint32_t)((ringEnd - ringVa) >> 12);   // + the descriptor table page with bit 0x8000
        uint32_t host = 0, vram = 0, dup = 0, missing = 0;
        uint64_t expect = ringVa;
        for (uint32_t i = 0; i < nPages; i++) {                           // gRenderPages is sorted by VA
            const RenderPage &pg = gRenderPages[i];
            if (pg.va < ringVa || pg.va >= ringEnd) continue;
            if (pg.va < expect) { dup++; continue; }
            if (pg.va > expect) missing += (uint32_t)((pg.va - expect) >> 12);
            if (pg.sys) host++; else vram++;
            expect = pg.va + 0x1000ull;
        }
        if (expect < ringEnd) missing += (uint32_t)((ringEnd - expect) >> 12);
        const bool ok = (host + vram) == want && missing == 0 && ringVa >= startVa && startVa != 0;
        HWLOG("renderib: GE ring pages (0.0.217): base %#llx..%#llx: want %u = found %u (HOST %u VRAM %u) + missing %u; "
              "duplicate VAs %u; Apple VA window start %#llx -> %s", (unsigned long long)ringVa, (unsigned long long)ringEnd,
              want, host + vram, host, vram, missing, dup, (unsigned long long)startVa, ok ? "ok" : "INCOMPLETE");
        v[1] |= ((uint64_t)((host + vram) & 0xFFFFu) << 24) | ((uint64_t)(ok ? 1u : 0u) << 40);
        if (!ok) {
            HWLOG("render-draw: the GE ring buffer is not completely mapped by the pending page tables - REFUSING (nothing "
                  "written)");
            return finish(0);
        }
        gRenderExtra.ring_va = ringVa;
        if (wantDesc) {   // Identity of the table before its VA goes into a register
            const uint64_t tva = ringVa + XLAT12_GE_RING_DESC_OFF;
            uint64_t tphys = 0;
            bool thost = false, tfound = false;
            for (uint32_t i = 0; i < nPages && !tfound; i++)
                if (gRenderPages[i].va == tva) { tfound = true; thost = gRenderPages[i].sys != 0; tphys = gRenderPages[i].phys; }
            static uint32_t tpage[1024];
            uint32_t bad = 0, want4[4] = { 0 }, nonzero = 0;
            xlat12_attr_ring_descriptor(ringVa, XLAT12_GE_RING_TOTAL, want4);
            const bool read = tfound && thost && render_page_io(tphys, tpage, 0, nullptr, 0, bad);
            const uint32_t at = XLAT12_RING_PS_ATTR_OFF / 4u;
            bool match = read;
            for (uint32_t k = 0; match && k < 4u; k++) match = tpage[at + k] == want4[k];
            for (uint32_t k = 0; read && k < 1024u; k++) if (tpage[k] && (k < at || k >= at + 4u)) nonzero++;
            HWLOG("renderib: ring-offsets table (0.0.226): VA %#llx %s, record at +0xa0 %08x %08x %08x %08x, want %08x %08x %08x %08x "
                  "(ac_build_attr_ring_descriptor), other nonzero dwords %u -> %s", (unsigned long long)tva,
                  !tfound ? "NOT pending" : !thost ? "VRAM" : read ? "HOST" : "unreadable", read ? tpage[at] : 0u, read ? tpage[at + 1u] : 0u,
                  read ? tpage[at + 2u] : 0u, read ? tpage[at + 3u] : 0u, want4[0], want4[1], want4[2], want4[3], nonzero,
                  (match && nonzero == 0u) ? "ok" : "MISMATCH");
            if (!match || nonzero) {
                HWLOG("render-draw: the ring-offsets table does not hold exactly the attribute-ring descriptor - REFUSING (nothing written)");
                return finish(0);
            }
            gRenderExtra.gs_sgpr0_va = tva;
        }
    }
    if (wantCu) gRenderExtra.rsrc3_gs = XLAT12_RSRC3_GS_CU_EN;

    // Walk the VA-sorted pages as runs (contiguous VA, same memory kind, at most 64 pages), read each run,
    // and look for PM4 at every offset.
    static uint32_t runBuf[64u * 1024u];
    static RenderCand cands[kRenderMaxCands];
    uint32_t nC = 0, runs = 0, readFail = 0, pagesRead = 0, pagesUnread = 0, ringSkipped = 0;
    auto inRing = [&](uint64_t va) { return ringVa && va >= ringVa && va < ringEnd; };
    for (uint32_t i = 0; i < nPages; ) {
        if (inRing(gRenderPages[i].va)) { ringSkipped++; i++; continue; }   // Zero-filled client ring, not scanned
        uint32_t j = i + 1;
        while (j < nPages && j - i < 64u && gRenderPages[j].va == gRenderPages[j - 1].va + 0x1000ull &&
               gRenderPages[j].sys == gRenderPages[i].sys && !inRing(gRenderPages[j].va)) j++;
        const uint32_t np = j - i;
        bool ok = true;
        for (uint32_t q = 0; q < np && ok; q++) {
            const RenderPage &pg = gRenderPages[i + q];
            if (pg.sys) {
                uint32_t bad = 0;
                ok = render_page_io(pg.phys, &runBuf[q * 1024u], 0, nullptr, 0, bad);
            } else {
                bool inRange = false;
                const uint64_t voff = vmib_to_vram_off(pg.phys, fbStart, vramSize, inRange);
                for (uint32_t d = 0; d < 1024u && ok; d += 64u)
                    ok = inRange && navi48_vram_read_mm(voff + (uint64_t)d * 4u, &runBuf[q * 1024u + d], 64u);
            }
        }
        HWLOG("renderib: run %u: VA %#llx..%#llx %s, %u page(s) from phys %#llx%s", runs,
              (unsigned long long)gRenderPages[i].va, (unsigned long long)(gRenderPages[j - 1].va + 0x1000ull),
              gRenderPages[i].sys ? "HOST" : "VRAM", np, (unsigned long long)gRenderPages[i].phys,
              ok ? "" : " - READ FAILED, not scanned");
        if (!ok) { readFail++; pagesUnread += np; runs++; i = j; continue; }
        pagesRead += np;
        const uint32_t nDw = np * 1024u;
        uint32_t nonzero = 0;
        for (uint32_t d = 0; d < nDw; d++) if (runBuf[d]) nonzero++;
        for (uint32_t d = 0; d < nDw; ) {
            if (!render_plausible_header(runBuf[d])) { d++; continue; }
            const uint32_t w = xlat12_ib_walk(&runBuf[d], nDw - d);
            xlat12_ib_census c;
            xlat12_ib_census_run(&runBuf[d], w, &c);
            const uint32_t sig = c.set_ctx + c.set_sh_gfx + c.set_sh_cs + c.set_ucfg + c.set_index + c.draws +
                                 c.dispatches + c.ctxctl_proven + c.ctxctl_other + c.clear_state + c.load_reg;
            if (c.packets < 4u || w < 16u || sig == 0u) { d++; continue; }
            const uint64_t va = gRenderPages[i].va + (uint64_t)d * 4u;
            HWLOG("renderib: PM4 at VA %#llx (run %u +%#x dw, %s page %#llx +%#x): walk %u dw, %u packets, ctxctl-first %u, "
                  "end-on-NOP-128 %u early %u; SET ctx %u sh-gfx %u sh-cs %u ucfg %u index %u; regs %u: identical %u moved "
                  "%u repack %u absent %u legacy-vs %u UNKNOWN %u cs-proven %u", (unsigned long long)va, runs, d,
                  gRenderPages[i].sys ? "HOST" : "VRAM", (unsigned long long)gRenderPages[i + d / 1024u].phys, d % 1024u,
                  w, c.packets, c.first_is_ctxctl, c.ends_on_nop_128, c.early_nop_128, c.set_ctx, c.set_sh_gfx,
                  c.set_sh_cs, c.set_ucfg, c.set_index, c.regs, c.reg_cls[0], c.reg_cls[1], c.reg_cls[2], c.reg_cls[3],
                  c.reg_cls[4], c.reg_cls[5], c.cs_proven_regs);
            HWLOG("renderib: PM4 at VA %#llx: CLEAR_STATE %u LOAD_* %u CONTEXT_CONTROL proven %u other %u; COND_EXEC %u "
                  "nested-IB %u DMA_DATA %u COPY_DATA %u bad-reg-operand %u; draws %u dispatches %u unlisted %u (first op %#x); "
                  "first UNKNOWN reg %#x; first memory-loaded op %#x", (unsigned long long)va, c.clear_state, c.load_reg,
                  c.ctxctl_proven, c.ctxctl_other, c.cond_exec, c.nested_ib, c.dma_data, c.copy_data, c.reg_operand_bad,
                  c.draws, c.dispatches, c.unlisted, c.first_unlisted_op, c.first_unknown_reg, c.first_memloaded_op);
            if (nC < kRenderMaxCands) {
                RenderCand &k = cands[nC];
                k.va = va; k.page = gRenderPages[i + d / 1024u].phys; k.run = runs; k.off = d % 1024u; k.walk = w;
                k.sys = gRenderPages[i].sys; k.c = c;
                if (nC < 3u) {
                    const uint32_t dumpN = w < 1024u ? w : 1024u;
                    for (uint32_t q = 0; q < dumpN; q += 8) {
                        uint32_t d8[8] = { 0 };
                        for (uint32_t z = 0; z < 8 && d + q + z < nDw; z++) d8[z] = runBuf[d + q + z];
                        HWLOG("renderib: cand%u pg[%03x] %08x %08x %08x %08x %08x %08x %08x %08x", nC + 1, q,
                              d8[0], d8[1], d8[2], d8[3], d8[4], d8[5], d8[6], d8[7]);
                    }
                }
            }
            nC++;
            d += w;
        }
        HWLOG("renderib: run %u: %u nonzero dword(s) of %u; head %08x %08x %08x %08x", runs, nonzero, nDw,
              runBuf[0], runBuf[1], runBuf[2], runBuf[3]);
        runs++;
        i = j;
    }
    v[5] = (nC & 0xFFu) | ((uint64_t)(readFail & 0xFFu) << 8) | ((uint64_t)(pagesRead & 0xFFFFu) << 16) |
           ((uint64_t)nPte << 32);
    HWLOG("renderib: %u run(s), %u page(s) read (%u run(s) unreadable), %u PM4 stream(s) found", runs, pagesRead,
          readFail, nC);
    HWLOG("renderib: page count check (0.0.217): %u pending page(s) = %u read + %u unreadable + %u GE ring page(s) not scanned "
          "(%s)", nPages, pagesRead, pagesUnread, ringSkipped,
          nPages == pagesRead + pagesUnread + ringSkipped ? "adds up" : "DOES NOT ADD UP");
    if (nC == 0u) {
        HWLOG("render-xlat: no PM4 stream in any pending page, host or VRAM, at any offset - %s",
              mode ? "REFUSING (nothing written)" : "census only");
        return finish(mode ? 0u : 5u);
    }
    // The primary candidate: the first stream with context registers or a draw, else the longest.
    uint32_t p = 0;
    for (uint32_t k = 0; k < nC && k < kRenderMaxCands; k++)
        if (cands[k].c.set_ctx || cands[k].c.draws) { p = k; break; }
    if (!(cands[p].c.set_ctx || cands[p].c.draws))
        for (uint32_t k = 1; k < nC && k < kRenderMaxCands; k++) if (cands[k].walk > cands[p].walk) p = k;
    const RenderCand &pc = cands[p];
    const xlat12_ib_census &cc = pc.c;
    v[2] = pc.va; v[3] = pc.page;
    v[4] = pc.walk | ((uint64_t)cc.ends_on_nop_128 << 16) | ((uint64_t)(cc.early_nop_128 & 0xFu) << 20) |
           ((uint64_t)cc.first_is_ctxctl << 24);
    v[6] = (cc.packets & 0xFFFFu) | ((uint64_t)(cc.set_ctx & 0xFFu) << 16) | ((uint64_t)(cc.set_sh_gfx & 0xFFu) << 24) |
           ((uint64_t)(cc.set_sh_cs & 0xFFu) << 32) | ((uint64_t)(cc.set_ucfg & 0xFFu) << 40) |
           ((uint64_t)(cc.set_index & 0xFFu) << 48);
    v[7] = (cc.reg_cls[0] & 0xFFFFu) | ((uint64_t)(cc.reg_cls[1] & 0xFFFFu) << 16) |
           ((uint64_t)(cc.reg_cls[2] & 0xFFFFu) << 32) | ((uint64_t)(cc.reg_cls[3] & 0xFFFFu) << 48);
    v[8] = (cc.reg_cls[4] & 0xFFFFu) | ((uint64_t)(cc.reg_cls[5] & 0xFFFFu) << 16) | ((uint64_t)cc.cs_proven_regs << 32);
    v[9] = (cc.clear_state & 0xFFu) | ((uint64_t)(cc.load_reg & 0xFFu) << 8) | ((uint64_t)(cc.ctxctl_other & 0xFFu) << 16) |
           ((uint64_t)(cc.ctxctl_proven & 0xFFu) << 24) | ((uint64_t)(cc.cond_exec & 0xFFu) << 32) |
           ((uint64_t)(cc.nested_ib & 0xFFu) << 40) | ((uint64_t)(cc.dma_data & 0xFFu) << 48) |
           ((uint64_t)(cc.reg_operand_bad & 0xFFu) << 56);
    v[10] = (cc.draws & 0xFFFFu) | ((uint64_t)(cc.dispatches & 0xFFFFu) << 16) | ((uint64_t)(cc.unlisted & 0xFFFFu) << 32) |
            ((uint64_t)(cc.first_unlisted_op == 0xFFFFFFFFu ? 0xFFu : (cc.first_unlisted_op & 0xFFu)) << 48);
    v[12] = cc.first_unknown_reg | ((uint64_t)(cc.first_memloaded_op & 0xFFu) << 32) | ((uint64_t)(pc.off & 0x3FFu) << 40) |
            ((uint64_t)pc.sys << 56);
    HWLOG("render-xlat: primary PM4 stream: VA %#llx %s page %#llx +%#x dw, %u dw", (unsigned long long)pc.va,
          pc.sys ? "HOST" : "VRAM", (unsigned long long)pc.page, pc.off, pc.walk);
    if (mode == 0u) return finish(5);
    if (mode == 4u || mode == 5u) return render_draw_write(mode, pc.va, pc.page, pc.off, pc.walk, pc.sys, cc, nC, nPages,
                                                           fbStart, vramSize, v, finish);
    if (suite) return render_suite_write(mlo, suiteCount, cands, nC, nPages, fbStart, vramSize, v, finish);

    // --- write modes: one stream, CONTEXT_CONTROL first, one padded Apple IB, inside ONE host page ---------
    if (nC != 1u) {
        HWLOG("render-xlat: %u PM4 streams found - which one the frame names is not known - REFUSING (nothing written)", nC);
        return finish(0);
    }
    if (!pc.sys || !cc.first_is_ctxctl || !cc.ends_on_nop_128 || cc.early_nop_128 || pc.off + pc.walk > 1024u) {
        HWLOG("render-xlat: the stream is not a writable one here (host %u, ctxctl-first %u, end-on-NOP-128 %u, early %u, "
              "page offset %#x + %u dw) - this build writes only a single padded IB inside one host page - REFUSING "
              "(nothing written)", pc.sys, cc.first_is_ctxctl, cc.ends_on_nop_128, cc.early_nop_128, pc.off, pc.walk);
        return finish(0);
    }
    if (gRenderWrittenPage == pc.page) {
        HWLOG("render-xlat: host page %#llx was already written this boot (mode %u) - nothing to do",
              (unsigned long long)pc.page, gRenderWriteMode);
        return finish(2);
    }
    static uint32_t cur[1024], wr[1024];
    uint32_t bad = 0;
    if (!render_page_io(pc.page, cur, 0, nullptr, 0, bad) || xlat12_ib_walk(&cur[pc.off], 1024u - pc.off) < pc.walk ||
        cur[pc.off] != XLAT12_IB_CTXCTL_HDR) {
        HWLOG("render-xlat: host page %#llx changed or could not be re-read - REFUSING", (unsigned long long)pc.page);
        return finish(0);
    }
    uint32_t wst = 0, olen = pc.walk, eop = 0xFFFFFFFFu;
    if (mode == 3u) {
        uint32_t kept = 0, blanked = 0;
        wst = xlat12_ib_blank(&cur[pc.off], pc.walk, wr, &kept, &blanked);
        HWLOG("render-xlat: BLANK (INSTRUMENT) of VA %#llx: %u packet(s) kept (proven), %u blanked to NOPs, status %s",
              (unsigned long long)pc.va, kept, blanked, xlat12_ib_status_name(wst));
    } else {
        xlat12_stats xs = { };
        wst = xlat12_ib_translate(&gRenderXlatCtx, &cur[pc.off], pc.walk, wr, 1024, &olen, &xs, &eop);
        HWLOG("render-xlat: TRANSLATE of VA %#llx (%u dw): %s at op %#x reg %#x (%s); regs in %u id %u mv %u rp %u "
              "absent %u legacy-vs %u; SET packets in %u out %u split %u; out %u dw",
              (unsigned long long)pc.va, pc.walk, xlat12_ib_status_name(wst), eop, xs.err_reg_addr,
              xs.err_name ? xs.err_name : "-", xs.regs_in, xs.regs_identical, xs.regs_moved, xs.regs_repacked,
              xs.regs_dropped_absent, xs.regs_dropped_legacy_vs, xs.set_packets_in, xs.set_packets_out,
              xs.set_runs_split, olen);
        if (wst == 0u) wst = xlat12_ib_pad(wr, olen, pc.walk);
    }
    v[11] = (wst & 0xFFFFu) | ((uint64_t)(olen & 0xFFFFu) << 16) | ((uint64_t)(eop & 0xFFu) << 32);
    if (wst != 0u) {
        HWLOG("render-xlat: %s - REFUSING (nothing written; the memory-loaded class, unknown registers and unlisted "
              "opcodes are never passed through)", xlat12_ib_status_name(wst));
        return finish(0);
    }
    if (!render_page_io(pc.page, nullptr, pc.off, wr, pc.walk, bad)) {
        HWLOG("render-xlat: host page %#llx could not be mapped for writing - REFUSING", (unsigned long long)pc.page);
        return finish(0);
    }
    v[11] |= (uint64_t)bad << 40;
    gRenderWriteMode = mode;
    gRenderWrittenPage = pc.page;
    HWLOG("render-xlat: WROTE %s IB at VA %#llx (host page %#llx +%#x), %u dwords, read-back %u mismatch(es); it now "
          "begins %08x %08x %08x %08x", mode == 3u ? "a BLANKED" : "a TRANSLATED", (unsigned long long)pc.va,
          (unsigned long long)pc.page, pc.off, pc.walk, bad, wr[0], wr[1], wr[2], wr[3]);
    return finish(bad ? 3u : 1u);
}

// ---------------------------------------------------------------------------
// MILESTONE 3 step 1 — the IH -> Apple completion bridge.
// Design: notes/MILESTONE3-DESIGN.md Q2. Evidence: addendum 2,.
// ---------------------------------------------------------------------------
//
// WHAT THIS IS FOR
// ----------------
// Apple retires a command buffer in two ways. The SYNCHRONOUS way is a wait
// path: AMDAccelEventMachine::waitForStamp and friends call
// AMDSWScheduler::checkTimestamps() @0xbe18070, which walks sched+0x58 and asks
// each channel to re-read its completion dword. That is the path milestone 1
// rode: blit2 blocked in waitUntilCompleted, so the wait path ran and the GPU's
// RELEASE_MEM write was noticed ( CONFIRMED - all seven callers
// of checkTimestamps are wait paths).
//
// The ASYNCHRONOUS way is an interrupt: Apple registers
// AMDHWChannel::timeStampInterruptCallback @0xbe08b26 through
// registerTimestampInterrupt @0xbe08cf0, and on a real Radeon the GPU's EOP
// interrupt reaches it and retires the channel with no client blocked. On OUR
// stack that never happens, because Navi48Bringup owns the MSI and the IH ring
// and Apple's callback is not registered against it ( addendum 2: Apple's
// traffic raised IRQFaults 3 -> 3 and IRQEop 4 -> 4, i.e. nothing of Apple's
// reached Apple). So a client that submits without blocking, or a second command
// buffer that depends on the first, never sees a completion.
//
// WHAT THIS DOES
// --------------
// On an end-of-pipe IH entry (src 181, client 0x14 - r38's measured pair,
// notes/logs/runs/r38/driverlog.txt), call Apple's OWN retire entry point for
// the accelerator's scheduler. Nothing is computed, nothing is fabricated and no
// completion value is invented: this is the identical call `runcheckts` (action
// 26) makes and that Apple's own wait paths make. The only new thing is WHO
// triggers it - the interrupt Apple would have used, instead of a blocked
// client or an ssh verb.
//
// SAFETY
// ------
// Same discipline as hw_hook_run_checktimestamps, which this is modelled on:
//   - the slide comes from a pointer Apple handed us (gOrigRingGetHead), and
//     BOTH ends are geometry-checked: the slide source must carry getHead's page
//     offset, the slide must be page-aligned, and the computed target must carry
//     checkTimestamps' page offset. Any mismatch REFUSES rather than calling an
//     unverified kernel address (rule 41);
//   - the scheduler is resolved through Apple's own accessor, iface vtbl[0x3b0],
//     never by arithmetic, and every pointer on the way is kernel-range checked;
//   - it is re-resolved on every call rather than cached, so a torn-down
//     accelerator cannot leave us holding a stale scheduler;
//   - it runs only when ARMED (verb 49 or boot-arg navi48-eop-bridge=1), so a
//     boot that does not ask for it behaves exactly as 0.0.234 did;
//   - it is capped at kEopBridgeMaxCalls per boot, so an interrupt storm cannot
//     wedge the work loop in Apple's code;
//   - a re-entrancy latch, because our handler and a verb could both call it.
//
// CONTEXT: our handler runs on OUR IOWorkLoop (IOInterruptEventSource dispatches
// there, not in primary interrupt context - see Navi48Bringup::handleInterrupt),
// so a call into Apple's scheduler is legal here. Nothing of Apple's waits on
// our work loop, so this cannot invert a lock order against Apple's own threads.
static bool     gEopBridgeArmed { false };
static bool     gEopBridgeBusy  { false };
// Which IH source fired the bridge this time (181 CP EOP, 49 the SDMA trap), for the log
// line, and the trap's own counters (out-scalars 11/12 of `eopbridge`).
static uint32_t gEopBridgeSrc   { 181 };
static uint64_t gTrapEntries { 0 }, gTrapCalls { 0 };
static struct {
    uint64_t entries;      // EOP IH entries seen while armed
    uint64_t calls;        // times checkTimestamps was actually called
    uint64_t skipped;      // nothing outstanding on any channel
    uint64_t retired;      // channels whose completed advanced ACROSS our call
    uint64_t refused;      // guard refusals
    uint64_t lastReason;   // why the last refusal refused
    uint64_t lastChan;     // the channel that had work outstanding
    uint64_t lastSubmitted, lastCompleted, lastAfter;
    uint64_t lastClient;   // IH client id of the entry that fired us
} gEop {};
// 4096 -> 262144. live1 measured one SDMA trap per drained frame, so bridging the trap makes the call
// count proportional to page-table work; a busy desktop would spend 4096 in minutes and silently fall back to Apple's
// 6-second progress check. The cap still bounds a storm (it is logged and counted when reached).
// 262144 -> 2^26. With the GFX neuter a compositor's every frame retires through this bridge (a GFX EOP
// plus its SDMA traps), and the machine may be LEFT ARMED at the login window for hours; at ~20 calls a second the old cap is
// spent in under four hours, after which WindowServer's syncs would fall back to Apple's multi-second timeouts. 2^26 is days.
static constexpr uint64_t kEopBridgeMaxCalls = 1ull << 26;

// Refusal reasons, returned in the out-scalars so no log flood can erase them
// (rule 27): 1 no Hardware, 2 ring hooks not installed (no slide), 3 slide page
// offset wrong, 4 slide not page-aligned, 5 computed checkTimestamps fails
// geometry, 6 no channel object at all, 7 iface/vtable/scheduler unusable,
// 8 the per-boot call cap is spent.
static uint32_t eop_bridge_call_once() {
    if (!gHardware)        { gEop.lastReason = 1; gEop.refused++; return 0; }
    if (!gOrigRingGetHead) { gEop.lastReason = 2; gEop.refused++; return 0; }
    const uintptr_t gh = reinterpret_cast<uintptr_t>(gOrigRingGetHead);
    if ((gh & 0xFFFULL) != (kVaRingGetHead & 0xFFFULL)) {
        gEop.lastReason = 3; gEop.refused++; return 0;
    }
    const uintptr_t slide = gh - kVaRingGetHead;
    if (slide & 0xFFFULL) { gEop.lastReason = 4; gEop.refused++; return 0; }

    static constexpr uintptr_t kVaCheckTimestampsBridge = 0x0be18070ULL;
    const uintptr_t fn = kVaCheckTimestampsBridge + slide;
    if (fn < kKernelHalfBase ||
        (fn & 0xFFFULL) != (kVaCheckTimestampsBridge & 0xFFFULL)) {
        gEop.lastReason = 5; gEop.refused++;
        HWLOG("eop-bridge: computed checkTimestamps %p fails geometry - REFUSING", (void *)fn);
        return 0;
    }

    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);

    // Which channels have work outstanding? checkTimestamps walks them all, so
    // unlike `runcheckts` (which looks only at chan 14) the bridge asks the same
    // question of every channel - that is the whole point of a general retire.
    void    *workChan = nullptr;
    unsigned workId   = 0;
    unsigned outstanding = 0;
    uint32_t before[kMaxChannels] = { 0 };
    void    *present[kMaxChannels] = { nullptr };
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        const uint32_t sub  = *reinterpret_cast<volatile uint32_t *>(c + 0x80);
        const uint32_t comp = *reinterpret_cast<volatile uint32_t *>(c + 0x84);
        present[id] = chan;
        before[id]  = comp;
        if (sub != comp) {
            outstanding++;
            if (!workChan) {
                workChan = chan;
                workId   = *reinterpret_cast<uint32_t *>(c + kChannelIdOff);
                gEop.lastChan = workId; gEop.lastSubmitted = sub; gEop.lastCompleted = comp;
            }
        }
    }
    if (!workChan) {
        // Not a refusal: the GPU raised EOP for work Apple has already accounted
        // for, and checkTimestamps would be a no-op. Recorded, not called.
        gEop.skipped++;
        return 2;
    }

    char *wc = reinterpret_cast<char *>(workChan);
    void *iface = *reinterpret_cast<void **>(wc + kChanIfaceOff);
    if (!iface || reinterpret_cast<uintptr_t>(iface) < kKernelHalfBase) {
        gEop.lastReason = 7; gEop.refused++;
        HWLOG("eop-bridge: chan %u iface not a kernel pointer - REFUSING", workId);
        return 0;
    }
    void **ivt = *reinterpret_cast<void ***>(iface);
    if (!ivt || reinterpret_cast<uintptr_t>(ivt) < kKernelHalfBase) {
        gEop.lastReason = 7; gEop.refused++;
        HWLOG("eop-bridge: chan %u iface has no vtable - REFUSING", workId);
        return 0;
    }
    typedef void *(*GetSchedFn)(void *);
    void *getSched = ivt[kIfaceSchedSlot];
    if (reinterpret_cast<uintptr_t>(getSched) < kKernelHalfBase) {
        gEop.lastReason = 7; gEop.refused++;
        HWLOG("eop-bridge: iface vtbl[0x3b0] not a kernel address - REFUSING");
        return 0;
    }
    void *sched = reinterpret_cast<GetSchedFn>(getSched)(iface);
    if (!sched || reinterpret_cast<uintptr_t>(sched) < kKernelHalfBase) {
        gEop.lastReason = 7; gEop.refused++;
        HWLOG("eop-bridge: scheduler %p unusable - REFUSING", sched);
        return 0;
    }

    if (gEop.calls < 8)
        HWLOG("eop-bridge: %s #%llu (IH client %#llx src %u): %u channel(s) outstanding, "
              "first is chan %u submitted=%u completed=%u; calling Apple's checkTimestamps(%p) "
              "at %p (slide %p)", gEopBridgeSrc == 181 ? "EOP" : "SDMA TRAP",
              (unsigned long long)(gEopBridgeSrc == 181 ? gEop.entries : gTrapEntries),
              (unsigned long long)gEop.lastClient, gEopBridgeSrc, outstanding, workId,
              (unsigned)gEop.lastSubmitted, (unsigned)gEop.lastCompleted, sched,
              (void *)fn, (void *)slide);

    typedef void (*CheckFn)(void *);
    reinterpret_cast<CheckFn>(fn)(sched);
    gEop.calls++;

    // What moved. This is the measurement the proving run reads: a channel whose
    // completed advanced ACROSS our call was retired by the interrupt, with no
    // blocked client and no ssh verb anywhere in the picture.
    unsigned advanced = 0;
    for (unsigned id = 0; id < kMaxChannels; id++) {
        if (!present[id]) continue;
        char *c = reinterpret_cast<char *>(present[id]);
        const uint32_t comp = *reinterpret_cast<volatile uint32_t *>(c + 0x84);
        if (comp != before[id]) {
            advanced++;
            gEop.lastAfter = comp;
            if (gEop.retired + advanced <= 8)
                HWLOG("eop-bridge: *** RETIRED *** chan %u completed %u -> %u across our "
                      "checkTimestamps call (no client was waiting)",
                      *reinterpret_cast<uint32_t *>(c + kChannelIdOff), before[id], comp);
        }
    }
    gEop.retired += advanced;
    return advanced ? 1u : 3u;      // 1 something retired, 3 called but nothing moved
}

// Called from Navi48Bringup::handleInterrupt after the IH drain, once per drain
// that saw an end-of-pipe entry. Returns 0 refused/disarmed, 1 retired something,
// 2 nothing outstanding, 3 called and nothing moved.
// The SDMA TRAP half of the bridge. live1 measured ten IH entries `client=0x0a src=0x31
// ring=1` for ten drained frames, each after its own submission, on the slot chan 14 is mapped to; Apple learned of
// those completions only when its 6-second progress check fired ("event timeout ... not hung, keep running"). This
// makes the same guarded checkTimestamps call for them. Same arming, same cap, same busy latch as the EOP half.
static uint32_t eop_bridge_fire_common(uint32_t clientId);
uint32_t hw_hook_sdma_trap_bridge_fire(uint32_t clientId) {
    if (!gEopBridgeArmed) return 0;
    gTrapEntries++;
    if (gEopBridgeBusy) return 0;
    gEopBridgeSrc = 49;
    const uint32_t r = eop_bridge_fire_common(clientId);
    if (r) gTrapCalls++;
    return r;
}

uint32_t hw_hook_eop_bridge_fire(uint32_t clientId) {
    if (!gEopBridgeArmed) return 0;
    gEop.entries++;
    gEopBridgeSrc = 181;
    return eop_bridge_fire_common(clientId);
}

static uint32_t eop_bridge_fire_common(uint32_t clientId) {
    gEop.lastClient = clientId;
    if (gEopBridgeBusy) return 0;                 // never re-enter Apple's retire
    if (gEop.calls >= kEopBridgeMaxCalls) {
        if (gEop.lastReason != 8)
            HWLOG("eop-bridge: per-boot call cap %llu reached - the bridge stops calling "
                  "for this boot (counters keep rising)", (unsigned long long)kEopBridgeMaxCalls);
        gEop.lastReason = 8;
        return 0;
    }
    gEopBridgeBusy = true;
    const uint32_t r = eop_bridge_call_once();
    gEopBridgeBusy = false;
    return r;
}

// `eopbridge [mode]` (action 49) and the boot-arg. mode 1 arms, 2 disarms,
// anything else only reads the counters back.
uint32_t hw_hook_eop_bridge_control(uint32_t mode, uint64_t *out, unsigned count) {
    if (mode == 1 && !gEopBridgeArmed) {
        gEopBridgeArmed = true;
        HWLOG("eop-bridge: ARMED for this boot - an end-of-pipe IH entry (src 181) now calls "
              "Apple's own AMDSWScheduler::checkTimestamps for every channel with work "
              "outstanding. Nothing is fabricated; this is the call `runcheckts` makes.");
    } else if (mode == 2 && gEopBridgeArmed) {
        gEopBridgeArmed = false;
        HWLOG("eop-bridge: DISARMED - end-of-pipe entries are counted and nothing is called");
    }
    const uint64_t v[13] = { gEopBridgeArmed ? 1u : 0u, gEop.entries, gEop.calls, gEop.skipped,
                             gEop.retired, gEop.refused, gEop.lastReason, gEop.lastChan,
                             gEop.lastSubmitted, gEop.lastCompleted, gEop.lastAfter,
                             gTrapEntries, gTrapCalls };
    if (out)
        for (unsigned i = 0; i < count && i < 13; i++) out[i] = v[i];
    return gEopBridgeArmed ? 1u : 0u;
}

// ---------------------------------------------------------------------------
// MILESTONE 3 step 3 — THE BOOT CHAIN.
// Design: notes/MILESTONE3-DESIGN.md Q1. Ordering: the project notes and rules 15-17.
// ---------------------------------------------------------------------------
//
// WHAT THIS REPLACES
//
//   Every accelerator run so far has been driven from userspace over ssh:
//     synctables setvspace pm4powerup kiqenable gfxmap pm4powerup sleep5 copyarm
//   then, after a client submits:
//     xlatregs neuterpoll sdmamap
//   That list is a real dependency graph, not a ritual, and each step exists for
//   a measured reason. Making the driver come up by itself means triggering each
//   one from the hardware state or the Apple call that currently makes the verb
//   safe, rather than from an ssh command and a sleep.
//
// WHY A KERNEL THREAD, AND NOT INLINE IN THE PEER CALLBACK
//
//   Phase A is armed from Navi48AccelPeer's kReqAccelStarted, which Apple sends
//   from GraphicsAccelerator::start() itself as the LAST thing before it decides
//   whether it started — exactly the TTL plateau rule 15 tells us to wait for,
//   and therefore the right moment. But pm4powerup blocks for the full 5 s
//   inside waitForHwStamp (measured: 5016 ms on r72/r73/r75, every run), and
//   running that inline would stall Apple's own accelerator start for five
//   seconds in a callback Apple is waiting on. So the chain runs on a plain
//   kernel thread, exactly as hw_hook_kiq_stamp's poller does and for exactly
//   the same reason — that precedent is recorded in this file: "a plain kernel
//   thread started with kernel_thread_start owes nothing to either". Falling off
//   the end of the function terminates it, which is the supported way to end it.
//
// WHY A BITMASK, AND WHY PHASE B IS SEPARATE
//
//   Phase A (bit 0) only re-orders calls we already make, in the order we
//   already make them, at a point Apple itself defines. Phase B (bit 1) changes
//   WHEN and IN WHAT THREAD CONTEXT the SDMA takeover happens, which is a
//   different kind of change: it is the one piece here that touches the takeover
//   the project treats as review-worthy. Keeping them on separate bits means
//   Phase A can be proven on its own, and a Phase B problem cannot invalidate it.
//
// NOTHING HERE IS NEW HARDWARE WORK. Every step calls a hook that already exists
// and is already guarded; the chain adds ordering, retry and a record. Default
// OFF (navi48-boot-chain unset or 0), so a boot that does not ask for it behaves
// exactly as 0.0.236 did and every verb keeps working for diagnosis.
enum : uint32_t {
    kBootChainPhaseA = 1u << 0,   // the accelerator-start chain
    kBootChainPhaseB = 1u << 1,   // the submission-time takeover (BUILT, NOT RUN; superseded by bit 2)
    kBootChainDrain  = 1u << 2,   // THE DRAIN - every SDMA submission translated before its doorbell
    kBootChainRingmap = 1u << 3,  // `ringmap 1` at arming, so the keystone arm has its target
    kBootChainRender = 1u << 4,   // THE RENDER DRAIN - keystone + suite translation at the GFX writeTail
    kBootChainLatch  = 1u << 5,   // THE CONTEXT LATCH (notes/M4-CONTEXT-LATCH.md): no client context before all protections
};
// The chain bits the latch needs to be able to open at all; a latch bit without them fails at configure.
static constexpr uint32_t kLatchNeeds = kBootChainPhaseA | kBootChainDrain | kBootChainRender;
static uint32_t drain_arm();      // 0.0.269, defined below the boot chain
static uint32_t render_drain_arm(); // 0.0.270, defined below the drain
static uint32_t gfx_protect_arm(const char *who);   // the ring neuter + source hook, defined below the source hook
static void     latch_chain_end();                  // the latch's only opening, defined below the source hook
static void     latch_fail(uint32_t why);            // CLOSED -> FAILED for the boot, same place
enum : uint32_t {
    kChainIdle = 0, kChainRunning = 1, kChainDone = 2, kChainFailed = 3,
};

static uint32_t          gBootChainMode  { 0 };
static volatile uint32_t gChainState     { kChainIdle };
static volatile uint32_t gChainArmed     { 0 };   // CAS latch: arm exactly once
static volatile uint32_t gTakeoverLatch  { 0 };   // CAS latch: fire Phase B once
static struct {
    uint32_t failedAt;            // 0 none, else the step number that refused
    uint32_t syncPages, syncTries, setvspace, pm4a, kiqenable, gfxmap, pm4b, copyarm;
    uint32_t xlatregs, neuterpoll, sdmamap, takeoverState;
    uint32_t chainMs, takeoverMs;
} gChain {};

// Step names, so a refusal is readable in the log and in the out-scalars without
// counting branches in this file.
static const char *chain_step_name(uint32_t n) {
    switch (n) {
    case 1: return "synctables"; case 2: return "setvspace";  case 3: return "pm4powerup#1";
    case 4: return "kiqenable";  case 5: return "gfxmap";     case 6: return "pm4powerup#2";
    case 7: return "copyarm";    case 12: return "context-latch hook"; default: return "-";
    }
}

static uint32_t chain_elapsed_ms(uint64_t t0) {
    uint64_t t1 = 0; clock_get_uptime(&t1);
    uint64_t ns = 0; absolutetime_to_nanoseconds(t1 - t0, &ns);
    return (uint32_t)(ns / 1000000ull);
}

// Phase B: xlatregs -> neuterpoll -> sdmamap, in that order (rule 19), on its
// own thread so Apple's submitting thread is never held while we walk its rings.
static void boot_chain_takeover_thread(void *, wait_result_t) {
    uint64_t t0 = 0; clock_get_uptime(&t0);
    CHAINLOG("PHASE B — a submission arrived and the chain is complete; running the "
          "takeover (xlatregs -> neuterpoll -> sdmamap) off Apple's submitting thread");

    gChain.xlatregs = hw_hook_translate_gcvm_regs();
    CHAINLOG("[B1] xlatregs -> %u operand(s) translated", gChain.xlatregs);

    gChain.neuterpoll = hw_hook_neuter_register_polls();
    CHAINLOG("[B2] neuterpoll -> %u poll(s) made always-true", gChain.neuterpoll);

    SdmaMapInfo s {};
    gChain.sdmamap = hw_hook_sdma_map(&s);
    CHAINLOG("[B3] sdmamap -> %s (mapped %u, unmapped %u, result %u, failStep %u)",
          gChain.sdmamap ? "ARMED" : "REFUSED", s.mappedCount, s.unmappedCount,
          s.mapResult, s.failStep);

    gChain.takeoverMs = chain_elapsed_ms(t0);
    gChain.takeoverState = gChain.sdmamap ? 2u : 3u;
    __asm__ __volatile__("mfence" ::: "memory");
    CHAINLOG("PHASE B %s in %u ms",
          gChain.sdmamap ? "COMPLETE" : "FINISHED WITH A REFUSAL", gChain.takeoverMs);
}

// Phase A: the accelerator-start chain.
static void boot_chain_thread(void *, wait_result_t) {
    uint64_t t0 = 0; clock_get_uptime(&t0);
    gChainState = kChainRunning;
    __asm__ __volatile__("mfence" ::: "memory");
    // THE CONTEXT LATCH cannot hold anyone if its hook is not installed (the VM manager's slot 40/41 geometry refused):
    // refuse the chain rather than run it under a latch that only looks closed (M4-BOOT-RACE.md (d), hazard 2).
    if (gLatch.enforced && !gVmCtxHooked) {
        CHAINLOG("[0] context latch: the createVMContext hook is NOT installed (geometry %s) - the latch cannot hold any "
                 "client, so the chain is REFUSED rather than run under a latch that only looks closed",
                 gVmCtxGeomBad ? "REFUSED" : "never reached");
        gChain.failedAt = 12;
        goto failed;
    }
    CHAINLOG("PHASE A START — running the accelerator-start sequence in-kext "
          "(synctables, setvspace, pm4powerup, kiqenable, gfxmap, pm4powerup, copyarm). "
          "No ssh verb is involved; every verb still works for diagnosis.");

    // [1] synctables. Rule 16: a hard precondition for residency and for gfxmap's
    // PTE check, and it can refuse (0xe00002d8) when it runs too soon after the
    // hook install. The verb is simply re-run by hand in that case; in-kext we
    // retry, because there is nobody to re-run it.
    for (gChain.syncTries = 1; gChain.syncTries <= 5; gChain.syncTries++) {
        gChain.syncPages = hw_hook_sync_apple_gart();
        if (gChain.syncPages) break;
        CHAINLOG("[1] synctables returned 0 on try %u - Apple's GART may not be "
              "populated yet; retrying in 200 ms", gChain.syncTries);
        IOSleep(200);
    }
    CHAINLOG("[1] synctables -> %u page(s) mirrored (try %u)",
          gChain.syncPages, gChain.syncTries);
    if (!gChain.syncPages) { gChain.failedAt = 1; goto failed; }

    // [2] setvspace BEFORE pm4powerup, or gate 2 fails identically (rule 17).
    gChain.setvspace = hw_hook_set_virtual_space();
    CHAINLOG("[2] setvspace -> %s", gChain.setvspace ? "INSTALLED" : "refused");
    if (!gChain.setvspace) { gChain.failedAt = 2; goto failed; }

    // [3] pm4powerup #1 — stores the KIQ doorbell. Blocks ~5 s; this is the whole
    // reason we are on our own thread.
    // Rule 28: this call's RESULT is engine+0x340 (0 = still NULL, 1 = populated),
    // not a success flag. The FIRST call's job is to store the KIQ doorbell, and it
    // returning 0 is the expected outcome on every run on record — it is the SECOND
    // call, after gfxmap, that returns true. r76 logged this as "refused", which
    // read as a failure when nothing had failed; say what it means instead.
    gChain.pm4a = hw_hook_pm4_power_up();
    CHAINLOG("[3] pm4powerup #1 -> engine+0x340 %s (0 here is EXPECTED: this call stores "
          "the KIQ doorbell; step 6 is the one that returns true)",
          gChain.pm4a ? "POPULATED" : "still NULL");

    // [4] kiqenable — refuses while the doorbell (+0xc0) is still NULL (rule 17).
    gChain.kiqenable = hw_hook_kiq_enable();
    CHAINLOG("[4] kiqenable -> %s", gChain.kiqenable ? "KIQ ring ENABLED" : "refused");
    if (!gChain.kiqenable) { gChain.failedAt = 4; goto failed; }

    // [5] gfxmap — the software-KIQ emulation. Mutually exclusive with kiqstamp
    // in one boot (rule 17); the chain never runs kiqstamp.
    {
        GfxMapInfo g {};
        gChain.gfxmap = hw_hook_gfx_map(&g);
        CHAINLOG("[5] gfxmap -> %s", gChain.gfxmap ? "emulator ARMED" : "refused");
        if (!gChain.gfxmap) { gChain.failedAt = 5; goto failed; }
    }

    // [6] pm4powerup #2 — closes the compute-engine power-up; ~40 ms once gfxmap
    // is armed, and the run is healthy when this one returns true .
    gChain.pm4b = hw_hook_pm4_power_up();
    CHAINLOG("[6] pm4powerup #2 -> %s", gChain.pm4b ? "returned TRUE" : "refused");

    // [7] the scripted sequence holds 5 s here before arming the residency copy;
    // keep it, because what it waits for (Apple settling after the power-up) is
    // the same whether a shell or a thread does the waiting.
    IOSleep(5000);
    gChain.copyarm = navi48_pagecopy_control(true, nullptr, 0);
    CHAINLOG("[7] copyarm -> residency copy state %#x", gChain.copyarm);

    gChain.chainMs = chain_elapsed_ms(t0);
    gChainState = kChainDone;
    __asm__ __volatile__("mfence" ::: "memory");
    CHAINLOG("PHASE A COMPLETE in %u ms — the accelerator-start sequence ran with no "
          "ssh verb. Phase B (the submission takeover) is %s.", gChain.chainMs,
          (gBootChainMode & kBootChainDrain) ? "SUPERSEDED by the drain (bit 2)"
          : (gBootChainMode & kBootChainPhaseB) ? "ARMED and waits for the first submission"
                                                : "NOT armed (bit 1 clear)");

    // The two steps a client still needed a verb for. ringmap first: it only builds OUR
    // L1 block and leaves in the reserved tail (no Apple object, no register), and the keystone arm at the first
    // client's mapVA needs it. Then the drain, which ends with sdmamap.
    if (gBootChainMode & kBootChainRingmap) {
        uint64_t o[16] = { 0 };
        const uint32_t rm = hw_hook_ring_map(1, o, 16);
        CHAINLOG("[8] ringmap 1 -> %u (out[0..3] %#llx %#llx %#llx %#llx) - the keystone's L1 block, built at "
              "arming with no verb", rm, (unsigned long long)o[0], (unsigned long long)o[1],
              (unsigned long long)o[2], (unsigned long long)o[3]);
    }
    if (gBootChainMode & kBootChainDrain) {
        const uint32_t dr = drain_arm();
        CHAINLOG("[9] drain -> %s", dr == 2 ? "LIVE" : "NOT live (see the drain: lines)");
        if ((gBootChainMode & kBootChainRender) && dr == 2) {
            const uint32_t rd = render_drain_arm();
            CHAINLOG("[10] render drain -> %s", rd == 1 ? "ARMED on Apple's GFX ring" : "NOT armed (see render-drain: lines)");
            // [10] continued: the ring neuter and the source hook, armed HERE with the render drain instead of by the recipe's
            // later `gfxneuter 1` step (hp2: fire+31.7 s, a 26.5 s GFX window). The same plan the verb now runs, so that step
            // finds nothing to do (ctx_latch.h n48_gfxprot_plan, idempotence tested). Both only ever remove work from the CP.
            if (rd == 1u || rd == 2u) {
                const uint32_t gp = gfx_protect_arm("boot-chain [10]");
                CHAINLOG("[10] ring neuter + source hook -> plan %#x (%s; see the gfx-protect: line for the resulting state)", gp,
                         (gp & N48_GP_REFUSE) ? "REFUSED" : gp == 0 ? "already armed" : "armed now");
            }
        }
    }
    latch_chain_end();   // [11]: OPEN only if all four protections are live now; otherwise FAILED for the boot
    return;

failed:
    gChain.chainMs = chain_elapsed_ms(t0);
    gChainState = kChainFailed;
    __asm__ __volatile__("mfence" ::: "memory");
    CHAINLOG("PHASE A FAILED at step %u (%s) after %u ms — nothing further is run. "
          "The individual verbs still work; run them by hand to see why.",
          gChain.failedAt, chain_step_name(gChain.failedAt), gChain.chainMs);
    latch_fail(gChain.failedAt == 12 ? N48_LF_HOOK_MISSING : N48_LF_CHAIN_STEP);   // closed for the rest of the boot
}

// Called from Navi48AccelPeer at kReqAccelStarted, after Apple's own start tail
// has been replicated. Arms exactly once per boot.
void hw_hook_boot_chain_arm() {
    n48dcn::FmAdmission admission;
    if (!admission) return;
    if (!(gBootChainMode & kBootChainPhaseA)) return;
    if (__sync_val_compare_and_swap(&gChainArmed, 0u, 1u) != 0u) return;   // already armed

    // The worker may outlive this admission. No proven Apple queue drain:
    // permanently exclude a later DP owner before the thread is exposed.
    navi48_note_external_vram_mapping();

    thread_t th = nullptr;
    const kern_return_t kr = kernel_thread_start(&boot_chain_thread, nullptr, &th);
    if (kr != KERN_SUCCESS) {
        gChainState = kChainFailed;
        gChain.failedAt = 0;
        __asm__ __volatile__("mfence" ::: "memory");
        CHAINLOG("kernel_thread_start failed (0x%x) - PHASE A NOT armed; "
              "fall back to the ssh verbs", kr);
        latch_fail(N48_LF_THREAD);
        return;
    }
    thread_deallocate(th);
    CHAINLOG("PHASE A armed at the accelerator-started callback (mode %#x)", gBootChainMode);
}

// Phase B's trigger, called from hook_ringWriteTail. The latch is taken BEFORE
// the thread is started so a burst of submissions cannot start two.
static void boot_chain_note_submission() {
    n48dcn::FmAdmission admission;
    if (!admission) return;
    if (!(gBootChainMode & kBootChainPhaseB)) return;
    if (gBootChainMode & kBootChainDrain) return;   // The drain supersedes Phase B; never both
    if (gChainState != kChainDone) return;          // never before Phase A finished
    if (__sync_val_compare_and_swap(&gTakeoverLatch, 0u, 1u) != 0u) return;

    navi48_note_external_vram_mapping(); // unknown asynchronous Apple writer, before launch

    gChain.takeoverState = 1;
    thread_t th = nullptr;
    const kern_return_t kr = kernel_thread_start(&boot_chain_takeover_thread, nullptr, &th);
    if (kr != KERN_SUCCESS) {
        gChain.takeoverState = 3;
        CHAINLOG("PHASE B kernel_thread_start failed (0x%x) - takeover NOT run", kr);
        return;
    }
    thread_deallocate(th);
}

uint64_t hw_hook_uptime_us() { return latch_now_us(); }

void hw_hook_boot_chain_configure(uint32_t mode) {
    gBootChainMode = mode;
    // THE CONTEXT LATCH: configured with the mode, which is always before `fire` (boot-arg at start(), or `accel bootchain`,
    // which refuses once the accelerator has fired), so before any client can exist. Never re-initialised under a waiter.
    const bool want = (mode & kBootChainLatch) != 0;
    if (want && !gLatchLock) gLatchLock = IOLockAlloc();
    if (gLatchLock) IOLockLock(gLatchLock);
    if (gLatch.deadline != 0) {
        if (gLatchLock) IOLockUnlock(gLatchLock);
        CHAINLOG("context latch: NOT reconfigured - a client has already waited on it this boot (state %s)",
                 n48_latch_state_name(gLatch.state));
        return;
    }
    uint64_t bound = 0;
    nanoseconds_to_absolutetime(kLatchBoundNs, &bound);
    n48_latch_init(&gLatch, want ? 1u : 0u, (mode & kLatchNeeds) == kLatchNeeds ? 1u : 0u, bound);
    if (want && !gLatchLock) n48_latch_fail(&gLatch, N48_LF_NO_LOCK);
    if (gLatchLock) IOLockUnlock(gLatchLock);
    CHAINLOG("configured: mode %#x; context latch %s%s%s (bound %llu s, boot-wide; bypass: kernel_task by identity)", mode,
             want ? "ENFORCED, " : "not enforced (bit 5 clear) - createVMContext behaves as 0.0.360",
             want ? n48_latch_state_name(gLatch.state) : "",
             gLatch.state == N48_LATCH_FAILED ? " - FAILED AT CONFIGURE, every client context will be refused" : "",
             (unsigned long long)(kLatchBoundNs / 1000000000ull));
    if (gLatch.state == N48_LATCH_FAILED)
        CHAINLOG("context latch failure: %s", n48_latch_fail_name(gLatch.fail_why));
}

uint32_t hw_hook_boot_chain_state(uint64_t *out, unsigned count) {
    const uint64_t v[13] = {
        gChainState, gBootChainMode, gChain.failedAt, gChain.syncPages,
        ((uint64_t)gChain.syncTries << 32) | gChain.setvspace,
        ((uint64_t)gChain.pm4a << 32) | gChain.kiqenable,
        ((uint64_t)gChain.gfxmap << 32) | gChain.pm4b,
        gChain.copyarm, gChain.chainMs,
        gChain.takeoverState, gChain.xlatregs,
        ((uint64_t)gChain.neuterpoll << 32) | gChain.sdmamap,
        gChain.takeoverMs,
    };
    if (out)
        for (unsigned i = 0; i < count && i < 13; i++) out[i] = v[i];
    // The latch's record (READ-ONLY), printed whenever `bootchain` is read.
    const uint64_t t = latch_now_us();
    CHAINLOG("context latch: %s%s, state %s (fail: %s), live at end %#x, at open %#x, opened at up %llu.%06llu s; pass %llu, "
             "admitted %llu, bypassed %llu, waited %llu (max %llu us), refused failed/timeout/intr %llu/%llu/%llu, "
             "deadlock suspected %llu; USER SUBMISSIONS WHILE NOT OPEN %llu (must be 0); read at up %llu.%06llu s",
             gLatch.enforced ? "ENFORCED" : "not enforced", gLatch.enforced ? " (navi48-boot-chain bit 5)" : "",
             n48_latch_state_name(gLatch.state),
             n48_latch_fail_name(gLatch.fail_why), gLatch.live_at_end, gLatch.live_at_open,
             (unsigned long long)(gLatchStats.openAtUs / 1000000ull), (unsigned long long)(gLatchStats.openAtUs % 1000000ull),
             (unsigned long long)gLatchStats.passOff, (unsigned long long)gLatchStats.admitted,
             (unsigned long long)gLatchStats.bypassed, (unsigned long long)gLatchStats.waited,
             (unsigned long long)gLatchStats.maxWaitUs, (unsigned long long)gLatchStats.refusedFailed,
             (unsigned long long)gLatchStats.refusedTimeout, (unsigned long long)gLatchStats.refusedIntr,
             (unsigned long long)gLatchStats.deadlockSuspected, (unsigned long long)gLatchStats.userSubsBeforeOpen,
             (unsigned long long)(t / 1000000ull), (unsigned long long)(t % 1000000ull));
    for (unsigned i = 0; i < kLatchPids; i++)
        if (gLatchPid[i].name[0])
            CHAINLOG("context latch:   pid %d (%s): waited %u (total %llu us), admitted %u, refused %u", gLatchPid[i].pid,
                     gLatchPid[i].name, gLatchPid[i].waited, (unsigned long long)gLatchPid[i].waitUs, gLatchPid[i].admitted,
                     gLatchPid[i].refused);
    return gChainState;
}

// ---------------------------------------------------------------------------
// THE DRAIN: engine liveness for ANY client, with no ssh step.
// ---------------------------------------------------------------------------
//
// WHAT WAS MISSING. `sdmamap` makes Apple's eight SDMA rings run on our spare hardware queues, but
// `xlatregs`/`neuterpoll` translate only the IBs that exist when they run: r99 sent fifteen later page-table
// submissions to the real doorbell untranslated, every one carrying opcode 16 (GPUVM_INV) that both writers
// refuse whole. A new client's VM-program frame polls a gfx10-numbered register with retry 0xfff, which wedges the
// queue; test A never mapped the rings at all, so SecurityAgent's page-table stream hung Apple's VMPT channel in 12 s
// and the failed reset (: TTL slot 39 unsupported) disabled the accelerator for everyone.
//
// WHAT THIS DOES. At the end of boot-chain phase A (navi48-boot-chain bit 2), under one IOLock:
//   1. record the eight Apple SDMA rings (the slot-36 records, sdma_enumerate_apple_rings) and hook writeTail on
//      each: chan 14's ring already carries the instrument table (gRingVt), the other seven get ONE vtable copy of
//      Apple's own AMDGFX10SDMARing table with only writeTail replaced - and only if they hold exactly that table;
//   2. translate what is already in every ring ([0, wptr)), the same catch-up the verbs do;
//   3. run sdmamap with its re-ring and its root re-arm switched off;
//   4. kick each mapped ring with the wptr the drain translated.
// From then on hook_ringWriteTail -> drain_write_tail translates [done, ring+0x58) and calls Apple's original
// writeTail under the same lock. The queues run WPTR_POLL_ENABLE 0 (amd/sdma_v7_0.cpp:779), so the engine learns a
// wptr only from that doorbell store: nothing can execute before it is translated.
//
// CONTEXT: Apple reaches writeTail from AMDSWScheduler::advance holding the scheduler's IOLock
// (branch stubs 0xc012/0xc018/0xc1f8 -> _IOLockLock/_IOLockUnlock/_IOLockTryLock), a mutex, so the IOMemoryDescriptor
// maps behind navi48_gart_read_range are legal here. The cost is latency on Apple's submit path; it is measured
// (microseconds per submission, max and total) and printed.
//
// NOTHING NEW TOUCHES HARDWARE: the transforms are xlatregs' and neuterpoll's (one shared implementation,
// sdma_drain_xlat.h), sdmamap is the existing verb's function, and a kick is the same doorbell store sdmamap's
// re-ring makes. Default OFF; `stage17-accel-pdb0-qn` never sets the bit.
// M4-WS-VMID-VALID (notes/M4-WS-VMID-VALID.md): the drain's keep-rule needs WindowServer's binding and the COMMIT arm, both
// defined further down; these are their accessors (defined with them). wsv_keep_snapshot never waits on the ws_ident lock.
static uint32_t xd_arm_now();
static void     wsv_keep_snapshot(n48_wsv_keep &k);
static constexpr uint32_t kDrainMaxRings     = 8;
static constexpr uint32_t kDrainMaxIbsPerCall= 512;
static constexpr uint32_t kDrainLogSubs      = 256;   // per-submission lines (rule 72: printed in the line)
static constexpr uint32_t kDrainSamples      = 12;    // per kind: refusals, ring stops, GPUVM_INV payloads, polls
static constexpr uint32_t kDrainPids         = 16;

struct DrainRing {
    void    *ring { nullptr };
    uint32_t chanId { 0 }, queue { 0 }, inst { 0 };
    uint64_t done { 0 };            // ring+0x58 value below which every packet has been translated
    uint64_t subs { 0 }, ibs { 0 }, kicks { 0 };
    bool     ownTable { false };    // the drain installed its vtable copy (not chan 14's instrument table)
    // M4-WS-VMID-VALID - THE RACE RECORD: the VMIDs whose GCVM page-table base a submission on THIS ring wrote (a REG_WRITE the
    // drain converted: Apple's own form never lands on SDMA 7,), and the ring position that submission ends at. The direct
    // write refuses unless every ring holding a record for its VMID is proven consumed by the engine.
    uint32_t baseWriteMask { 0 };
    uint64_t baseWriteEnd { 0 }, baseWrites { 0 };
};
static DrainRing gDrainRings[kDrainMaxRings];
static uint32_t  gDrainRingCount { 0 };
enum : uint32_t { kDrainOff = 0, kDrainArming = 1, kDrainLive = 2, kDrainRefused = 3 };
static volatile uint32_t gDrainState { kDrainOff };
static uint32_t  gDrainRefuseWhy { 0 };
static uint32_t  gDrainMapped { 0 };
static IOLock   *gDrainLock { nullptr };
static void    **gRingVtDrain { nullptr };
static uint32_t *gDxRing { nullptr }, *gDxIb { nullptr }, *gDxBack { nullptr };
static SdmaDrainRingIb gDxIbs[kDrainMaxIbsPerCall];
static uint32_t  gDxGcBase { 0 };
static uint64_t  gDxArenaBot { 0 }, gDxArenaTop { 0 };
static struct {
    uint64_t calls, subs, emptyCalls, backwards, overruns, dwords;
    uint64_t ibs, ibsChanged, ibsUnchanged, ibsRefused, ibsUnreadable, ibsOverCap, writeFails, verifyBad;
    uint64_t ringStops, ringFallbackIbs, ringIbsBeyondCap;
    uint64_t regWritesConverted, regWritesLeft, ctx2Bases, pollsNeutered, pollsShifted, pollsAlreadyNeutered;
    uint64_t pollsKept, pollsAlreadyKept;   // TLB-invalidate ACK waits KEPT (sdma_drain_xlat.h)
    uint64_t pteRoots, pteL1, pteLeaves, pteAlready, pteForeign, gpuvmInv, timestamps, memPolls;
    uint64_t microsTotal, microsMax, kicks;
    uint32_t refusalSamples, stopSamples, gpuvmSamples, pollSamples;
    uint64_t wsBasesKept, wsKeepRefused, wsKeepArmedSubs, wsKeepLockBusy;   // M4-WS-VMID-VALID
} gDx {};
static n48_wsv_keep gDxKeep {};          // M4-WS-VMID-VALID: this submission's keep-rule input (under gDrainLock)
static uint32_t     gDxPassBaseMask { 0 };   // the PT-base VMID mask of the IBs of the range being translated (under gDrainLock)
// Keep the renumbered GCVM_INVALIDATE_ENGn_ACK wait (ref/mask as Apple wrote them) in the shape upstream
// emits, instead of neutering it. ON by default; `gfxneuter 9 | 2 << 8` switches it off (0.0.357 behaviour) for the rest of the
// boot, `9 | 1 << 8` back on, `9` reads it. Read once per IB under gDrainLock.
static volatile uint32_t gDxAckReal { 1u };
struct DrainPid { int pid; uint32_t subs; uint32_t ibs; char name[24]; };
static DrainPid gDxPids[kDrainPids];
static uint32_t gDxPidCount { 0 };
static uint64_t gDxPidOverflow { 0 };

static uint64_t drain_now_us() {
    uint64_t t = 0; clock_get_uptime(&t);
    uint64_t ns = 0; absolutetime_to_nanoseconds(t, &ns);
    return ns / 1000ull;
}

static DrainRing *drain_find(void *ring) {
    for (uint32_t i = 0; i < gDrainRingCount; i++)
        if (gDrainRings[i].ring == ring) return &gDrainRings[i];
    return nullptr;
}

static void drain_note_pid(int pid, const char *name, uint32_t ibs) {
    for (uint32_t i = 0; i < gDxPidCount; i++)
        if (gDxPids[i].pid == pid) { gDxPids[i].subs++; gDxPids[i].ibs += ibs; return; }
    if (gDxPidCount >= kDrainPids) { gDxPidOverflow++; return; }
    DrainPid &e = gDxPids[gDxPidCount++];
    e.pid = pid; e.subs = 1; e.ibs = ibs;
    for (unsigned k = 0; k + 1 < sizeof(e.name) && name[k]; k++) { e.name[k] = name[k]; e.name[k + 1] = 0; }
    HWLOG("drain: FIRST submission serviced for pid %d (%s)", pid, e.name);
}

// F3's SDMA watch (defined with the F3 reader below; read-only, armed only with it).
static void f3_sdma_watch(uint32_t chanId, uint64_t ib, const uint32_t *d, uint32_t dw, uint32_t vmid);

// One IB: read, translate in place (pure pass, sdma_drain_xlat.h), write back only if changed, read back and
// compare. Returns 1 changed, 0 unchanged, -1 refused/unreadable/over cap/write or verify failure.
// `vmid` is the ring INDIRECT header's VMID field (bits 19:16, upstream SDMA_PKT_INDIRECT_HEADER; SUSPECTED here), used
// ONLY by the F3 SDMA watch to resolve a destination.
static int drain_translate_ib(const DrainRing &dr, uint64_t ib, uint32_t dw, uint32_t vmid) {
    gDx.ibs++;
    if (dw == 0 || dw > 16384u) {   // navi48_gart_read_range reads at most 65536 BYTES (Navi48Bringup.cpp)
        gDx.ibsOverCap++;
        HWLOG("drain: chan %u IB %#llx is %u dwords - over the 16384-dword read cap, NOT translated (rule 72)",
              dr.chanId, (unsigned long long)ib, dw);
        return -1;
    }
    const uint32_t bytes = dw * 4u;
    if (!navi48_gart_read_range(ib, gDxIb, bytes)) {
        gDx.ibsUnreadable++;
        HWLOG("drain: chan %u IB %#llx (%u dw) UNREADABLE (a page is not resident in our GART) - NOT translated",
              dr.chanId, (unsigned long long)ib, dw);
        return -1;
    }
    memcpy(gDxBack, gDxIb, bytes);                          // the original, for samples
    f3_sdma_watch(dr.chanId, ib, gDxBack, dw, vmid);        // Read-only, over the ORIGINAL dwords (no-op unless armed)
    SdmaDrainIbStats st {};
    // M4-WS-VMID-VALID: gDxKeep.armed is 0 unless COMMIT is armed and WindowServer is BOUND on a RECORDED VMID (taken once per
    // submission by drain_write_tail); at 0 this call is aed4ff2's sdma_drain_translate_ib_ex, byte for byte.
    const int rc = sdma_drain_translate_ib_keep(gDxIb, dw, gDxGcBase, gDxArenaBot, gDxArenaTop, &st,
                                                gDxAckReal == 1u ? kDxKeepInvAck : 0u, &gDxKeep);
    gDxPassBaseMask |= st.ptBaseVmidMask;   // counted whatever rc says: a partial write-back may still have landed
    gDx.wsBasesKept += st.wsBasesKept; gDx.wsKeepRefused += st.wsKeepRefused;

    gDx.regWritesConverted += st.regWritesConverted; gDx.regWritesLeft += st.regWritesLeft;
    gDx.ctx2Bases += st.ctx2BasesValidated;
    gDx.pollsNeutered += st.pollsNeutered; gDx.pollsShifted += st.pollsShifted;
    gDx.pollsAlreadyNeutered += st.pollsAlreadyNeutered;
    gDx.pollsKept += st.pollsKept; gDx.pollsAlreadyKept += st.pollsAlreadyKept;
    gDx.pteRoots += st.pte.roots; gDx.pteL1 += st.pte.l1ptrs; gDx.pteLeaves += st.pte.leaves;
    gDx.pteAlready += st.pte.already; gDx.pteForeign += st.pte.foreign;
    gDx.gpuvmInv += st.gpuvmInv; gDx.timestamps += st.timestamps; gDx.memPolls += st.memPolls;

    if (rc < 0) {
        gDx.ibsRefused++;
        if (gDx.refusalSamples < kDrainSamples) {
            gDx.refusalSamples++;
            uint32_t w[8] = { 0 };
            for (uint32_t z = 0; z < 8 && st.refusedAt + z < dw; z++) w[z] = gDxBack[st.refusedAt + z];
            HWLOG("drain: REFUSAL sample %u/%u: chan %u IB %#llx (%u dw) %s op %u header %#010x at dword %u - "
                  "NOTHING written; raw [%u..]: %08x %08x %08x %08x %08x %08x %08x %08x", gDx.refusalSamples,
                  kDrainSamples, dr.chanId, (unsigned long long)ib, dw,
                  st.refused == 1 ? "UNKNOWN" : st.refused == 2 ? "OVERRUNNING" : "BAD-ARG", st.refusedOp,
                  st.refusedHeader, st.refusedAt, st.refusedAt, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
        }
        return -1;
    }
    // GPUVM_INV payload samples (the witness for what the count counts): first op 16 in this IB.
    if (st.gpuvmInv && gDx.gpuvmSamples < kDrainSamples) {
        for (uint32_t k = 0; k < dw; ) {
            const uint32_t h = gDxBack[k], s2 = sdma_drain_ib_stride(h);
            if (s2 == 0) break;
            if ((h & 0xFFu) == 16u && k + 3 < dw) {
                gDx.gpuvmSamples++;
                HWLOG("drain: GPUVM_INV sample %u/%u: chan %u IB %#llx (%u dw) dword %u: %08x %08x %08x %08x "
                      "(%u in this IB; passed through UNCHANGED)", gDx.gpuvmSamples, kDrainSamples, dr.chanId,
                      (unsigned long long)ib, dw, k, gDxBack[k], gDxBack[k + 1], gDxBack[k + 2], gDxBack[k + 3],
                      st.gpuvmInv);
                break;
            }
            k += s2;
        }
    }
    if (rc == 0) { gDx.ibsUnchanged++; return 0; }
    // Poll samples, neutered AND kept: before and after, from the same dword.
    if ((st.pollsNeutered || st.pollsKept) && gDx.pollSamples < kDrainSamples) {
        for (uint32_t k = 0; k < dw && gDx.pollSamples < kDrainSamples; ) {
            const uint32_t h = gDxBack[k], s2 = sdma_drain_ib_stride(h);
            if (s2 == 0) break;
            if ((h & 0xFFu) == 8u && !((h >> 31) & 1u) && gDxBack[k + 4] != 0 &&
                (gDxIb[k + 4] == 0 || gDxIb[k + 1] != gDxBack[k + 1])) {
                gDx.pollSamples++;
                const bool kept = gDxIb[k + 4] != 0;
                HWLOG("drain: POLL sample %u/%u: chan %u IB %#llx dword %u header %#010x REG dw %#x -> %#x, ref %#x "
                      "mask %#x -> %#x/%#x (%s), DW5 (retry/interval) %#x", gDx.pollSamples, kDrainSamples, dr.chanId,
                      (unsigned long long)ib, k, h, gDxBack[k + 1] >> 2, gDxIb[k + 1] >> 2, gDxBack[k + 3],
                      gDxBack[k + 4], gDxIb[k + 3], gDxIb[k + 4],
                      kept ? "KEPT: the SDMA waits for the invalidation's ACK, as upstream's sdma_v7_0 does" : "neutered",
                      gDxBack[k + 5]);
            }
            k += s2;
        }
    }
    if (!navi48_gart_write_range(ib, gDxIb, bytes)) {
        gDx.writeFails++;
        HWLOG("drain: chan %u IB %#llx (%u dw) WRITE-BACK FAILED - it may be PARTIALLY translated", dr.chanId,
              (unsigned long long)ib, dw);
        return -1;
    }
    if (!navi48_gart_read_range(ib, gDxBack, bytes) || memcmp(gDxBack, gDxIb, bytes) != 0) {
        gDx.verifyBad++;
        HWLOG("drain: chan %u IB %#llx (%u dw) READ-BACK does NOT match what was written", dr.chanId,
              (unsigned long long)ib, dw);
        return -1;
    }
    gDx.ibsChanged++;
    return 1;
}

// Translate every IB the ring gained in [from, to) (ring+0x58 units, dwords). Caller holds gDrainLock.
struct DrainPass { uint32_t ibs, changed, unchanged, failed; };
static void drain_translate_range(DrainRing &dr, uint64_t from, uint64_t to, DrainPass &p) {
    const char *r = reinterpret_cast<const char *>(dr.ring);
    const uint32_t size = *reinterpret_cast<const uint32_t *>(r + kRingSizeOff);
    void *cpu = *reinterpret_cast<void *const *>(r + kRingCpuBufOff);
    if (!size || size > kDxMaxDwords || !cpu || reinterpret_cast<uintptr_t>(cpu) < kKernelHalfBase) {
        HWLOG("drain: chan %u ring size %u / cpu %p unusable - range [%llu..%llu) NOT translated", dr.chanId, size, cpu,
              (unsigned long long)from, (unsigned long long)to);
        return;
    }
    uint64_t count = to - from;
    if (count > size) {
        gDx.overruns++;
        HWLOG("drain: chan %u gained %llu dwords in one call, more than the %u-dword ring - only the last %u are "
              "reachable (a submission bypassed the hook?)", dr.chanId, (unsigned long long)count, size, size);
        from = to - size; count = size;
    }
    const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(cpu);
    const uint32_t base = (uint32_t)(from % size);
    for (uint32_t i = 0; i < (uint32_t)count; i++) gDxRing[i] = d[(base + i) % size];
    gDx.dwords += count;

    uint32_t more = 0, stopAt = 0, stopHdr = 0;
    uint32_t n = sdma_drain_ring_walk(gDxRing, (uint32_t)count, gDxIbs, kDrainMaxIbsPerCall, &more, &stopAt, &stopHdr);
    if (stopAt != (uint32_t)count) {
        gDx.ringStops++;
        if (gDx.stopSamples < kDrainSamples) {
            gDx.stopSamples++;
            uint32_t w[6] = { 0 };
            for (uint32_t z = 0; z < 6 && stopAt + z < count; z++) w[z] = gDxRing[stopAt + z];
            HWLOG("drain: RING STOP sample %u/%u: chan %u ring dword %llu (+%u of %llu) header %#010x has no known ring "
                  "stride: %08x %08x %08x %08x %08x %08x - the rest of this range is scanned for strict INDIRECT "
                  "headers (0x80000004 / 0x00000004)", gDx.stopSamples, kDrainSamples, dr.chanId,
                  (unsigned long long)(from + stopAt), stopAt, (unsigned long long)count, stopHdr, w[0], w[1], w[2],
                  w[3], w[4], w[5]);
        }
        for (uint32_t k = stopAt; k + 5 < (uint32_t)count; k++) {
            const uint32_t h = gDxRing[k];
            if (h != 0x80000004u && h != 0x00000004u) continue;
            const uint64_t ib = ((uint64_t)gDxRing[k + 2] << 32) | gDxRing[k + 1];
            const uint32_t dw = gDxRing[k + 3];
            if (!ib || !dw) continue;
            if (n < kDrainMaxIbsPerCall) { gDxIbs[n].ib = ib; gDxIbs[n].dwords = dw; gDxIbs[n].at = k; n++; gDx.ringFallbackIbs++; }
            else more++;
            k += 5;
        }
    }
    if (more) {
        gDx.ringIbsBeyondCap += more;
        HWLOG("drain: chan %u range [%llu..%llu) holds %u INDIRECT(s) beyond the %u-per-call cap - NOT translated "
              "(rule 72)", dr.chanId, (unsigned long long)from, (unsigned long long)to, more, kDrainMaxIbsPerCall);
    }
    gDxPassBaseMask = 0u;
    for (uint32_t i = 0; i < n; i++) {
        p.ibs++;
        const int rc = drain_translate_ib(dr, gDxIbs[i].ib, gDxIbs[i].dwords,
                                          gDxIbs[i].at < (uint32_t)count ? ((gDxRing[gDxIbs[i].at] >> 16) & 0xFu) : 0u);
        if (rc > 0) p.changed++; else if (rc == 0) p.unchanged++; else p.failed++;
    }
    dr.ibs += n;
    if (gDxPassBaseMask) {   // M4-WS-VMID-VALID: the race record (read-only bookkeeping)
        dr.baseWriteMask |= gDxPassBaseMask;
        dr.baseWriteEnd = to;
        dr.baseWrites++;
    }
}

// The writeTail entry (forward-declared above hook_ringWriteTail).
static bool drain_write_tail(void *self, uint64_t &rv) {
    const uint32_t state = gDrainState;
    if (state != kDrainArming && state != kDrainLive) return false;
    if (!gDrainLock || !gOrigRingWriteTail || !self) return false;
    if (!drain_find(self)) return false;          // not one of the eight: 0.0.268 behaviour

    IOLockLock(gDrainLock);
    if (gDrainState != kDrainLive) {              // the arm refused while we waited
        IOLockUnlock(gDrainLock);
        return false;
    }
    DrainRing *dr = drain_find(self);
    gDx.calls++;
    const char *r = reinterpret_cast<const char *>(self);
    const uint64_t wptr = *reinterpret_cast<const volatile uint64_t *>(r + 0x58);
    wsv_keep_snapshot(gDxKeep);   // M4-WS-VMID-VALID: armed 0 unless COMMIT is armed (0.0.371, ) - see ws_valid.h
    if (gDxKeep.armed) gDx.wsKeepArmedSubs++;
    if (wptr > dr->done) {
        const uint64_t t0 = drain_now_us();
        DrainPass p {};
        const uint64_t from = dr->done;
        drain_translate_range(*dr, from, wptr, p);
        gDxKeep = n48_wsv_keep {};   // M4-WS-VMID-VALID: one snapshot, one submission
        dr->done = wptr;
        dr->subs++;
        gDx.subs++;
        const uint64_t us = drain_now_us() - t0;
        gDx.microsTotal += us;
        if (us > gDx.microsMax) gDx.microsMax = us;
        char nm[24] = { 0 };
        proc_selfname(nm, (int)sizeof(nm));
        const int pid = proc_selfpid();
        drain_note_pid(pid, nm, p.ibs);
        if (gDx.subs <= kDrainLogSubs)
            HWLOG("drain: chan %u sub #%llu [%llu..%llu) %llu dw: %u IB(s) = %u translated + %u unchanged + %u failed | "
                  "totals regw %llu polls neutered %llu pte leaves %llu gpuvm %llu | %llu us | pid %d (%s) "
                  "(line %llu of at most %u)", dr->chanId, (unsigned long long)dr->subs, (unsigned long long)from,
                  (unsigned long long)wptr, (unsigned long long)(wptr - from), p.ibs, p.changed, p.unchanged,
                  p.failed, (unsigned long long)gDx.regWritesConverted, (unsigned long long)gDx.pollsNeutered,
                  (unsigned long long)gDx.pteLeaves, (unsigned long long)gDx.gpuvmInv, (unsigned long long)us, pid,
                  nm, (unsigned long long)gDx.subs, kDrainLogSubs);
    } else if (wptr < dr->done) {
        gDx.backwards++;
        HWLOG("drain: chan %u ring+0x58 went BACKWARDS %llu -> %llu (Apple reset the ring, AMDRTRing::reset "
              "@0xbe1bce0 reloads it from the read pointer) - resyncing, nothing translated", dr->chanId,
              (unsigned long long)dr->done, (unsigned long long)wptr);
        dr->done = wptr;
    } else {
        gDx.emptyCalls++;
    }
    typedef uint64_t (*Fn)(void *);
    rv = reinterpret_cast<Fn>(gOrigRingWriteTail)(self);   // Apple's own writeTail: the doorbell store
    IOLockUnlock(gDrainLock);
    return true;
}

static void render_drain_report();   // 0.0.271, defined with the render drain
static void keystone_report();       // 0.0.373, defined with the COMMIT gate
static uint32_t drain_refuse(uint32_t why, const char *text) {
    gDrainRefuseWhy = why;
    gDrainState = kDrainRefused;
    __asm__ __volatile__("mfence" ::: "memory");
    HWLOG("drain: REFUSED (reason %u): %s - the drain is NOT live; every verb still works", why, text);
    return kDrainRefused;
}

// Called once, on the boot-chain thread, at the end of phase A. Returns the drain state.
static uint32_t drain_arm() {
    if (gDrainState != kDrainOff) return gDrainState;
    HWLOG("drain: ARMING (navi48-boot-chain bit 2) - hook writeTail on Apple's SDMA rings, translate what they hold, "
          "map them, then translate every later submission before its doorbell. No verb is involved.");
    gDxGcBase = navi48_gc_base();
    uint64_t fbStart = 0, vramSize = 0;
    if (!gDxGcBase || !navi48_vram_aperture(fbStart, vramSize))
        return drain_refuse(7, "GC base or VRAM aperture unknown");
    gDxArenaTop = vramSize - amdgpu::kVramHiTailReserve;
    gDxArenaBot = gDxArenaTop - kAppleArenaSize;
    if (!gDrainLock) gDrainLock = IOLockAlloc();
    if (!gDrainLock) return drain_refuse(1, "IOLockAlloc failed");
    if (!gDxRing) gDxRing = static_cast<uint32_t *>(IOMalloc((vm_size_t)kDxMaxDwords * sizeof(uint32_t)));
    if (!gDxIb)   gDxIb   = static_cast<uint32_t *>(IOMalloc((vm_size_t)16384u * sizeof(uint32_t)));
    if (!gDxBack) gDxBack = static_cast<uint32_t *>(IOMalloc((vm_size_t)16384u * sizeof(uint32_t)));
    if (!gDxRing || !gDxIb || !gDxBack) return drain_refuse(2, "IOMalloc of the drain's scratch buffers failed");
    if (!gRingVt || !gAppleSdmaRingVt || !gOrigRingWriteTail ||
        (reinterpret_cast<uintptr_t>(gOrigRingWriteTail) & 0xFFFu) != kRingWriteTailPageOff)
        return drain_refuse(3, "chan 14's ring hooks are not installed (no Apple SDMA ring table captured)");

    AppleSdmaChan list[kMaxAppleSdmaQueues] {};
    const uint32_t n = sdma_enumerate_apple_rings(list, kMaxAppleSdmaQueues, "drain");
    if (n == 0 || n > kDrainMaxRings) return drain_refuse(4, "no Apple SDMA ring enumerated");

    // Validate EVERY ring's table before writing any: chan 14's instrument copy, or Apple's own SDMA ring table.
    for (uint32_t k = 0; k < n; k++) {
        void **vt = *reinterpret_cast<void ***>(list[k].ring);
        const bool instrument = (vt == gRingVt + kVtHeaderWords);
        const bool apple      = (vt == gAppleSdmaRingVt);
        if (!instrument && !apple) {
            HWLOG("drain: chan %u ring %p vtable %p is neither chan 14's instrument table %p nor Apple's SDMA ring "
                  "table %p", list[k].chanId, list[k].ring, vt, gRingVt + kVtHeaderWords, gAppleSdmaRingVt);
            return drain_refuse(5, "a ring holds an unexpected vtable");
        }
    }
    if (!gRingVtDrain) {
        const size_t bytes = (kRingVtableSlots + kVtHeaderWords) * sizeof(void *);
        void **copy = static_cast<void **>(IOMalloc(bytes));
        if (!copy) return drain_refuse(6, "IOMalloc of the vtable copy failed");
        memcpy(copy, gAppleSdmaRingVt - kVtHeaderWords, bytes);
        if (copy[kVtHeaderWords + kRingWriteTailSlot] != gOrigRingWriteTail) {
            IOFree(copy, bytes);
            return drain_refuse(6, "Apple's SDMA ring table's writeTail slot is not the writeTail chan 14 saved");
        }
        copy[kVtHeaderWords + kRingWriteTailSlot] = reinterpret_cast<void *>(&hook_ringWriteTail);
        gRingVtDrain = copy;
    }

    IOLockLock(gDrainLock);
    gDrainRingCount = 0;
    for (uint32_t k = 0; k < n; k++) {
        DrainRing &e = gDrainRings[gDrainRingCount++];
        e.ring = list[k].ring; e.chanId = list[k].chanId; e.queue = list[k].queue; e.inst = list[k].inst;
        e.done = 0; e.subs = 0; e.ibs = 0; e.kicks = 0; e.ownTable = false;
    }
    gDrainState = kDrainArming;            // hooked rings now block on the lock until we finish
    __asm__ __volatile__("mfence" ::: "memory");
    for (uint32_t k = 0; k < gDrainRingCount; k++) {
        DrainRing &e = gDrainRings[k];
        void ***s = reinterpret_cast<void ***>(e.ring);
        if (*s == gAppleSdmaRingVt) {
            __asm__ __volatile__("sfence" ::: "memory");
            *s = gRingVtDrain + kVtHeaderWords;
            e.ownTable = (*s == gRingVtDrain + kVtHeaderWords);
        }
        HWLOG("drain: chan %u = (queue type %u, inst %u) ring %p writeTail -> drain via %s", e.chanId, e.queue,
              e.inst, e.ring, e.ownTable ? "the drain's table copy (only writeTail replaced)"
                                         : "chan 14's instrument table (already hooked)");
    }

    // Catch-up: everything the rings already hold.
    const uint64_t t0 = drain_now_us();
    for (uint32_t k = 0; k < gDrainRingCount; k++) {
        DrainRing &e = gDrainRings[k];
        const uint64_t w = *reinterpret_cast<const volatile uint64_t *>(reinterpret_cast<const char *>(e.ring) + 0x58);
        DrainPass p {};
        gDxKeep = n48_wsv_keep {};   // M4-WS-VMID-VALID: the catch-up never keeps (it runs at arm, before any COMMIT)
        if (w) drain_translate_range(e, 0, w, p);
        e.done = w;
        HWLOG("drain: catch-up chan %u [0..%llu): %u IB(s) = %u translated + %u unchanged + %u failed", e.chanId,
              (unsigned long long)w, p.ibs, p.changed, p.unchanged, p.failed);
    }

    // Map the rings (sdmamap), with its re-ring and its root re-arm off.
    gSdmaMapNoRering = true; gSdmaMapNoRearm = true;
    SdmaMapInfo mi {};
    gDrainMapped = hw_hook_sdma_map(&mi);
    gSdmaMapNoRering = false; gSdmaMapNoRearm = false;

    // Kick each mapped ring with the wptr the drain translated - through the doorbell pointer sdmamap installed,
    // identity-checked against the BAR2 dword for the slot it chose.
    for (uint32_t k = 0; k < gDrainRingCount; k++) {
        DrainRing &e = gDrainRings[k];
        const SdmaMappedRing *m = sdma_mapping_for_chan(e.chanId);
        const char *r = reinterpret_cast<const char *>(e.ring);
        if (!m) { HWLOG("drain: chan %u NOT mapped by sdmamap - its doorbell stays private", e.chanId); continue; }
        void *db = *reinterpret_cast<void *const *>(r + kRingDoorbellOff);
        void *want = nullptr; uint64_t off = 0;
        if (!navi48_sdma_q1_doorbell_ptr(m->doorbell, &want, &off) || !want || db != want) {
            HWLOG("drain: chan %u ring->0xc0 %p is not the BAR2 dword %p for doorbell %#x - NOT kicked", e.chanId, db,
                  want, m->doorbell);
            continue;
        }
        if (e.done == 0) { HWLOG("drain: chan %u mapped, empty - no kick", e.chanId); continue; }
        const uint8_t shift = *reinterpret_cast<const uint8_t *>(r + 0xa0);
        const uint64_t val = e.done << (shift & 0x3fu);
        *reinterpret_cast<volatile uint64_t *>(db) = val;
        e.kicks++; gDx.kicks++;
        HWLOG("drain: chan %u KICKED doorbell %#x with %#llx (translated wptr %llu << ring+0xa0 shift %u)", e.chanId,
              m->doorbell, (unsigned long long)val, (unsigned long long)e.done, shift);
    }
    gDrainState = gDrainMapped ? kDrainLive : kDrainRefused;
    if (!gDrainMapped) gDrainRefuseWhy = 8;
    __asm__ __volatile__("mfence" ::: "memory");
    IOLockUnlock(gDrainLock);
    HWLOG("drain: %s - %u ring(s) hooked, %u mapped by sdmamap (result %u, failStep %u), %llu kick(s), arm took "
          "%llu us. From here every writeTail on these rings is translated before Apple's own doorbell store.",
          gDrainMapped ? "*** LIVE ***" : "NOT LIVE (sdmamap mapped nothing; reason 8)", gDrainRingCount,
          gDrainMapped, mi.mapResult, mi.failStep, (unsigned long long)gDx.kicks,
          (unsigned long long)(drain_now_us() - t0));
    return gDrainState;
}

// `drain` (action 58): READ-ONLY. Counters through out-scalars (rule 27), plus a summary and the pid table in the log.
uint32_t hw_hook_drain_state(uint64_t *out, unsigned count) {
    const uint64_t v[13] = {
        (uint64_t)gDrainState | ((uint64_t)gDrainRefuseWhy << 8) | ((uint64_t)gDrainRingCount << 16) |
            ((uint64_t)gDrainMapped << 24),
        gDx.subs, gDx.ibs, gDx.ibsChanged, gDx.ibsRefused,
        gDx.ibsUnreadable | (gDx.ibsOverCap << 32),
        gDx.writeFails | (gDx.verifyBad << 32),
        gDx.pollsNeutered, gDx.regWritesConverted, gDx.pteLeaves, gDx.gpuvmInv, gDx.microsMax,
        gDx.ringStops | (gDx.backwards << 32),
    };
    if (out) for (unsigned i = 0; i < count && i < 13; i++) out[i] = v[i];
    static const char *sn[] = { "OFF", "ARMING", "LIVE", "REFUSED" };
    HWLOG("drain: STATE %s (refusal reason %u), %u ring(s), %u mapped; writeTail calls %llu = %llu with new work + %llu "
          "empty + %llu backwards; %llu dword(s) walked, %llu overrun(s)", sn[gDrainState <= 3 ? gDrainState : 0],
          gDrainRefuseWhy, gDrainRingCount, gDrainMapped, (unsigned long long)gDx.calls, (unsigned long long)gDx.subs,
          (unsigned long long)gDx.emptyCalls, (unsigned long long)gDx.backwards, (unsigned long long)gDx.dwords,
          (unsigned long long)gDx.overruns);
    HWLOG("drain: IB count check: %llu IB(s) = %llu translated + %llu unchanged + %llu refused + %llu unreadable + %llu "
          "over cap + %llu write fail + %llu verify bad -> %s; ring stops %llu (fallback INDIRECTs %llu), beyond cap %llu",
          (unsigned long long)gDx.ibs, (unsigned long long)gDx.ibsChanged, (unsigned long long)gDx.ibsUnchanged,
          (unsigned long long)gDx.ibsRefused, (unsigned long long)gDx.ibsUnreadable,
          (unsigned long long)gDx.ibsOverCap, (unsigned long long)gDx.writeFails, (unsigned long long)gDx.verifyBad,
          (gDx.ibsChanged + gDx.ibsUnchanged + gDx.ibsRefused + gDx.ibsUnreadable + gDx.ibsOverCap + gDx.writeFails +
           gDx.verifyBad == gDx.ibs) ? "adds up" : "DOES NOT ADD UP",
          (unsigned long long)gDx.ringStops, (unsigned long long)gDx.ringFallbackIbs,
          (unsigned long long)gDx.ringIbsBeyondCap);
    HWLOG("drain: transforms: REG_WRITE converted %llu (left %llu, CONTEXT2 bases validated %llu); register polls "
          "neutered %llu (renumbered %llu, already neutered %llu), TLB-ACK waits KEPT %llu (already kept %llu; mode %s), "
          "memory polls %llu; PTEPDE roots %llu L1 %llu leaves "
          "%llu (already gfx12 %llu, outside arena %llu); GPUVM_INV %llu passed through; TIMESTAMP %llu; "
          "latency total %llu us, max %llu us, %llu kick(s)",
          (unsigned long long)gDx.regWritesConverted, (unsigned long long)gDx.regWritesLeft,
          (unsigned long long)gDx.ctx2Bases, (unsigned long long)gDx.pollsNeutered,
          (unsigned long long)gDx.pollsShifted, (unsigned long long)gDx.pollsAlreadyNeutered,
          (unsigned long long)gDx.pollsKept, (unsigned long long)gDx.pollsAlreadyKept,
          gDxAckReal == 1u ? "REAL" : "neutered (0.0.357)",
          (unsigned long long)gDx.memPolls, (unsigned long long)gDx.pteRoots, (unsigned long long)gDx.pteL1,
          (unsigned long long)gDx.pteLeaves, (unsigned long long)gDx.pteAlready, (unsigned long long)gDx.pteForeign,
          (unsigned long long)gDx.gpuvmInv, (unsigned long long)gDx.timestamps,
          (unsigned long long)gDx.microsTotal, (unsigned long long)gDx.microsMax, (unsigned long long)gDx.kicks);
    for (uint32_t k = 0; k < gDrainRingCount; k++)
        HWLOG("drain: ring chan %u (type %u inst %u): done wptr %llu, %llu submission(s), %llu IB(s), %llu kick(s)",
              gDrainRings[k].chanId, gDrainRings[k].queue, gDrainRings[k].inst,
              (unsigned long long)gDrainRings[k].done, (unsigned long long)gDrainRings[k].subs,
              (unsigned long long)gDrainRings[k].ibs, (unsigned long long)gDrainRings[k].kicks);
    for (uint32_t k = 0; k < gDxPidCount; k++)
        HWLOG("drain: pid %d (%s): %u submission(s), %u IB(s)", gDxPids[k].pid, gDxPids[k].name, gDxPids[k].subs,
              gDxPids[k].ibs);
    if (gDxPidOverflow)
        HWLOG("drain: %llu submission(s) from pids beyond the %u-entry table", (unsigned long long)gDxPidOverflow,
              kDrainPids);
    render_drain_report();
    keystone_report();   // All zeros and one line unless COMMIT was armed
    return gDrainState;
}


// ---------------------------------------------------------------------------
// THE RENDER DRAIN: the render path's steps at the only point the drain leaves for them.
// ---------------------------------------------------------------------------
//
// r99's render recipe translated tri's command stream INSIDE a window: while chan 14's page-table batch sat unrun,
// `renderdrawsuiteown` found the stream among the pending pages and rewrote it, then `sdmamap` let the batch run, the
// in-sdmamap re-arm put the root keystone back after Apple's clear, and only then did Apple write the GFX frame (rule
// 65). The drain closes that window: the batch runs as it is submitted. What remains is the moment Apple writes the
// GFX frame that names the client's stream - AMDGFX10GraphicsRing's writeTail, which (like every AMDRTRing) publishes
// the wptr to its doorbell in its last two stores. Before that store, on a VMID-2 INDIRECT_BUFFER:
//   1. the keystone: arm the context whose root CONTEXT2 names right now, through the same rootwrite_arm_context and
//      its six guards (live1 measured the mapVA arm REFUSED at G3 because root[0] was not yet drained; by the time
//      Apple dispatches the GFX frame its page-table batch has run, root[0] is live and Apple's clear is behind us);
//   2. the suite translation: hw_hook_render_xlat with r99's argument (own mapping | 0x9600 | mode 8), the pass count
//      taken from the stream (gSuiteCountAuto) because no client stdout exists here.
// Then Apple's original writeTail rings. At most kRenderDrainMaxAttempts frames per boot are examined, and one
// successful write ends it (render_xlat itself refuses a second write mode).
//
// Identity: the ring is gGfxEngine+0x50 (the engine gfxmap took over), its GPU VA must equal the slot-36 record for
// queue type 9, and its vtable must carry AMDGFX10GraphicsRing's geometry, decoded from __ZTV35AMDRadeonX6000_
// AMDGFX10GraphicsRing @0xbf33048 (chained fixups, slot N at +16+8N): slot 38 enable 0xbe1ce24, slot 40 0xbe1ce8e,
// slot 47 writeTail 0xbe1bb5c - the same writeTail the SDMA rings hold. 61 slots, like the SDMA ring table.
static constexpr unsigned  kGfxRingEnablePageOff = 0xe24;
static constexpr long      kGfxRingGateMinusEnable = 0x6a;          // 0xbe1ce8e - 0xbe1ce24
static constexpr uint32_t  kRenderDrainMaxAttempts = 4;
static constexpr uint64_t  kRenderDrainArg = 0x100ull | 0x9600ull | (1ull << 4) | 8ull;   // r99's, count auto
static void    **gGfxRingVtRender { nullptr };
static void     *gGfxRingHooked   { nullptr };
static IOLock   *gRenderDrainLock { nullptr };
static uint64_t  gGfxDone { 0 };
static volatile uint32_t gRenderDrainState { 0 };   // 0 off, 1 armed, 2 wrote, 3 refused to arm
static struct {
    uint64_t calls, framesWalked, vmid2Ibs, walkStops, attempts, written, refused, noNewWork, unusable, packets;
    uint64_t keystoneTried, keystoneOk, keystoneAlready, keystoneNoCtx;
    uint32_t lastXlatStatus, lastKeystoneGuard;
    uint64_t lastIbVa; uint32_t lastIbLen;
    // The walk's IBs of ANY VMID, split by whether the neuter was armed when the frame was walked
    // (the X9 v2 identities: found == armed + native, armed == NOPed + mismatched + not-an-IB + over cap), frames sent to the
    // ring NOP, the GFX ring going BACKWARDS (it was counted as "no new work" and never resynced), and the arm-time walk of
    // what the ring already held (the EARLY observer).
    uint64_t ibsFound, ibsArmed, ibsNative, otherVmidIbs, framesNeutered, backwards, resyncs;
    uint32_t preWalked, preWrapped, preStopped, preIbs, prePackets;
    uint64_t preWptr;
    // RULE E1's verdict, latched ONCE at arm time (gfx_e1.h). preE1 is 1 only when n48_e1_eval
    // returned N48_E1_PASS; preE1Clause is what it returned, for the log and for the X9 gather's instrument line.
    uint32_t preE1, preE1Clause;
    uint64_t suiteNotWs;   // Suite attempts refused because VMID 2 was not WindowServer's by owner
} gRd {};
// The CP stall detector (gfx_dep.h n48_stall), sampled under gRenderDrainLock at every GFX writeTail
// entry and at every X9 gather. One stall = one CP_RB0_RPTR position held short of WPTR for kStallUs.
static n48_stall gStall {};
static constexpr uint64_t kStallUs = 1000000ull;

// Arm the root keystone in the context VMID 2 is about to use. Returns the guard verdict, or 0xFFFF for "nothing to do".
static uint32_t render_drain_keystone() {
    const uint32_t gcb = navi48_gc_base();
    if (!gcb) return 0xFFFFu;
    const uint64_t ctx2 = ((((uint64_t)navi48_reg_read32(gcb + 0x1694) << 32) | navi48_reg_read32(gcb + 0x1693))) &
                          0x0000FFFFFFFFF000ull;
    gRd.keystoneTried++;
    if (!ctx2) { gRd.keystoneNoCtx++; HWLOG("render-drain: keystone - CONTEXT2 not programmed, nothing to arm"); return 0xFFFFu; }
    for (unsigned i = 0; i < kVmCtxSlots; i++) {
        VmCtxObs &e = gVmCtx[i];
        if (e.state != 1) continue;
        uint64_t root = 0; const char *why = "ok";
        if (!vmctx_read_root(e, root, &why) || root != ctx2) continue;
        if (e.wrote && !e.withdrawn) {
            gRd.keystoneAlready++;
            HWLOG("render-drain: keystone - ctx %p (create #%u) root %#llx = CONTEXT2 is ALREADY armed", e.ctx, e.seq,
                  (unsigned long long)root);
            return kRootWriteOk;
        }
        if (gArmed >= kArmMaxContexts) {
            HWLOG("render-drain: keystone - %u context(s) armed, at the cap of %u - NOT arming", gArmed, kArmMaxContexts);
            return 0xFFFEu;
        }
        const uint32_t g = rootwrite_arm_context(&e, root, /*perform=*/true, /*fromHook=*/true);
        gRd.lastKeystoneGuard = g;
        if (g == kRootWriteOk) { gArmed++; gRd.keystoneOk++; } else { gArmRefused++; gArmLastGuard = g; }
        HWLOG("render-drain: keystone - ctx %p (create #%u) root %#llx = CONTEXT2: guard verdict %u (%s)", e.ctx, e.seq,
              (unsigned long long)root, g, g == kRootWriteOk ? "WRITTEN" : "REFUSED - nothing written");
        return g;
    }
    gRd.keystoneNoCtx++;
    HWLOG("render-drain: keystone - no live recorded context has root %#llx (CONTEXT2) - nothing armed",
          (unsigned long long)ctx2);
    return 0xFFFFu;
}

// ---------------------------------------------------------------------------
// THE GFX CENSUS. READ-ONLY: it translates, writes and neuters nothing.
//
// testa2 ended with WindowServer blocked in IOAccel2DContext::finish -> finishAllStamps, which waits for EVERY
// stamp index whose target (em+0xf0+i*24+0xc) is ahead of the live HW stamp (IOAccelEventMachineFast2::finishStamp
// @0x145b24a0: 145b24b8 reads +0xfc, 145b24c0 +0xf8, then *(em+0x28)[i]); channel 26's GFX work never retired. What that
// work IS was never read. At Apple's GFX-ring writeTail (the render drain's hook, before the doorbell) this logs, for up to
// kGfxcFrames frames per boot: the frame's packets; each INDIRECT_BUFFER it names, read through Apple's own VMID-2 table
// (CONTEXT2's root, the same software walk `vmib` does, quietly) up to kGfxcIbDwords: a hex head, every packet up to
// kGfxcPackets (register writes with absolute offsets and values), the opcode histogram, nested IBs, and the first 8
// dwords of every shader program the stream points SPI_SHADER_PGM_LO/HI_{PS,VS,GS,ES,HS,LS} or COMPUTE_PGM at (gfx10.3
// absolute dwords 0x2c08/0x2c48/0x2c88/0x2cc8/0x2d08/0x2d48/0x2e0c, from gc_10_3_0_offset.h + GC base 0x1260). The
// process is named by matching CONTEXT2's root against the VM contexts vmctx recorded at createVMContext.
// ---------------------------------------------------------------------------
static volatile uint32_t gGfxCensus { 0 };      // 1 armed
static constexpr uint32_t kGfxcFrames = 40, kGfxcIbs = 4, kGfxcIbDwords = 2048, kGfxcPackets = 48;
static struct { uint64_t frames, detailed, ibs, ibReadFail, ibDwords, pgms; } gGfxc {};
static uint32_t gGfxcBuf[kGfxcIbDwords];

struct GfxcVm { uint64_t rootOff, startVa, fbStart, vramSize, root; bool ok; };

static bool gfxc_vm_open(GfxcVm &vm) {
    vm = GfxcVm {};
    const uint32_t gcb = navi48_gc_base();
    if (!gcb || !navi48_vram_aperture(vm.fbStart, vm.vramSize)) return false;
    const uint64_t rootRaw = ((uint64_t)navi48_reg_read32(gcb + 0x1694) << 32) | navi48_reg_read32(gcb + 0x1693);
    vm.root = rootRaw & 0x0000FFFFFFFFF000ull;
    vm.startVa = (((uint64_t)navi48_reg_read32(gcb + 0x16b4) << 32) | navi48_reg_read32(gcb + 0x16b3)) << 12;
    bool ok = false;
    vm.rootOff = vmib_to_vram_off(vm.root, vm.fbStart, vm.vramSize, ok);
    vm.ok = ok && vm.root != 0;
    return vm.ok;
}

// THE ROOT THE HARDWARE USES FOR `vmid`, read from its own GFXHUB context registers - READ-ONLY, three
// register pairs and two CNTLs, nothing written. hp1's other-VMID reader chose a root by probing every live context for a PM4
// header at IB 0's VA and found TWO (`NOT UNIQUE`, 4 of 4): every Apple context allocates the same VAs upward from 0x400000000,
// so that probe cannot discriminate. The register can. GCVM_CONTEXTn_PAGE_TABLE_BASE_ADDR_LO32/HI32 = 0x168f + 2n / 0x1690 + 2n
// and START_ADDR_LO32/HI32 = 0x16af + 2n / 0x16b0 + 2n, BASE_IDX 0 (ref/linux-asic-reg/gc_12_0_0_offset.h:3106-3120 and
// :3182-3184, CONTEXT3 = 0x1695/0x1696 and 0x16b5/0x16b6; the per-context stride is upstream's ctx_addr_distance,
// ref/linux-amdgpu/gfxhub_v12_0.c:493, as programmed by gfxhub_v12_0_setup_vm_pt_regs :125-138). CONTEXTn_CNTL = 0x1624 + n
// (gc_12_0_0_offset.h:2896-2898). The walk below it (gfxc_page) is Apple's three-level layout, so it is used only when the
// context is ENABLED and its PAGE_TABLE_DEPTH and PAGE_TABLE_BLOCK_SIZE (CNTL bits [2:1] and [7:4],
// gc_12_0_0_sh_mask.h:9517-9519) equal CONTEXT2's, the layout gfxc_page is proven on. VMID 0 is our GART, never walked here.
static_assert(kGcvmCtxBaseLo0 + 2u * 3u == 0x1695u && kGcvmCtxStartLo0 + 2u * 3u == 0x16b5u && kGcvmCtxCntl0 + 3u == 0x1627u,
              "GCVM CONTEXT3 registers must be gc_12_0_0_offset.h's");
static constexpr uint32_t kGcvmProvenLayout = 0x72u;   // CNTL & 0xF6 as measured on every context (hp3), see below
enum : uint32_t { kVmidOpenOk = 0u, kVmidOpenVmid = 1u, kVmidOpenNoGc = 2u, kVmidOpenDisabled = 3u, kVmidOpenLayout = 4u,
                  kVmidOpenRoot = 5u };
static uint32_t gfxc_vm_open_vmid(GfxcVm &vm, uint32_t vmid, uint32_t &cntlOut, uint32_t &cntl2Out) {
    vm = GfxcVm {};
    cntlOut = cntl2Out = 0u;
    if (vmid == 0u || vmid > 15u) return kVmidOpenVmid;
    const uint32_t gcb = navi48_gc_base();
    if (!gcb || !navi48_vram_aperture(vm.fbStart, vm.vramSize)) return kVmidOpenNoGc;
    cntlOut = navi48_reg_read32(gcb + kGcvmCtxCntl0 + vmid);
    cntl2Out = navi48_reg_read32(gcb + kGcvmCtxCntl0 + 2u);
    if (!(cntlOut & 1u)) return kVmidOpenDisabled;
    // Compared with the PROVEN layout, no longer with CONTEXT2's. CONTEXT2 belongs to whichever client got
    // VMID 2 (hp3: the draw client), and once that client is gone its CNTL says nothing about anyone else's table. 0x72 = depth
    // 1, block size 7 (CNTL & 0xF6) is what every context read on hardware held: hp3, 16 of 16 other-VMID lines, "CNTL 0x3fffd73
    // (CONTEXT2's 0x3fffd73)" - the layout gfxc_page walks. CONTEXT2's CNTL is still read and printed, for comparison only.
    if ((cntlOut & 0xF6u) != kGcvmProvenLayout) return kVmidOpenLayout;
    const uint64_t rootRaw = ((uint64_t)navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 1u + 2u * vmid) << 32) |
                             navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 2u * vmid);
    vm.root = rootRaw & 0x0000FFFFFFFFF000ull;
    vm.startVa = (((uint64_t)navi48_reg_read32(gcb + kGcvmCtxStartLo0 + 1u + 2u * vmid) << 32) |
                  navi48_reg_read32(gcb + kGcvmCtxStartLo0 + 2u * vmid)) << 12;
    bool ok = false;
    vm.rootOff = vmib_to_vram_off(vm.root, vm.fbStart, vm.vramSize, ok);   // the root must be a page of device VRAM
    vm.ok = ok && vm.root != 0 && vm.startVa != 0;
    return vm.ok ? kVmidOpenOk : kVmidOpenRoot;
}
static const char *gfxc_vmid_open_name(uint32_t r) {
    static const char *const n[] = { "ok", "VMID 0 or >15 (not an Apple context)", "no GC base / VRAM aperture",
                                     "context NOT ENABLED (CNTL bit 0 clear)", "table layout is not the proven one (CNTL & 0xF6 != 0x72)",
                                     "root 0, outside VRAM, or START 0" };
    return r < 6u ? n[r] : "?";
}

// ---------------------------------------------------------------------------------------------------------------------
// WINDOWSERVER'S IDENTITY BY THE OWNER OF ITS VM CONTEXT (ws_ident.h, tests/ws_ident_test.cpp).
// ---------------------------------------------------------------------------------------------------------------------
// hp3: VMID 2 was the forced-draw client's; WindowServer 1142 drew on VMID 3 and SecurityAgent 1263 on VMID 4. Every
// GFX safety path assumed VMID 2 = WindowServer: the source route judged the draw client's frames and dropped the compositor's,
// the decide path read through CONTEXT2's root, the ring exemption spared only a VMID-2 IB, and the F3 reader resolved
// "WindowServer's 0x400006000" through CONTEXT2. From 0.0.362 every one of them takes WindowServer from HERE:
//   - the SELECTION is re-run for every frame (ws_snapshot -> n48_ws_update_table): exactly one live record whose creator was
//     named WindowServer at createVMContext, is alive now under that name (proc_name), re-validates (vmctx_read_root: vtable and
//     ctx->0x28 task as recorded) and has a root. Otherwise nothing is WindowServer's.
//   - the FRAME is WindowServer's only if the hardware page-table base of the frame's OWN VMID (GCVM_CONTEXTn, read-only) is the
//     bound root, on the VMID recorded for this binding (recorded from the hardware at its first judged frame).
//   - the explicit drop (ws_note_gone) runs from hook_unmapVA when the bound context's root is freed and from
//     hook_releaseVMContext.
// READ-ONLY: the selection reads our own table, the context objects (behind the rule-35 identity check), proc_name, and three
// GCVM register pairs + one CNTL per frame. Nothing is written anywhere.
struct WsFrame {
    uint32_t asked;          // 1 = ws_classify ran for this submission (only the proven shape is asked)
    uint32_t verdict;        // N48_WSF_*
    uint32_t update;         // N48_WSU_* of this frame's selection
    uint32_t vmid;           // the submission's VMID field (low 4 bits)
    uint32_t op, cntl, cntl2;// gfxc_vm_open_vmid for that VMID
    uint32_t baseLo, baseHi; // that VMID's GCVM_CONTEXTn_PAGE_TABLE_BASE, raw (bit 0 is the VALID bit the drain sets on CONTEXT2 only)
    GfxcVm   vm;             // that VMID's hardware context, when op == kVmidOpenOk
    // WindowServer's binding at this frame, copied under gWsLock
    uint32_t wsState, wsSeq, wsVmid, wsNcand;
    int32_t  wsPid;
    uint64_t wsRoot, wsCtx;
    // who owns this VMID's root among the live records (the drop tallies name it)
    uint32_t owners, ownerSeq;
    int32_t  ownerPid;
    char     ownerName[20];
};
static IOLock  *gWsLock { nullptr };
static n48_ws   gWs {};                       // state NONE: nothing is WindowServer's until the first selection says so
// (switch 98) after every n48_ws_update_table (under gWsLock): a binding that moved (gWs.gen) bumps the walk
// cache's generation. The cache's key is the VM's own root/START, so this is belt and braces.
static uint32_t gWcWsGen { 0u };
static void wc98_ws_gen_note() {
    if (gWs.gen != gWcWsGen) { gWcWsGen = gWs.gen; n48_wc_bump(&gN48WcGen, N48_WC_B_REBIND); }
}
static uint32_t gWsLines { 0 }, gWsFrameLines { 0 };
static uint64_t gWsNoLock { 0 }, gWsGoneCalls { 0 }, gWsSnapIncomplete { 0 };
static struct {
    uint64_t frames, judged, dropped[N48_WSF_REASONS];
    uint32_t ownerSeq, owners, logged;
    int32_t  ownerPid;
    char     ownerName[20];
    uint64_t lastBase;
} gWsVm[16] {};
static constexpr uint32_t kWsFrameLines = 24u, kWsTransitionLines = 64u;

// ---------------------------------------------------------------------------------------------------------------------
// (notes/M4-PREARM-FORGIVENESS.md) X9-F: THE PRE-BASELINE DROPPED-WRITE FORGIVENESS. DEFAULT OFF.
// ---------------------------------------------------------------------------------------------------------------------
// The RULE is gfx_forgive.h's and is pure; everything here is the GATHER that feeds it and the two places the kext has to
// count something it never counted before:
//
//   1. THE PER-CONTEXT DROP CENSUS (gFgLive). Every submission NOPed at the source hook is attributed to the ONE live VM
//      context that owns the root it submitted through (ws_snapshot's `wf.owners == 1` / `wf.ownerSeq`, already computed
//      under gWsLock for every frame of the proven shape). A drop with no unique owner, a drop taken while the
//      WindowServer snapshot was incomplete, and a drop this table had no room for are each counted APART, and every one
//      of those three makes the forgiveness refuse. X9's `source_neuters` is the sum this census partitions, and
//      gfx_forgive.h clause 7 checks that it does.
//
//   2. THE BASELINE (gFgBase), latched ONCE, at the committing context's BIND (N48_WSU_BIND), inside ws_classify under
//      gWsLock — the same instant and the same lock as the bind itself, so no drop can land between the bind and the
//      latch. It FREEZES the census: what gFgLive holds at that instant IS the pre-baseline census, by construction,
//      which is why there is no "was this drop before or after the baseline" question anywhere in the rule.
//
// hp9 is the case this was measured against: 583 pre-bind drops, ALL of them create #5 `drawclient`, which
// is still ALIVE at ws#1 and is released 11,500 log lines later. X9-F therefore forgives NOTHING on hp9's recipe, and
// says so with two named clauses (CTX_ALIVE and COEXISTED). That is the correct answer: the stale surfaces belong to a
// client that is still drawing. notes/M4-PREARM-FORGIVENESS.md has the arithmetic and the two recipe changes that
// would make a first frame commit.
static uint32_t gXdForgive { 0 };            // `accel gfxneuter 15 | 1 << 8`. OFF at boot, OFF by default, never implicit
static n48_fg_latch gFgLatch {};             // clause 11: one grant per boot, withdrawn for good on any later refusal
static n48_fg_in gFgIn {};                   // the LAST request the rule was asked, kept so the verb prints what it saw
static uint32_t gFgLines { 0 };
static constexpr uint32_t kFgLines = 24u;

// EXIT C: THE RUNNING BUDGET, THE SECOND GRANT SOURCE. `accel gfxneuter 19 | N << 8`.
// N = 0 AT BOOT, N = 0 BY DEFAULT, AND N = 0 IS OFF: with it 0 the rule answers `N-is-0-(OFF,-the-default)`, the amount
// is 0, and gfx_dep.h's arithmetic is 0.0.380's byte for byte on every path.
//
// THIS IS THE SECOND SWITCH IN THIS KEXT THAT MAKES A SAFETY CHECK WEAKER AND IT IS THE WEAKER OF THE TWO. X9-F above
// forgives only PRE-baseline drops, none of them the compositor's own, every owning context provably dead and provably
// never coexisting. THIS ONE FORGIVES POST-BASELINE DROPS INCLUDING THE COMPOSITOR'S OWN, from contexts that are alive
// right now, and it has neither clause 5 nor clause 9. The whole of the safety case is a BOUND on how many, plus the
// monotone latch. gfx_forgive.h's header block is where the price, the lost protection and the choice of N are
// written down; nothing here re-argues them.
static uint32_t gXdRunBudget { 0 };          // N. 0 = OFF = the boot value = the default. Never a boot-arg.
// Clause 11 again, on its OWN latch - and with ONE deliberate difference that must not be glossed: what it freezes is
// THE BOUND N, not the amount, because `now_total` only grows and the gather runs on nearly every judged frame (freezing
// the amount would spend the boot's one grant on whatever frame was judged first and never reach f15). SO THIS IS NOT
// "ONE FORGIVEN FRAME PER BOOT": while the grant stands, EVERY judged frame at or under N clears X9's source-neuter
// rung. How many of them COMMIT is bounded by n48_cm_gate's other rungs and above all by the COMMIT arm's frame budget
// (`gfxneuter 20`), which is 1 by default. THE TWO ARE ONE UNIT. What IS monotone: the grant is made once, and any later
// refusal - including the world drifting past N - withdraws it for the rest of the boot and is never cleared.
static n48_fg_latch gRbLatch {};
static n48_rb_in gRbIn {};                   // the LAST request the rule was asked, kept so the verb prints what it saw
static uint32_t gRbClause { N48_RB_NOT_GATHERED };
static uint64_t gRbForgiven { 0 };           // gathers this boot that the running budget actually forgave something on
static uint64_t gRbForgivenMax { 0 };        // the LARGEST amount it ever forgave - the exposure, in one number
// WHICH SOURCE FILLED THE SOCKET on the last gather: 0 neither, 1 X9-F, 2 the running budget. Printed, never read by a rule.
static uint32_t gXdFgSource { 0 };
// The COMMIT one-shot's frame budget, `accel gfxneuter 20 | N << 8`. 1 AT BOOT AND BY DEFAULT,
// which is the one-shot 0.0.380 shipped. Copied into the shot AT the arm and never read afterwards (gfx_commit.ha).
static uint32_t gXdShotBudget { 1 };

// One census: per-context drop tallies plus the three counts that refuse. `incomplete` is deliberately a COUNT and not a
// bool (rule 72: keep the number), and any non-zero value refuses.
struct FgCensus {
    uint64_t total;                          // drops the census counted = attributed + unattributed, by construction
    uint64_t srcTotal;                       // gGs.neuteredSubs + gGs.neuteredOtherSubs AS READ AT THE LAST DROP COUNTED:
                                             // the authoritative baseline total, and what clause 7's identity is against.
                                             // A drop the census missed leaves attributed + unattributed BELOW it, which
                                             // refuses at N48_FG_ACCOUNT rather than shrinking silently.
    uint64_t attributed, unattributed;
    uint64_t own;                            // of those, WindowServer's own judged-and-neutered frames
    uint32_t rows, over, incomplete;
    struct { uint32_t seq; uint64_t drops; } c[N48_FG_ROWS];
};
static FgCensus gFgLive {};
// The frozen pre-baseline census and the world as it read AT the bind. `valid` is POSITIVELY set and nothing else sets it.
static struct {
    uint32_t valid, ctxSeq;
    uint64_t atUs;
    uint64_t binds, rebinds, unbinds, gone;
    FgCensus c;
} gFgBase {};

// Count ONE source-neutered submission into the live census. Called from hook_gfxCommitIB's two neuter sites with gWsLock
// HELD by the caller, so the census and the bind that freezes it cannot interleave. `own` is 1 for WindowServer's own
// judged frame (gGs.neuteredSubs) and 0 for every other client's (gGs.neuteredOtherSubs).
static void fg_note_drop_locked(const WsFrame &wf, uint32_t own, uint64_t srcTotal) {
    gFgLive.total++;
    gFgLive.srcTotal = srcTotal;
    if (own) gFgLive.own++;
    // A drop we cannot attribute to exactly one owning context is NOT forgivable by an owner-based rule, and neither is
    // one taken while the context table or the liveness pass had overflowed - ws_classify counts that in
    // gWsSnapIncomplete, and `wf.asked == 0` means the classification never ran at all.
    if (!wf.asked) { gFgLive.incomplete++; gFgLive.unattributed++; return; }
    if (wf.owners != 1u || wf.ownerSeq == 0u) { gFgLive.unattributed++; return; }
    for (uint32_t i = 0; i < gFgLive.rows && i < N48_FG_ROWS; i++)
        if (gFgLive.c[i].seq == wf.ownerSeq) { gFgLive.c[i].drops++; gFgLive.attributed++; return; }
    if (gFgLive.rows >= N48_FG_ROWS) { gFgLive.over++; gFgLive.unattributed++; return; }
    gFgLive.c[gFgLive.rows].seq = wf.ownerSeq;
    gFgLive.c[gFgLive.rows].drops = 1u;
    gFgLive.rows++;
    gFgLive.attributed++;
}

// The creator-liveness half of the selection, taken OUTSIDE gWsLock: proc_name (proc_find, a proc-list lock) is never called
// while we hold our own lock, so no ordering between the two can exist. At most kWsLivePids distinct WindowServer-created pids
// are looked up; more (or a WindowServer record that appears after this pass) makes the table INCOMPLETE, which refuses.
static constexpr uint32_t kWsLivePids = 8u;
struct WsLive { uint32_t n, over; int32_t pid[kWsLivePids]; uint8_t ws[kWsLivePids]; };
static void ws_liveness(WsLive &L) {
    static const char kOwner[] = N48_WS_OWNER;
    L = WsLive {};
    for (unsigned i = 0; i < kVmCtxSlots; i++) {
        const VmCtxObs &e = gVmCtx[i];
        if (e.state != 1 || e.pid <= 0 || strncmp(e.pname, kOwner, sizeof(kOwner)) != 0) continue;
        bool seen = false;
        for (uint32_t k = 0; k < L.n; k++) if (L.pid[k] == (int32_t)e.pid) { seen = true; break; }
        if (seen) continue;
        if (L.n >= kWsLivePids) { L.over = 1u; continue; }
        char nowName[32];
        memset(nowName, 0, sizeof(nowName));
        proc_name(e.pid, nowName, (int)sizeof(nowName));
        L.pid[L.n] = (int32_t)e.pid;
        L.ws[L.n] = strncmp(nowName, kOwner, sizeof(kOwner)) == 0 ? 1u : 0u;
        L.n++;
    }
}

// This frame's observation of every live recorded context (ws_ident.h n48_ws_rec), and the owner(s) of `hwRoot` among them.
// Under gWsLock; no proc calls here (the liveness is L's). *complete is 0 when the observation cannot prove "exactly one": our
// context table overflowed, the liveness pass overflowed, or a WindowServer record has no liveness answer.
static uint32_t ws_snapshot(n48_ws_rec *recs, uint64_t hwRoot, WsFrame &wf, const WsLive &L, uint32_t *complete) {
    static const char kOwner[] = N48_WS_OWNER;
    uint32_t n = 0;
    *complete = (gVmCtxOverflow == 0u && !L.over) ? 1u : 0u;
    wf.owners = 0; wf.ownerSeq = 0; wf.ownerPid = -1; strlcpy(wf.ownerName, "none", sizeof(wf.ownerName));
    for (unsigned i = 0; i < kVmCtxSlots; i++) {
        VmCtxObs &e = gVmCtx[i];
        if (e.state != 1) continue;
        n48_ws_rec &r = recs[n++];
        r = n48_ws_rec {};
        r.live = 1u; r.seq = e.seq; r.ctx = reinterpret_cast<uint64_t>(e.ctx); r.task = reinterpret_cast<uint64_t>(e.task);
        r.pid = (int32_t)e.pid;
        r.ws_at_create = strncmp(e.pname, kOwner, sizeof(kOwner)) == 0 ? 1u : 0u;
        if (r.ws_at_create && e.pid > 0) {
            bool answered = false;
            for (uint32_t k = 0; k < L.n; k++)
                if (L.pid[k] == (int32_t)e.pid) { r.ws_now = L.ws[k]; answered = true; break; }
            if (!answered) *complete = 0u;
        }
        uint64_t root = 0; const char *why = "ok";
        r.id_ok = vmctx_read_root(e, root, &why) ? 1u : 0u;
        r.root = r.id_ok ? root : 0u;
        if (hwRoot && r.id_ok && (root & N48_WS_ROOT_MASK) == hwRoot) {
            wf.owners++; wf.ownerSeq = e.seq; wf.ownerPid = (int32_t)e.pid; strlcpy(wf.ownerName, e.pname, sizeof(wf.ownerName));
        }
    }
    return n;
}

// ---------------------------------------------------------------------------------------------------------------------
// M4-WS-VMID-VALID (notes/M4-WS-VMID-VALID.md; ws_valid.h, tests/ws_valid_test.cpp) — THE VALID BIT OF WINDOWSERVER'S BASE.
// ---------------------------------------------------------------------------------------------------------------------
// Only when COMMIT is armed (xd_arm_now() == 2, which `gfxneuter 4 | 1 << 8` sets as a ONE-SHOT since 0.0.371, ;
// it was unreachable in every build up to and including 0.0.370,): on a frame judged WindowServer's, under
// gWsLock, if its recorded VMID's base names the bound root with bit 0 CLEAR and CNTL is 0x03fffd73, write LO | 1 (HI untouched),
// read both back, and invalidate that VMID's TLB (navi48_gmc_flush_tlb_vmid, engine 17, bounded 100 ms ACK poll).
// ROUTE: a direct MMIO write, because the drain can only rewrite a base write Apple emits, and Apple emits a client's
// VM-program frame once, when the client first runs - long before COMMIT is armed. RACE: the write happens only with
// gDrainLock held (tried, never waited for) - every doorbell of Apple's drained SDMA rings is inside it (drain_write_tail), so no
// new SDMA work reaches the engine - and with every ring that ever carried a converted base write for that VMID proven
// CONSUMED: its rptr report (RB_RPTR_ADDR = Apple's ring->0xb8, RPTR_WRITEBACK_ENABLE 1, WPTR_POLL_ENABLE 0 at
// amd/sdma_v7_0.cpp:777-779) reads the position the drain last published. Apple's own-form register writes never land on SDMA 7
//, so no other SDMA packet can write a GCVM base. Anything unproven refuses (logged), and a refusal leaves bit 0 clear, so
// the committed-frame exemption refuses too (N48_GFXN_EX_BASE): fail closed, never a write.
static struct {
    uint64_t decided[N48_WSV_REASONS];
    uint64_t writes, readbackBad, flushAcked, flushUnacked, flushRetries, flushRetryOk;
    uint64_t idleWhy[8];
    uint32_t lines, lastD;
} gWsv {};
static volatile uint32_t gWsvUnacked { 0 }, gWsvUnackedVmid { 0 };   // a validation's invalidate was not ACKed: the exemption refuses
static constexpr uint32_t kWsvLines = 24u;
static const char *wsv_idle_name(uint32_t w) {
    static const char *const n[8] = { "idle", "the SDMA drain is not LIVE", "a base-writing ring has no rptr report / size / shift",
                                      "its rptr report is not readable through our GART", "its engine has NOT consumed what the drain published",
                                      "its base write lies beyond the published position", "no drained ring ever wrote this VMID's base, or xlatregs converted a base write this boot (writer unknown)",
                                      "the SDMA drain lock was busy" };
    return w < 8u ? n[w] : "?";
}

struct WsvResult {
    uint32_t ran, d, vmid, cntl, lo, hi, newLo, wrote, rdLo, rdHi, rbOk, flushed, flushOk, idleWhy, rings, chan;
    uint64_t rptrRaw, published;
};

// Under gDrainLock. 1 only when every drained ring holding a base-write record for `vmid` is consumed up to what the drain published.
static uint32_t wsv_sdma_idle_locked(uint32_t vmid, WsvResult &res) {
    if (gDrainState != kDrainLive) { res.idleWhy = 1u; return 0u; }
    for (uint32_t i = 0; i < gDrainRingCount; i++) {
        DrainRing &dr = gDrainRings[i];
        if (!(dr.baseWriteMask & (1u << vmid))) continue;
        res.rings++; res.chan = dr.chanId;
        const char *r = reinterpret_cast<const char *>(dr.ring);
        const uint32_t size = r ? *reinterpret_cast<const uint32_t *>(r + kRingSizeOff) : 0u;
        const uint32_t shift = r ? *reinterpret_cast<const uint32_t *>(r + kRingRptrShiftOff) : 32u;
        const uint64_t rep = r ? *reinterpret_cast<const volatile uint64_t *>(r + kRingRptrReportOff) : 0ull;
        if (!size || shift >= 32u || !rep) { res.idleWhy = 2u; return 0u; }
        uint64_t w = 0;
        if (!navi48_gart_read_range(rep, &w, sizeof(w))) { res.idleWhy = 3u; return 0u; }
        res.rptrRaw = w; res.published = dr.done;
        if (((w >> shift) % size) != (dr.done % size)) { res.idleWhy = 4u; return 0u; }
        if (dr.baseWriteEnd > dr.done) { res.idleWhy = 5u; return 0u; }
    }
    if (!res.rings || gXlatRegsPtBaseWrites) { res.idleWhy = 6u; return 0u; }
    res.idleWhy = 0u;
    return 1u;
}

// Under gWsLock, right after n48_ws_frame judged `wf`. Not armed: returns at once, reads nothing, counts nothing.
static void wsv_validate_locked(const WsFrame &wf, WsvResult &res) {
    res = WsvResult {};
    if (xd_arm_now() != N48_SD_ARM_COMMIT) return;
    res.ran = 1u;
    const uint32_t gcb = navi48_gc_base(), v = wf.vmid;
    res.vmid = v;
    n48_wsv_in in {};
    in.arm = N48_SD_ARM_COMMIT; in.ws_state = gWs.state; in.ws_vmid = gWs.vmid; in.ws_root = gWs.root;
    in.frame_vmid = v; in.verdict = wf.verdict; in.sdma_idle = 1u;   // the pre-check: idleness is proved only if it would write
    auto readRegs = [&]() {
        if (gcb && v >= 1u && v <= 15u) {
            in.cntl = navi48_reg_read32(gcb + kGcvmCtxCntl0 + v);
            in.lo = navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 2u * v);
            in.hi = navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 1u + 2u * v);
        }
    };
    readRegs();
    uint32_t newLo = in.lo;
    uint32_t d = n48_wsv_decide(&in, &newLo);
    if (d == N48_WSV_WRITE) {
        if (!gDrainLock || !IOLockTryLock(gDrainLock)) { d = N48_WSV_BUSY; res.idleWhy = 7u; }
        else {
            in.sdma_idle = wsv_sdma_idle_locked(v, res);
            readRegs();                                          // fresh, with no SDMA doorbell possible
            d = n48_wsv_decide(&in, &newLo);
            if (d == N48_WSV_WRITE) {
                n48_wc_bump(&gN48WcGen, N48_WC_B_WSV_BASE);   // (switch 98) a context base register moves
                navi48_reg_write32(gcb + kGcvmCtxBaseLo0 + 2u * v, newLo);   // LO only: HI is never written
                res.wrote = 1u;
                res.rdLo = navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 2u * v);
                res.rdHi = navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 1u + 2u * v);
                res.rbOk = n48_wsv_readback(newLo, in.hi, res.rdLo, res.rdHi);
            }
            IOLockUnlock(gDrainLock);
        }
    }
    res.d = d; res.cntl = in.cntl; res.lo = in.lo; res.hi = in.hi; res.newLo = newLo;
    gWsv.decided[d < N48_WSV_REASONS ? d : 0u]++;
    if (d == N48_WSV_BUSY) gWsv.idleWhy[res.idleWhy & 7u]++;
    if (res.wrote) {
        gWsv.writes++;
        if (!res.rbOk) { gWsv.readbackBad++; gWsvUnackedVmid = v; gWsvUnacked = 1u; }   // never spared on a base we cannot account for
        else {
            res.flushed = 1u;
            res.flushOk = navi48_gmc_flush_tlb_vmid(v, 0) ? 1u : 0u;
            if (res.flushOk) { gWsv.flushAcked++; if (gWsvUnackedVmid == v) gWsvUnacked = 0u; }
            else { gWsv.flushUnacked++; gWsvUnackedVmid = v; gWsvUnacked = 1u; }
        }
    } else if (d == N48_WSV_ALREADY && gWsvUnacked && gWsvUnackedVmid == v) {
        gWsv.flushRetries++;                                     // a TLB invalidate only: no register of the base is written
        res.flushed = 1u;
        res.flushOk = navi48_gmc_flush_tlb_vmid(v, 0) ? 1u : 0u;
        if (res.flushOk) { gWsv.flushRetryOk++; gWsvUnacked = 0u; }
    }
}

static void wsv_log(const WsvResult &res, int32_t pid) {
    if (!res.ran) return;
    const bool change = res.d != gWsv.lastD;
    gWsv.lastD = res.d;
    if (!(res.wrote || res.flushed || change) || gWsv.lines >= kWsvLines) return;
    gWsv.lines++;
    HWLOG("ws-valid: [COMMIT armed] WindowServer pid %d VMID %u: %s - CNTL %#010x base %#010x:%#010x%s%s; write %s (LO -> %#010x, "
          "read back %#010x:%#010x: %s); TLB invalidate %s; SDMA idle proof: %s (%u base-writing ring(s), last chan %u, rptr report "
          "%#llx vs published %#llx) (line %u of at most %u)", pid, res.vmid, n48_wsv_name(res.d), res.cntl, res.hi, res.lo,
          (res.lo & 1u) ? " (bit 0 SET)" : " (bit 0 CLEAR)", "", res.wrote ? "DONE" : "not made", res.newLo, res.rdHi, res.rdLo,
          res.wrote ? (res.rbOk ? "MATCHES, HI untouched" : "MISMATCH - the exemption refuses this VMID") : "-",
          res.flushed ? (res.flushOk ? "ACKED" : "NOT ACKED - the exemption refuses until one is") : "not issued",
          wsv_idle_name(res.idleWhy), res.rings, res.chan, (unsigned long long)res.rptrRaw, (unsigned long long)res.published,
          gWsv.lines, kWsvLines);
}

// The drain's input (declared above the drain). Not armed: armed 0 and not even a lock attempt, so the drain is aed4ff2's.
static void wsv_keep_snapshot(n48_wsv_keep &k) {
    k = n48_wsv_keep {};
    if (xd_arm_now() != N48_SD_ARM_COMMIT || !gWsLock) return;
    if (!IOLockTryLock(gWsLock)) { gDx.wsKeepLockBusy++; return; }
    if (gWs.state == N48_WS_BOUND && gWs.vmid >= 1u && gWs.vmid <= 15u && gWs.root) {
        k.armed = 1u; k.vmid = gWs.vmid; k.root = gWs.root;
    }
    IOLockUnlock(gWsLock);
}


// Select, then judge one submission. Never waits on Apple: the only lock is our own gWsLock, held for the pure update/frame.
static void ws_classify(const uint8_t *info, WsFrame &wf) {
    wf = WsFrame {};
    wf.asked = 1u;
    wf.wsPid = -1; wf.ownerPid = -1;
    wf.vmid = n48_rd32(info, N48_SCB_VMID) & 0xFu;
    wf.op = gfxc_vm_open_vmid(wf.vm, wf.vmid, wf.cntl, wf.cntl2);
    const uint32_t gcb = navi48_gc_base();
    if (gcb && wf.vmid >= 1u && wf.vmid <= 15u) {
        wf.baseLo = navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 2u * wf.vmid);
        wf.baseHi = navi48_reg_read32(gcb + kGcvmCtxBaseLo0 + 1u + 2u * wf.vmid);
    }
    const uint64_t hwRoot = wf.op == kVmidOpenOk ? wf.vm.root : 0ull;
    static n48_ws_rec recs[kVmCtxSlots];   // static (48 x 56 bytes, Apple's submit path); filled and used only under gWsLock
    if (!gWsLock) { gWsNoLock++; wf.verdict = N48_WSF_NONE; wf.update = N48_WSU_STILL_NONE; return; }
    WsLive L;
    ws_liveness(L);                        // proc_name, outside our lock
    IOLockLock(gWsLock);
    uint32_t complete = 0;
    const uint32_t n = ws_snapshot(recs, hwRoot, wf, L, &complete);
    if (!complete) gWsSnapIncomplete++;    // "exactly one" unprovable -> refused as ambiguous
    const uint32_t gen0 = gWs.gen;
    wf.update = n48_ws_update_table(&gWs, recs, n, complete);
    wc98_ws_gen_note();   // (switch 98) a moved binding bumps the walk cache's generation
    // X9-F's BASELINE, LATCHED ONCE, HERE. This is the bind instant itself, under the bind's own
    // lock, so no drop can land between the bind and the latch: whatever gFgLive holds now IS the pre-baseline census,
    // by construction. The latch is taken on the FIRST bind of the boot only (`!gFgBase.valid`) - a rebind must never
    // move a baseline, because a moved baseline would forgive a prefix that includes the previous binding's own dropped
    // frames. gfx_forgive.h's clause 3 then refuses if any binding counter moves afterwards, and its clause 11
    // withdraws a standing grant for good if it does. Nothing here depends on the switch: the baseline is an
    // OBSERVATION, taken on every boot, and the switch only decides whether the rule may act on it.
    if (wf.update == N48_WSU_BIND && !gFgBase.valid) {
        gFgBase.c = gFgLive;
        gFgBase.ctxSeq = gWs.seq;
        gFgBase.binds = gWs.binds; gFgBase.rebinds = gWs.rebinds; gFgBase.unbinds = gWs.unbinds; gFgBase.gone = gWs.gone;
        gFgBase.atUs = latch_now_us();
        gFgBase.valid = 1u;
    }
    const uint32_t vmid0 = gWs.vmid;
    wf.verdict = n48_ws_frame(&gWs, wf.vmid, wf.op == kVmidOpenOk ? 1u : 0u, hwRoot);
    wf.wsState = gWs.state; wf.wsSeq = gWs.seq; wf.wsVmid = gWs.vmid; wf.wsNcand = gWs.ncand; wf.wsPid = gWs.pid;
    wf.wsRoot = gWs.root; wf.wsCtx = gWs.ctx;
    const bool transition = gWs.gen != gen0, latched = vmid0 == 0u && gWs.vmid != 0u;
    const uint64_t binds = gWs.binds, unbinds = gWs.unbinds;
    // The per-VMID tally, and the owner each VMID's root had when it last changed hands.
    auto &t = gWsVm[wf.vmid & 0xFu];
    t.frames++;
    if (wf.verdict == N48_WSF_JUDGE) t.judged++; else t.dropped[wf.verdict < N48_WSF_REASONS ? wf.verdict : 0u]++;
    const bool newOwner = t.frames == 1u || t.ownerSeq != wf.ownerSeq || t.lastBase != hwRoot;
    t.ownerSeq = wf.ownerSeq; t.owners = wf.owners; t.ownerPid = wf.ownerPid; t.lastBase = hwRoot;
    strlcpy(t.ownerName, wf.ownerName, sizeof(t.ownerName));
    const bool logOwner = newOwner && t.logged < 4u;
    if (logOwner && gWsFrameLines < 4u * kWsFrameLines) t.logged++;
    WsvResult wsvRes;
    wsv_validate_locked(wf, wsvRes);       // M4-WS-VMID-VALID: returns at once, reading nothing, unless COMMIT is armed
    IOLockUnlock(gWsLock);
    wsv_log(wsvRes, wf.wsPid);
    const uint64_t up = latch_now_us();
    if (transition && gWsLines < kWsTransitionLines) {
        gWsLines++;
        if (wf.wsState == N48_WS_BOUND)
            HWLOG("ws-ident: [up %llu.%06llu s] WindowServer %s - create #%u ctx %#llx pid %d, root %#llx: owner evidence HOLDS "
                  "(exactly one of %u live record(s): created by '%s', alive now as '%s', identity re-validated, root present). "
                  "Its VMID is NOT assumed: it is recorded from the hardware at its first judged frame. (binds %llu, unbinds %llu)",
                  up / 1000000ull, up % 1000000ull, n48_ws_update_name(wf.update), wf.wsSeq, (unsigned long long)wf.wsCtx,
                  wf.wsPid, (unsigned long long)wf.wsRoot, n, N48_WS_OWNER, N48_WS_OWNER, (unsigned long long)binds,
                  (unsigned long long)unbinds);
        else
            HWLOG("ws-ident: [up %llu.%06llu s] WindowServer %s -> state %s: %u candidate(s)%s among %u live record(s). EVERY "
                  "GFX frame is now dropped and counted; none is judged. (binds %llu, unbinds %llu)",
                  up / 1000000ull, up % 1000000ull, n48_ws_update_name(wf.update), n48_ws_state_name(wf.wsState),
                  wf.wsNcand == 0xFFFFFFFFu ? 0u : wf.wsNcand,
                  complete ? "" : " (the observation is INCOMPLETE - context table or liveness pass overflowed, or a "
                                  "WindowServer record appeared after its liveness was read: uniqueness unprovable)", n,
                  (unsigned long long)binds, (unsigned long long)unbinds);
    }
    if (latched && gWsLines < kWsTransitionLines) {
        gWsLines++;
        HWLOG("ws-ident: [up %llu.%06llu s] WindowServer's VMID RECORDED = %u, from the hardware: GCVM_CONTEXT%u_PAGE_TABLE_BASE "
              "raw %#010x:%#010x -> root %#llx = the root of create #%u pid %d (WindowServer, by owner); CNTL %#x. Its frames are "
              "judged on VMID %u only while CONTEXT%u names that root; every other VMID's frames are dropped.",
              up / 1000000ull, up % 1000000ull, wf.wsVmid, wf.vmid, wf.baseHi, wf.baseLo, (unsigned long long)hwRoot, wf.wsSeq,
              wf.wsPid, wf.cntl, wf.wsVmid, wf.wsVmid);
    }
    if ((gWsFrameLines < kWsFrameLines || logOwner) && gWsFrameLines < 4u * kWsFrameLines) {
        gWsFrameLines++;
        HWLOG("ws-ident: frame (VMID %u, stamp %#x) -> %s. VMID %u's page-table base %#llx (raw %#010x:%#010x, open: %s) is owned "
              "by %u live record(s)%s (create #%u pid %d '%s'); WindowServer: %s create #%u pid %d root %#llx VMID %u%s",
              wf.vmid, n48_rd32(info, N48_SCB_STAMP), n48_ws_frame_name(wf.verdict), wf.vmid, (unsigned long long)hwRoot,
              wf.baseHi, wf.baseLo, gfxc_vmid_open_name(wf.op), wf.owners, wf.owners == 1u ? " (UNIQUE)" : "", wf.ownerSeq,
              wf.ownerPid, wf.ownerName, wf.wsState == N48_WS_BOUND ? "BOUND" : n48_ws_state_name(wf.wsState), wf.wsSeq,
              wf.wsPid, (unsigned long long)wf.wsRoot, wf.wsVmid, wf.wsVmid ? "" : " (not yet recorded)");
    }
}

// The explicit drop (ws_ident.h n48_ws_gone): hook_unmapVA when the bound context's root is freed, hook_releaseVMContext. On
// Apple's client threads: our lock only, one comparison, one line when it fires.
static void ws_note_gone(uint32_t seq, void *ctx, const char *where) {
    if (!gWsLock) return;
    gWsGoneCalls++;
    IOLockLock(gWsLock);
    const int32_t pid = gWs.pid;
    const uint32_t vmid = gWs.vmid;
    const uint32_t dropped = n48_ws_gone(&gWs, seq, reinterpret_cast<uint64_t>(ctx));
    IOLockUnlock(gWsLock);
    if (dropped && gXdResProv) gfxsrc_rp_ws_gone();   // (switch on only): no WindowServer, no residency provenance
    if (dropped && gN48Sk82Live) navi48_sk82_ev(N48_SK82_EV_WS, 0u, 0u);   // (SKIP82.md item 4) every entry
    if (dropped && gN48D84Live) navi48_d84_inval_all();   // (CG84.md item 7) a WindowServer drop - every key
    if (dropped && gWsLines < kWsTransitionLines) {
        gWsLines++;
        const uint64_t up = latch_now_us();
        HWLOG("ws-ident: [up %llu.%06llu s] WindowServer's bound context create #%u (pid %d, VMID %u) DROPPED at %s: nothing is "
              "WindowServer's until a new selection finds exactly one candidate.", up / 1000000ull, up % 1000000ull, seq, pid,
              vmid, where);
    }
}

// Refresh the selection outside the source hook (the suite route and the verbs), and report whether VMID 2 is WindowServer's by
// owner right now: bound, VMID 2 recorded for the binding, and CONTEXT2 naming its root. Refuse-only uses.
static bool ws_vmid_is_ws_now(uint32_t vmid) {
    if (!gWsLock) return false;
    GfxcVm v {};
    uint32_t c1 = 0, c2 = 0;
    const uint32_t op = gfxc_vm_open_vmid(v, vmid, c1, c2);
    WsLive L;
    ws_liveness(L);
    if (!IOLockTryLock(gWsLock)) return false;
    WsFrame tmp {};
    static n48_ws_rec recs2[kVmCtxSlots];   // under gWsLock
    uint32_t complete = 0;
    const uint32_t n = ws_snapshot(recs2, op == kVmidOpenOk ? v.root : 0ull, tmp, L, &complete);
    (void)n48_ws_update_table(&gWs, recs2, n, complete);
    wc98_ws_gen_note();   // (switch 98) a moved binding bumps the walk cache's generation
    const bool yes = gWs.state == N48_WS_BOUND && gWs.vmid == vmid && op == kVmidOpenOk && v.root == gWs.root;
    IOLockUnlock(gWsLock);
    return yes;
}
