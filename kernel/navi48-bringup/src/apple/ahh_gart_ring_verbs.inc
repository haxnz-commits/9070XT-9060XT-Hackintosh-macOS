// ahh_gart_ring_verbs.inc — part of AppleHardwareHook.cpp: the accelerator's enabled bit and memory allocations, the GART mirror and sync, and the ring verbs (enable, report, dump rings, dump indirect buffers).
// AMDHardware::setMemoryAllocationsEnabled(bool) — vtable slot 78 (byte 0x270),
// the same slot on AMDHardware and AMDGFX10Hardware, so the subclass does not
// override it.
//
// WHY THIS EXISTS
// ---------------
// Forcing the accelerator's fEnabled bit (Navi48AccelPeer) let Metal past its
// allocation wait, and it went on to submit a command buffer — then faulted in
// AMDHWVMM::endVMPTUpdate because `vmm->0x28` was NULL.
//
// `vmm->0x28` is established by AMDHWVMM::setMemoryAllocationsEnabled(true) and
// cleared by acceleratorWillStop(). That method is virtual and implemented right
// across the hardware layer — Hardware, HWVMM, HWGart, HWMemory,
// GFX10PM4Engine — so it is a cascade: enabling it on the Hardware enables it on
// everything underneath.
//
// Poking the fEnabled bit skipped that cascade entirely. This drives it, which
// is closer to what the real enable path does than a bare bit-set was.
// AMDRTHardware::setVirtualSpaceReady(bool) — vtable slot 77 (byte 0x268),
// the slot immediately BEFORE setMemoryAllocationsEnabled, and the same slot on
// every Hardware subclass Apple ships (RT, GFX10, Navi10/12/14/21/23 all put
// AMDRTHardware's implementation there).
//
// WHY THIS EXISTS
// ---------------
// Driving setMemoryAllocationsEnabled(true) on its own was not enough, and the
// reason was measured with DTrace on an earlier run rather than guessed:
//
//   AMDHWVMM::setMemoryAllocationsEnabled(1)
//     AMDHWHandler::createVidMemoryWithPhysicalAddress(physAddr = 0x0,
//                                                      size = 0x4400000)
//       AMDHWMemory::reserve(addr = 0x0, size = 0x4400000)  -> false
//     ...and it returns leaving vmm->0x58, ->0x78 and ->0x80 all NULL.
//
// That physAddr is vmm->0x50, and vmm->0x50 is written in exactly one place:
//
//   AMDHWVMM::setVirtualSpaceReady(true):
//       off = hw->appendToReservedVRAMOffset(type 1, 0x4400000, align 0x1000)
//       if (off == -1) return;              // 0x50 left at 0
//       this->0x50 = vramBase() + off;
//
// So the real sequence is setVirtualSpaceReady FIRST, which carves the 68 MiB
// page-table region out of reserved VRAM and records where it landed, and
// setMemoryAllocationsEnabled SECOND, which reserves that address and builds
// the page-table block allocators on top of it. We were only ever calling the
// second half, so it asked to reserve VRAM at physical address 0 and was
// refused — and every consequence followed from there:
//
// AND IT HAS TO BE CALLED WITH false FIRST
// ----------------------------------------
// Adding the true call alone still failed, and the trace said why:
// appendToReservedVRAMOffset(type 1, 0x4400000, align 0x1000) returned -1. That
// function is a pair of descending watermarks in the Hardware object —
//
//   type 0:  if (this->0x340 <= size) return -1;
//            this->0x340 -= round_up(size); return this->0x340;
//   type 1:  if (this->0x350 <= visibleSize + size) return -1;  ...same shape
//
// — and BOTH watermarks are seeded in exactly one place: the `false` branch of
// RTHardware::setVirtualSpaceReady, which sets 0x340 and 0x350 from the memory
// manager's two size getters and zeroes the running totals at 0x348/0x358.
// Enable never seeds them. On Apple's own hardware the disable runs first as
// part of the reset sequence; here nothing had ever called it, so both
// watermarks were 0 and every request was refused by the very first bounds
// test. Hence reset-then-enable, which is what a real start does anyway.
//
// The consequences that followed from the missing setup:
//
//   allocVMBlock()   false, because its first test is `if (!this->0x78)`
//   mapVA()          false
//   commitIntoGPUPageTable()                       false
//   BatchPrepare / SegmentResourceList::prepare()  false, three times
//   IOAccelCommandQueue::coalesceSegment           kIOReturnNoMemory
//
// which is why every HWChannel "Commands Submitted" counter read zero. Nothing
// was wrong with submission: no resource could be made resident, so there was
// never anything legal to submit.
// AMDHWMemory::enableAllocations() — the one call that hands the two VRAM arenas
// to the memory manager's allocators.
//
// WHY IT HAS TO BE CALLED BY HAND
// ------------------------------
// Traced across an entire accelerator start: it is never called once. Its only
// caller is AMDGraphicsAccelerator::powerUpHW(), which is itself never called on
// this path — and powerUpHW() cannot simply be invoked, because it goes
//
//   powerUpHW -> Navi21Hardware::powerUp -> AMDHardware::powerUp
//             -> GFX10Hardware::setupInternalSpace
//             -> GFX10Hardware::initializeVmHardware
//
// and initializeVmHardware programs the GFX10 memory-controller registers
// through Hardware+0x368 — the register block our own allocRegisters hook
// deliberately withholds, because those offsets are wrong on gfx12. Calling
// powerUpHW() panics there with CR2 = 0 (measured.
//
// enableAllocations() itself touches no registers on this path: with a VRAM base
// of 0 it adds the two arenas to the allocators and skips the block guarded by
// `if (this->0x50)`. So it is the surgical half of powerUpHW worth taking.
static void   **gGartVt { nullptr };
static void    *gOrigGartAdd { nullptr };
static uint32_t gGartMirrored { 0 };
static uint32_t gGartMirrorFailed { 0 };

// AMDHWGart::add(IOMemoryDescriptor*, uint64* outGartAddr, uint32, originator,
//                type, bool, bool) -> bool
//
// UNTESTED ON HARDWARE as of 0.0.79 — written while the PC was unavailable, and
// gated off by default (boot-arg navi48-mirror-gart=1). Do not assume it works.
typedef uint8_t (*GartAddFn)(void *, IOMemoryDescriptor *, uint64_t *, uint32_t,
                             uint32_t, uint32_t, uint8_t, uint8_t);

static void    *gOrigGartUpdatePT { nullptr };
static uint32_t gUptMirrored { 0 };
static uint32_t gUptFailed { 0 };

// updatePageTable(self, IOAccelSysMemory* sysmem, uint64 gpuAddr, bool, bool) -> bool.
// Apple's real GART-mapping path for IOAccelSysMemory (the user-queue ring and
// command buffers). We let Apple run, then re-walk the SAME sysmem with its own
// getLength / getPhysicalSegment accessors — the ABI taken verbatim from Apple's
// updatePageTable — and mirror each physical segment into our GFX12 page table at
// the same GART address. gpuAddr is an absolute GART MC address (bounds-checked
// by the original against gart_start/size), which is exactly what
// navi48_gart_bind_at expects.
typedef uint8_t  (*GartUpdatePTFn)(void *, void *, uint64_t, uint8_t, uint8_t);
typedef uint64_t (*SysMemLenFn)(void *);
typedef uint64_t (*SysMemSegFn)(void *, uint64_t, uint64_t *);

static uint8_t hook_gart_update_page_table(void *self, void *sysmem, uint64_t gpuAddr,
                                           uint8_t b1, uint8_t b2) {
    const uint8_t ok = reinterpret_cast<GartUpdatePTFn>(gOrigGartUpdatePT)(
        self, sysmem, gpuAddr, b1, b2);
    if (!ok || !sysmem || !gpuAddr) return ok;

    void **svt = *reinterpret_cast<void ***>(sysmem);
    if (!svt) return ok;
    void *lenFn = svt[kSysMemGetLengthSlot];
    void *segFn = svt[kSysMemGetSegSlot];
    if (reinterpret_cast<uintptr_t>(lenFn) < kKernelHalfBase ||
        reinterpret_cast<uintptr_t>(segFn) < kKernelHalfBase) {
        if (gUptFailed++ < 4)
            HWLOG("gart-mirror(upt): sysmem accessors not kernel addrs — skipping");
        return ok;
    }

    const uint64_t len = reinterpret_cast<SysMemLenFn>(lenFn)(sysmem);
    uint64_t off = 0;
    uint32_t segs = 0;
    bool allOk = (len != 0);
    // Cap iterations: a 64 KiB ring is 16 pages; even a large buffer is bounded.
    while (off < len && segs < 0x100000) {
        uint64_t segLen = 0;
        uint64_t pa = reinterpret_cast<SysMemSegFn>(segFn)(sysmem, off, &segLen);
        if (pa == 0 || segLen == 0) { allOk = false; break; }
        if (!navi48_gart_bind_at(gpuAddr + off, pa, segLen)) allOk = false;
        off += segLen;
        segs++;
    }
    if (allOk) gUptMirrored++; else gUptFailed++;

    if ((gUptMirrored + gUptFailed) <= 12 || (gUptMirrored % 64) == 0)
        HWLOG("gart-mirror(upt): gpu=%#llx len=%#llx segs=%u -> %s (ok %u, failed %u)",
              (unsigned long long)gpuAddr, (unsigned long long)len, segs,
              allOk ? "mirrored" : "INCOMPLETE", gUptMirrored, gUptFailed);
    return ok;
}

static uint8_t hook_gart_add(void *self, IOMemoryDescriptor *md, uint64_t *outAddr,
                             uint32_t a3, uint32_t orig, uint32_t type,
                             uint8_t b1, uint8_t b2) {
    const uint8_t ok = reinterpret_cast<GartAddFn>(gOrigGartAdd)(
        self, md, outAddr, a3, orig, type, b1, b2);
    if (!ok || !md || !outAddr || !*outAddr) return ok;

    // Walk the descriptor's physical segments and write the same mapping into
    // the page table the GPU is really walking, in GFX12 PTE format.
    const uint64_t gartAddr = *outAddr;
    const IOByteCount len   = md->getLength();
    IOByteCount off = 0;
    uint32_t segs = 0;
    bool allOk = true;
    while (off < len) {
        IOByteCount segLen = 0;
        addr64_t pa = md->getPhysicalSegment(off, &segLen, 0);   // device address: the IOVA under VT-d, physical without
        if (pa == 0 || segLen == 0) { allOk = false; break; }
        if (!navi48_gart_bind_at(gartAddr + off, (uint64_t)pa, (uint64_t)segLen))
            allOk = false;
        off += segLen;
        segs++;
    }
    if (allOk) gGartMirrored++; else gGartMirrorFailed++;

    if ((gGartMirrored + gGartMirrorFailed) <= 8 || (gGartMirrored % 64) == 0)
        HWLOG("gart-mirror: gart=%#llx len=%#llx segs=%u -> %s (ok %u, failed %u)",
              (unsigned long long)gartAddr, (unsigned long long)len, segs,
              allOk ? "mirrored" : "INCOMPLETE", gGartMirrored, gGartMirrorFailed);
    return ok;
}

// Install the mirror. Opt-in: boot-arg navi48-mirror-gart=1.
bool hw_hook_mirror_apple_gart() {
    uint32_t want = 0;
    if (!PE_parse_boot_argn("navi48-mirror-gart", &want, sizeof(want)) || !want)
        return false;
    if (!gHardware) { HWLOG("gart-mirror: no Hardware pointer"); return false; }
    if (gGartVt) return true;                    // already installed

    void *gart = *reinterpret_cast<void **>(
        reinterpret_cast<char *>(gHardware) + kHardwareGartOff);
    if (!gart || reinterpret_cast<uintptr_t>(gart) < kKernelHalfBase) {
        HWLOG("gart-mirror: Hardware+%#lx is not an AMDHWGart (%p) — REFUSING",
              (unsigned long)kHardwareGartOff, gart);
        return false;
    }
    void ***slot = reinterpret_cast<void ***>(gart);
    void  **vt   = *slot;
    if (!vt) { HWLOG("gart-mirror: AMDHWGart has no vtable"); return false; }

    const uintptr_t a = reinterpret_cast<uintptr_t>(vt[kGartAddSlot]);
    const uintptr_t c = reinterpret_cast<uintptr_t>(vt[kGartAnchorSlot]);
    if (a < kKernelHalfBase || c < kKernelHalfBase) {
        HWLOG("gart-mirror: slots 40/39 are not kernel addresses (%p / %p) — REFUSING",
              (void *)a, (void *)c);
        return false;
    }
    if ((long)(a - c) != kGartAddDelta ||
        (a & 0xFFF) != kGartAddPageOff || (c & 0xFFF) != kGartClearPageOff) {
        HWLOG("gart-mirror: geometry mismatch (delta %#lx expected %#lx, pages "
              "%#lx/%#lx expected %#lx/%#lx) — REFUSING", (long)(a - c), kGartAddDelta,
              (unsigned long)(a & 0xFFF), (unsigned long)(c & 0xFFF),
              (unsigned long)kGartAddPageOff, (unsigned long)kGartClearPageOff);
        return false;
    }
    const uintptr_t u = reinterpret_cast<uintptr_t>(vt[kGartUpdatePTSlot]);
    if (u < kKernelHalfBase ||
        (long)(u - c) != kGartUpdatePTDelta || (u & 0xFFF) != kGartUpdatePTPageOff) {
        HWLOG("gart-mirror: updatePageTable geometry mismatch (delta %#lx expected "
              "%#lx, page %#lx expected %#lx) — REFUSING", (long)(u - c),
              kGartUpdatePTDelta, (unsigned long)(u & 0xFFF),
              (unsigned long)kGartUpdatePTPageOff);
        return false;
    }

    const size_t bytes = (kGartVtableSlots + kVtHeaderWords) * sizeof(void *);
    void **copy = static_cast<void **>(IOMalloc(bytes));
    if (!copy) { HWLOG("gart-mirror: IOMalloc(%lu) failed", (unsigned long)bytes); return false; }
    memcpy(copy, vt - kVtHeaderWords, bytes);
    gOrigGartAdd = vt[kGartAddSlot];
    gOrigGartUpdatePT = vt[kGartUpdatePTSlot];
    copy[kVtHeaderWords + kGartAddSlot] = reinterpret_cast<void *>(&hook_gart_add);
    copy[kVtHeaderWords + kGartUpdatePTSlot] = reinterpret_cast<void *>(&hook_gart_update_page_table);
    gGartVt = copy;
    __asm__ __volatile__("sfence" ::: "memory");
    *slot = copy + kVtHeaderWords;

    HWLOG("gart-mirror: AMDHWGart at %p — add() (slot %u) and updatePageTable() "
          "(slot %u) now ours. Every GART mapping Apple makes — including the "
          "IOAccelSysMemory user-queue ring via updatePageTable — is mirrored into "
          "OUR page table in GFX12 PTE format.", gart, kGartAddSlot, kGartUpdatePTSlot);
    return true;
}

// hw_hook_sync_apple_gart — option 2: instead of intercepting
// Apple's GART-mapping calls (which are direct, not virtual, so a vtable hook
// cannot catch them —), read the CPU-side PTE array Apple has ALREADY built
// at AMDHWGart+0x50 and reformat every valid entry into our GFX12 page table.
//
// Confirmed on hardware: +0x50[0x220] (the SDMA ring page) and +0x50[0x820]
// (an IB page) hold valid GFX10 PTEs whose physical frame extracts with
// (pte & 0xFFFFFFF000). Apple's GART base (+0x20) equals our gart_start, so
// Apple's array index i == our page-table index i, and each page maps at
// gart_start + i*4KB. One pass, on a trigger — no interception, no kernel-text
// patching. Reuses the proven navi48_gart_bind_at write path (bounds-checked,
// refuses anything below our own bump region).
uint32_t hw_hook_sync_apple_gart() {
    if (!gHardware) { HWLOG("gart-sync: no Hardware pointer"); return 0; }
    void *gart = *reinterpret_cast<void **>(
        reinterpret_cast<char *>(gHardware) + kHardwareGartOff);
    if (!gart || reinterpret_cast<uintptr_t>(gart) < kKernelHalfBase) {
        HWLOG("gart-sync: Hardware+%#lx is not an AMDHWGart (%p)",
              (unsigned long)kHardwareGartOff, gart); return 0;
    }
    const uint32_t count = *reinterpret_cast<uint32_t *>(reinterpret_cast<char *>(gart) + 0x38);
    const uint32_t alloc = *reinterpret_cast<uint32_t *>(reinterpret_cast<char *>(gart) + 0x3c);
    const uint64_t dflt  = *reinterpret_cast<uint64_t *>(reinterpret_cast<char *>(gart) + 0x40);
    const uint64_t base  = *reinterpret_cast<uint64_t *>(reinterpret_cast<char *>(gart) + 0x20);
    uint64_t *arr = *reinterpret_cast<uint64_t **>(reinterpret_cast<char *>(gart) + 0x50);
    if (!arr || reinterpret_cast<uintptr_t>(arr) < kKernelHalfBase) {
        HWLOG("gart-sync: +0x50 array is not a kernel pointer (%p)", arr); return 0;
    }
    // Bound the walk by the smaller of the two counts, and hard-cap it.
    uint32_t n = count < alloc ? count : alloc;
    if (n == 0 || n > 0x100000) {
        HWLOG("gart-sync: implausible entry count (count=%#x alloc=%#x) — REFUSING", count, alloc);
        return 0;
    }
    HWLOG("gart-sync: AMDHWGart %p, base=%#llx, %u entries at %p (dflt=%#llx) — "
          "reformatting valid PTEs into our GFX12 table", gart,
          (unsigned long long)base, n, arr, (unsigned long long)dflt);
    uint32_t synced = 0, refused = 0;
    uint32_t maxPage = 0, firstRefused = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        const uint64_t ape = arr[i];
        if (ape == dflt || !(ape & 1)) continue;          // invalid / unmapped
        const uint64_t phys = ape & 0xFFFFFFF000ULL;
        // The log MUST report the outcome, not the intent. It used to sit outside
        // this branch and printed "page N -> gart X phys Y" for binds that were
        // REFUSED — which is how the page-0 collision stayed invisible for
        // so long: every later reading was interpreted against a mapping that did
        // not exist.
        const bool bound =
            navi48_gart_bind_at(base + (uint64_t)i * 0x1000ULL, phys, 0x1000ULL);
        if (i > maxPage) maxPage = i;
        if (bound) {
            synced++;
            if (synced <= 8)
                HWLOG("gart-sync:   page %#x -> gart %#llx phys %#llx BOUND", i,
                      (unsigned long long)(base + (uint64_t)i * 0x1000ULL),
                      (unsigned long long)phys);
        } else {
            refused++;
            if (firstRefused == 0xFFFFFFFFu) firstRefused = i;
            if (refused <= 8)
                HWLOG("gart-sync:   page %#x -> gart %#llx phys %#llx *** REFUSED — "
                      "NOT MAPPED ***", i,
                      (unsigned long long)(base + (uint64_t)i * 0x1000ULL),
                      (unsigned long long)phys);
        }
    }
    if (refused == 0)
        HWLOG("gart-sync: done — %u bound, 0 REFUSED, highest valid Apple page %#x",
              synced, maxPage);
    else
        HWLOG("gart-sync: done — %u bound, %u REFUSED (first refused page %#x), "
              "highest valid Apple page %#x", synced, refused, firstRefused, maxPage);
    return synced;
}

bool hw_hook_enable_vram_allocations() {
    if (!gHardware) { HWLOG("enableAllocations: no Hardware pointer"); return false; }
    void *mm = *reinterpret_cast<void **>(reinterpret_cast<char *>(gHardware) + kHardwareMemMgrOff);
    if (!mm || reinterpret_cast<uintptr_t>(mm) < kKernelHalfBase) {
        HWLOG("enableAllocations: Hardware+%#lx is not a memory manager (%p) — REFUSING",
              (unsigned long)kHardwareMemMgrOff, mm);
        return false;
    }
    void **vt = *reinterpret_cast<void ***>(mm);
    if (!vt) { HWLOG("enableAllocations: memory manager has no vtable"); return false; }

    const uintptr_t a = reinterpret_cast<uintptr_t>(vt[kEnableAllocationsSlot]);
    const uintptr_t b = reinterpret_cast<uintptr_t>(vt[kDisableAllocationsSlot]);
    if (a < kKernelHalfBase || b < kKernelHalfBase) {
        HWLOG("enableAllocations: slots 35/36 are not kernel addresses (%p / %p) — REFUSING",
              (void *)a, (void *)b);
        return false;
    }
    if ((long)(b - a) != kEnableAllocationsDelta ||
        (a & 0xFFF) != kEnableAllocationsPageOff ||
        (b & 0xFFF) != kDisableAllocationsPageOff) {
        HWLOG("enableAllocations: geometry mismatch (delta %#lx expected %#lx, pages "
              "%#lx/%#lx expected %#lx/%#lx) — REFUSING", (long)(b - a), kEnableAllocationsDelta,
              (unsigned long)(a & 0xFFF), (unsigned long)(b & 0xFFF),
              (unsigned long)kEnableAllocationsPageOff, (unsigned long)kDisableAllocationsPageOff);
        return false;
    }

    typedef uint8_t (*Fn)(void *);
    const uint8_t ok = reinterpret_cast<Fn>(vt[kEnableAllocationsSlot])(mm);
    HWLOG("enableAllocations() on memory manager %p -> %u (hands the two VRAM arenas "
          "to the allocators; without it every AMDHWMemory::reserve fails no matter "
          "how correct its arguments are)", mm, (unsigned)ok);
    return ok != 0;
}


bool hw_hook_set_virtual_space_ready(bool ready) {
    if (!gHardware) { HWLOG("setVirtualSpaceReady: no Hardware pointer"); return false; }
    void **vt = *reinterpret_cast<void ***>(gHardware);
    if (!vt) { HWLOG("setVirtualSpaceReady: Hardware has no vtable"); return false; }

    // Same discipline as every other hook here: prove the layout before calling
    // through it. Slot 78 is already known-good (the memory-allocations hook
    // uses it), so slot 77 is checked against it by the fixed distance between
    // the two implementations, plus both page offsets.
    const uintptr_t a = reinterpret_cast<uintptr_t>(vt[kSetVirtualSpaceReadySlot]);
    const uintptr_t b = reinterpret_cast<uintptr_t>(vt[kSetMemAllocEnabledSlot]);
    if (a < kKernelHalfBase || b < kKernelHalfBase) {
        HWLOG("setVirtualSpaceReady: slots 77/78 are not kernel addresses (%p / %p) — REFUSING",
              (void *)a, (void *)b);
        return false;
    }
    if ((long)(b - a) != kSetVirtualSpaceReadyDelta ||
        (a & 0xFFF) != kSetVirtualSpaceReadyPageOff ||
        (b & 0xFFF) != kSetMemAllocEnabledPageOff) {
        HWLOG("setVirtualSpaceReady: geometry mismatch (delta %#lx expected %#lx, "
              "pages %#lx/%#lx expected %#lx/%#lx) — REFUSING",
              (long)(b - a), kSetVirtualSpaceReadyDelta,
              (unsigned long)(a & 0xFFF), (unsigned long)(b & 0xFFF),
              (unsigned long)kSetVirtualSpaceReadyPageOff,
              (unsigned long)kSetMemAllocEnabledPageOff);
        return false;
    }

    typedef uint64_t (*Fn)(void *, bool);
    Fn fn = reinterpret_cast<Fn>(vt[kSetVirtualSpaceReadySlot]);
    const uint64_t r = fn(gHardware, ready);
    HWLOG("setVirtualSpaceReady(%d) on Hardware %p -> %#llx (carves the 68 MiB "
          "page-table region out of reserved VRAM and sets vmm->0x50; without it "
          "setMemoryAllocationsEnabled reserves at address 0 and is refused)",
          (int)ready, gHardware, (unsigned long long)r);
    return true;
}


bool hw_hook_enable_memory_allocations(bool enable) {
    if (!gHardware) { HWLOG("setMemoryAllocationsEnabled: no Hardware pointer"); return false; }
    void **vt = *reinterpret_cast<void ***>(gHardware);
    if (!vt) { HWLOG("setMemoryAllocationsEnabled: Hardware has no vtable"); return false; }
    typedef uint64_t (*Fn)(void *, bool);
    Fn fn = reinterpret_cast<Fn>(vt[kSetMemAllocEnabledSlot]);
    if (reinterpret_cast<uintptr_t>(fn) < kKernelHalfBase) {
        HWLOG("setMemoryAllocationsEnabled: slot %u is not a kernel address (%p) — REFUSING",
              kSetMemAllocEnabledSlot, (void *)fn);
        return false;
    }
    const uint64_t r = fn(gHardware, enable);
    HWLOG("setMemoryAllocationsEnabled(%d) on Hardware %p -> %#llx "
          "(cascades to VMM/GART/Memory/PM4Engine; this is what populates vmm->0x28)",
          (int)enable, gHardware, (unsigned long long)r);
    return true;
}


// --- Apple's channel table, and enabling the SDMA rings -------------------
//
// AMDHardware::getHWChannel(int id) @0xbe2c810 is a pure array read with no
// side effects, so we read the array rather than calling it:
//     movslq %esi,%rax ; movq 0x408(%rdi,%rax,8),%rax ; retq
// AMDHardware::registerChannel @0xbe2c822 caps the id at 0x1f and keeps the
// count at 0x508.
// powerUp() state, and the engine array. AMDHardware::powerUp() @0xbe2bff8 is
// the ONLY caller of startHWEngines (slot 195), which is the only caller of
// SDMAEngine::start(), which is the only caller of ring enable(). It opens with
//     testb $0x1, 0x30f(%rbx) ; jne -> already powered, bail before everything
// and ends, on success, with
//     movb $0x1, 0x30c(%rbx) ; movb $0x1, 0x30f(%rbx)
// so 0x30f bit0 tells us directly whether powerUp ran to completion. Reading it
// is worth more than an fbt count: dtrace -Z silently permits probes that match
// nothing, so a zero from a -Z run cannot distinguish "never called" from "no
// such probe". This cannot be fooled that way.
static constexpr uintptr_t kHardwarePowered30cOff = 0x30c;
static constexpr uintptr_t kHardwarePowered30fOff = 0x30f;
// powerUpHWEngines walks 0x3b0[0..10]; startHWEngines walks 0x3b8[i] == 0x3b0[i+1].
static constexpr uintptr_t kHardwareEnginesOff   = 0x3b0;
static constexpr unsigned  kHardwareEngineSlots  = 11;
static constexpr uintptr_t kHardwareChannelsOff  = 0x408;
static constexpr uintptr_t kHardwareChanCountOff = 0x508;
static constexpr unsigned  kMaxChannels          = 32;

// AMDHWChannel::init(id, interface, engine, ring, name) @0xbe07bbe stores:
//     channel->0x0c = id   0x20 = interface   0x28 = engine   0x30 = ring
// The 0x30 offset is corroborated by submitCommandBuffer's gate, which reads
// `this->0x30 /*ring*/ ->vtbl[0x140]()`.
static constexpr uintptr_t kChannelIdOff   = 0x0c;
// AMDHWChannel::init stores the IAMDHWInterface* here, and
// AMDHWChannel::init dispatches registerChannel through it:
//   movq 0x20(%rbx),%rdi ; movq (%rdi),%rax ; callq *0x330(%rax)
// If this is not our patched Hardware instance, our slot-102 patch is inert.
static constexpr uintptr_t kChannelIfaceOff = 0x20;

// AMDGFX10SDMAChannel vtable: 113 slots, 0xbf35c28..0xbf35fc0.
//   slot 49 (byte 0x188) AMDDMAHWChannel::submitCommandBuffer      @0xbe0c248
//   slot 48 (byte 0x180) AMDHWChannel::initializeSubmitCommandBufferInfo @0xbe0836c
//
// WHY THE ENABLE HAPPENS HERE. registerChannel fires at the right time but
// ring->0x30 (the ring size) is still 0 then, so the divide-by-zero guard
// refuses -- enable() does `movl 0x30(%rbx),%ecx ... divq %rcx`. The size is
// filled in later. submitCommandBuffer is the correct moment by definition: the
// ring has to be enabled exactly when Apple tries to submit, and by then it is
// sized. patch_one's geometry check is also the filter that keeps this off PM4
// and every other channel class -- theirs fail it and are refused.
static constexpr unsigned  kChanVtableSlots     = 113;
static constexpr unsigned  kSubmitSlot          = 49;
static constexpr unsigned  kSubmitAnchorSlot    = 48;
static constexpr long      kSubmitDeltaToAnchor = 0x3edc;
static constexpr uintptr_t kSubmitPageOff       = 0x248;
static constexpr uintptr_t kChannelRingOff = 0x30;

// AMDRTRing fields. The first two are not diagnostics — enable() will fault on
// them, so they are checked before it is called:
//   0x30 ring size   `movl 0x30(%rbx),%ecx ... divq %rcx`   -> #DE if zero
//   0xc8 tail wb     `movq 0xc8(%rbx),%rax ; movq %rsi,(%rax)` -> deref
static constexpr uintptr_t kRingSizeOff    = 0x30;
static constexpr uintptr_t kRingEnabledOff = 0xa8;
static constexpr uintptr_t kRingTailWbOff  = 0xc8;
// The AMDHWRegisters object this ring writes through. Confirmed from
// programReadAndWritePointers, which reaches it as `movq 0x68(%rdi),%rdi`
// before every `callq *0x120(%rax)` / `*0x118(%rax)`.
// AMDCommandRing::writeData @0xbdef6fe proves the CPU-side ring buffer base:
//     movl 0x54(%rdi),%edi ; shlq $0x2,%rdi ; addq 0x40(%rbx),%rdi ; memcpy
// so ring->0x40 is the CPU VA and ring->0x30 is the size in DWORDS (it is the
// wrap divisor), i.e. 0x10000 dwords = 256 KiB, matching the 0x40000 that
// startEngineQueue receives in its IN params.
static constexpr uintptr_t kRingGpuVaOff   = 0x48;  // ring GPU VA (= startEngineQueue IN+0x08)

// AMDGFX10SDMARing vtable: 0xbf33628..0xbf33820 = 61 slots. proved all three
// of these are reached ONLY through the vtable (no direct callers), unlike
// AMDHWGart::updatePageTable (150 direct calls, hook never fired) -- so a
// vtable hook here WILL fire.
//   slot 43 (0x158) submit    @0xbe1bc14 page 0xc14
//   slot 45 (0x168) getHead   @0xbe1bc5c page 0xc5c
//   slot 47 (0x178) writeTail @0xbe1bb5c page 0xb5c
// The SDMA subclass does not override them; all three hold AMDRTRing's.
static constexpr unsigned  kRingVtableSlots   = 61;
static constexpr unsigned  kRingSubmitSlot    = 43;
static constexpr unsigned  kRingGetHeadSlot   = 45;
static constexpr unsigned  kRingWriteTailSlot = 47;
static constexpr long      kRingSubmitMinusGetHead = -0x48;  // submit - getHead
static constexpr uintptr_t kRingSubmitPageOff = 0xc14;
static constexpr uintptr_t kRingCpuBufOff  = 0x40;
static constexpr uintptr_t kRingRegsOff    = 0x68;
// AMDRTRing::writeTail @0xbe1bb5c, doorbell path (ring->0xa4 & 2):
//     movq 0xc8(%r14),%rax ; movq %rbx,(%rax)   tail writeback
//     movq 0xc0(%r14),%rax ; movq %rbx,(%rax)   <-- faults if 0xc0 is NULL
// 0xc0 is filled by SDMAEngine::start() from the queue-manager out-param
// (movq -0x40(%rbp),%rax ; movq %rax,0xc0(%r13)). start() never runs, so it is
// NULL -- and RTRing::submit is gated on 0xa8, the very flag we set, then calls
// writeTail. Setting 0xa8 without 0xc0 therefore guarantees a panic on the first
// submit. Measured on 0.0.91: CR2=0, writeTail+0x6c.
static constexpr uintptr_t kRingDoorbellOff = 0xc0;
static constexpr uintptr_t kRingFlagsOff    = 0xa4;

// AMDHardware::startHWEngines, vtable slot 195 (byte 0x618), anchored on
// stopHWEngines at slot 196 (delta 0xb6). Confirmed present at the same slots in
// the live Navi21Hardware table, and within our 265-slot gHwVt copy.
static constexpr unsigned  kStartHwEnginesSlot  = 195;
static constexpr unsigned  kStopHwEnginesSlot   = 196;
static constexpr long      kStartEnginesDelta   = 0xb6;
static constexpr uintptr_t kStartEnginesPageOff = 0xe18;
static constexpr uintptr_t kRingRptrLoOff  = 0x8c;
static constexpr uintptr_t kRingRptrHiOff  = 0x90;
static constexpr uintptr_t kRingWptrLoOff  = 0x94;
static constexpr uintptr_t kRingWptrHiOff  = 0x98;
// ring->0x9c is the rptr shift. The disassembly at the top of this file records
// the contract in BOTH directions: writes store `value << shift`, and the reader
// composes lo|hi<<32 then `>>= shift`. So the register domain is BYTES and the
// ring domain is DWORDS -- measured on chan 14: tailWb 0xa00 == (wptr << 2).
static constexpr uintptr_t kRingRptrShiftOff = 0x9c;

// AMDGFX10SDMARing vtable: slot 38 (byte 0x130) is enable() @0xbe1d458, slot 40
// (byte 0x140) the isEnabled gate @0xbe1d4b6. Checking the pair pins the class
// exactly, which is what keeps this off PM4 and any other ring: their enable()
// lives elsewhere, so they fail the check and are skipped rather than having an
// unrelated slot 38 called on them.
static constexpr unsigned  kRingEnableSlot      = 38;
static constexpr unsigned  kRingGateSlot        = 40;
static constexpr long      kRingGateMinusEnable = 0x5e;
static constexpr uintptr_t kRingEnablePageOff   = 0x458;

// Enable ONE ring, with every gate that stands between us and a panic.
//
// `verbose` is the difference between the on-demand walk and the registerChannel
// hook. The hook runs once per registration (25 times), and a full detail line
// per channel would be ~450 lines into a 1 MiB buffer -- the same flood that
// destroyed the hook-install records once already. Quiet mode therefore
// logs only state transitions and refusals that indicate a real problem.
static bool enable_one_ring(void *ring, unsigned id, uint32_t chanId, bool verbose) {
    if (!ring || reinterpret_cast<uintptr_t>(ring) < kKernelHalfBase) {
        if (verbose) HWLOG("enable-rings: slot %u (chan id %u) ring = %p - SKIPPING", id, chanId, ring);
        return false;
    }
    void **rvt = *reinterpret_cast<void ***>(ring);
    if (reinterpret_cast<uintptr_t>(rvt) < kKernelHalfBase) {
        if (verbose) HWLOG("enable-rings: slot %u (chan id %u) vtable %p - SKIPPING", id, chanId, rvt);
        return false;
    }
    const uintptr_t en   = reinterpret_cast<uintptr_t>(rvt[kRingEnableSlot]);
    const uintptr_t gate = reinterpret_cast<uintptr_t>(rvt[kRingGateSlot]);
    if (en < kKernelHalfBase || gate < kKernelHalfBase) {
        if (verbose) HWLOG("enable-rings: slot %u (chan id %u) vtable slots not kernel addresses "
                           "(%p / %p) - SKIPPING", id, chanId, (void *)en, (void *)gate);
        return false;
    }
    // This is also what keeps us off PM4 and every other ring class: theirs fail
    // the check and are skipped rather than having an unrelated slot 38 called.
    if ((long)(gate - en) != kRingGateMinusEnable || (en & 0xFFF) != kRingEnablePageOff) {
        if (verbose) HWLOG("enable-rings: slot %u (chan id %u) is not an AMDGFX10SDMARing "
                           "(delta %#lx expected %#lx, page %#lx expected %#lx) - SKIPPING",
                           id, chanId, (long)(gate - en), kRingGateMinusEnable,
                           (unsigned long)(en & 0xFFF), (unsigned long)kRingEnablePageOff);
        return false;
    }

    char *r = reinterpret_cast<char *>(ring);
    const uint32_t size   = *reinterpret_cast<uint32_t *>(r + kRingSizeOff);
    void    *tailWb       = *reinterpret_cast<void **>(r + kRingTailWbOff);
    const uint8_t wasOn   = *reinterpret_cast<uint8_t *>(r + kRingEnabledOff);
    const uint32_t rptrLo = *reinterpret_cast<uint32_t *>(r + kRingRptrLoOff);
    const uint32_t rptrHi = *reinterpret_cast<uint32_t *>(r + kRingRptrHiOff);
    const uint32_t wptrLo = *reinterpret_cast<uint32_t *>(r + kRingWptrLoOff);
    const uint32_t wptrHi = *reinterpret_cast<uint32_t *>(r + kRingWptrHiOff);

    if (wasOn & 1) return true;                 // enable() is idempotent; say so cheaply

    if (verbose)
        HWLOG("enable-rings: slot %u chan id %u ring %p: size 0x%x tailWb %p enabled %u "
              "regs rptr 0x%05x/0x%05x wptr 0x%05x/0x%05x",
              id, chanId, ring, size, tailWb, wasOn, rptrLo, rptrHi, wptrLo, wptrHi);

    // enable() faults on these two before it reaches anything we control:
    //   movl 0x30(%rbx),%ecx ... divq %rcx        -> #DE if the size is 0
    //   movq 0xc8(%rbx),%rax ; movq %rsi,(%rax)   -> NULL deref on the tail wb
    if (size == 0) {
        HWLOG("enable-rings: slot %u ring size is 0; enable() does `divq` by it "
              "- REFUSING to call", id);
        return false;
    }
    if (!tailWb || reinterpret_cast<uintptr_t>(tailWb) < kKernelHalfBase) {
        HWLOG("enable-rings: slot %u tail writeback is %p; enable() dereferences it "
              "- REFUSING to call", id, tailWb);
        return false;
    }

    // writeTail will dereference the doorbell pointer the moment Apple submits.
    void *doorbell = *reinterpret_cast<void **>(r + kRingDoorbellOff);
    if (!doorbell || reinterpret_cast<uintptr_t>(doorbell) < kKernelHalfBase) {
        HWLOG("enable-rings: slot %u doorbell ring->0xc0 = %p (flags 0xa4=%#x); "
              "AMDRTRing::writeTail dereferences it on the first submit - REFUSING to enable",
              id, doorbell, *reinterpret_cast<uint32_t *>(r + kRingFlagsOff));
        return false;
    }

    // Patch THIS ring's registers object first. Without it the writes below are
    // not intercepted at all and reach real silicon at Navi21 SDMA offsets on a
    // gfx12 part -- the 0.0.52 hang class. The slot-187 factory hook never fires
    //, so this is the only thing that arms the block.
    void *regs = *reinterpret_cast<void **>(r + kRingRegsOff);
    if (!ensure_regs_hooked(regs, "from ring->0x68")) {
        HWLOG("enable-rings: slot %u regs %p NOT hooked; enable() would write "
              "0x%05x-0x%05x to real hardware - REFUSING to call", id, regs, rptrLo, wptrHi);
        return false;
    }

    // Arm the shadow BEFORE calling: programReadAndWritePointers writes these
    // four and reads them straight back, and the readback has to match or
    // enable() returns false at its second gate.
    shadow_arm(rptrLo, "rptr lo");
    shadow_arm(rptrHi, "rptr hi");
    shadow_arm(wptrLo, "wptr lo");
    shadow_arm(wptrHi, "wptr hi");

    typedef uint64_t (*EnableFn)(void *);
    const uint64_t rv = reinterpret_cast<EnableFn>(rvt[kRingEnableSlot])(ring);
    const uint8_t nowOn = *reinterpret_cast<uint8_t *>(r + kRingEnabledOff);
    // Transitions are logged even in quiet mode: this is the evidence.
    HWLOG("enable-rings: slot %u chan id %u enable() returned %llu, ring->0xa8 %u -> %u",
          id, chanId, (unsigned long long)rv, wasOn, nowOn);
    return (nowOn & 1) != 0;
}

// Walk Apple's channel array and enable every SDMA ring in it.
static uint32_t enable_all_rings(bool verbose) {
    if (!gHardware) { if (verbose) HWLOG("enable-rings: no Hardware pointer"); return 0; }

    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);

    if (verbose) {
        const uint32_t registered = *reinterpret_cast<uint32_t *>(hw + kHardwareChanCountOff);
        HWLOG("enable-rings: Hardware %p, %u channel(s) registered", gHardware, registered);
        // Did Apple's own power-up path run? Print the values; judge afterwards.
        HWLOG("enable-rings: powerUp state: 0x30c=%u 0x30f=%u",
              *reinterpret_cast<uint8_t *>(hw + kHardwarePowered30cOff),
              *reinterpret_cast<uint8_t *>(hw + kHardwarePowered30fOff));

        // IDENTITY CHECK. The registerChannel hook installed cleanly and never
        // fired, while the channels demonstrably landed in this object's
        // 0x408[]. registerChannel is dispatched virtually through
        // channel->0x20, so if that pointer is not the instance whose vtable we
        // patched, the patch is inert. Print the values; judge afterwards.
        HWLOG("enable-rings: identity: gHardware=%p liveVt=%p ourVt=%p %s",
              gHardware, *reinterpret_cast<void **>(hw),
              gHwVt ? (void *)(gHwVt + kVtHeaderWords) : nullptr,
              (gHwVt && *reinterpret_cast<void **>(hw) == (void *)(gHwVt + kVtHeaderWords))
                  ? "(our vtable IS installed)" : "(MISMATCH - our vtable is NOT installed)");
        void **engines = reinterpret_cast<void **>(hw + kHardwareEnginesOff);
        for (unsigned e = 0; e < kHardwareEngineSlots; e++)
            if (engines[e])
                HWLOG("enable-rings: engine 0x3b0[%u] = %p%s", e, engines[e],
                      e == 0 ? "" : "  (startHWEngines walks these from index 1)");
    }

    uint32_t enabled = 0;
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan) continue;
        if (reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) {
            if (verbose) HWLOG("enable-rings: slot %u holds %p, not a kernel address - SKIPPING", id, chan);
            continue;
        }
        char *c = reinterpret_cast<char *>(chan);
        const uint32_t chanId = *reinterpret_cast<uint32_t *>(c + kChannelIdOff);
        void *ring = *reinterpret_cast<void **>(c + kChannelRingOff);
        if (verbose && ring) {
            void *iface = *reinterpret_cast<void **>(c + kChannelIfaceOff);
            void *ifaceVt = (iface && reinterpret_cast<uintptr_t>(iface) >= kKernelHalfBase)
                          ? *reinterpret_cast<void **>(iface) : nullptr;
            HWLOG("enable-rings: chan id %u iface=%p %s  ifaceVt=%p %s",
                  chanId, iface, iface == gHardware ? "(== gHardware)" : "(!= gHardware)",
                  ifaceVt,
                  (gHwVt && ifaceVt == (void *)(gHwVt + kVtHeaderWords))
                      ? "(ours)" : "(NOT ours - slot 102 patch is inert for this object)");
        }
        if (enable_one_ring(ring, id, chanId, verbose)) enabled++;
    }

    if (verbose)
        HWLOG("enable-rings: %u ring(s) enabled; shadow armed for %u register(s), %u read(s) served",
              enabled, gShadowArmed, gShadowHits);
    return enabled;
}

uint32_t hw_hook_enable_sdma_rings() { return enable_all_rings(true); }

// Run Apple's own engine-start path instead of calling enable() ourselves.
//
// 0.0.91 proved that enabling the ring is enough to make Apple's whole submit
// path execute -- submitCommandBuffer stopped bailing and ran through
// commitIndirectCommandBuffer -> RTRing::submit -> RTRing::writeTail, the three
// functions measured at 0 calls. It then panicked in writeTail on a NULL
// ring->0xc0, because that field is filled by SDMAEngine::start(), which is what
// we bypassed.
//
// startHWEngines walks Hardware->0x3b8[i] calling engine->vtbl[0x148]
// (= SDMAEngine::start), which does the queue-manager allocation, stores the
// result in ring->0xc0, and only then calls enable(). That is the whole sequence
// we have been approximating, so run it rather than reimplement it.
// Read-only: is Apple actually FILLING the rings?
//
// The decisive evidence needs no GART dumper. AMDRTRing::writeTail stores the
// shifted wptr into the doorbell word we handed out in startEngineQueue:
//     movq 0xc8(%r14),%rax ; movq %rbx,(%rax)    tail writeback
//     movq 0xc0(%r14),%rax ; movq %rbx,(%rax)    the doorbell
// so a NON-ZERO doorbell word is direct proof that submit -> writeTail ran and
// Apple advanced the ring. ring->0x58 is the wptr, 0x54/0x50 its wrapped forms,
// and 0xd8 the last value submit() published.
//
// This reads and reports only. Nothing here enables, writes a register, or
// touches the GPU -- it is safe to run repeatedly at any point.
// How far into Apple's ring every scanner looks.
//
// This was hardcoded as 512 in FIVE functions (dump_rings, dump_indirect_buffers,
// rebase_ib_fills, open_cond_exec_gate, dump_ring_refs). With wptr = 640 that hid
// submission 5 completely: it was never dumped, never decoded, its COND_EXE gate
// was never opened and its IB was never rebased -- yet the doorbell was kicked at
// 640, past everything that had been verified.
//
// 2048 dwords = 16 submissions of 128, with headroom. Scanning is cheap; only
// PRINTING is expensive, so dump_rings bounds its output separately.
static constexpr uint32_t kRingScanDwords  = 2048;
// (review report 7) every takeover instrument used to drop Apple SDMA IBs over 1024
// dwords with no log line, and ringib listed only IBs <= 2048 while printing "N of N decoded". The tri
// submission's page-map batch is 2240 dwords (r40 frame 6, IB 0x8400801880), so xlatregs/neuterpoll left its
// PTEPDEs gfx10-encoded. One cap for every site, heap buffers sized to it, every IB over it logged by size, and
// each verb's closing line adds its counts up (rule 25).
static constexpr uint32_t kSdmaIbMaxDwords = 65536;    // 256 KiB (0.0.217, : was 16384; the GE ring's 10.5 MiB
                                                        // host mapping multiplies Apple's page-map batch); measured max 2240 dw
enum : unsigned { kIbSlotDumpib = 0, kIbSlotXlat, kIbSlotXlatBack, kIbSlotRebase, kIbSlotRebaseBack,
                  kIbSlotNeuter, kIbSlotNeuterBack, kIbSlotRingib, kIbSlotCollect, kIbSlotRoots,
                  kIbSlotRootWrite,   // Guard G5's read-only pending-PTEPDE scan
                  kIbSlotCount };
static uint32_t *sdma_ib_scratch(unsigned slot) {
    static uint32_t *gScratch[kIbSlotCount] = { nullptr };
    if (slot >= kIbSlotCount) return nullptr;
    if (!gScratch[slot])
        gScratch[slot] = static_cast<uint32_t *>(IOMalloc((vm_size_t)kSdmaIbMaxDwords * sizeof(uint32_t)));
    return gScratch[slot];
}
// The takeover verbs' Apple SDMA ring scan, bounded by what was written (wptr) and by the
// ring's own size (ring+0x30, the value enable() divides by) instead of a silent 2048 dwords. A scan that still stops before
// wptr is logged SHORT; renderxlat refuses on it, because an IB it never saw would run untranslated after sdmamap.
static constexpr uint32_t kRingScanDwordsTakeover = 65536;
static uint32_t apple_ring_scan_len(const char *r, uint64_t wptr, const char *who, uint32_t chanId, bool &shortScan) {
    const uint32_t size = *reinterpret_cast<const uint32_t *>(r + kRingSizeOff);
    uint64_t n = wptr;
    if (size && n > size) n = size;
    if (n > kRingScanDwordsTakeover) n = kRingScanDwordsTakeover;
    shortScan = n < wptr;
    if (shortScan || wptr > kRingScanDwords)
        HWLOG("%s: chan %u ring wptr %llu dwords, ring size %u: scanning %llu dwords%s", who, chanId,
              (unsigned long long)wptr, size, (unsigned long long)n,
              shortScan ? " - SHORT, entries beyond NOT seen" : " (beyond the pre-0.0.217 2048-dword scan)");
    return (uint32_t)n;
}
static constexpr uint32_t kRingPrintDwords = 640;   // keep the log ring usable

uint32_t hw_hook_report_ring_state() {
    if (!gHardware) { HWLOG("ring-state: no Hardware pointer"); return 0; }
    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);

    uint32_t active = 0;
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        void *ring = *reinterpret_cast<void **>(c + kChannelRingOff);
        if (!ring || reinterpret_cast<uintptr_t>(ring) < kKernelHalfBase) continue;
        char *r = reinterpret_cast<char *>(ring);

        const uint8_t  on   = *reinterpret_cast<uint8_t  *>(r + kRingEnabledOff);
        const uint64_t wptr = *reinterpret_cast<uint64_t *>(r + 0x58);
        const uint32_t w54  = *reinterpret_cast<uint32_t *>(r + 0x54);
        const uint32_t w50  = *reinterpret_cast<uint32_t *>(r + 0x50);
        const uint32_t d8   = *reinterpret_cast<uint32_t *>(r + 0xd8);
        void    *db   = *reinterpret_cast<void **>(r + kRingDoorbellOff);
        void    *twb  = *reinterpret_cast<void **>(r + kRingTailWbOff);
        uint64_t dbv = 0, twbv = 0;
        if (db  && reinterpret_cast<uintptr_t>(db)  >= kKernelHalfBase)
            dbv  = *reinterpret_cast<volatile uint64_t *>(db);
        if (twb && reinterpret_cast<uintptr_t>(twb) >= kKernelHalfBase)
            twbv = *reinterpret_cast<volatile uint64_t *>(twb);

        if (wptr || dbv || twbv || d8) active++;
        HWLOG("ring-state: chan id %u enabled=%u wptr 0x58=0x%llx 0x54=0x%x 0x50=0x%x "
              "lastSubmit 0xd8=0x%x | doorbell %p = 0x%llx | tailWb %p = 0x%llx",
              *reinterpret_cast<uint32_t *>(c + kChannelIdOff), on,
              (unsigned long long)wptr, w54, w50, d8,
              db, (unsigned long long)dbv, twb, (unsigned long long)twbv);
        //: ring+0xa4 bit 1 selects how AMDRTRing::writeTail commits the wptr.
        // Set = memory writeback to *(+0xc0)/*(+0xc8); clear = an MMIO write to the
        // register indices at +0x94/+0x98 -- the write our hook blocks. enable-rings
        // has printed this word since 0.0.92, but ONLY on its refusal path, so it has
        // never been read on a ring that actually enabled. That bit decides whether
        // translating Navi21 offsets onto gfx12 is the right mechanism at all.
        const uint32_t flags  = *reinterpret_cast<uint32_t *>(r + kRingFlagsOff);
        const uint32_t rptrIx = *reinterpret_cast<uint32_t *>(r + kRingRptrLoOff);
        const uint32_t wptrIx = *reinterpret_cast<uint32_t *>(r + kRingWptrLoOff);
        HWLOG("ring-state: chan id %u flags 0xa4=%#010x bit1=%u -> wptr via %s ; "
              "regIdx rptr=%#06x wptr=%#06x",
              *reinterpret_cast<uint32_t *>(c + kChannelIdOff), flags, (flags >> 1) & 1u,
              ((flags >> 1) & 1u) ? "WRITEBACK(+0xc8) *AND* DOORBELL(+0xc0) - both stores"
                                  : "MMIO write(ring[0x94]/[0x98]) - the path our hook blocks",
              rptrIx, wptrIx);
    }
    HWLOG("ring-state: %u ring(s) show a non-zero wptr/doorbell/writeback "
          "(non-zero = Apple's writeTail ran and the ring is being filled)", active);
    return active;
}

// Read-only: dump what Apple actually wrote into its rings.
//
// is explicit that this comes BEFORE anything is allowed to fetch: the
// packets must be decoded and every address inside them verified to lie within
// the GART, because a wrong or stale address means the engine DMAs into host RAM.
// This only reads CPU memory -- it programs nothing and rings no doorbell.
//
// Output is 8-hex-digit dwords so tools/sdma-decode.py can parse the log directly.
uint32_t hw_hook_dump_rings() {
    if (!gHardware) { HWLOG("ring-dump: no Hardware pointer"); return 0; }
    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);

    uint32_t dumped = 0;
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        void *ring = *reinterpret_cast<void **>(c + kChannelRingOff);
        if (!ring || reinterpret_cast<uintptr_t>(ring) < kKernelHalfBase) continue;
        char *r = reinterpret_cast<char *>(ring);

        const uint64_t wptr = *reinterpret_cast<uint64_t *>(r + 0x58);   // dwords
        if (!wptr) continue;                       // nothing written to this ring
        void *cpu = *reinterpret_cast<void **>(r + kRingCpuBufOff);
        const uint32_t chanId = *reinterpret_cast<uint32_t *>(c + kChannelIdOff);
        if (!cpu || reinterpret_cast<uintptr_t>(cpu) < kKernelHalfBase) {
            HWLOG("ring-dump: chan id %u has wptr 0x%llx but ring->0x40 = %p - cannot read",
                  chanId, (unsigned long long)wptr, cpu);
            continue;
        }

        // Bound it: we only ever need what was written, and the log is shared.
        uint32_t n = (wptr > kRingScanDwords) ? kRingScanDwords : (uint32_t)wptr;
        HWLOG("ring-dump: chan id %u ring %p cpu %p wptr %llu dwords (%llu bytes) "
              "- dumping %u dwords", chanId, ring, cpu,
              (unsigned long long)wptr, (unsigned long long)(wptr * 4), n);
        const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(cpu);
        // Scan far, PRINT bounded. kRingScanDwords is 2048 so the walkers can
        // see every submission, but 2048 dwords is 256 log lines and the driver
        // log ring is the only way to read this driver - flooding it
        // destroys the evidence being collected.
        const uint32_t printMax = (n > kRingPrintDwords) ? kRingPrintDwords : n;
        for (uint32_t i = 0; i < printMax; i += 8) {
            const uint32_t k = (n - i) < 8 ? (n - i) : 8;
            uint32_t w[8] = {0,0,0,0,0,0,0,0};
            for (uint32_t j = 0; j < k; j++) w[j] = d[i + j];
            HWLOG("ring-dump: [%04x] %08x %08x %08x %08x %08x %08x %08x %08x",
                  i, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
        }
        // step 2: RESIDENCY, not just range. Check the ring's own page and
        // every GART address embedded in what Apple wrote. The scan looks for
        // (lo,hi) dword pairs whose high half is 0x84 -- the GART aperture's top
        // dword -- which deliberately over-checks: it catches every address in
        // the stream (IB, fence, cond-exec) without needing a packet parser in
        // the kernel, and a false positive costs one extra PTE read.
        {
            uint64_t seen[24]; unsigned nseen = 0;
            const uint64_t ringVa = *reinterpret_cast<uint64_t *>(r + kRingGpuVaOff);
            if (ringVa) { seen[nseen++] = ringVa & ~0xFFFULL; }
            for (uint32_t i = 0; i + 1 < n && nseen < 24; i++) {
                if (d[i + 1] != 0x84) continue;                 // high dword of a GART VA
                const uint64_t va = ((uint64_t)d[i + 1] << 32) | d[i];
                const uint64_t pg = va & ~0xFFFULL;
                bool dup = false;
                for (unsigned k = 0; k < nseen; k++) if (seen[k] == pg) { dup = true; break; }
                if (!dup) seen[nseen++] = pg;
            }
            uint32_t resident = 0;
            for (unsigned k = 0; k < nseen; k++) {
                uint64_t pte = 0;
                if (!navi48_gart_read_pte(seen[k], pte)) {
                    HWLOG("ring-dump:   page %#llx -> PTE UNREADABLE (outside our GART, or "
                          "the table is not up) - NOT SAFE TO FETCH",
                          (unsigned long long)seen[k]);
                    continue;
                }
                // GFX12 needs BOTH: VALID (bit 0) and IS_PTE (bit 63).
                const bool ok = (pte & 1ULL) && (pte & (1ULL << 63));
                if (ok) resident++;
                HWLOG("ring-dump:   page %#llx -> PTE %#llx phys %#llx %s",
                      (unsigned long long)seen[k], (unsigned long long)pte,
                      (unsigned long long)(pte & 0xFFFFFFF000ULL),
                      ok ? "RESIDENT" : "*** NOT RESIDENT - NOT SAFE TO FETCH ***");
            }
            HWLOG("ring-dump: chan id %u: %u of %u GART page(s) resident in our table",
                  chanId, resident, nseen);
        }

        dumped++;
    }
    HWLOG("ring-dump: %u ring(s) had content. Decode with tools/sdma-decode.py and "
          "verify EVERY embedded address is inside the GART before programming a queue.",
          dumped);
    return dumped;
}

// step 3, in its SAFE form: point SDMA1 QUEUE1 at Apple's ring, but do not
// let the engine fetch. Read-only with respect to the GPU's data path -- it
// writes queue registers with RB_ENABLE=0 and rings no doorbell.
//
// Every precondition is re-checked here rather than assumed from an earlier run,
// because the last time residency was assumed it was wrong (: two of three
// pages were NOT mapped).
//: follow the ring's INDIRECT packets and dump the buffers they point at.
//
// The engine will execute these 85 dwords once enabled, and they are where the
// real work lives — the ring is mostly a wrapper. Any address inside (a COPY's
// src/dst, say) is one the engine will DMA to or from, so it has to be decoded
// and range-checked exactly like the ring was. Read-only; programs nothing.
uint32_t hw_hook_dump_indirect_buffers() {
    if (!gHardware) { HWLOG("ib-dump: no Hardware pointer"); return 0; }
    char  *hw       = reinterpret_cast<char *>(gHardware);
    void **channels = reinterpret_cast<void **>(hw + kHardwareChannelsOff);

    uint32_t dumped = 0;
    for (unsigned id = 0; id < kMaxChannels; id++) {
        void *chan = channels[id];
        if (!chan || reinterpret_cast<uintptr_t>(chan) < kKernelHalfBase) continue;
        char *c = reinterpret_cast<char *>(chan);
        void *ring = *reinterpret_cast<void **>(c + kChannelRingOff);
        if (!ring || reinterpret_cast<uintptr_t>(ring) < kKernelHalfBase) continue;
        char *r = reinterpret_cast<char *>(ring);
        const uint64_t wptr = *reinterpret_cast<uint64_t *>(r + 0x58);
        if (!wptr) continue;
        void *cpu = *reinterpret_cast<void **>(r + kRingCpuBufOff);
        if (!cpu || reinterpret_cast<uintptr_t>(cpu) < kKernelHalfBase) continue;
        const uint32_t chanId = *reinterpret_cast<uint32_t *>(c + kChannelIdOff);
        const volatile uint32_t *d = reinterpret_cast<const volatile uint32_t *>(cpu);
        const uint32_t n = (wptr > kRingScanDwords) ? kRingScanDwords : (uint32_t)wptr;

        // Find INDIRECT (op 4) headers and follow them.
        for (uint32_t i = 0; i + 3 < n; i++) {
            if ((d[i] & 0xFF) != 4) continue;                  // not INDIRECT
            const uint64_t ib = ((uint64_t)d[i + 2] << 32) | d[i + 1];
            const uint32_t szDw = d[i + 3];
            if (ib == 0 || szDw == 0) continue;
            if (szDw > kSdmaIbMaxDwords) {
                HWLOG("ib-dump: chan id %u IB %#llx is %u dwords, over the %u-dword IB cap - SKIPPED",
                      chanId, (unsigned long long)ib, szDw, kSdmaIbMaxDwords);
                continue;
            }
            const uint32_t bytes = szDw * 4u;
            if (bytes > 8192) {
                HWLOG("ib-dump: chan id %u IB %#llx is %u dwords (>8 KiB) - "
                      "dumping the first 8 KiB only", chanId,
                      (unsigned long long)ib, szDw);
            }
            const uint32_t want = bytes > 8192 ? 8192u : bytes;
            static uint32_t buf[2048];
            // Range, not page. Apple's IB at 0x8400800f20 is 768 dwords starting
            // at page offset 0xf20, so it ends at 0x1b20 - inside the NEXT page.
            // The single-page helper refuses that, which is why the rebase walker
            // could read and rebase this IB while dumpib could not show it
            //. Fixing one caller of a helper does not fix its others.
            if (!navi48_gart_read_range(ib, buf, want)) {
                HWLOG("ib-dump: chan id %u could not read IB %#llx (%u bytes)",
                      chanId, (unsigned long long)ib, want);
                continue;
            }
            HWLOG("ib-dump: chan id %u IB %#llx, %u dwords — contents follow",
                  chanId, (unsigned long long)ib, want / 4);
            for (uint32_t k = 0; k < want / 4; k += 8) {
                const uint32_t m = (want / 4 - k) < 8 ? (want / 4 - k) : 8;
                uint32_t w[8] = {0,0,0,0,0,0,0,0};
                for (uint32_t j = 0; j < m; j++) w[j] = buf[k + j];
                HWLOG("ib-dump: [%04x] %08x %08x %08x %08x %08x %08x %08x %08x",
                      k, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
            }
            dumped++;
        }
    }
    HWLOG("ib-dump: %u indirect buffer(s) dumped. Decode with "
          "tools/sdma-decode.py and residency-check EVERY address inside before "
          "RB_ENABLE=1.", dumped);
    return dumped;
}

// — rebase every Apple-VM-context destination in Apple's indirect buffers.
//
// THE PROBLEM. Apple's submissions write to its 68 MiB page-table arena using
// addresses with NO MC prefix (0x3d6c00000 and up). fb_start is 0x8000000000
// (read from MMHUB), so on gfx12 those route through the page tables as
// system addresses, hit nothing, and VM-fault. Submission 1 zeroes the arena with
// CONST_FILLs; submissions 2+ populate it with PTEPDE + POLL_REGMEM.
//
// THE RULE, and why it is safer than special-casing each opcode:
// rebase ONLY addresses that fall inside Apple's arena. That leaves the FENCE
// (0x8400000180) and the INDIRECT (0x8400800000) untouched because they are
// already GART-prefixed, and — critically — it never touches PTEPDE's dwords
// [5][6], because a PTE VALUE like 0x7131c5000 is not in the arena. Destination
// only, by construction rather than by a table of exceptions.
//
// Strides are the reference's own emitters (ref/linux-amdgpu/sdma_v7_0.c), each
// cross-checked against real data: PTEPDE(10) + POLL_REGMEM(6) = 16, exactly the
// observed repeat, and 864/16 = 54 pairs.
//
// ANY opcode not in the table refuses the whole IB. Walking with a wrong stride
// misparses everything downstream, so an unknown packet is a stop, not a skip.
// Apple's page-table arena size. This is MEASURED behaviour, not a value we
// control: AMDHWVMM::setVirtualSpaceReady asks appendToReservedVRAMOffset for
// 0x4400000, and the 17 CONST_FILLs cover exactly that. It is deliberately
// NOT in amdgpu_gmc.h, because that header holds reserves WE choose.
static constexpr uint64_t kAppleArenaSize = 0x4400000ull;   // 68 MiB, measured

// ---------------------------------------------------------------------------
// The PTEPDE entry encoding (0.0.193,) - kPteHi*, kAppleMtypeToGfx12, XlatPteStats and
// ptepde_to_gfx12() - MOVED verbatim to sdma_drain_xlat.h, shared with the drain.

struct SdmaStride { uint8_t op; uint8_t dwords; bool hasAddr; };
static constexpr SdmaStride kSdmaStrides[] = {
    { 0,  1,  false },   // NOP
    { 5,  4,  true  },   // FENCE        [1][2] addr
    { 6,  1,  false },   // TRAP
    { 8,  6,  true  },   // POLL_REGMEM  [1][2] addr
    { 11, 5,  true  },   // CONST_FILL   [1][2] dst
    { 12, 10, true  },   // PTEPDE       [1][2] dst  ([5][6] is the VALUE - never touch)
    { 14, 3,  false },   // REG_WRITE (SDMA_OP_SRBM_WRITE): header, reg, value.
                         // hasAddr=false DELIBERATELY. [1] is a register index and
                         // [2] is DATA. Apple writes 0x3d6c00000 here as a lo/hi
                         // pair, which the arena rule would happily "rebase" -
                         // corrupting a VM register instead of misaiming a fill.
                         // Never touch it as an address.
                         //
                         // CORRECTION: [1] is a DWORD INDEX, not a byte
                         // offset. Apple's operands (0x2885..0x290c) only cohere
                         // as dword indices - 0x28cb as a byte offset is dword
                         // 0xa32.75, non-integral. The register-form POLL_REGMEM
                         // is the one that carries reg<<2 (0xa25c -> 0x2897).
};

// POLL_REGMEM (op 8) has TWO forms and only one carries an address:
//   MEM_POLL set   (0x80.. header) - [1][2] are a memory address
//   MEM_POLL clear (0x30.. header) - emit_reg_wait: [1] is reg<<2, [2] is zero pad
// The stride is 6 either way, but treating the register form's operand as an
// address is simply wrong, so the walker must check the header bit.
static inline bool sdma_poll_is_memory(uint32_t header) {
    return (header >> 31) & 1u;
}

static const SdmaStride *sdma_stride_for(uint32_t op) {
    for (const auto &e : kSdmaStrides) if (e.op == op) return &e;
    return nullptr;
}
