// VCN50-BEGIN
#include "amd/vcn50.h"
// VCN50-END
// VCN45-BEGIN
#include "amd/psp_owner.h"
// VCN45-END
//
//  Navi48Bringup.cpp — bring-up service: read-only survey by default, PSP
//  bootloader chain when navi48-psp=1.
//
// VCN43-BEGIN
#include "amd/vcn_runtime.h"
// VCN43-END
// HDMI47-BEGIN
#include "dcn/navi48_hdmiretime.h"
// VTGVA-BEGIN
#include "Navi48GvaABI.h"
static bool gGvaLatched = false;   // NVRAM navi48-gva=1, latched once in start
bool navi48_gva_latched() { return gGvaLatched; }   // VTGVA2
void navi48_gva_alias_withdraw();   // REVIEW 957: Navi48UserClient.cpp
// VTGVA-END
// HDMI47-END
#include "Navi48Bringup.hpp"
#include "apple/Navi48Ttl.hpp"
#include "apple/AppleTtlHook.hpp"
#include "apple/AppleHardwareHook.hpp"
#include "apple/pairing_policy.h"
#include "regs.hpp"
#include "amd/amdgpu_discovery.h"
#include "amd/vcn_stage.h"
#include "amd/amdgpu_init.h"
#include "amd/n48_vmfault_pure.h"   // roadmap-4k160 0.0.817 (C3d)
#include "amd/amdgpu_regs.h"
#include "amd/n48_ports_pure.h"
#include "amd/n48_role_pure.h"   // 878: which display the firmware lit
#include "amd/n48_mainhdmi_pure.h"   // An HDMI monitor as the main display
#include "amd/amdgpu_sdma.h"
#include "amd/card_profile.h"   // UNI: one kext for Navi 48 + Navi 44
#include "fw/fw_table.h"
#include "Navi48MetalNub.hpp"   // Terminate a published Metal nub at stop
#include "Navi48DisplayNub.hpp"       // Fbpublish 2
#include "Navi48DmubPsp.h"            // (C3 M-B2) the native boot starts the DAL firmware itself before the second DisplayPort link
#include "Navi48DmubBoot.h"
#include "Navi48Dp2ABI.h"
#include "amd/display_memory_observer.h"
#include <libkern/c++/OSData.h>
#include "amd/native_s1b.h"   // (native S1b) navi48-native=1, default OFF
#include "amd/native_s1c.h"   // N1c_latch_pci_bars
#include "Navi48NativeClient.hpp"   // (native S1c) the N48N user client
#include "Navi48UserClient.hpp"
#include "dcn/navi48_dcn.hpp"
#include "dcn/navi48_dp4k_pure.h"
#include "dcn/navi48_dp2_engine_rows_pure.h"   // option 4, stage 5: n48e2r::boot (the 4K as the second display)
#include "dcn/navi48_hdmic_why.h"   // The HdmiC adoption (NVRAM navi48-n44hdmirates)
// HDMI40-BEGIN
#include "dcn/navi48_hdmiedid.hpp"
// HDMI40-END
#include "dcn/navi48_scanout_pure.h"   // (native S2a) n48scan::accel_exempt
#include "amd/native_disp.h"            // (#11 11h.2) the display pipe glue (boot-arg navi48-metal-disp=1)
#include "amd/native_disp_pure.h"
#include "amd/n48_kc_profile_pure.h"     // macOS 26 / macOS 27 profile
#include <libkern/version.h>
#include "amd/native_agdc_pure.h"      // (#11 11h.3) the native AGDC service (verb 88)
#include "amd/native_g1_pure.h"        // (GPU-apps G1) hangtest / hangrecover / hangstat (verbs 100..102, boot-arg navi48-g1=1)
#include "amd/native_g5_pure.h"        // (GPU-apps G5 Stage 1) sessstat page 5 (boot-arg navi48-g5=1)
#include "amd/native_g2_pure.h"        // (GPU-apps G2) sessstat (verb 103, boot-arg navi48-multisession=1)
#include "amd/native_g4_pure.h"        // (GPU-apps G4) appallow (verb 104, boot-args navi48-apps=1 + navi48-multisession=1)
#include "amd/native_appident.h"       // 0.1.165: appallow operations 5..7, the identity pins
#include "amd/native_appident_pure.h"
#include "dcn/navi48_fbname.hpp"
#include <IOKit/IOLib.h>
#include "amd/amdgpu_smu.h"
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>            // current_thread() - the MM-window priority owner identity
#include <sys/proc.h>               // build 0.0.512 Part B: proc_selfpid/proc_name on the clock88w watch lines
#include <sys/vnode.h>              // 844 (N1): the "not headless" marker file is created from the kernel
#include <sys/fcntl.h>
#include <libkern/OSKextLib.h>       // 844 (N1): OSKextLoadKextWithIdentifier for the accelerator kext
#include <IOKit/IODeviceTreeSupport.h>   // 844 (N1): gIODTPlane, the /options (NVRAM) node
#include "apple/gfx_clock88.h"      // build 0.0.512 Part B: the clock88 watch (pure)
#include "apple/gfx_ks81.h"         // The marker-holder gate in switch 37's yield (pure)
#include "apple/gfx_sk82.h"         // Switch 82, the byte-identical re-copy skip (pure)
#include <IOKit/IOMemoryDescriptor.h> // The source re-read under gSk82Lock (readBytes)
#include <kern/clock.h>             // clock_get_uptime/absolutetime_to_nanoseconds - the owner's wait and non-owner
#include "apple/scanout_copy.h"
#include "apple/gfx_flipmode.h"
#include "apple/scanout_full.h"
#include "apple/display_pipe_guard.h"
#include "apple/sdma_gcr.h"
#include "apple/sdma_dcc.h"
#include "Navi48BringupInternal.hpp"
                                     // yields are both timed (mirrors AppleHardwareHook.cpp's n48_pol_ns)

extern "C" {
extern const uint8_t fw_psp_14_0_3_sos[];
extern const size_t  fw_psp_14_0_3_sos_size;
}

OSDefineMetaClassAndStructors(Navi48Bringup, IOService)

namespace {
// Everything the kext puts in VRAM fits in this span above vramBase:
//   +0x000000 fw_pri (1 MiB)   +0x100000 PSP ring/cmd/fence   +0x200000 TMR (4 MiB)
//   +0x1000000 fw_buf (8 MiB)  — mirrors mac-amdgpu's layout, relocated.
constexpr uint64_t kBringupSpan   = 32ULL << 20;
constexpr uint64_t kOneMiB        = 1ULL << 20;
constexpr uint64_t kFallbackBase  = 64ULL << 20;   // if the console FB can't be located
constexpr uint64_t kMaxBar0Map    = n48rebar::kMaxBar0Map;   // (ReBAR item 1) 1 GiB, what Tahoe's IOPCIFamily can size; never map more aperture than this (was 256 MiB)

// Drain write-combining buffers so BAR0 writes are visible to the GPU before
// we ring its doorbell registers.
inline void storeFence() { __asm__ __volatile__("sfence" ::: "memory"); }

// n48::HwAccess adapter: keeps the IOKit class single-inheritance.
struct HwBridge final : n48::HwAccess {
	Navi48Bringup *o;
	explicit HwBridge(Navi48Bringup *owner) : o(owner) {}
	uint32_t regReadIp (uint16_t h, uint8_t i, uint8_t s, uint32_t d) override { return o->regReadIp(h, i, s, d); }
	bool     regWriteIp(uint16_t h, uint8_t i, uint8_t s, uint32_t d, uint32_t v) override { return o->regWriteIp(h, i, s, d, v); }
	bool     vramWrite (uint64_t off, const void *src, size_t len) override { return o->vramWrite(off, src, len); }
	bool     vramMemset(uint64_t off, uint8_t v, size_t len) override { return o->vramMemset(off, v, len); }
};
} // namespace

// ---------------------------------------------------------------------------
// BAR5 register harness
// ---------------------------------------------------------------------------

// (review item A) read every PCI BAR of this GPU ONCE, at start, from the IOPCIDevice: the six BAR registers and the expansion ROM, each through getDeviceMemoryWithRegister (the
// FULL assigned range: BAR0 is 16 GiB on a ReBAR boot, not the 256 MiB window bar0Size maps; a 64-bit BAR is one range, its upper-half register yields none). Hands the list to
// native_s1c.cpp, which keeps it (first writer wins) and refuses any BoImportHost page inside one. Read-only: config-space reads and registry data, no register write.
// (ReBAR item 5) the BAR0 range is the UNION of IOPCIFamily's and our own config-space one (base from the BAR0/BAR1 dwords, size from the ReBAR capability, read-only). A BAR0 that IOPCIFamily dropped
// (it publishes length 0 for a BAR it cannot size) is therefore still guarded, and a disagreement refuses the native client open (n1c_latch_bar0_conflict).
static n48rebar::Census readRebarCensus(IOPCIDevice *pci) {
	return n48rebar::census_read([pci](uint32_t o) -> uint32_t { return pci->configRead32(o); });
}
// True host physical address of a BAR range. getPhysicalAddress() is getPhysicalSegment(0,0,0): under VT-d that MAPS the
// BAR in the system IOMMU and returns the IOVA (0x100000000 here), which made every BAR check below DISAGREE.
static uint64_t barPhys(IODeviceMemory *m) { IOByteCount l = 0; return (uint64_t)m->getPhysicalSegment(0, &l, kIOMemoryMapperNone); }
static uint64_t readCfgBar0(IOPCIDevice *pci) {
	const uint32_t lo = pci->configRead32(kIOPCIConfigBaseAddress0);
	const uint32_t hi = ((lo & 0x6) == 0x4) ? pci->configRead32(kIOPCIConfigBaseAddress1) : 0;
	return n48rebar::cfg_bar_addr(lo, hi);
}
static void latchPciBars(IOPCIDevice *pci) {
	static const UInt8 kRegs[] = { kIOPCIConfigBaseAddress0, kIOPCIConfigBaseAddress1, kIOPCIConfigBaseAddress2, kIOPCIConfigBaseAddress3,
	                                  kIOPCIConfigBaseAddress4, kIOPCIConfigBaseAddress5, kIOPCIConfigExpansionROMBase };
	uint64_t base[7] = {}, size[7] = {};
	uint32_t n = 0;
	uint64_t io0Base = 0, io0Len = 0;
	for (uint32_t i = 0; i < 7u; i++) {
		// An I/O-space BAR (config-space bit 0 = 1, e.g. Navi 44's BAR4 at port 0xe000) is a PORT range, not physical memory.
		// Latching it refused every host import that held the RAM page at the same number (tester: 4781 refusals of pa 0xe000).
		if (kRegs[i] != kIOPCIConfigExpansionROMBase && (pci->configRead32(kRegs[i]) & 1u)) {
			N48LOG("pci bars: register %#x is an I/O-port BAR: not a memory range, skipped", kRegs[i]);
			continue;
		}
		IODeviceMemory *m = pci->getDeviceMemoryWithRegister(kRegs[i]);
		if (!m) continue;
		const uint64_t len = m->getLength();
		if (len == 0) continue;
		base[n] = barPhys(m); size[n] = len; n++;
		if (i == 0) { io0Base = base[n - 1]; io0Len = len; }
		N48LOG("pci bars: register %#x -> [%#llx, +%#llx)", kRegs[i], (unsigned long long)base[n - 1], (unsigned long long)len);
	}
	// The config-space BAR0 and the ReBAR capability's current size, then the union.
	const n48rebar::Census cen = readRebarCensus(pci);
	const int e0 = n48rebar::census_entry(cen, 0u);
	const uint64_t cfgLen = (cen.found && e0 >= 0) ? n48rebar::entry_bytes(cen.e[e0].ctrlReg) : 0ull;
	const uint64_t cfgBase = readCfgBar0(pci);
	const n48rebar::LatchOut u = n48rebar::bar0_latch(io0Base, io0Len, cfgBase, cfgLen);
	if (u.have) {
		if (io0Len != 0 && n > 0 && base[0] == io0Base) { base[0] = u.base; size[0] = u.len; }              // BAR0 is entry 0 when IOPCIFamily published it
		else if (n < 7u) { for (uint32_t k = n; k > 0; k--) { base[k] = base[k - 1]; size[k] = size[k - 1]; } base[0] = u.base; size[0] = u.len; n++; }   // a dropped BAR0 is added
		N48LOG("pci bars: BAR0 union [%#llx, +%#llx) (IOPCIFamily [%#llx, +%#llx), config space %#llx, ReBAR size %#llx)%s", (unsigned long long)u.base, (unsigned long long)u.len,
		       (unsigned long long)io0Base, (unsigned long long)io0Len, (unsigned long long)cfgBase, (unsigned long long)cfgLen, u.conflict ? " - DISAGREE" : "");
	}
	amdgpu::n1c_latch_bar0_conflict(u.conflict);
	amdgpu::n1c_latch_pci_bars(base, size, n);
}

bool Navi48Bringup::mapRegisters() {
	IODeviceMemory *bar = pciDevice->getDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5);
	if (!bar) { N48LOG("mmio: BAR5 not present/assigned"); return false; }
	rmmioMap = bar->map();
	if (!rmmioMap) { N48LOG("mmio: failed to map BAR5"); return false; }
	rmmio     = reinterpret_cast<volatile uint32_t *>(rmmioMap->getVirtualAddress());
	rmmioSize = rmmioMap->getLength();
	N48LOG("mmio: BAR5 mapped, %zu KiB", rmmioSize / 1024);
	return rmmio != nullptr;
}

void Navi48Bringup::unmapRegisters() {
	rmmio = nullptr; rmmioSize = 0;
	if (rmmioMap) { rmmioMap->release(); rmmioMap = nullptr; }
}

uint32_t Navi48Bringup::regRead32(uint32_t byteOffset) const {
	if (!rmmio || byteOffset + 4 > rmmioSize) return 0xFFFFFFFF;
	return rmmio[byteOffset / 4];
}

bool Navi48Bringup::regWrite32(uint32_t byteOffset, uint32_t value) {
	if (!rmmio || byteOffset + 4 > rmmioSize) return false;
	rmmio[byteOffset / 4] = value;
	return true;
}

uint32_t Navi48Bringup::regReadIp(uint16_t hwId, uint8_t inst, uint8_t seg, uint32_t dword) {
	uint32_t off;
	if (!ipDiscovery.isValid() || !ipDiscovery.regByteOffset(hwId, inst, seg, dword, off)) return 0xFFFFFFFF;
	return regRead32(off);
}

bool Navi48Bringup::regWriteIp(uint16_t hwId, uint8_t inst, uint8_t seg, uint32_t dword, uint32_t value) {
	const bool display=hwId==IpDiscovery::HwDmu;
	if(display&&!n48dcn::displayTopologyWriterEnter())return false;
	struct Release {bool display;~Release(){if(display)n48dcn::displayTopologyWriterLeave();}} release{display};
	uint32_t off;
	if (!ipDiscovery.isValid() || !ipDiscovery.regByteOffset(hwId, inst, seg, dword, off)) return false;
	return regWrite32(off, value);
}

uint32_t Navi48Bringup::vramRead32(uint64_t pos) const {
	if (!rmmio) return 0xFFFFFFFF;
	rmmio[n48::kMMIndexHiDword] = static_cast<uint32_t>(pos >> 31);
	rmmio[n48::kMMIndexDword]   = (static_cast<uint32_t>(pos) & 0x7ffffffc) | 0x80000000u;
	return rmmio[n48::kMMDataDword];
}

// ---------------------------------------------------------------------------
// BAR0 VRAM aperture
// ---------------------------------------------------------------------------

// (ReBAR items 2, 3, 6) plan BEFORE mapping. The inputs: IOPCIFamily's BAR0 range, config space's BAR0 address, the ReBAR capability's current BAR0 size (READ-ONLY; the capability is never written),
// the VRAM size and the hi-pool reserve. A refusal maps nothing: the ladder stops at "no-bar0" and the machine keeps its CPU desktop (RDNA4FB), exactly as with no BAR0. The census is published as registry
// properties and logged either way. The console is added by finishVramPlan once it has been located.
bool Navi48Bringup::mapVramAperture() {
	IODeviceMemory *bar = pciDevice->getDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0);
	if (!bar) { N48LOG("vram: BAR0 not present/assigned"); return false; }
	const uint64_t fullLen = bar->getLength();
	const n48rebar::Census cen = readRebarCensus(pciDevice);
	{
		const int e0 = n48rebar::census_entry(cen, 0u), e2 = n48rebar::census_entry(cen, 2u);
		N48LOG("rebar census: extended config %s; Resizable BAR capability %s at %#x, %u entr%s", cen.extReadable ? "readable" : "UNREADABLE (all ones)", cen.found ? "found" : "NOT found", cen.capOff, cen.n, cen.n == 1 ? "y" : "ies");
		setProperty("ReBAR,Found", cen.found);
		setProperty("ReBAR,ExtConfigReadable", cen.extReadable);
		if (cen.found) setProperty("ReBAR,CapOffset", (uint64_t)cen.capOff, 32);
		for (uint32_t k = 0; k < 2u; k++) {
			const int e = k == 0 ? e0 : e2;
			const char *nm = k == 0 ? "BAR0" : "BAR2";
			if (e < 0) { N48LOG("rebar census: %s has no resizable entry", nm); continue; }
			const uint32_t cap = cen.e[e].capReg, ctl = cen.e[e].ctrlReg;
			N48LOG("rebar census: %s capability dword %#010x (supported sizes mask %#x, bit k = 1 MiB << k), control dword %#010x -> current size code %u = %llu MiB", nm, cap, n48rebar::entry_supported_mask(cap), ctl,
			       n48rebar::entry_code(ctl), (unsigned long long)(n48rebar::entry_bytes(ctl) >> 20));
			char key[40];
			snprintf(key, sizeof(key), "ReBAR,%s,SupportedMask", nm); setProperty(key, (uint64_t)n48rebar::entry_supported_mask(cap), 32);
			snprintf(key, sizeof(key), "ReBAR,%s,CurrentMB", nm);     setProperty(key, (uint64_t)(n48rebar::entry_bytes(ctl) >> 20), 64);
		}
	}
	const uint64_t cfgAddr = readCfgBar0(pciDevice);
	const int e0 = n48rebar::census_entry(cen, 0u);
	rebarFound = cen.found && e0 >= 0;
	rebarMask = rebarFound ? n48rebar::entry_supported_mask(cen.e[e0].capReg) : 0u;
	rebarCurMB = rebarFound ? (n48rebar::entry_bytes(cen.e[e0].ctrlReg) >> 20) : 0ull;
	if (rebarFound) N48LOG("rebar census: BAR0 offers sizes mask %#x, smallest %llu MiB, current %llu MiB (ResizeAppleGpuBars code for 'smallest' = the lowest set bit)", rebarMask, (unsigned long long)(n48rebar::entry_min_bytes(rebarMask) >> 20), (unsigned long long)rebarCurMB);
	n48rebar::PlanIn pin {};
	pin.ioLen = fullLen; pin.ioAddr = barPhys(bar); pin.cfgAddr = cfgAddr;
	pin.rebarPresent = cen.found && e0 >= 0; pin.rebarBytes = pin.rebarPresent ? n48rebar::entry_bytes(cen.e[e0].ctrlReg) : 0ull;
	pin.vramBytes = static_cast<uint64_t>(vramMB) << 20; pin.hiReserve = amdgpu::kVramHiTotalReserve;
	pin.consoleOff = n48rebar::kNoConsole; pin.consoleLen = 0; pin.mapCap = kMaxBar0Map;
	const n48rebar::PlanOut pl = n48rebar::plan_bar0(pin);
	N48LOG("vram: BAR0 plan: IOPCIFamily [%#llx, +%llu MiB), config space %#llx, ReBAR %s %llu MiB, VRAM %llu MiB -> %s%s (map %llu MiB, vramLimit %llu MiB)", (unsigned long long)pin.ioAddr, (unsigned long long)(pin.ioLen >> 20),
	       (unsigned long long)pin.cfgAddr, pin.rebarPresent ? "current" : "absent", (unsigned long long)(pin.rebarBytes >> 20), (unsigned long long)(pin.vramBytes >> 20),
	       pl.ok ? "OK" : "REFUSED: ", pl.ok ? "" : n48rebar::reason_name(pl.reason), (unsigned long long)(pl.mapLen >> 20), (unsigned long long)(pl.vramLimit >> 20));
	setProperty("BAR0,PlanReason", n48rebar::reason_name(pl.reason));
	if (!pl.ok) { N48LOG("vram: BAR0 refused (%s): nothing is mapped, the native ladder will not run", n48rebar::reason_name(pl.reason)); return false; }
	bar0Plan = pin;
	// Map the planned length: all of a BAR up to 1 GiB; anything larger is capped by kMaxBar0Map.
	const uint64_t winLen  = pl.mapLen;
	IODeviceMemory *win = IODeviceMemory::withSubRange(bar, 0, winLen);
	if (!win) { N48LOG("vram: BAR0 sub-range failed"); return false; }
	bar0Map = win->map(kIOMapWriteCombineCache);
	if (!bar0Map) bar0Map = win->map();
	win->release();                              // the map holds its own reference
	if (!bar0Map) { N48LOG("vram: failed to map BAR0"); return false; }
	bar0     = reinterpret_cast<volatile uint8_t *>(bar0Map->getVirtualAddress());
	bar0Size = bar0Map->getLength();             // item 3: bar0Size is the bytes ACTUALLY mapped
	if (bar0Size != winLen) {
		N48LOG("vram: BAR0 mapped %zu MiB but %llu MiB was planned; refusing", bar0Size >> 20, (unsigned long long)(winLen >> 20));
		unmapVramAperture();
		return false;
	}
	if (fullLen != bar0Size) N48LOG("vram: BAR0 is %llu MiB; mapped the first %zu MiB", fullLen >> 20, bar0Size >> 20);

	bar0Phys = cfgAddr;                          // planned equal to IOPCIFamily's address (plan_bar0 refuses a difference)
	N48LOG("vram: BAR0 aperture phys 0x%llx, %zu MiB, mapped %s", bar0Phys, bar0Size >> 20,
	       (bar0Map->getMapOptions() & kIOMapWriteCombineCache) ? "write-combining" : "uncached");
	setProperty("BAR0,Phys", bar0Phys, 64);
	setProperty("BAR0,SizeMB", static_cast<uint64_t>(bar0Size >> 20), 32);
	return bar0 != nullptr && bar0Size >= 2 * kOneMiB;
}

// The plan again, now that the console is located: judges the console against vramLimit and fixes bar0Limit (what buildDeviceContext hands the allocator as dev.vramLimit).
bool Navi48Bringup::finishVramPlan() {
	n48rebar::PlanIn pin = bar0Plan;
	const uint64_t effFbLen = n48dp4k::effective_console_len(bootFbOff, bootFbLen, n48dcn::dp4kLevel(),
	                                                         amdgpu::card_profile_for_device(0x7550) == &amdgpu::card(), bar0Size);
	if (bootFbOff != ~0ULL) { pin.consoleOff = bootFbOff; pin.consoleLen = effFbLen; }
	const n48rebar::PlanOut pl = n48rebar::plan_bar0(pin);
	if (!pl.ok || pl.mapLen != bar0Size) {
		N48LOG("vram: BAR0 plan with the console: REFUSED (%s; planned map %llu MiB, mapped %zu MiB)", n48rebar::reason_name(pl.reason), (unsigned long long)(pl.mapLen >> 20), bar0Size >> 20);
		return false;
	}
	bar0Limit = pl.vramLimit;
	N48LOG("vram: vramLimit %llu MiB (mapped %zu MiB, VRAM %u MiB, hi reserve %llu MiB)", (unsigned long long)(bar0Limit >> 20), bar0Size >> 20, vramMB, (unsigned long long)(amdgpu::kVramHiTotalReserve >> 20));
	setProperty("BAR0,VramLimitMB", static_cast<uint64_t>(bar0Limit >> 20), 32);
	return true;
}

bool Navi48Bringup::mapDoorbells() {
	if (bar2Map) return true;
	IODeviceMemory *bar = pciDevice->getDeviceMemoryWithRegister(kIOPCIConfigBaseAddress2);
	if (!bar) { N48LOG("doorbell: BAR2 not present/assigned"); return false; }
	{   // (F2) IOPCIFamily's BAR2 address must be config space's (the self-ring aperture is pointed at the config-space one): same equality rule as BAR0
		const uint32_t clo = pciDevice->configRead32(kIOPCIConfigBaseAddress2);
		const uint32_t chi = ((clo & 0x6) == 0x4) ? pciDevice->configRead32(kIOPCIConfigBaseAddress3) : 0;
		if (!n48rebar::bar_addr_agree(barPhys(bar), n48rebar::cfg_bar_addr(clo, chi))) {
			N48LOG("doorbell: BAR2 refused: IOPCIFamily address %#llx != config space %#llx", (unsigned long long)barPhys(bar), (unsigned long long)n48rebar::cfg_bar_addr(clo, chi));
			return false;
		}
	}
	bar2Map = bar->map();                     // uncached: doorbells are MMIO
	if (!bar2Map) { N48LOG("doorbell: failed to map BAR2"); return false; }
	dev.bar2     = reinterpret_cast<volatile uint8_t *>(bar2Map->getVirtualAddress());
	dev.bar2Size = bar2Map->getLength();
	{
		uint32_t lo = pciDevice->configRead32(kIOPCIConfigBaseAddress2);
		uint32_t hi = ((lo & 0x6) == 0x4) ? pciDevice->configRead32(kIOPCIConfigBaseAddress3) : 0;
		dev.bar2Phys = (static_cast<uint64_t>(hi) << 32) | (lo & ~0xFULL);
	}
	N48LOG("doorbell: BAR2 mapped, %zu KiB at phys 0x%llx", dev.bar2Size >> 10, dev.bar2Phys);
	setProperty("BAR2,SizeKB", static_cast<uint64_t>(dev.bar2Size >> 10), 32);
	return dev.bar2 != nullptr;
}

// (F4) after a refusal past the map the machine must be exactly the 'no BAR0' state: the map released, bar0 / bar0Size / bar0Phys / bar0Limit / vramBase all zero (nothing later may use a window the checks refused).
void Navi48Bringup::dropBar0() {
	unmapVramAperture();
	bar0Phys = 0; bar0Limit = 0; vramBase = 0;
}

void Navi48Bringup::unmapVramAperture() {
	bar0 = nullptr; bar0Size = 0;
	if (bar0Map) { bar0Map->release(); bar0Map = nullptr; }
}

uint32_t Navi48Bringup::bar0Read32(uint64_t vramOffset) const {
	if (!bar0 || vramOffset + 4 > bar0Size) return 0xFFFFFFFF;
	return *reinterpret_cast<const volatile uint32_t *>(bar0 + vramOffset);
}

bool Navi48Bringup::vramWrite(uint64_t vramOffset, const void *src, size_t len) {
	if (!bar0 || vramOffset + len > bar0Size) return false;
	const uint8_t *s = static_cast<const uint8_t *>(src);
	volatile uint8_t *d = bar0 + vramOffset;
	size_t i = 0;
	for (; i + 4 <= len; i += 4) {
		uint32_t w; __builtin_memcpy(&w, s + i, 4);
		*reinterpret_cast<volatile uint32_t *>(d + i) = w;
	}
	for (; i < len; i++) d[i] = s[i];
	storeFence();
	return true;
}

bool Navi48Bringup::vramMemset(uint64_t vramOffset, uint8_t value, size_t len) {
	if (!bar0 || vramOffset + len > bar0Size) return false;
	volatile uint8_t *d = bar0 + vramOffset;
	const uint32_t w = static_cast<uint32_t>(value) * 0x01010101u;
	size_t i = 0;
	for (; i + 4 <= len; i += 4) *reinterpret_cast<volatile uint32_t *>(d + i) = w;
	for (; i < len; i++) d[i] = value;
	storeFence();
	return true;
}

// The UEFI GOP framebuffer the kernel console (and IONDRVFramebuffer) draw
// into is VRAM behind BAR0 — Linux reserves it as "stolen VGA memory" at VRAM
// offset 0. Find it so nothing we stage lands on it.
// build 0.0.544 item 4b/4c: the console's size as getConsoleInfo reported it at start (0 until then), for the
// consumers that must follow the resolution (the fill set's members, gfx_fillset.h N48_FS_GEO_*). Written once, here; read-only after.
static uint32_t gN48ConsoleW { 0u }, gN48ConsoleH { 0u };
bool navi48_console_size(uint32_t &w, uint32_t &h) {
	if (!gN48ConsoleW || !gN48ConsoleH) return false;
	w = gN48ConsoleW; h = gN48ConsoleH;
	return true;
}

// The console region for the display pipe's present. Known only when the boot capture located it inside BAR0 and rowBytes * height is its length.
bool Navi48Bringup::consoleGeometry(uint64_t *off, uint64_t *len, uint32_t *w, uint32_t *h, uint32_t *rowBytes) const {
	if (bootFbOff == ~0ULL || bootFbLen == 0 || bootFbRow == 0 || !gN48ConsoleW || !gN48ConsoleH) return false;
	if (bootFbRow * gN48ConsoleH != bootFbLen || bootFbOff + bootFbLen > bar0Size) return false;
	if (off) *off = bootFbOff;
	if (len) *len = bootFbLen;
	if (w) *w = gN48ConsoleW;
	if (h) *h = gN48ConsoleH;
	if (rowBytes) *rowBytes = static_cast<uint32_t>(bootFbRow);
	return true;
}
bool Navi48Bringup::consoleWrite(uint64_t consoleOff, const void *src, size_t len) {
	uint64_t off = 0, clen = 0;
	if (!consoleGeometry(&off, &clen, nullptr, nullptr, nullptr)) return false;
	if (len == 0 || consoleOff > clen || len > clen - consoleOff) return false;              // the write stays inside the console, overflow-safe
	return vramWrite(off + consoleOff, src, len);
}


// Role swap (dcn/navi48_roleswap_pure.h; NVRAM navi48-roleswap=1, a ONE-boot switch written back to 0 when it is read, so a boot that
// goes wrong is followed by an ordinary one). Stage 2: the firmware lit another display on the lowest connector; this driver lights the 4K
// on pipe 0 and the boot goes on as in the qualified layout. Read in captureBootFramebuffer (the console must be sized for the 4K
// before RDNA4FB and this driver's own VRAM plan use it), decided in nativeBoot from the EDIDs, lit after the DAL firmware start.
static bool gRoleSwapArmed = false, gRoleSwapConsole = false;
static uint32_t gRoleSwapFrom = 0xffu, gRoleSwapTo = 0xffu;
namespace { uint32_t nb_nvram_u32(const char *name); }
static bool nb_roleswap_take() { return gRoleSwapArmed; }
bool n48_roleswap_active() { return gRoleSwapTo < n48port::kDpConnectors; }      // the S3 arming refuses a swapped boot
static bool nb_roleswap_disarm() {
	if (nb_nvram_u32("navi48-roleswap") != 1u) return false;
	bool wr = false;
	if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
		if (OSData *zero = OSData::withBytes("0", 1)) {
			wr = options->setProperty("navi48-roleswap", zero);
			(void)options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", "navi48-roleswap");
			zero->release();
		}
		options->release();
	}
	const bool ok = wr && nb_nvram_u32("navi48-roleswap") == 0u;
	N48LOG("roleswap: NVRAM navi48-roleswap=1 read and %s", ok ? "written back to 0 (one boot)" : "NOT written back: ignored");
	return ok;
}

bool Navi48Bringup::captureBootFramebuffer() {
	PE_Video video {};
	IOPlatformExpert *platform = getPlatform();
	if (!platform || platform->getConsoleInfo(&video) != kIOReturnSuccess) {
		N48LOG("vram: getConsoleInfo failed — boot framebuffer location unknown");
		return false;
	}
	// Role swap: the firmware lit a display on the lowest connector and another DisplayPort connector has a sink. The console becomes
	// 3840 x 2160 (same base, 32 bpp) BEFORE RDNA4FB reads it and before this driver places its own VRAM above it: the 4K that the
	// native boot lights on pipe 0 scans that size. The EDIDs are checked later (nativeBoot); a mismatch there stops the activation.
	if (!gRoleSwapArmed && nb_roleswap_disarm()) {
		gRoleSwapArmed = true;
		uint32_t be[n48port::kDpConnectors] = {}, hpd[n48port::kDpConnectors] = {}; uint32_t others = 0u;
		IpDiscovery::IpEntry e {};
		const bool regs = ipDiscovery.findIp(IpDiscovery::HwDmu, 0, e) && e.numBases >= 3;
		for (uint32_t i = 0; regs && i < n48port::kDpConnectors; ++i) {
			be[i] = regRead32((e.bases[2] + n48port::kDigBeEn0 + n48port::kEncStride * i) * 4u);
			hpd[i] = regRead32((e.bases[2] + n48port::kHpdStatus0 + 8u * i) * 4u);
		}
		const uint32_t lit = regs ? n48port::discover(be, hpd) : 0xffu;
		for (uint32_t i = 0; regs && i < n48port::kDpConnectors; ++i) if (i != lit && hpd[i] != 0xffffffffu && (hpd[i] & 2u)) ++others;
		const bool small = video.v_width != 3840u || video.v_height != 2160u;
		if (regs && lit < n48port::kDpConnectors && others >= 1u && small && video.v_depth == 32u) {
			PE_Video big = video;
			big.v_width = 3840u; big.v_height = 2160u; big.v_rowBytes = 3840u * 4u; big.v_length = 3840u * 4u * 2160u;
			const IOReturn rc = platform->setConsoleInfo(&big, kPEBaseAddressChange);
			PE_Video now {};
			if (rc == kIOReturnSuccess && platform->getConsoleInfo(&now) == kIOReturnSuccess && now.v_width == 3840u && now.v_height == 2160u) {
				N48LOG("roleswap: the console %lux%lu (rowBytes %lu) is now 3840x2160 (rowBytes 15360) at the same base: the 4K is lit on pipe 0 later in this boot", video.v_width, video.v_height, video.v_rowBytes);
				video = now; gRoleSwapConsole = true;
			} else N48LOG("roleswap: the console could not be resized (rc %#x): the swap is off for this boot", rc);
		} else N48LOG("roleswap: the console is not resized here (lit connector %u, other sinks %u, console %lux%lu depth %lu; RDNA4FB, which starts first, may have done it)", lit, others, video.v_width, video.v_height, video.v_depth);
	}
	// v_baseAddr carries flag bits in its low bits on this platform (RDNA4FB
	// observed 0x840000001); the base itself is page aligned.
	bootFbPhys = static_cast<uint64_t>(video.v_baseAddr) & ~0xFFFULL;
	bootFbLen  = static_cast<uint64_t>(video.v_rowBytes) * video.v_height;
	bootFbRow  = static_cast<uint64_t>(video.v_rowBytes);
	gN48ConsoleW = static_cast<uint32_t>(video.v_width); gN48ConsoleH = static_cast<uint32_t>(video.v_height);   // build 0.0.544 4b
	if (bootFbPhys == 0 || bootFbLen == 0) {
		N48LOG("vram: console info empty (base 0x%llx len 0x%llx)", bootFbPhys, bootFbLen);
		return false;
	}
	const bool inBar0 = bootFbPhys >= bar0Phys && bootFbPhys + bootFbLen <= bar0Phys + bar0Size;
	bootFbOff = inBar0 ? bootFbPhys - bar0Phys : ~0ULL;
	N48LOG("vram: console framebuffer phys 0x%llx %lux%lu rowBytes %lu depth %lu (%llu KiB) -> %s",
	       bootFbPhys, video.v_width, video.v_height, video.v_rowBytes, video.v_depth, bootFbLen >> 10,
	       inBar0 ? "inside BAR0" : "NOT inside BAR0");
	if (inBar0) {
		N48LOG("vram: console framebuffer occupies vram+[0x%llx, 0x%llx)", bootFbOff, bootFbOff + bootFbLen);
		setProperty("BootFB,VramOffset", bootFbOff, 64);
		setProperty("BootFB,Length", bootFbLen, 64);
	}
	return true;
}

bool Navi48Bringup::refreshResizedConsole() {
	IOPlatformExpert *platform = getPlatform();
	PE_Video video {};
	if (!platform || platform->getConsoleInfo(&video) != kIOReturnSuccess) return false;
	const uint64_t phys = static_cast<uint64_t>(video.v_baseAddr) & ~0xFFFULL;
	if (video.v_width != 3840u || video.v_height != 2160u || video.v_rowBytes != 3840u * 4u ||
	    phys != bootFbPhys || !n48dp4k::promote_gate_ok(true, bootFbOff, vramBase)) {
		N48LOG("vram: dp4k console refresh refused (PE_Video %lux%lu row %lu phys 0x%llx vs boot 0x%llx off 0x%llx vramBase 0x%llx)",
		       video.v_width, video.v_height, video.v_rowBytes, phys, bootFbPhys, bootFbOff, vramBase);
		return false;
	}
	bootFbLen = static_cast<uint64_t>(video.v_rowBytes) * video.v_height;
	bootFbRow = static_cast<uint64_t>(video.v_rowBytes);
	gN48ConsoleW = 3840u; gN48ConsoleH = 2160u;
	setProperty("BootFB,Length", bootFbLen, 64);
	N48LOG("vram: dp4k console geometry refreshed to 3840x2160 rowBytes %llu (%llu KiB, vramBase 0x%llx)",
	       bootFbRow, bootFbLen >> 10, vramBase);
	return true;
}

bool Navi48Bringup::chooseVramBase() {
	const uint64_t effFbLen = n48dp4k::effective_console_len(bootFbOff, bootFbLen, n48dcn::dp4kLevel(),
	                                                         amdgpu::card_profile_for_device(0x7550) == &amdgpu::card(), bar0Size);
	const uint64_t reserveLen = effFbLen > bootFbLen ? effFbLen + n48dp4k::kCursorBytes : bootFbLen;
	uint64_t base;
	if (bootFbOff != ~0ULL) {
		// First choice: just above the console FB (1 MiB aligned). If that does
		// not fit in the aperture (FB parked at the top), fall back to offset 0
		// provided the whole span ends below the FB.
		base = (bootFbOff + reserveLen + kOneMiB - 1) & ~(kOneMiB - 1);
		if (base + kBringupSpan > bar0Size) {
			if (kBringupSpan <= bootFbOff) {
				N48LOG("vram: no room above the console FB; using vram+0 (FB starts at 0x%llx)", bootFbOff);
				base = 0;
			} else {
				N48LOG("vram: console FB at vram+0x%llx (%llu KiB) leaves no %llu MiB window in a %zu MiB BAR0; refusing",
				       bootFbOff, effFbLen >> 10, kBringupSpan >> 20, bar0Size >> 20);
				return false;
			}
		}
	} else {
		base = kFallbackBase;                                             // unknown: assume it is low
		N48LOG("vram: console FB not located in BAR0; using fallback base %llu MiB", base >> 20);
		if (base + kBringupSpan > bar0Size) {
			N48LOG("vram: fallback base does not fit in a %zu MiB BAR0; refusing", bar0Size >> 20);
			return false;
		}
	}
	// Belt and braces: never overlap the console FB whatever the arithmetic said.
	if (bootFbOff != ~0ULL && base < bootFbOff + effFbLen && base + kBringupSpan > bootFbOff) {
		N48LOG("vram: chosen base overlaps console FB; refusing");
		return false;
	}
	vramBase = base;
	if (effFbLen > bootFbLen)
		N48LOG("vram: navi48-dp4k reserved 4K console footprint (%llu KiB vs boot %llu KiB) -> base 0x%llx",
		       effFbLen >> 10, bootFbLen >> 10, vramBase);
	N48LOG("vram: bring-up region vram+[0x%llx, 0x%llx) (%llu MiB in)", vramBase, vramBase + kBringupSpan, vramBase >> 20);
	setProperty("Navi48,VramBaseOffset", vramBase, 64);
	if (pciDevice) pciDevice->setProperty("Navi48,VramBaseOffset", vramBase, 64);
	return true;
}

// Write a pattern through BAR0 and read it back through the MM_INDEX/MM_DATA
// indirect window (the path that already read the on-die discovery table).
// Both address VRAM by byte offset; if they agree, BAR0 offset == VRAM offset
// and our MC arithmetic (FB_LOCATION_BASE + offset) stands. Touches only the
// first 16 bytes of our own region.
#include "amd/n48_wc.inc"
// Called once BAR0 is mapped and proven (apertureCheckWindow): times stores into our own first megabyte before and after.
void Navi48Bringup::writeCombineSetup() {
	if (!bar0 || bar0Size < vramBase + 65536u) return;
	static uint64_t save[2048];
	volatile uint8_t *scratch = bar0 + vramBase + 4096u;
	const uint64_t before = n48wc::store_ns(scratch, 2048u, save);
	if (!n48wc::wanted()) {
		N48LOG("write-combine: OFF (boot-arg navi48-wc=0): a store into VRAM through BAR0 takes %llu ns", (unsigned long long)before);
		setProperty("Navi48,WriteCombine", "off (boot-arg)");
		return;
	}
	const uint32_t changed = n48wc::apply();
	const uint64_t after = n48wc::store_ns(scratch, 2048u, save);
	if (changed + n48wc::gAlready != n48wc::gRuns) N48LOG("write-combine: %u CPU(s) ran the change but %u report entry 6 = WC", n48wc::gRuns, changed + n48wc::gAlready);
	N48LOG("write-combine: PAT entry 6 set to WC on %u CPU(s) (%u had it; PAT %#llx -> %#llx): a store into VRAM through BAR0 took %llu ns, now %llu ns",
	       changed, n48wc::gAlready, (unsigned long long)n48wc::gPatBefore, (unsigned long long)(changed ? n48wc::gPatAfter : n48wc::gPatBefore), (unsigned long long)before, (unsigned long long)after);
	char txt[96]; snprintf(txt, sizeof(txt), "PA6=WC on %u CPUs; store %llu ns -> %llu ns", changed + n48wc::gAlready, (unsigned long long)before, (unsigned long long)after);
	setProperty("Navi48,WriteCombine", txt);
	writeCombineOn = true;
}
bool Navi48Bringup::apertureCheck(uint64_t off) {
	const uint32_t pat[4] = { 0x4E343821u, 0xA5C3F00Du, static_cast<uint32_t>(off), static_cast<uint32_t>(~off) };
	uint32_t before[4], mm[4], bar[4];
	for (uint64_t i = 0; i < 4; i++) before[i] = vramRead32(off + 4 * i);
	if (!vramWrite(off, pat, sizeof(pat))) return false;
	for (uint64_t i = 0; i < 4; i++) { mm[i] = vramRead32(off + 4 * i); bar[i] = bar0Read32(off + 4 * i); }
	bool ok = true;
	for (int i = 0; i < 4; i++) ok = ok && mm[i] == pat[i] && bar[i] == pat[i];
	N48LOG("vram: aperture check at vram+0x%llx: wrote %08x %08x %08x %08x; MM window read %08x %08x %08x %08x; "
	       "BAR0 read %08x %08x %08x %08x -> %s (was %08x %08x %08x %08x)",
	       off, pat[0], pat[1], pat[2], pat[3], mm[0], mm[1], mm[2], mm[3], bar[0], bar[1], bar[2], bar[3],
	       ok ? "MATCH" : "MISMATCH", before[0], before[1], before[2], before[3]);
	// (ReBAR item 4) put back the bytes that were there (0.0.662 zeroed them). The restore is read back through the MM window; a byte that does not come back refuses like a mismatch.
	if (!vramWrite(off, before, sizeof(before))) ok = false;
	for (uint64_t i = 0; i < 4; i++) {
		const uint32_t back = vramRead32(off + 4 * i);
		if (back != before[i]) { N48LOG("vram: aperture check at vram+0x%llx: RESTORE FAILED at dword %llu (wanted %08x, read %08x)", off, i, before[i], back); ok = false; }
	}
	return ok;
}

// (ReBAR item 4) three points across the window (n48rebar::aperture_points): proves BAR0 offset == VRAM offset at the bottom, the middle and the top of the planned window, BEFORE the allocator exists
// (stagePSP calls this ahead of buildDeviceContext; the visible pool never starts until all three MATCH). Any mismatch, or a degenerate window, refuses.
bool Navi48Bringup::apertureCheckWindow() {
	uint64_t pt[3] = {};
	if (bar0Limit == 0 || !n48rebar::aperture_points(vramBase, bar0Limit, bar0Size, pt)) {
		N48LOG("vram: aperture check: no valid check points for vramBase %#llx vramLimit %#llx mapped %zu; refusing", (unsigned long long)vramBase, (unsigned long long)bar0Limit, bar0Size);
		setProperty("Navi48,ApertureCheck", "mismatch");
		return false;
	}
	const uint64_t effFbLen = n48dp4k::effective_console_len(bootFbOff, bootFbLen, n48dcn::dp4kLevel(),
	                                                         amdgpu::card_profile_for_device(0x7550) == &amdgpu::card(), bar0Size);
	if (!n48rebar::layout_ok(bootFbOff == ~0ULL ? n48rebar::kNoConsole : bootFbOff, effFbLen, vramBase, pt, vramBase + n48rebar::kVisAllocOffset, bar0Limit)) {
		N48LOG("vram: aperture check: vramBase %#llx, a check point or the visible pool overlaps the console [%#llx, +%#llx) or its 64 KiB cursor; refusing before any write", (unsigned long long)vramBase, (unsigned long long)bootFbOff, (unsigned long long)effFbLen);
		setProperty("Navi48,ApertureCheck", "mismatch");
		return false;
	}
	bool all = true;
	for (int i = 0; i < 3; i++) all = apertureCheck(pt[i]) && all;     // every point is tried and logged even after a mismatch
	N48LOG("vram: aperture checks at vram+[%#llx, %#llx, %#llx] -> %s", (unsigned long long)pt[0], (unsigned long long)pt[1], (unsigned long long)pt[2], all ? "ALL MATCH" : "MISMATCH");
	setProperty("Navi48,ApertureCheck", all ? "match" : "mismatch");
	return all;
}

// ---------------------------------------------------------------------------
// Read-only survey stages
// ---------------------------------------------------------------------------

bool Navi48Bringup::probeMemSize() {
	uint32_t off = n48::kNbifMemsizeByteFallback, discOff;
	if (ipDiscovery.isValid() &&
	    ipDiscovery.regByteOffset(IpDiscovery::HwNbif, 0, n48::kNbifMemsizeSeg, n48::kNbifMemsizeDword, discOff))
		off = discOff;
	vramMB = regRead32(off);
	if (vramMB == 0 || vramMB == 0xFFFFFFFF) {
		N48LOG("mmio: RCC_CONFIG_MEMSIZE read failed (0x%08x) — MMIO not usable", vramMB);
		return false;
	}
	N48LOG("mmio: VRAM size %u MiB (RCC_CONFIG_MEMSIZE @ 0x%x)", vramMB, off);
	setProperty("VRAM,TotalMB", static_cast<uint64_t>(vramMB), 32);
	setProperty("MMIO,Verified", vramMB >= 1024 && vramMB <= 65536);
	return true;
}

// UNI: the card profile the PCI ID chose (probe) must match what the card's own discovery table says, or the driver stays
// read-only. A proven profile (Navi 48) then continues exactly as 0.0.969; an unproven one (Navi 44) continues only up to the
// stage the tester allows with boot-arg navi48-n44=<stage> (1..17, the navi48-stage numbering; 5 = PSP SOS).
namespace { uint32_t gUnprovenStageCap = ~0u; }   // ~0 = no cap (proven card)
namespace { bool nb_nvram_on(); }   // Defined with nativeBoot() below (the latched NVRAM navi48-nativeboot)
bool Navi48Bringup::cardConfirmed() {
	const amdgpu::CardProfile &c = amdgpu::card();
	IpDiscovery::IpEntry gc = {}, mp0 = {}, mp1 = {}, sd = {};
	const bool hGc = ipDiscovery.findIp(IpDiscovery::HwGc, 0, gc), hP = ipDiscovery.findIp(IpDiscovery::HwMp0, 0, mp0);
	const bool hS = ipDiscovery.findIp(IpDiscovery::HwMp1, 0, mp1), hD = ipDiscovery.findIp(IpDiscovery::HwSdma0, 0, sd);
	const bool match = hGc && hP && hS && hD && amdgpu::card_ver_is(c.gc, gc.major, gc.minor, gc.revision) &&
	                   amdgpu::card_ver_is(c.psp, mp0.major, mp0.minor, mp0.revision) && amdgpu::card_ver_is(c.smu, mp1.major, mp1.minor, mp1.revision) &&
	                   amdgpu::card_ver_is(c.sdma, sd.major, sd.minor, sd.revision);
	uint32_t allow = 0;
	const char *allowFrom = "";
	if (!c.proven) {   // 974: the tester's step comes from the boot-arg, else from NVRAM navi48-n44 (written by RDNA4 Settings; OpenCore's
	                   // "Reset NVRAM" clears it = back to the read-only survey, the way out of a step that hangs)
		if (PE_parse_boot_argn("navi48-n44", &allow, sizeof(allow))) allowFrom = " (boot-arg)";
		else {
			char t[8] = {};
			const size_t l = navi48_nvram_text("navi48-n44", t, sizeof(t) - 1);
			uint32_t v = 0; bool ok = l > 0 && l <= 2;
			for (size_t i = 0; ok && i < l; i++) { if (t[i] < '0' || t[i] > '9') ok = false; else v = v * 10u + static_cast<uint32_t>(t[i] - '0'); }
			if (ok) { allow = v; allowFrom = " (NVRAM)"; }
			else if (l) N48LOG("card: NVRAM navi48-n44 is not a step number 0..99: ignored");
		}
	}
	char s[240];
	snprintf(s, sizeof(s), "%s (%s): discovery GC %u.%u.%u PSP %u.%u.%u SMU %u.%u.%u SDMA %u.%u.%u -> %s%s", c.chip, c.gfx,
	         gc.major, gc.minor, gc.revision, mp0.major, mp0.minor, mp0.revision, mp1.major, mp1.minor, mp1.revision, sd.major, sd.minor, sd.revision,
	         !match ? "MISMATCH, read-only" : c.proven ? "proven profile" : allow ? "unproven profile, tester step allowed" : "unproven profile, read-only (navi48-n44 not set)",
	         allow ? allowFrom : "");
	N48LOG("card: %s", s);
	setProperty("Navi48,CardProfile", s);
	{   // UNI: the graphics layout from the card's own GC table (gfx_gpu_early_init uses it off Navi 48; Navi 48 only cross-checks)
		amdgpu::CardGcInfo gi = {};
		const size_t at = ipDiscovery.binaryOffset();
		if (onDieDisc && at < n48::kDiscTmrSize) amdgpu::card_parse_gc_info(onDieDisc + at, n48::kDiscTmrSize - at, gi);
		amdgpu::card_set_gc_info(gi);
		char g[96];
		if (gi.valid) snprintf(g, sizeof(g), "%u SE x %u SA x %u CU/SA = %u CU, %u RB/SE", gi.se, gi.sa_per_se, gi.cu_per_sa, gi.se * gi.sa_per_se * gi.cu_per_sa, gi.rb_per_se);
		else snprintf(g, sizeof(g), "no valid GC table");
		N48LOG("card: graphics layout from discovery: %s", g);
		setProperty("Navi48,GcLayout", g);
	}
	if (!match) return false;
	if (c.proven) return true;
	if (!allow) return false;
	gUnprovenStageCap = allow > 17u ? 17u : allow;
	setProperty("Navi48,UnprovenStageCap", static_cast<uint64_t>(gUnprovenStageCap), 32);
	// (981, rc4k) tester step 4 (desktop) = step 17 + the one-boot native-boot switch. Latched here, once, before any switch is read.
	if (gUnprovenStageCap == 17u && nb_nvram_on()) {
		__atomic_store_n(&amdgpu::gN48TesterDesktop, 1u, __ATOMIC_RELEASE);
		N48LOG("card: %s tester step 4 (desktop): NVRAM navi48-nativeboot=1 with navi48-n44=17: the native / Metal switches count as set for THIS boot only", c.chip);
		setProperty("Navi48,TesterDesktop", "armed for this boot");
	}
	return true;
}

bool Navi48Bringup::loadOnDieDiscovery() {
	if (!rmmio || vramMB == 0) return false;
	onDieDisc = static_cast<uint8_t *>(IOMalloc(n48::kDiscTmrSize));
	if (!onDieDisc) return false;
	uint64_t pos = (static_cast<uint64_t>(vramMB) << 20) - n48::kDiscTmrOffset;
	uint32_t *dw = reinterpret_cast<uint32_t *>(onDieDisc);
	for (uint32_t i = 0; i < n48::kDiscTmrSize / 4; i++) dw[i] = vramRead32(pos + 4ULL * i);
	N48LOG("discovery: on-die TMR at vram+0x%llx, first dwords %08x %08x", pos, dw[0], dw[1]);
	if (!ipDiscovery.init(onDieDisc, n48::kDiscTmrSize)) {
		N48LOG("discovery: on-die TMR did not validate");
		IOFree(onDieDisc, n48::kDiscTmrSize); onDieDisc = nullptr;
		return false;
	}
	N48LOG("discovery: on-die binary valid, %u IPs", ipDiscovery.ipCount());
	setProperty("Discovery,Source", "on-die TMR");
	setProperty("Discovery,IPCount", static_cast<uint64_t>(ipDiscovery.ipCount()), 16);
	return true;
}

void Navi48Bringup::surveyIPs() {
	struct { uint16_t id; const char *name; } kWanted[] = {
		{ IpDiscovery::HwGc, "GC" }, { IpDiscovery::HwMmhub, "MMHUB" }, { IpDiscovery::HwMp0, "PSP" },
		{ IpDiscovery::HwMp1, "SMU" }, { IpDiscovery::HwSdma0, "SDMA" }, { IpDiscovery::HwOsssys, "IH" },
		{ IpDiscovery::HwNbif, "NBIF" }, { IpDiscovery::HwDmu, "DCN" }, { IpDiscovery::HwHdp, "HDP" },
		{ IpDiscovery::HwUmc, "UMC" },
	};
	for (auto &w : kWanted) {
		IpDiscovery::IpEntry ip;
		if (!ipDiscovery.findIp(w.id, 0, ip)) continue;
		N48LOG("ip: %-5s v%u.%u.%u  (%u segment base%s)", w.name, ip.major, ip.minor, ip.revision,
		       ip.numBases, ip.numBases == 1 ? "" : "s");
		char key[32], ver[16];
		snprintf(key, sizeof(key), "IP,%s", w.name);
		snprintf(ver, sizeof(ver), "%u.%u.%u", ip.major, ip.minor, ip.revision);
		setProperty(key, ver);
	}
}

void Navi48Bringup::surveyPSP() {
	uint32_t boot = regReadIp(IpDiscovery::HwMp0, 0, 0, n48::kPspC2PMsg35);
	uint32_t sol  = regReadIp(IpDiscovery::HwMp0, 0, 0, n48::kPspC2PMsg81);
	uint32_t ring = regReadIp(IpDiscovery::HwMp0, 0, 0, n48::kPspC2PMsg64);
	N48LOG("psp: boot=0x%08x sos=0x%08x ring64=0x%08x  [bootloader %s, sOS %s, C2PMSG_64 resp-flag %s]",
	       boot, sol, ring, (boot & n48::kPspBootReadyBit) ? "READY" : "not-ready",
	       sol ? "ALIVE" : "down", (ring & n48::kPspRespFlagBit) ? "set" : "clear");
	if (sol && sol != 0xFFFFFFFF) {
		uint32_t v58 = regReadIp(IpDiscovery::HwMp0, 0, 0, n48::kPspFwVer58);
		uint32_t v59 = regReadIp(IpDiscovery::HwMp0, 0, 0, n48::kPspFwVer59);
		N48LOG("psp: sOS alive: C2PMSG_81=0x%08x C2PMSG_58=0x%08x C2PMSG_59=0x%08x", sol, v58, v59);
		setProperty("PSP,SOSSignOfLife", static_cast<uint64_t>(sol), 32);
		setProperty("PSP,Alive", true);
	}
}

void Navi48Bringup::surveySMU() {
	uint32_t on = 0;
	if (!PE_parse_boot_argn("navi48-smu", &on, sizeof(on)) || on == 0) return;
	uint32_t regMsg, regParam, regResp;
	if (!ipDiscovery.regByteOffset(IpDiscovery::HwMp1, 0, n48::kSmuSeg, n48::kSmuMsgDword,   regMsg)   ||
	    !ipDiscovery.regByteOffset(IpDiscovery::HwMp1, 0, n48::kSmuSeg, n48::kSmuParamDword, regParam) ||
	    !ipDiscovery.regByteOffset(IpDiscovery::HwMp1, 0, n48::kSmuSeg, n48::kSmuRespDword,  regResp)) {
		N48LOG("smu: MP1 mailbox not in discovery table"); return;
	}
	if (regMsg + 4 > rmmioSize || regParam + 4 > rmmioSize || regResp + 4 > rmmioSize) return;
	auto send = [&](uint32_t msgId, uint32_t param, uint32_t *ret) -> uint32_t {
		rmmio[regResp / 4] = 0; rmmio[regParam / 4] = param; rmmio[regMsg / 4] = msgId;
		uint32_t resp = 0;
		for (int i = 0; i < 500; i++) { resp = rmmio[regResp / 4]; if (resp) break; IOSleep(1); }
		if (ret) *ret = rmmio[regParam / 4];
		return resp;
	};
	uint32_t ret = 0;
	if (send(n48::kSmuMsgTestMessage, 0xC0FFEE, &ret) != n48::kSmuRespOK) { N48LOG("smu: TestMessage not acked"); return; }
	N48LOG("smu: PING OK (ret=0x%08x)", ret);
	if (send(n48::kSmuMsgGetSmuVersion, 0, &ret) == n48::kSmuRespOK) {
		N48LOG("smu: PMFW version %u.%u.%u", (ret >> 16) & 0xff, (ret >> 8) & 0xff, ret & 0xff);
		setProperty("SMU,FirmwareVersion", static_cast<uint64_t>(ret), 32);
	}
	setProperty("SMU,Verified", true);
}

// ---------------------------------------------------------------------------
// navi48-psp=1 — FIRST WRITING STAGE: PSP bootloader chain -> SOS alive
// ---------------------------------------------------------------------------

void Navi48Bringup::stagePSP() {
	uint32_t on = 0;
	if (!PE_parse_boot_argn("navi48-psp", &on, sizeof(on)) || on == 0) on = targetStage >= 5;
	if (on && gUnprovenStageCap < 5u) { N48LOG("psp-stage: navi48-psp ignored: navi48-n44=%u stops before the PSP on %s", gUnprovenStageCap, amdgpu::card().chip); on = 0; }
	if (!on) return;
	N48LOG("psp-stage: requested (navi48-psp=1) — this stage WRITES to VRAM and the PSP mailbox");
	setProperty("PSP,Stage", "requested");

	if (!mapVramAperture())        { N48LOG("psp-stage: no usable BAR0 aperture; aborting"); setProperty("PSP,Stage", "no-bar0"); return; }
	captureBootFramebuffer();      // best effort; chooseVramBase() copes if unknown
	if (!chooseVramBase())         { dropBar0(); setProperty("PSP,Stage", "no-vram-region"); return; }
	if (!finishVramPlan())         { dropBar0(); N48LOG("psp-stage: BAR0 plan refused with the console located; aborting (BAR0 unmapped: the no-BAR0 state)"); setProperty("PSP,Stage", "no-bar0"); return; }
	if (!apertureCheckWindow())    { dropBar0(); N48LOG("psp-stage: aperture check failed — BAR0 offsets are not VRAM offsets here; refusing (BAR0 unmapped: the no-BAR0 state)"); setProperty("PSP,Stage", "aperture-mismatch"); return; }
	writeCombineSetup();

	HwBridge hw(this);
	n48::PspLoader psp(hw);
	const amdgpu::FwBlob *sosBlob = amdgpu::fw_get(amdgpu::FwId::PSP_SOS);   // UNI: the card's own set (Navi 48 = fw_psp_14_0_3_sos, as before)
	if (!sosBlob || !sosBlob->data || !sosBlob->size) {
		N48LOG("psp-stage: no PSP firmware for %s in this build (firmware/%s.bin absent); aborting", amdgpu::card().chip, sosBlob ? sosBlob->name : "?");
		setProperty("PSP,Stage", "no-firmware"); return;
	}
	if (!psp.parseContainer(sosBlob->data, sosBlob->size)) {
		N48LOG("psp-stage: embedded container failed to parse; aborting"); setProperty("PSP,Stage", "bad-container"); return;
	}
	setProperty("PSP,ContainerSOSVersion", static_cast<uint64_t>(psp.sosVersion()), 32);
	if (!psp.setFwPriOffset(vramBase)) { setProperty("PSP,Stage", "bad-fwpri"); return; }
	if (!psp.preflight()) { N48LOG("psp-stage: preflight refused; nothing sent to the PSP"); setProperty("PSP,Stage", "preflight-refused"); return; }
	setProperty("PSP,VramMCBase", psp.mcBase(), 64);
	setProperty("PSP,FwPriMC", psp.fwPriMC(), 64);

// VCN45-BEGIN
	bool ok=false;
	{ n48psp::Guard pspOwner;
	  if(!pspOwner.held)return;
	  ok=psp.runChain();
	  if(!ok)n48psp::poison();
	}
#if 0
// VCN45-END
	const bool ok = psp.runChain();
// VCN45-BEGIN
#endif
// VCN45-END
	setProperty("PSP,Stage", ok ? "sos-alive" : "chain-failed");
	setProperty("PSP,LastStep", psp.lastStep());
	setProperty("PSP,LastStatus", static_cast<uint64_t>(psp.lastBootloaderStatus()), 32);
	if (ok) N48LOG("psp-stage: SUCCESS — SOS alive (sign-of-life 0x%08x)", psp.lastBootloaderStatus());
	else    N48LOG("psp-stage: FAILED at step %s, bootloader status 0x%08x", psp.lastStep(), psp.lastBootloaderStatus());
	surveyPSP();   // record the live state either way
	if (ok && targetStage > 5) {
		if (buildDeviceContext()) { dev.psoCAlive = true; runStages(targetStage); }
	}
}

// roadmap-4k160 841 (C2, "virtual port"; amd/n48_portswap_pure.h): which DisplayPort connector did the firmware light? Read ONCE
// here, with the raw accessor, from the boot state: the enabled DisplayPort back ends (DIG0..2) and their hot-plug lines. Connector 1
// (the layout every engine was qualified on) or anything unclear (none / two lit, hot-plug low, no DMU entry) leaves the exchange OFF.
// Off as well with boot-arg navi48-port=1 (any other value is ignored: the connector is measured, never taken from an argument) and in
// a safe boot. Reads only.
extern "C" void dcn41_dmub_set_port(uint32_t connector);
namespace amdgpu { PortSwapState gPortSwap { 0u, n48port::kHome, 0u, 0u, 0u, 0u, n48port::kHome, n48port::kHome }; uint32_t gPortsIrregular = 0u; }
namespace amdgpu { uint32_t gMainHdmiDdc = 0xffffffffu; }      // The single definition (see amd/amdgpu_regs.h)
static uint32_t gBootBeLit = 0u;      // Bit i = DIGi's back end was enabled when this driver started (i = 0..2; 0.1.130: and 3); read once in resolvePortSwap
static bool gPortExchangeForcedOff = false;      // Boot-arg navi48-port=1 or a safe boot: no exchange of any kind   // the single definition (see amd/amdgpu_regs.h)
namespace amdgpu { volatile uint32_t gN48NoHwAccess = 0u; }
namespace amdgpu { volatile uint32_t gN48MmioWatch = 0u; volatile uint64_t gN48MmioSlot[64] = {}; }      // 10 Dec 2026: the register-access watch of the black box (amd/amdgpu_regs.h)
namespace amdgpu { volatile uint32_t gN48TesterDesktop = 0u; }   // (981) see amd/card_profile.h   // 0.0.977 / 0.0.982: the single definition (see amd/amdgpu_regs.h)

void Navi48Bringup::resolvePortSwap() {
	IpDiscovery::IpEntry e {};
	if (!ipDiscovery.findIp(IpDiscovery::HwDmu, 0, e) || e.numBases < 3) { N48LOG("port: no DMU entry in discovery; the connector exchange stays OFF"); return; }
	const uint32_t seg1 = e.bases[1], seg2 = e.bases[2];
	uint32_t be[n48port::kDpConnectors], hpd[n48port::kDpConnectors], cntl[n48port::kDpConnectors];
	for (uint32_t i = 0; i < n48port::kDpConnectors; ++i) {
		be[i]   = regRead32((seg2 + n48port::kDigBeEn0 + n48port::kEncStride * i) * 4u);
		cntl[i] = regRead32((seg2 + n48port::kDigBeCntl0 + n48port::kEncStride * i) * 4u);
		hpd[i]  = regRead32((seg2 + n48port::kHpdStatus0 + 8u * i) * 4u);
	}
	const uint32_t found = n48port::discover(be, hpd);
	// DIG3's back end too (the fourth transmitter, PHY D: the reference card's HDMI connector), read only; not part of the exchange
	const uint32_t be3 = regRead32((seg2 + n48port::kDigBeEn0 + n48port::kEncStride * 3u) * 4u);
	for (uint32_t i = 0; i < 4u; ++i) { const uint32_t v = i < n48port::kDpConnectors ? be[i] : be3; if (v != 0xffffffffu && (v & 1u)) gBootBeLit |= 1u << i; }
	uint32_t arg = 0u, safe = 0u;
	const bool forcedHome = PE_parse_boot_argn("navi48-port", &arg, sizeof(arg)) && arg == n48port::kHome;
	const bool safeBoot = PE_parse_boot_argn("-x", &safe, sizeof(safe));
	const bool on = n48port::active(found) && !forcedHome && !safeBoot;
	N48LOG("port: DisplayPort back ends enabled %u/%u/%u (BE_CNTL %08x %08x %08x; DIG3 %08x), hot-plug %08x %08x %08x -> monitor on connector %u; exchange 1<->%u %s%s%s",
	       be[0] & 1u, be[1] & 1u, be[2] & 1u, cntl[0], cntl[1], cntl[2], be3, hpd[0], hpd[1], hpd[2], found, found,
	       on ? "ON" : "off", forcedHome ? " (boot-arg navi48-port=1)" : "", safeBoot ? " (safe boot)" : "");
	setProperty("Navi48,DpConnector", static_cast<uint64_t>(found), 32);
	setProperty("Navi48,DpConnectorExchange", on ? kOSBooleanTrue : kOSBooleanFalse);
	gPortExchangeForcedOff = forcedHome || safeBoot;
	// 10 Dec 2026 (877 again, proven on the card 07:54): the live move of the main display needs the card's segments ALSO in a boot whose monitor
	// sits on the home connector (exchange off): 08:00 the move 1 -> 2 was refused as "layout" for exactly that (the segments were 0). The
	// accessors read these four words only while the exchange is on, so setting them changes nothing until a move flips it. Not when the
	// exchange is forced off (boot-arg navi48-port=1, safe boot): then the move stays refused.
	if (!on) {
		if (!gPortExchangeForcedOff) { amdgpu::gPortSwap.seg1 = seg1; amdgpu::gPortSwap.seg2 = seg2; amdgpu::gPortSwap.lo = seg1 + n48port::kWindowLo1; amdgpu::gPortSwap.hi = seg2 + n48port::kWindowHi2; }
		return;
	}
	amdgpu::gPortSwap.port = found; amdgpu::gPortSwap.edidPort = found; amdgpu::gPortSwap.aux = found; amdgpu::gPortSwap.seg1 = seg1; amdgpu::gPortSwap.seg2 = seg2;
	amdgpu::gPortSwap.lo = seg1 + n48port::kWindowLo1; amdgpu::gPortSwap.hi = seg2 + n48port::kWindowHi2;
	dcn41_dmub_set_port(found);
	__atomic_store_n(&amdgpu::gPortSwap.on, 1u, __ATOMIC_RELEASE);
}

// ---------------------------------------------------------------------------
// Compat layer for the ported mac-amdgpu modules (src/amd/*)
// ---------------------------------------------------------------------------

// REVIEW 959-BEGIN: PCIe link power management (ASPM) of the card and of the bridges above it (the switch's two ports and the
// root port). WHY (17 Nov 2026): VCN work on ~4K pictures (12 MB read from system memory per frame) runs 2 - 6 times slower
// whenever the card had a few milliseconds without graphics traffic; FCLK, UCLK and the link SPEED are not it (boot records).
// n48_pcie_describe: read-only (Link Control / Link Status of each hop). n48_pcie_aspm_off: clears the two ASPM enable bits of
// Link Control on each hop, endpoint first (NVRAM navi48-noaspm=1, one boot per arming). Only virtual IOPCIDevice calls.
static unsigned n48_pcie_hops(IOPCIDevice *pci, IOPCIDevice *out[4], UInt8 cap[4]) {
	unsigned n = 0;
	IORegistryEntry *e = pci;
	for (unsigned depth = 0; e && n < 4 && depth < 12; depth++) {
		if (IOPCIDevice *d = OSDynamicCast(IOPCIDevice, e)) {
			UInt8 off = 0;
			if (d->findPCICapability(kIOPCIPCIExpressCapability, &off) && off >= 0x40) { out[n] = d; cap[n] = off; n++; }
		}
		e = e->getParentEntry(gIOServicePlane);
	}
	return n;
}
static void n48_pcie_describe(IOPCIDevice *pci, char *text, size_t bytes) {
	IOPCIDevice *hop[4] = {}; UInt8 cap[4] = {};
	const unsigned n = pci ? n48_pcie_hops(pci, hop, cap) : 0;
	size_t used = 0;
	if (bytes) text[0] = 0;
	for (unsigned i = 0; i < n && used + 48 < bytes; i++) {
		const unsigned ctl = hop[i]->configRead16(static_cast<UInt8>(cap[i] + 0x10)), sta = hop[i]->configRead16(static_cast<UInt8>(cap[i] + 0x12));
		used += static_cast<size_t>(snprintf(text + used, bytes - used, "%s%s ctl %#06x (ASPM %s) sta %#06x", i ? "; " : "", hop[i]->getName(), ctl,
		                                     (ctl & 3u) == 0u ? "off" : (ctl & 3u) == 1u ? "L0s" : (ctl & 3u) == 2u ? "L1" : "L0s+L1", sta));
	}
	if (!n && bytes) snprintf(text, bytes, "no PCI Express capability found");
}
static unsigned n48_pcie_aspm_off(IOPCIDevice *pci) {
	IOPCIDevice *hop[4] = {}; UInt8 cap[4] = {};
	const unsigned n = pci ? n48_pcie_hops(pci, hop, cap) : 0;
	unsigned changed = 0;
	for (unsigned i = 0; i < n; i++) {      // endpoint first, then each port above it
		const UInt16 ctl = hop[i]->configRead16(static_cast<UInt8>(cap[i] + 0x10));
		// the VIRTUAL write (address space + offset): the short form is an inline over extendedConfigWrite16, a symbol this driver does not import
		if (ctl & 3u) { hop[i]->configWrite16(hop[i]->space, static_cast<UInt8>(cap[i] + 0x10), static_cast<UInt16>(ctl & ~3u)); changed++; }
	}
	return changed;
}
// REVIEW 959-END

bool Navi48Bringup::buildDeviceContext() {
	// Stages >= 6 DMA into system memory (IH ring, GART-mapped buffers, MES
	// queues): the PCI nub must be a bus master. Memory space is already on.
	pciDevice->setBusMasterEnable(true);
	N48LOG("dev: PCI command 0x%04x (bus master %s)", pciDevice->configRead16(kIOPCIConfigCommand),
	       (pciDevice->configRead16(kIOPCIConfigCommand) & 0x4) ? "ON" : "off");
	dev.rmmio = rmmio; dev.rmmioSize = rmmioSize;
	dev.bar0 = bar0; dev.bar0Size = bar0Size; dev.bar0Phys = bar0Phys;
	dev.vramSizeBytes = static_cast<uint64_t>(vramMB) << 20;
	dev.vramBase  = vramBase;
	dev.vramLimit = bar0Limit;   // (ReBAR item 3) n48rebar::plan_bar0's clamp (== bar0Size at a 256 MiB BAR0); finishVramPlan has run (stagePSP)
	uint32_t fbBase = regReadIp(IpDiscovery::HwMmhub, 0, 0, 0x0554);
	if (fbBase == 0xFFFFFFFF) { N48LOG("dev: cannot read FB_LOCATION_BASE"); return false; }
	dev.vramMcBase = static_cast<uint64_t>(fbBase & 0x00FFFFFF) << 24;
	if (!amdgpu::fill_ip_base_table(ipDiscovery, dev.ip)) { N48LOG("dev: IP base table incomplete"); return false; }
	N48LOG("dev: context ready — MC base 0x%llx, region vram+[0x%llx, 0x%llx), GC base 0x%x MP0 base 0x%x MMHUB base 0x%x",
	       dev.vramMcBase, dev.vramBase, dev.vramLimit, dev.ip.get(amdgpu::IPBlock::GC),
	       dev.ip.get(amdgpu::IPBlock::MP0), dev.ip.get(amdgpu::IPBlock::MMHUB));
	return true;
}

amdgpu::BringupContext gBringup;   // one ladder per boot; constructed at kext load

// ---- 0.0.977 (re-created in 0.0.982 from the 0.0.981 binary): the final reset ----------------------------------------------------
// macOS never resets a PCI card at restart. A second start without a power cycle then finds the card as this driver left it
// (security OS alive, engines running) and the screen stays black. Linux amdgpu resets the card when it shuts down; this does the
// same reset (SMU debug mailbox: parameter 0, message 2 = Mode1Reset, response 0) from the system's power-off / restart notice.
// Order, as in 0.0.981: once per boot; only when the ladder went past the PSP (stage > 4: otherwise this driver changed nothing);
// the five registers must be inside the mapping; the security OS must be alive (C2PMSG_81); interrupts off; the PCI header is saved,
// bus mastering is switched off, the reset is sent and every later register access of the driver is fenced (gN48NoHwAccess); one
// second later the BARs and the interrupt line are written back (the reset clears them) with bus mastering still off.
namespace {
constexpr uint32_t kMp1DebugParam = 0x0075u;   // regMP1_SMN_C2PMSG_53, BASE_IDX 1
constexpr uint32_t kMp1DebugMsg   = 0x008bu;   // regMP1_SMN_C2PMSG_75, BASE_IDX 1
constexpr uint32_t kMp1DebugResp  = 0x0076u;   // regMP1_SMN_C2PMSG_54, BASE_IDX 1
constexpr uint32_t kDebugMsgMode1Reset = 2u;   // DEBUGSMC_MSG_Mode1Reset
constexpr uint32_t kFinalResetWaitMs = 1000u;
}
void Navi48Bringup::finalReset(const char *why) {
	uint32_t expected = 0u;
	if (!__atomic_compare_exchange_n(&finalResetDone, &expected, 1u, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) return;
	if (!finalResetOn) return;
	const uint32_t reached = static_cast<uint32_t>(gBringup.reached);
	if (reached <= static_cast<uint32_t>(amdgpu::BringupStage::PSPInit)) {
		N48LOG("final-reset: skipped (%s): the ladder stopped at stage %u, this driver did not change the card", why, reached);
		return;
	}
	volatile uint32_t *mm = dev.rmmio;
	const uint32_t mp1 = dev.ip.getBase(amdgpu::IPBlock::MP1, 1), mp0 = dev.ip.get(amdgpu::IPBlock::MP0);
	if (!pciDevice || !mm || mp1 == 0u || mp1 == 0xFFFFFFFFu || mp0 == 0u || mp0 == 0xFFFFFFFFu) {
		N48LOG("final-reset: skipped (%s): registers not mapped or MP0 / MP1 not resolved", why);
		return;
	}
	const uint32_t regs[5] = { mp1 + kMp1DebugParam, mp1 + kMp1DebugMsg, mp1 + kMp1DebugResp,
	                           mp0 + amdgpu::MP0Regs::C2PMSG_35, mp0 + amdgpu::MP0Regs::C2PMSG_81 };
	for (uint32_t i = 0; i < 5u; i++) {
		if (static_cast<size_t>(regs[i]) * 4 + 4 > dev.rmmioSize) {
			N48LOG("final-reset: skipped (%s): register %#x is outside the mapping", why, regs[i]);
			return;
		}
	}
	const uint32_t c35 = mm[regs[3]], c81 = mm[regs[4]];
	if (c81 == 0u || c81 == 0xFFFFFFFFu) {
		N48LOG("final-reset: skipped (%s): the security OS is not running (C2PMSG_81 %#x, C2PMSG_35 %#x): nothing to reset", why, c81, c35);
		return;
	}
	if (intSource) intSource->disable();
	uint32_t cfg[16];
	for (uint32_t i = 0; i < 16u; i++) cfg[i] = pciDevice->extendedConfigRead32(i * 4u);
	const uint16_t cmd = static_cast<uint16_t>(cfg[1] & 0xFFFBu);        // command register with bus mastering off
	pciDevice->extendedConfigWrite16(kIOPCIConfigCommand, cmd);
	mm[regs[0]] = 0u;
	mm[regs[1]] = kDebugMsgMode1Reset;
	mm[regs[2]] = 0u;
	(void)__atomic_exchange_n(&amdgpu::gN48NoHwAccess, 1u, __ATOMIC_SEQ_CST);
	for (uint32_t i = 0; i < kFinalResetWaitMs; i++) IODelay(1000);
	for (uint32_t off = kIOPCIConfigBaseAddress0; off < 0x28u; off += 4u) pciDevice->extendedConfigWrite32(off, cfg[off / 4u]);
	pciDevice->extendedConfigWrite32(kIOPCIConfigInterruptLine, cfg[15]);
	pciDevice->extendedConfigWrite16(kIOPCIConfigCommand, cmd);
	const uint32_t a35 = mm[regs[3]], a81 = mm[regs[4]];
	const char *verdict =
	    (a35 == 0xFFFFFFFFu && a81 == 0xFFFFFFFFu) ? "registers unreadable after the reset (expected in a VM: the host owns the real BARs)" :
	    a81 != 0u ? "NOT RESET: the security OS still reports in" :
	    (a35 & 0x80000000u) ? "POWER-ON STATE: bootloader ready, security OS down" : "security OS down, bootloader not ready yet";
	N48LOG("final-reset: (%s) mode-1 reset sent. before: C2PMSG_35 %#x C2PMSG_81 %#x; after %u ms: C2PMSG_35 %#x C2PMSG_81 %#x -> %s",
	       why, c35, c81, kFinalResetWaitMs, a35, a81, verdict);
}
// ---- 0.0.989: power-off quiesce -------------------------------------------------------------------------------------------------
// The functions whose PME could wake the board from S5: every IOPCIDevice under the card's switch downstream port (VGA + HDMI audio)
// and each port above the card (SWDS, SWUS, the root port). PMCSR = PM capability + 4: bit 8 PME_En, bit 15 PME_Status (write 1 clears).
static unsigned n48_pme_targets(IOPCIDevice *pci, IOPCIDevice *out[8]) {
	unsigned n = 0;
	if (!pci) return 0;
	IORegistryEntry *parent = pci->getParentEntry(gIOServicePlane);
	if (parent) {      // the card's functions: siblings under the same bridge
		if (OSIterator *it = parent->getChildIterator(gIOServicePlane)) {
			while (OSObject *o = it->getNextObject()) if (IOPCIDevice *d = OSDynamicCast(IOPCIDevice, o)) if (n < 4) out[n++] = d;
			it->release();
		}
	}
	bool self = false; for (unsigned i = 0; i < n; i++) if (out[i] == pci) self = true;
	if (!self && n < 8) out[n++] = pci;
	unsigned ports = 0;
	for (IORegistryEntry *e = parent; e && n < 8 && ports < 3; e = e->getParentEntry(gIOServicePlane))
		if (IOPCIDevice *d = OSDynamicCast(IOPCIDevice, e)) { out[n++] = d; ports++; }
	return n;
}
static void n48_pme_describe(IOPCIDevice *pci, char *text, size_t bytes) {
	IOPCIDevice *t[8] = {}; const unsigned n = n48_pme_targets(pci, t); size_t used = 0;
	if (bytes) text[0] = 0;
	for (unsigned i = 0; i < n && used + 40 < bytes; i++) {
		UInt8 off = 0;
		if (!t[i]->findPCICapability(kIOPCIPowerManagementCapability, &off) || !n48xhci::pm_cap_off_valid(off)) {
			used += static_cast<size_t>(snprintf(text + used, bytes - used, "%s%s no-PM", i ? "; " : "", t[i]->getName())); continue;
		}
		const unsigned cs = t[i]->configRead16(static_cast<UInt8>(off + 4));
		used += static_cast<size_t>(snprintf(text + used, bytes - used, "%s%s %#06x%s%s", i ? "; " : "", t[i]->getName(), cs,
		                                     (cs & 0x0100u) ? " EN" : "", (cs & 0x8000u) ? " ST" : ""));
	}
	if (!n && bytes) snprintf(text, bytes, "no PCI device");
}
static unsigned n48_pme_off(IOPCIDevice *pci) {
	IOPCIDevice *t[8] = {}; const unsigned n = n48_pme_targets(pci, t); unsigned changed = 0;
	for (unsigned i = 0; i < n; i++) {
		UInt8 off = 0;
		if (!t[i]->findPCICapability(kIOPCIPowerManagementCapability, &off) || !n48xhci::pm_cap_off_valid(off)) continue;
		const UInt16 cs = t[i]->configRead16(static_cast<UInt8>(off + 4));
		if (cs == 0xFFFFu || !(cs & 0x8100u)) continue;
		// PME_En off, PME_Status cleared (RW1C), power state and the rest unchanged; the VIRTUAL write (see n48_pcie_aspm_off)
		t[i]->configWrite16(t[i]->space, static_cast<UInt8>(off + 4), static_cast<UInt16>((cs & ~0x0100u) | 0x8000u));
		changed++;
	}
	return changed;
}
// At power off / restart the SMU unload (DisableAllSmuFeatures + PrepareMp1ForUnload) or the final reset ran while the
// displays still scanned out video memory: memory refresh / clocks went away under a live scanout (and on 4K DSC / HDR monitors,
// DPG black under active DSC/HDR packets caused two link-loss garbage flashes before dark). Blank DP streams cleanly at VBLANK,
// disable DSC/PPS/HDR packets and DP PHY transmitters first (n48dcn::shutdownBlankDisplays), falling back to DPG solid black if
// the display layer was never armed. navi48-offblank=0 turns it off.
void Navi48Bringup::shutdownBlank(const char *why, bool powerOff) {
	uint32_t expected = 0u;
	if (!__atomic_compare_exchange_n(&shutdownBlankDone, &expected, 1u, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) return;
	uint32_t on = 1u; PE_parse_boot_argn("navi48-offblank", &on, sizeof on);
	if (!on) { N48LOG("shutdown-blank (%s): off (navi48-offblank=0)", why); return; }
	if (!dev.rmmio || amdgpu::gN48NoHwAccess || static_cast<size_t>(0x34c0u + 0x1854u + 0x5au * 3u + 7u) * 4u + 4u > dev.rmmioSize) {
		N48LOG("shutdown-blank (%s): skipped (registers not mapped or fenced)", why);
		return;
	}
	if (n48dcn::shutdownBlankDisplays(why, powerOff)) return;
	constexpr uint32_t kSeg2 = 0x34c0u, kDpg0 = 0x1854u, kDpgStride = 0x5au;   // DPGn_DPG_CONTROL; COLOUR_R/G/B +3/+4/+5, STATUS +7
	uint32_t ctlBefore[4] = {}, live = 0u;
	for (uint32_t n = 0; n < 4u; n++) {
		const uint32_t b = kSeg2 + kDpg0 + kDpgStride * n;
		ctlBefore[n] = amdgpu::RREG32(dev, b);
		if (ctlBefore[n] == 0xFFFFFFFFu) continue;
		amdgpu::WREG32(dev, b + 5u, 0u); amdgpu::WREG32(dev, b + 4u, 0u); amdgpu::WREG32(dev, b + 3u, 0u);
		amdgpu::WREG32(dev, b, (ctlBefore[n] & ~0x71u) | 0x41u);
		if (amdgpu::RREG32(dev, kSeg2 + 0x1b43u + 0x80u * n) & 0x1u) live |= 1u << n;   // OTGn running (information only)
	}
	unsigned waited = 0u;
	for (; waited < 50u; waited++) {
		bool pending = false;
		for (uint32_t n = 0; n < 4u; n++) if (amdgpu::RREG32(dev, kSeg2 + kDpg0 + kDpgStride * n + 7u) & 0x1u) pending = true;
		if (!pending) break;
		IODelay(1000);
	}
	N48LOG("shutdown-blank (%s): pattern generators 0-3 solid black (DPG_CONTROL before %#x %#x %#x %#x; OTG running mask %#x), %u ms",
	       why, ctlBefore[0], ctlBefore[1], ctlBefore[2], ctlBefore[3], live, waited);
}
void Navi48Bringup::powerOffQuiesce() {
	uint32_t expected = 0u;
	if (!__atomic_compare_exchange_n(&powerOffDone, &expected, 1u, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST)) return;
	uint32_t mode = 1u; PE_parse_boot_argn("navi48-poweroff", &mode, sizeof mode);
	if (!mode) { N48LOG("power-off: quiesce off (navi48-poweroff=0)"); return; }
	char before[256]; n48_pme_describe(pciDevice, before, sizeof before);
	const unsigned pme = n48_pme_off(pciDevice);
	kern_return_t k1 = kIOReturnUnsupported, k2 = kIOReturnUnsupported;
	const char *smu = "not asked (navi48-poweroff=2)";
	if (mode != 2u) {
		if (static_cast<uint32_t>(gBringup.reached) <= static_cast<uint32_t>(amdgpu::BringupStage::PSPInit) || !dev.smuOnline) smu = "skipped (SMU not online)";
		else if (amdgpu::gN48NoHwAccess) smu = "skipped (register access fenced)";
		else {
			amdgpu::SmuTrySeq seq;      // never wait at power off for a sender that holds the mailbox
			if (!seq.held) smu = "skipped (SMU mailbox busy)";
			else {
				if (intSource) intSource->disable();
				// Linux order: smu_smc_hw_cleanup (features off), then the SMC block's mp1 state (smu_v14_0_2_set_mp1_state: UNLOAD)
				k1 = amdgpu::smu_send_msg(dev, amdgpu::PPSMC::DisableAllSmuFeatures);
				k2 = amdgpu::smu_send_msg_with_param(dev, amdgpu::PPSMC::PrepareMp1ForUnload, 0u, nullptr);
				(void)__atomic_exchange_n(&amdgpu::gN48NoHwAccess, 1u, __ATOMIC_SEQ_CST);   // nothing of this driver touches the card after the unload
				smu = "sent";
			}
		}
	}
	N48LOG("power-off: PME before [%s], %u cleared; SMU %s (DisableAllSmuFeatures kr %#x, PrepareMp1ForUnload kr %#x)",
	       before, pme, smu, (unsigned)k1, (unsigned)k2);
}
// ---- 0.0.991: built-in boot-argument defaults ----------------------------------------------------------------------------------
// "Navi48,BootSwitches" = every switch of amd/n48_bootarg_defaults.h with the value this boot uses (from boot-args, else the default),
// "Navi48,BootDefaults" = whether the defaults are active. The desktop service checks its required switches against this list.
#include "amd/n48_bootarg_defaults.h"
bool n48_bootarg_defaults_on();
void Navi48Bringup::publishBootSwitches() {
	char text[1400]; size_t used = 0; text[0] = 0; unsigned fromDefault = 0;
	for (unsigned i = 0; i < n48bootarg::kNavi48DefaultCount && used + 48 < sizeof text; i++) {
		uint32_t v = 0;
		if (!PE_parse_boot_argn(n48bootarg::kNavi48Defaults[i].name, &v, sizeof(v))) continue;
		used += static_cast<size_t>(snprintf(text + used, sizeof text - used, "%s%s=%u", used ? " " : "", n48bootarg::kNavi48Defaults[i].name, v));
	}
	for (unsigned i = 0; i < n48bootarg::kNavi48DefaultCount; i++) {
		uint32_t v = 0;
		// count the switches whose value came from the table: the kernel's own boot-args line does not name them
		const char *n = n48bootarg::kNavi48Defaults[i].name;
		if (PE_parse_boot_argn(n, &v, sizeof(v)) && !bootArgsLineHas(n)) fromDefault++;
	}
	setProperty("Navi48,BootSwitches", text);
	char st[96]; snprintf(st, sizeof st, "%s (%u of %u switches from the built-in table)", n48_bootarg_defaults_on() ? "on" : "off", fromDefault, n48bootarg::kNavi48DefaultCount);
	setProperty("Navi48,BootDefaults", st);
	N48LOG("boot-switch defaults: %s; switches: %s", st, text);
}
bool n48_boot_argn_real(const char *name, void *value, int size);
bool Navi48Bringup::bootArgsLineHas(const char *name) {
	uint64_t v = 0;      // the kernel's own parser on the real line: true only when the user / OpenCore wrote the switch
	return n48_boot_argn_real(name, &v, sizeof(v));
}

#include "Navi48BringupUsbQuiesce.inc"

IOReturn Navi48Bringup::finalResetPowerNotice(void *target, void *, UInt32 message, IOService *, void *, vm_size_t) {
	auto *self = static_cast<Navi48Bringup *>(target);
	// At POWER OFF the reset is not sent any more (unless navi48-final-reset=2). The card loses its power there, so the
	// next start finds it in its power-on state anyway; and on the RX 9070 XT of 20 Nov 2026 a "Shut Down" from the desktop ended in
	// the machine switching off and coming straight back on (the reset makes the card leave and re-enter the bus one second before
	// the platform goes to S5: a wake event for the board). A restart keeps the reset: without it the next start is black.
	if (message == kIOMessageSystemWillPowerOff || message == kIOMessageSystemWillRestart) {
		amdgpu::n1c_note_system_shutdown();
		self->shutdownBlank(message == kIOMessageSystemWillPowerOff ? "power off" : "restart", message == kIOMessageSystemWillPowerOff);
	}
	if (message == kIOMessageSystemWillPowerOff) {
		self->powerOffQuiesce();
		if (self->finalResetOn >= 2u) self->finalReset("power off");
		else N48LOG("final-reset: not sent at power off (the card loses its power; navi48-final-reset=2 sends it there too)");
		// Normal path runs usbQuiesce(0u) in N48ShutdownTail::systemWillShutdown (PMHaltWorker),
		// AFTER AppleUSBHostController::systemWillShutdown; only fall back here if usbTail failed to attach.
		if (!self->usbTail) self->usbQuiesce(0u);
	} else if (message == kIOMessageSystemWillRestart) self->finalReset("restart");
	else if (message == kIOMessageSystemHasPoweredOn && self->writeCombineOn) {   // XNU rewrote the PAT when the CPUs came back
		const uint32_t changed = n48wc::apply();
		N48LOG("write-combine: after wake: PAT entry 6 set to WC again on %u CPU(s) (%u still had it)", changed, n48wc::gAlready);
	}
	return kIOReturnSuccess;
}
void Navi48Bringup::finalResetTestFire(void *owner, void *) {
	static_cast<Navi48Bringup *>(owner)->finalReset("self-test (navi48-final-reset-test)");
}
void Navi48Bringup::armFinalReset() {
	uint32_t on = amdgpu::card().proven ? 1u : 0u, test = 0u;
	PE_parse_boot_argn("navi48-final-reset", &on, sizeof on);
	PE_parse_boot_argn("navi48-final-reset-test", &test, sizeof test);
	finalResetOn = on;
	// The notifier is registered in every case: the power-off quiesce needs it even when the final reset is off
	finalResetNotifier = registerPrioritySleepWakeInterest(finalResetPowerNotice, this, nullptr);
	{
		char pm[256]; n48_pme_describe(pciDevice, pm, sizeof pm);
		uint32_t mode = 1u; PE_parse_boot_argn("navi48-poweroff", &mode, sizeof mode);
		N48LOG("power-off: quiesce %s (navi48-poweroff=%u)%s; PME now: %s", mode == 0u ? "OFF" : mode == 2u ? "PME only" : "PME + SMU unload",
		       mode, finalResetNotifier ? "" : " - NO power notifier", pm);
		setProperty("Navi48,PowerOffPME", pm);
		setProperty("Navi48,PowerOff", !finalResetNotifier ? "not-armed" : mode == 0u ? "off" : mode == 2u ? "armed (PME only)" : "armed (PME + SMU unload)");
	}
	if (!on) {
		N48LOG("final-reset: off (%s): the card stays as it is at shutdown / restart",
		       amdgpu::card().proven ? "navi48-final-reset=0" : "unproven card; navi48-final-reset=1 turns it on");
		setProperty("Navi48,FinalReset", "off");
		return;
	}
	N48LOG("final-reset: %s for %s (SMU debug mailbox, mode-1 reset; ladder reached stage %u)",
	       finalResetNotifier ? "armed" : "NOT armed (no power notifier)", on >= 2u ? "restart and power off" : "restart only",
	       static_cast<uint32_t>(gBringup.reached));
	setProperty("Navi48,FinalReset", !finalResetNotifier ? "not-armed" : on >= 2u ? "armed (restart and power off)" : "armed (restart only)");
	if (test >= 1u && test <= 3600u) {      // seconds: the reset fires while the system keeps running (a test of the reset itself)
		finalResetTestCall = thread_call_allocate(finalResetTestFire, this);
		if (finalResetTestCall) {
			uint64_t deadline = 0;
			clock_interval_to_deadline(test, kSecondScale, &deadline);
			thread_call_enter_delayed(finalResetTestCall, deadline);
			N48LOG("final-reset: SELF-TEST in %u s (navi48-final-reset-test): the card is reset while the system keeps running", test);
		}
	}
}
// roadmap-4k160 856 (C3 M-B1): selector 34 with the allocator context of the plane's two buffers (Navi48UserClient.cpp).
struct Navi48Dp2Report;
uint32_t navi48_dp2_call(uint32_t op, uint64_t magic, struct Navi48Dp2Report *out) { return n48dcn::dp2(op, magic, out, &gBringup); }


IOService *gBringupPci { nullptr };      // our IOPCIDevice, for finding RDNA4FB under it
IOService *gBringupSelf { nullptr };     // Our Navi48Bringup service, the AGDC nub's provider
IOService *navi48_bringup_pci(void) { return gBringupPci; }
IOService *navi48_bringup_service(void) { return gBringupSelf; }
// (amd/native_disp.h) the display pipe's window onto the console buffer. No-ops (false) before start() published the service.
bool navi48_console_region(uint64_t *off, uint64_t *len, uint32_t *w, uint32_t *h, uint32_t *rowBytes) {
	return gBringupSelf && static_cast<Navi48Bringup *>(gBringupSelf)->consoleGeometry(off, len, w, h, rowBytes);
}
bool navi48_bar0_write_combined(void) {   // (W1) `pipe stat` flag bit 32; false before start() published the service
	return gBringupSelf && static_cast<Navi48Bringup *>(gBringupSelf)->bar0WriteCombined();
}
bool navi48_console_write(uint64_t consoleOff, const void *src, size_t len) {
	return gBringupSelf && static_cast<Navi48Bringup *>(gBringupSelf)->consoleWrite(consoleOff, src, len);
}

// Publish the option-B' (navi48-pdb0=1) result. `Navi48,PDB0` is a single
// sentence so `ioreg` alone answers "did the alias work"; `Navi48,PDB0Regs`
// carries the seven GFXHUB CONTEXT0 registers the design turns on. Both are
// absent entirely when the boot-arg is off, which is itself the answer.
static void publishPDB0On(IOService *svc, const amdgpu::BringupContext &ctx) {
	const amdgpu::PDB0SelfTest &t = ctx.pdb0Test;
	if (!ctx.gmc.pdb0_want) return;
	char s[192];
	if (!t.ran) {
		snprintf(s, sizeof(s), "off: navi48-pdb0=1 but the PDB0 was not enabled "
		         "(build refused or SDMA not up)");
	} else {
		snprintf(s, sizeof(s),
		         "%s: alias %s, identity %s, gart %s%s",
		         ctx.gmc.pdb0_active ? "on" : "off",
		         t.alias_ok    ? "ok" : "FAILED",
		         t.identity_ok ? "ok" : "FAILED",
		         t.gart_ok     ? "ok" : "FAILED",
		         t.reverted ? " (CONTEXT0 REVERTED to the flat table)" : "");
	}
	svc->setProperty("Navi48,PDB0", s);
	char r[256];
	snprintf(r, sizeof(r),
	         "CNTL(0x1624)=%#010x BASE(0x168f/0x1690)=%#010x:%#010x "
	         "START(0x16af/0x16b0)=%#010x:%#010x END(0x16cf/0x16d0)=%#010x:%#010x "
	         "depth=%u block_size=%u",
	         t.regs[0], t.regs[2], t.regs[1], t.regs[4], t.regs[3],
	         t.regs[6], t.regs[5],
	         (unsigned)((t.regs[0] >> 1) & 0x3u),
	         (unsigned)((t.regs[0] >> 4) & 0xFu));
	svc->setProperty("Navi48,PDB0Regs", r);
	if (t.ran) {
		svc->setProperty("Navi48,PDB0Addr", ctx.gmc.pdb0_mc, 64);
		svc->setProperty("Navi48,PDB0AliasAddr", t.alias_addr, 64);
		svc->setProperty("Navi48,PDB0BadDwords",
		                 static_cast<uint64_t>(t.alias_bad + t.identity_bad + t.gart_bad), 32);
	}
}

// `Navi48,SDMAQ1Test` answers ONE question in one sentence, so `ioreg`
// alone settles whether `sdmamap` may be run on this boot: does BAR2 doorbell
// dword 0x202 reach SDMA0 QUEUE1? "MMIO only" means the queue works and the
// doorbell does not route — then the S2A window has to be widened before
// Apple's ring is handed over, and `sdmamap` will refuse.
static void publishSDMAQ1On(IOService *svc, const amdgpu::BringupContext &ctx) {
	if (!ctx.sdmaQ1TestWant) return;
	const amdgpu::SDMAQ1TestResult &t = ctx.sdmaQ1Test;
	char s[224];
	if (!t.ran) {
		snprintf(s, sizeof(s), "skipped: navi48-sdma-q1-test=1 but SDMA0 QUEUE0 was "
		         "not running (or no VRAM for the scratch ring)");
	} else if (t.doorbell_ok) {
		snprintf(s, sizeof(s), "doorbell dword %#x ROUTES to SDMA0 QUEUE1 — fence in "
		         "%llu us (ring %#llx, %u dwords)", t.doorbell_index,
		         (unsigned long long)t.doorbell_us,
		         (unsigned long long)t.ring_gpu_va, t.ring_dwords);
	} else if (t.mmio_ok) {
		snprintf(s, sizeof(s), "MMIO ONLY: QUEUE1 executes (fence in %llu us via "
		         "RB_WPTR) but doorbell dword %#x does NOT route — widen the S2A "
		         "window before sdmamap", (unsigned long long)t.mmio_us,
		         t.doorbell_index);
	} else {
		snprintf(s, sizeof(s), "FAILED: neither the doorbell nor MMIO fenced "
		         "(fence slot read %#010x) — QUEUE1 is not executing; do NOT run "
		         "sdmamap", t.fence_last);
	}
	svc->setProperty("Navi48,SDMAQ1Test", s);
	if (t.ran) {
		char r[192];
		snprintf(r, sizeof(r), "RB_CNTL=%#010x RPTR=%#010x WPTR=%#010x "
		         "doorbell=%#x fence_gpu=%#llx last=%#010x",
		         t.rb_cntl, t.rb_rptr, t.rb_wptr, t.doorbell_index,
		         (unsigned long long)t.fence_gpu, t.fence_last);
		svc->setProperty("Navi48,SDMAQ1TestRegs", r);
	}
}

// `Navi48,SRBMTest` answers's open question in one sentence:
// does an SDMA SRBM_WRITE packet change a register on this card, from the ring
// and from an IB, for a harmless scratch register and for the VM-context
// register Apple programs? "ok(apple)" means the form Apple emits (header
// 0xf000000e + the register's DWORD index) worked; "ok(linux)" means only the
// form sdma_v7_0_ring_emit_wreg emits (header 0x0000000e + reg<<2) worked —
// which would mean our `xlatregs` hook has been writing a well-formed packet
// with the wrong operand all along.
static const char *srbmLegWord(const amdgpu::SDMASRBMTargetResult &r,
                               bool ib)
{
	const uint32_t a = ib ? 2u : 0u;
	const uint32_t l = ib ? 3u : 1u;
	if (r.landed[a]) return "ok(apple)";
	if (r.landed[l]) return "ok(linux)";
	if (ib && r.landed[4]) return "ok(plain-hdr)";
	if (!r.mmio_ok)  return "VOID(reg not MMIO-writable)";
	// Distinguish "the engine never ran the packet" from "it ran and the
	// register did not move" — they have completely different causes.
	const bool fenced = r.fenced[a] || r.fenced[l] || (ib && r.fenced[4]);
	return fenced ? "FAILED(fenced, reg unchanged)" : "FAILED(no fence)";
}

static void publishSRBMOn(IOService *svc, const amdgpu::BringupContext &ctx) {
	if (!ctx.srbmTestWant) return;
	const amdgpu::SDMASRBMTestResult &t = ctx.srbmTest;
	char s[320];
	if (!t.ran) {
		snprintf(s, sizeof(s), "skipped: navi48-srbm-test=1 but SDMA0 QUEUE0 was "
		         "not running (or no VRAM for the IB page)");
	} else {
		snprintf(s, sizeof(s),
		         "ring-scratch %s, ib-scratch %s, ring-ctx2 %s, ib-ctx2 %s",
		         srbmLegWord(t.scratch, false), srbmLegWord(t.scratch, true),
		         srbmLegWord(t.ctx2, false),    srbmLegWord(t.ctx2, true));
	}
	svc->setProperty("Navi48,SRBMTest", s);
	if (t.ran) {
		char r[352];
		snprintf(r, sizeof(r),
		         "scratch dw %#x before %#010x want %#010x read ring %#010x/%#010x "
		         "ib %#010x/%#010x/%#010x | ctx2 dw %#x before %#010x want %#010x "
		         "read ring %#010x/%#010x ib %#010x/%#010x/%#010x | IB mc %#llx",
		         t.scratch.reg_dw, t.scratch.before, t.scratch.value,
		         t.scratch.readback[0], t.scratch.readback[1],
		         t.scratch.readback[2], t.scratch.readback[3], t.scratch.readback[4],
		         t.ctx2.reg_dw, t.ctx2.before, t.ctx2.value,
		         t.ctx2.readback[0], t.ctx2.readback[1],
		         t.ctx2.readback[2], t.ctx2.readback[3], t.ctx2.readback[4],
		         (unsigned long long)t.ib_gpu_va);
		svc->setProperty("Navi48,SRBMTestRegs", r);
	}
}

// Navi48,VMFragTest. One line that answers INCREMENT 1's question:
// does gfx12's walker accept an Apple-SHAPED tree (DEPTH 1 / BLOCK_SIZE 7,
// 64 KiB L1 entries, 16-entry sub-tables) written in gfx12 ENCODING?
static void publishVMFragOn(IOService *svc, const amdgpu::BringupContext &ctx) {
	if (!ctx.vmfragTestWant) return;
	const amdgpu::VMFragTestResult &t = ctx.vmfragTest;
	char s[320];
	if (!t.ran) {
		snprintf(s, sizeof(s), "skipped: navi48-vmfrag-test=1 but GFXHUB or SDMA0 "
		         "QUEUE0 was not ready (or no VRAM for the table)");
	} else {
		snprintf(s, sizeof(s),
		         "sub-table %s%s (%u dw wrong), 64K leaf %s (%u dw wrong); "
		         "CONTEXT1_CNTL %#010x; last STATUS_LO32 %#010x walker %u",
		         t.sub_ok ? "ok" : "FAILED",
		         t.inverted ? "(inverse-P)" : "", t.sub_bad,
		         t.leaf_ok ? "ok" : "FAILED", t.leaf_bad,
		         t.ctx1_cntl, t.fault_lo, t.fault_walker);
	}
	svc->setProperty("Navi48,VMFragTest", s);
	if (ctx.vmfragNoValidWant) {   // M4-WS-VMID-VALID: leg (c), only with navi48-vmfrag-novalid=1
		char nv[256];
		if (!t.nv_ran)
			snprintf(nv, sizeof(nv), "not run: leg (b) did not pass with VALID, so a bare-base result would mean nothing");
		else
			snprintf(nv, sizeof(nv), "base LO %#010x (bit 0 %s): copy %s (%u dw wrong); STATUS_LO32 %#010x walker %u vmid %u "
			         "ADDR_LO %#010x -> %s", t.nv_base_lo, (t.nv_base_lo & 1u) ? "SET, leg void" : "clear",
			         t.nv_ok ? "ok" : "FAILED", t.nv_bad, t.nv_fault_lo, (t.nv_fault_lo >> 1) & 7u,
			         (t.nv_fault_lo >> 20) & 0xfu, t.nv_fault_addr_lo,
			         t.nv_ok ? "gfx12 IGNORED bit 0" : "gfx12 CHECKS bit 0 (or the leg failed otherwise)");
		svc->setProperty("Navi48,VMFragNoValid", nv);
	}
	if (t.ran) {
		char r[256];
		snprintf(r, sizeof(r), "table mc %#llx, data mc %#llx, VA start %#llx, "
		         "sub-table VA %#llx, 64K leaf VA %#llx",
		         (unsigned long long)t.table_mc, (unsigned long long)t.data_mc,
		         (unsigned long long)t.va_start, (unsigned long long)t.sub_va,
		         (unsigned long long)t.leaf_va);
		svc->setProperty("Navi48,VMFragTestGeom", r);
	}
}

// NATIVE S1b: navi48-native=1 asks for the reserved-VMID VM
// self-test at the END of the ladder. It is REFUSED (logged, nothing native runs) when the Apple accelerator experiment, the boot
// chain, any of the four self-tests (they rewrite CONTEXT1 with RETRY = 1) or the two Apple-only hooks are also armed. Absent (every
// current config) it reads one boot-arg, finds it 0 and does nothing else: no log line, no property, no register. noinline and
// file-static so runStages' frame does not grow.
static __attribute__((noinline)) uint32_t nativeS1bGate(IOService *svc) {
	auto bootArgU32 = [](const char *name) -> uint32_t {
		uint32_t v = 0;
		return PE_parse_boot_argn(name, &v, sizeof(v)) ? v : 0u;
	};
	n48native::GateArgs ga {};
	ga.native = bootArgU32("navi48-native");
	if (amdgpu::tester_desktop()) ga.native = 1u;   // (981) tester step 4
	if (ga.native == 0u) return (uint32_t)n48native::kGateOff;
	ga.accelExperiment = bootArgU32("navi48-accel-experiment");
	ga.bootChain       = bootArgU32("navi48-boot-chain");
	ga.sdmaQ1Test      = bootArgU32("navi48-sdma-q1-test");
	ga.sdmaQnTest      = bootArgU32("navi48-sdma-qn-test");
	ga.srbmTest        = bootArgU32("navi48-srbm-test");
	ga.vmfragTest      = bootArgU32("navi48-vmfrag-test");
	ga.eopBridge       = bootArgU32("navi48-eop-bridge");
	ga.shaderCache     = bootArgU32("navi48-shader-cache");
	const uint32_t gate = (uint32_t)n48native::gate_decide(ga);
	amdgpu::native_s1b_set_gate(gate, n48native::gate_conflicts(ga));
	if (gate == n48native::kGateRefused) {
		N48LOG("native-s1b: REFUSED navi48-native=%u: conflicting boot-args armed (mask %#x: 1 accel-experiment, 2 boot-chain, 4 sdma-q1-test, "
		       "8 sdma-qn-test, 0x10 srbm-test, 0x20 vmfrag-test, 0x40 eop-bridge, 0x80 shader-cache). Nothing native runs on this boot.",
		       ga.native, n48native::gate_conflicts(ga));
	} else {
		N48LOG("native-s1b: navi48-native=%u accepted (no Apple-path or self-test boot-arg armed); the VM self-test runs after stage 17", ga.native);
	}
	char nb[384];
	amdgpu::native_s1b_format(nb, sizeof(nb));
	svc->setProperty("Navi48,NativeS1b", nb);
	return gate;
}
static __attribute__((noinline)) void publishNativeS1bOn(IOService *svc) {
	char nb[384];
	amdgpu::native_s1b_format(nb, sizeof(nb));
	svc->setProperty("Navi48,NativeS1b", nb);
}

// (K5, cosmetic) About This Mac / system_profiler fall back to RDNA4FB's IOFBMemorySize ("VRAM (Total): 14 MB") because Apple's drivers publish "VRAM,totalMB" (32-bit) and "VRAM,totalsize" (8-byte
// OSData, bytes) on the GPU's IOPCIDevice and ours only had "VRAM,TotalMB" (capital T, on the service). Native boots only (called inside the native latch); the old key stays. No register is touched.
static __attribute__((noinline)) void publishNativeVramOn(IOService *pci, uint32_t vramMB) {
	if (!pci || vramMB == 0u || vramMB == 0xFFFFFFFFu) return;
	pci->setProperty("VRAM,totalMB", static_cast<uint64_t>(vramMB), 32);
	const uint64_t bytes = static_cast<uint64_t>(vramMB) << 20;
	OSData *d = OSData::withBytes(&bytes, sizeof(bytes));
	if (d) { pci->setProperty("VRAM,totalsize", d); d->release(); }
	N48LOG("native: published VRAM,totalMB = %u and VRAM,totalsize = %llu on the IOPCIDevice (About This Mac)", vramMB, (unsigned long long)bytes);
}

// roadmap-4k160 888: NVRAM navi48-gfxcg latched at the start of start(): 0 = not read, 1 = off, 2 = on (start() is single-threaded).
static uint32_t gGfxCgSwitch = 0;
// 890: NVRAM navi48-surfalign as latched at the start of start() (0 = not read, 1 = off, 2 = on); read by the accelerator config hook
// (Navi48MetalNub.cpp), which runs when the auxiliary accelerator kext probes, long after the guard has cleared the switch.
uint32_t gNavi48SurfAlignSwitch = 0;
// 891: NVRAM navi48-gfxmax as latched at the start of start() (0 = not read, 1 = off, 2 = on): the boot's GFX 200 MHz maximum is waived.
static uint32_t gGfxMaxSwitch = 0;
namespace { size_t nb_nvram_text(const char *name, char *out, size_t cap); }   // 895: defined with nb_nvram_read in the unnamed namespace below. (895 first shipped with a file-scope "static" declaration here: a DIFFERENT function that was never defined -> an undefined symbol, and OpenCore refused to inject the kext.)

void n48_bootcap_normal_boot(Navi48Bringup *drv);      // Below, beside the other boot-capture code
bool n48_s3_armed();   // Defined next to gS3Resume
void Navi48Bringup::runStages(uint32_t target) {
	if (target > (uint32_t)amdgpu::BringupStage::Max) target = (uint32_t)amdgpu::BringupStage::Max;
	amdgpu::BringupContext &ctx = gBringup;
	ctx.dev = &dev;
	n48_bootcap_normal_boot(this);      // The firmware-lit display state, read before the ladder writes anything (normal boots only)
	ctx.reached = amdgpu::BringupStage::IPDiscovery;     // discovery done by the survey; SOS by stagePSP
	uint32_t full = 0;
	// SMU feature enable is REQUIRED for the GFX core to power up (stage 11+ hardware finding,
	//: default it on for targets >= RLCInit; navi48-smu-basic=1 forces it off.
	uint32_t basic = 0;
	ctx.smuFullSetup = (PE_parse_boot_argn("navi48-smu-full", &full, sizeof(full)) && full != 0) ||
	                   (target >= (uint32_t)amdgpu::BringupStage::RLCInit &&
	                    !(PE_parse_boot_argn("navi48-smu-basic", &basic, sizeof(basic)) && basic != 0));
	// (0.0.981, read from the rc4k binary) a tester step that reaches the SMU (target >= 9 on an unproven card) always runs the FULL
	// SMU setup unless navi48-smu-basic says otherwise; without this "Step 2: SMU" (stage 9 / 10) ran the basic setup only.
	if (target >= 9u && gUnprovenStageCap != ~0u && basic == 0u) ctx.smuFullSetup = true;
	uint32_t mnf = 0;
	ctx.mesNonFatal = PE_parse_boot_argn("navi48-mes-nonfatal", &mnf, sizeof(mnf)) && mnf != 0;
	uint32_t legacyRb = 0;
	ctx.cpLegacyRb = PE_parse_boot_argn("navi48-cp-legacy-rb", &legacyRb, sizeof(legacyRb)) && legacyRb != 0;
	// The kernel compute queue is proven as of 0.0.29 (MES maps it, the MEC
	// executes indirect buffers on it, fences land in ~78 us), so it is on by
	// default; navi48-kcq=0 turns it off.
	uint32_t clamp = 1;
	PE_parse_boot_argn("navi48-idle-clamp", &clamp, sizeof(clamp));
	ctx.idleClamp = (clamp != 0) && gGfxMaxSwitch != 2u;   // 891: waived with NVRAM navi48-gfxmax=1
	uint32_t kcq = 1;
	PE_parse_boot_argn("navi48-kcq", &kcq, sizeof(kcq));
	ctx.wantKcq = (kcq != 0);
	uint32_t hsa = 0;
	ctx.hsaAbi = PE_parse_boot_argn("navi48-hsa-abi", &hsa, sizeof(hsa)) && hsa != 0;
	uint32_t legacyDb = 0;
	ctx.doorbellLegacy = PE_parse_boot_argn("navi48-doorbell-legacy", &legacyDb, sizeof(legacyDb)) && legacyDb != 0;
	dev.doorbell.index.legacy_map = ctx.doorbellLegacy;
	//: move our GART bump region to the top of the aperture so it stops
	// contending with Apple's page 0 (its completion frame). MUST be set before
	// the ladder reaches GMCInit, which is where gmc_mc_init reads it. Off by
	// default — this relocates the CP ring, MQD, WB and MES buffers.
	uint32_t gartHigh = 0;
	ctx.gmc.gart_high_bump =
	    PE_parse_boot_argn("navi48-gart-high", &gartHigh, sizeof(gartHigh)) && gartHigh != 0;
	// navi48-pdb0=1 (0.0.183, option B'): give GFXHUB VMID-0 a two-level page
	// table whose PDB0 aliases MC [0, 16 GiB) onto VRAM physical [0, 16 GiB),
	// so Apple's 0-based VRAM addresses (MQDs at 0x0fffd000, CONST_FILLs at
	// 0x3d6c00000, IB bases) become valid GPU addresses without rewriting
	// them. MMHUB is never touched — the VBIOS scanout goes through it.
	// MUST be set before the ladder reaches CPInit, which is where
	// ensure_gfxhub_gart -> gmc_gfxhub_gart_enable programs CONTEXT0.
	// Default OFF: with this clear, not one byte of behaviour changes.
	uint32_t pdb0 = 0;
	ctx.gmc.pdb0_want =
	    PE_parse_boot_argn("navi48-pdb0", &pdb0, sizeof(pdb0)) && pdb0 != 0;
	if (ctx.gmc.pdb0_want)
		N48LOG("stages: navi48-pdb0=1 — GFXHUB VMID-0 will use the two-level PDB0 "
		       "(option B'); MMHUB stays on the flat table");
	// navi48-sdma-q1-test=1: at the END of stage 15, prove whether BAR2
	// doorbell dword 0x202 reaches SDMA0 QUEUE1, using OUR OWN 4 KiB ring and one
	// FENCE packet. Open question 1 of notes/re/sdma-takeover-design.md; it must
	// be answered before `sdmamap` points the engine at Apple's ring, because a
	// silent takeover failure and a doorbell that does not route look identical.
	// QUEUE1 is left DISABLED and the scratch ring freed, so this changes nothing
	// a later boot depends on. Default OFF.
	uint32_t q1t = 0;
	ctx.sdmaQ1TestWant =
	    PE_parse_boot_argn("navi48-sdma-q1-test", &q1t, sizeof(q1t)) && q1t != 0;
	if (ctx.sdmaQ1TestWant)
		N48LOG("stages: navi48-sdma-q1-test=1 — the SDMA0 QUEUE1 doorbell-routing "
		       "self-test will run at the end of SDMAInit (doorbell dword 0x%x)",
		       navi48_sdma_q1_doorbell_index());
	// navi48-sdma-qn-test=1: the same FENCE self-test, once per entry
	// of amdgpu::kSDMAExtSlots — every (instance, queue, doorbell) triple the
	// generalised `sdmamap` may hand Apple. Each leg leaves its queue DISABLED
	// and frees its scratch ring, so a test boot still ends inert. It answers the
	// one thing no amount of reading settles: whether the single routed S2A
	// window (RANGE_OFFSET 0x200, RANGE_SIZE 0x14) reaches SDMA1 as well as
	// SDMA0. Default OFF.
	uint32_t qnt = 0;
	ctx.sdmaQnTestWant =
	    PE_parse_boot_argn("navi48-sdma-qn-test", &qnt, sizeof(qnt)) && qnt != 0;
	if (ctx.sdmaQnTestWant)
		N48LOG("stages: navi48-sdma-qn-test=1 — %u (instance, queue, doorbell) "
		       "triples will be fence-tested at the end of SDMAInit",
		       navi48_sdma_slot_count());
	// navi48-srbm-test=1: at the very END of stage 15, ask whether an
	// SDMA_OP_SRBM_WRITE packet from OUR SDMA0 QUEUE0 changes a register at all —
	// in the ring and from an INDIRECT_BUFFER, to a free scratch register and to
	// GCVM_CONTEXT2_PAGE_TABLE_BASE_ADDR_LO32. measured Apple's SDMA IB
	// fencing while those very registers stayed zero; until this is settled every
	// VMID-2 theory rests on a packet nobody has seen work on this silicon.
	// Both registers are restored through MMIO afterwards. Default OFF.
	uint32_t srbmt = 0;
	ctx.srbmTestWant =
	    PE_parse_boot_argn("navi48-srbm-test", &srbmt, sizeof(srbmt)) && srbmt != 0;
	if (ctx.srbmTestWant)
		N48LOG("stages: navi48-srbm-test=1 — the SDMA SRBM_WRITE self-test will run "
		       "at the end of SDMAInit (SCRATCH_REG7 and GCVM_CONTEXT2 PT base LO, "
		       "ring and IB, both operand encodings; every leg restores the register)");
	// navi48-vmfrag-test=1: INCREMENT 1 of the Apple page-table
	// encoding fix. At the very end of stage 15, build an APPLE-SHAPED
	// tree (DEPTH 1 / BLOCK_SIZE 7, a 256 MiB root entry, 64 KiB L1 entries,
	// 16-entry sub-tables) in OUR VRAM using GFX12 ENTRY ENCODING, put it on
	// GFXHUB CONTEXT1 (VMID 1 — nothing else on this machine uses it), and copy
	// through it with SDMA IBs submitted under VMID 1. CONTEXT1's six registers
	// are saved and restored; Apple's arena is never read or written. Default
	// OFF: with this clear the self-test does not run at all.
	uint32_t vmfragt = 0;
	ctx.vmfragTestWant =
	    PE_parse_boot_argn("navi48-vmfrag-test", &vmfragt, sizeof(vmfragt)) && vmfragt != 0;
	if (ctx.vmfragTestWant)
		N48LOG("stages: navi48-vmfrag-test=1 — the Apple-shaped-page-table self-test "
		       "will run at the end of SDMAInit on GFXHUB CONTEXT1/VMID 1 "
		       "(saved and restored); Apple's arena is not touched");
	// M4-WS-VMID-VALID: leg (c) of that self-test - the leaf copy again on a base WITHOUT the VALID bit. A SEPARATE boot-arg, honoured
	// only together with navi48-vmfrag-test; absent (every variant) it is false and the self-test is exactly 0.0.193's.
	uint32_t vmfragnv = 0;
	ctx.vmfragNoValidWant = ctx.vmfragTestWant &&
	    PE_parse_boot_argn("navi48-vmfrag-novalid", &vmfragnv, sizeof(vmfragnv)) && vmfragnv == 1;
	if (ctx.vmfragNoValidWant)
		N48LOG("stages: navi48-vmfrag-novalid=1 — vmfrag leg (c) will copy through CONTEXT1 with its base WITHOUT the "
		       "VALID bit (retry off for that leg; CONTEXT1 restored after)");
	// NATIVE S1b: the gate for navi48-native=1 (default OFF; see nativeS1bGate above). Absent, it reads one boot-arg and returns.
	const uint32_t nativeGate = nativeS1bGate(this);
	IOAccelNavi48NativeClient::latchBootArgs();   // Boot-arg navi48-metal-ws is read ONCE here (default absent = OFF); the N48N open policy uses the latched value
	mapDoorbells();   // NBIO doorbell path init (stage 2) needs the BAR2 physical base
	N48LOG("stages: running ladder to %u (%s); smu-full=%d", target,
	       amdgpu::stage_name((amdgpu::BringupStage)target), ctx.smuFullSetup);
	setProperty("Navi48,StageTarget", static_cast<uint64_t>(target), 32);
	// A previous load of this kext this boot already took the GPU through
	// PSPFwLoad? The marker lives on the IOPCIDevice, which outlives our
	// unload, so a kmutil reload adopts the provisioned GPU instead of asking
	// the PSP to load firmware it already holds (which never fences).
	// Has an earlier load of this kext already run the ladder this boot? The
	// marker lives on the IOPCIDevice, which outlives our unload.
	//
	// REFUSE to run again. Measured: unloading is clean (MES
	// REMOVE_QUEUE, engines halted, buffers freed — the machine carries on),
	// but `kmutil load` afterwards restarts the box every time. Not a panic:
	// the SMC reports shutdown cause 5, a clean OS-initiated restart, with no
	// panic report and nothing in our log past stage 2.
	//
	// What it looks like on the monitor says where it happens: the desktop
	// turns green and purple while staying recognisably the same image, then
	// goes black, then the link drops. That is the display engine scanning the
	// same framebuffer bytes through a changed translation — MMHUB — so the
	// culprit is stage 3 (GMCInit) re-programming the page-table base, system
	// aperture and L2/TLB config of the hub the console is scanning through.
	// Skipping the PSP stages (0.0.20's adopt path) could never have helped.
	// Reproduced at the login window and with a user logged in.
	//
	// The honest fix is a GPU reset before re-initialising, which we cannot do
	// while the display lives on this card. So: one ladder per boot. Iteration
	// happens through the user client, which needs no reload.
	ctx.adoptProvisioned = pciDevice && pciDevice->getProperty("Navi48,ProvisionedThisBoot") != nullptr;
	if (ctx.adoptProvisioned) {
		N48LOG("stages: REFUSING to re-run — this boot already took the GPU through the ladder. "
		       "Re-initialising a live GPU (SMU/IMU/RLC) restarts the machine. Reboot to test a "
		       "new build; use the user client to iterate without one.");
		setProperty("Navi48,LadderSkipped", "already-run-this-boot");
		setProperty("Navi48,StageReached", static_cast<uint64_t>(ctx.reached), 32);
		return;
	}

	kern_return_t r;
	{
		const bool compat = ctx.smuFullSetup && target >= static_cast<uint32_t>(amdgpu::BringupStage::SMUInit) && prepareBootSmuCompatibility();
		n48captureboot::Ticket ticket(clockCaptureGate,&dev,reinterpret_cast<uintptr_t>(current_thread()));
		amdgpu::Smu704BootScope boot(dev,ticket,compat);
		r = amdgpu::bringup_to(ctx, (amdgpu::BringupStage)target);
	}
	if (amdgpu::smu_704_boot_blocked()) clockCaptureGate.quarantine();
	const auto idleClampMhz=amdgpu::smu_boot_idle_clamp_mhz(dev);
	setProperty("Navi48,BootIdleClampRequestMHz",static_cast<uint64_t>(idleClampMhz),32);
	setProperty("Navi48,BootIdleClampAcknowledged",idleClampMhz==200u);
	setProperty("Navi48,GfxClockPolicy", amdgpu::smu_boot_idle_clamp_waived(dev) ? "firmware (no maximum requested: the clock follows the load)" : idleClampMhz==200u ? "clamped (200 MHz maximum requested at boot)" : "unknown");   // 891
	{   // 906: the GFX soft minimum of this boot (NVRAM navi48-gfxmin)
		char gm[96]; const uint32_t rq = amdgpu::smu_boot_gfx_min_requested(), ak = amdgpu::smu_boot_gfx_min_acked();
		if (rq == 0u) snprintf(gm, sizeof(gm), "none requested");
		else if (ak != 0u) snprintf(gm, sizeof(gm), "%u MHz acknowledged", ak);
		else snprintf(gm, sizeof(gm), "%u MHz requested, NOT acknowledged (response %#x)", rq, amdgpu::smu_boot_gfx_min_response());
		setProperty("Navi48,GfxClockMinimum", gm);
		{   // REVIEW 958: the FCLK soft minimum of this boot (NVRAM navi48-fclkmin)
			const uint32_t frq = amdgpu::smu_boot_fclk_min_requested(), fak = amdgpu::smu_boot_fclk_min_acked();
			if (frq == 0u) snprintf(gm, sizeof(gm), "none requested");
			else if (fak != 0u) snprintf(gm, sizeof(gm), "%u MHz acknowledged", fak);
			else snprintf(gm, sizeof(gm), "%u MHz requested, NOT acknowledged (response %#x)", frq, amdgpu::smu_boot_fclk_min_response());
			setProperty("Navi48,FclkMinimum", gm);
			if (amdgpu::smu_boot_n44_mem_floor_requested()) {   // The RX 9060 XT memory floor of this boot (NVRAM navi48-n44mem)
				char mf[160];
				snprintf(mf, sizeof(mf), "requested %u: UCLK max %u MHz, held %u MHz (response %#x); FCLK max %u MHz, held %u MHz (response %#x)",
				         amdgpu::smu_boot_n44_mem_floor_requested(),
				         amdgpu::smu_boot_n44_mem_floor_max(0u), amdgpu::smu_boot_n44_mem_floor_mhz(0u), amdgpu::smu_boot_n44_mem_floor_response(0u),
				         amdgpu::smu_boot_n44_mem_floor_max(1u), amdgpu::smu_boot_n44_mem_floor_mhz(1u), amdgpu::smu_boot_n44_mem_floor_response(1u));
				setProperty("Navi48,N44MemoryFloor", mf);
			}
			if (amdgpu::smu_boot_n44_disp_trial_requested()) {   // The RX 9060 XT display clock trial of this boot (NVRAM navi48-n44disp)
				char df[200];
				snprintf(df, sizeof(df), "trial %u: DISPCLK %u .. %u MHz, held %u MHz (response %#x); DPPCLK %u .. %u MHz, held %u MHz (response %#x)",
				         amdgpu::smu_boot_n44_disp_trial_requested(),
				         amdgpu::smu_boot_n44_disp_min(0u), amdgpu::smu_boot_n44_disp_max(0u), amdgpu::smu_boot_n44_disp_held(0u), amdgpu::smu_boot_n44_disp_response(0u),
				         amdgpu::smu_boot_n44_disp_min(1u), amdgpu::smu_boot_n44_disp_max(1u), amdgpu::smu_boot_n44_disp_held(1u), amdgpu::smu_boot_n44_disp_response(1u));
				setProperty("Navi48,N44DisplayClock", df);
				if (amdgpu::smu_boot_n44_disp_trial_requested() == 2u) {   // The DAL mailbox half
					char dl[720]; amdgpu::smu_boot_n44_dal_report(dl, sizeof(dl));
					setProperty("Navi48,N44DisplayClockDAL", dl);
				}
			}
		}
		// 908: the media blocks
		const uint32_t mm = amdgpu::smu_boot_mm_off_acked();
		if (!amdgpu::smu_boot_mm_off_requested()) snprintf(gm, sizeof(gm), "left as the firmware started them (no request)");
		else snprintf(gm, sizeof(gm), "JPEG %s, VCN %s (responses %#x)", (mm & 1u) ? "powered down" : "NOT acknowledged", (mm & 2u) ? "powered down" : "NOT acknowledged", amdgpu::smu_boot_mm_off_responses());
		setProperty("Navi48,MediaPower", gm);
	}
	setProperty("Navi48,BoardBootMeasurementsLive",false);
	if (const auto *od = amdgpu::smu_zero_rpm_probe_record()) {
		auto *data = OSData::withBytes(od, sizeof(*od));
		if (data) { setProperty("Navi48,ZeroRpmProbeRecord",data);data->release(); }
		setProperty("Navi48,ZeroRpmOverrideApplied",false);
	}
	{   // roadmap-4k160 886: what the fan policy of this boot is
		bool zeroOn = false; uint64_t fanEpoch = 0;
		const bool known = amdgpu::smu_zero_rpm_policy(&zeroOn, &fanEpoch);
		setProperty("Navi48,ZeroRpmKept", amdgpu::smu_zero_rpm_kept());
		setProperty("Navi48,FanPolicy", !known ? "unknown" : zeroOn ? "zero-rpm on (firmware default: fans stand still while cool)" : "zero-rpm off (fans always turn)");
		char fg[320];   // UNI: the generic fan settings (NVRAM navi48-fan-zero / navi48-fan-curve) and the board's own limits
		amdgpu::smu_fan_generic_describe(fg, sizeof(fg));
		setProperty("Navi48,FanSettings", fg);
		if (const auto *g = amdgpu::smu_fan_generic_record()) {
			if (auto *data = OSData::withBytes(g, sizeof(*g))) { setProperty("Navi48,FanSettingsRecord", data); data->release(); }
		}
	}
	if (const auto *off = amdgpu::smu_zero_rpm_override_record()) {
		auto *data = OSData::withBytes(off, sizeof(*off));
		if (data) { setProperty("Navi48,ZeroRpmOverrideRecord",data);data->release(); }
		setProperty("Navi48,ZeroRpmOverrideApplied",off->state==n48zero::State::Applied);
		setProperty("Navi48,ZeroRpmDisabledAtBoot",dev.smuOnline && n48zero::confirmedOff(*off));
		setProperty("Navi48,ZeroRpmOverrideState",static_cast<uint64_t>(off->state),32);
	}
	if (const auto *board = amdgpu::smu_board_boot_record()) {
		auto *data = OSData::withBytes(board, sizeof(*board));
		if (data) { setProperty("Navi48,BoardBootRecord", data); data->release(); }
		setProperty("Navi48,BoardBootExport", data ? "copied-to-registry" : "allocation-failed");
		setProperty("Navi48,BoardBootState", static_cast<uint64_t>(board->state), 32);
		setProperty("Navi48,BoardBootObservation", static_cast<uint64_t>(board->observation), 32);
		setProperty("Navi48,BoardBootThermalReady", false);
	} else if (const auto *seriesBoard = amdgpu::smu_board_boot_series_record()) {
		auto *data = OSData::withBytes(seriesBoard, sizeof(*seriesBoard));
		if (data) { setProperty("Navi48,BoardBootRecord", data); data->release(); }
		setProperty("Navi48,BoardBootExport", data ? "copied-to-registry" : "allocation-failed");
		setProperty("Navi48,BoardBootState", static_cast<uint64_t>(seriesBoard->state), 32);
		setProperty("Navi48,BoardBootObservation", static_cast<uint64_t>(seriesBoard->observation), 32);
		setProperty("Navi48,BoardBootThermalReady", false);
	}
	setProperty("Navi48,SMU704CompatibilityResult",dev.smuOnline ? "mailbox-online-see-stage-result" : "offline-see-stage-result");
	if (pciDevice && ctx.reached >= amdgpu::BringupStage::PSPFwLoad)
		pciDevice->setProperty("Navi48,ProvisionedThisBoot", true);
	setProperty("Navi48,StageReached", static_cast<uint64_t>(ctx.reached), 32);
	setProperty("Navi48,StageReachedName", amdgpu::stage_name(ctx.reached));
	setProperty("Navi48,StageResult", static_cast<uint64_t>(r), 32);
	if (r != kIOReturnSuccess) setProperty("Navi48,StageFailed", amdgpu::stage_name(ctx.failedAt));
	if (ctx.smuOnline) setProperty("SMU,FirmwareVersion", static_cast<uint64_t>(ctx.smuVersion), 32);
	if (ctx.mesFailed) setProperty("Navi48,MESFailed", true);
	if (ctx.reached >= amdgpu::BringupStage::ComputeDispatch || ctx.failedAt == amdgpu::BringupStage::ComputeDispatch) {
		setProperty("Navi48,ComputeDispatch", ctx.computePassed ? "passed" : "failed");
		setProperty("Navi48,IBTest", ctx.computeResult.ib_test_passed ? "passed" : "failed");
		setProperty("Navi48,ComputeLanesCorrect", static_cast<uint64_t>(ctx.computeResult.lanes_checked - ctx.computeResult.lanes_mismatched), 32);
		setProperty("Navi48,ComputeObserved0", static_cast<uint64_t>(ctx.computeResult.observed[0]), 32);
	}
	if (ctx.reached >= amdgpu::BringupStage::PM4Test || ctx.failedAt == amdgpu::BringupStage::PM4Test) {
		setProperty("Navi48,GFXQueueMappedByMES", ctx.cpLegacyRb ? "legacy-rb" : (ctx.kgqMapped ? "yes" : "no"));
		setProperty("Navi48,CPRingTest", ctx.cpRingTestPassed ? "passed" : "failed");
		setProperty("Navi48,ComputeQueueMapped", ctx.kcqMapped ? "yes" : "no");
		setProperty("Navi48,ComputeQueueTest", ctx.kcqTestPassed ? "passed" : "failed");
		setProperty("Navi48,CPEopTest", ctx.cpEopPassed ? "passed" : "failed");
		setProperty("Navi48,CPWriteDataTest", ctx.cpWriteDataPassed ? "passed" : "failed");
	}
	if (ctx.reached >= amdgpu::BringupStage::SDMAInit) {
		setProperty("Navi48,SDMACopyTest", ctx.sdmaCopyPassed ? "passed" : "failed");
		setProperty("Navi48,SDMACopyMismatched", static_cast<uint64_t>(ctx.sdmaCopy.mismatched), 32);
		// E1: the SDMA0_DCC_CNTL no-PTE compression clear is the DEFAULT.
		// The SDMAInit stage already applied it right after `sdma_init_full` (before its own copy test and
		// sweep), so this call is then a logged no-op (gSdmaDccDefaultDone). `navi48-sdmadcc=0` skips it.
		navi48_sdmadcc_default();
	}
	publishPDB0On(this, ctx);
	publishSDMAQ1On(this, ctx);
	publishSRBMOn(this, ctx);
	publishVMFragOn(this, ctx);
	// roadmap-4k160 887: GFX clock gating, opt-in (NVRAM navi48-gfxcg=1), right after the ladder and BEFORE the native self-test, which then
	// runs on the gated core (a second proof besides the ring test inside).
	if (r == kIOReturnSuccess && gGfxCgSwitch == 2u) {   // 888: the value latched at the start of start() (before the guard clears the switch)
		n48gfxcg::Report cg{};
		const kern_return_t cr = amdgpu::gfx_clock_gating_boot(ctx, cg);
		char text[160];
		snprintf(text, sizeof(text), "%s%s (safe mode %s, %u write(s); CGCG_CGLS_CTRL %#x -> %#x, MGCG_OVERRIDE %#x -> %#x)",
		         n48gfxcg::result_name(cg.result), cg.rolledBack ? ", put back" : "", cg.entered ? "entered" : "not entered", cg.writes,
		         cg.before[n48gfxcg::CgcgCtrl], cg.after[n48gfxcg::CgcgCtrl], cg.before[n48gfxcg::MgcgOverride], cg.after[n48gfxcg::MgcgOverride]);
		setProperty("Navi48,GfxClockGating", cr == kIOReturnNotReady ? "not run" : text);
	} else setProperty("Navi48,GfxClockGating", gGfxCgSwitch == 2u ? "armed, ladder incomplete" : gGfxCgSwitch == 1u ? "off" : "off (switch not read)");
	{   // roadmap-4k160 893: the busy state after the whole bring-up (read-only), and what the idle experiment switch did this boot
		if (ctx.dev) amdgpu::idle_trace(*ctx.dev, "after the ladder and clock gating");
		// 900 (experiment bit 7): the idle poke starts here, once the whole bring-up has passed
		if (r == kIOReturnSuccess && ctx.dev && n48idlex::idle_poke(amdgpu::idlex_bits())) amdgpu::idle_poke_start(*ctx.dev, ctx.mes);
		char ix[400];
		snprintf(ix, sizeof(ix), "armed %u, applied %u (bit 0 = scheduler named on pipe 0, bit 1 = scheduler pipe 1 started, bit 2 = GC hub fault defaults, bit 3 = first GC flush after the core setup, bit 5 = kernel graphics queue marked KMD_QUEUE, bit 6 = IB test packets one at a time, bit 7 = idle poke, bit 8 = poke the CPF_BUSY-alone state)", amdgpu::idlex_bits(), amdgpu::idlex_applied());
		setProperty("Navi48,IdleX", ix);
	}
	// NATIVE S1b: once, after the ladder, only when the gate accepted navi48-native=1. Every wait inside is bounded at 2 s.
	if (nativeGate == n48native::kGateOn && r == kIOReturnSuccess) {
		(void)amdgpu::native_s1b_run(ctx);
		publishNativeS1bOn(this);
		if (amdgpu::native_s1b_latched()) publishNativeVramOn(pciDevice, vramMB);   // (K5) only on a native boot whose self-test latched
	}
	// (S3 resume diagnosis) in a boot armed for the resume, the graphics-core registers as the boot's ladder leaves them (once)
	if (n48_s3_armed() && r == kIOReturnSuccess && ctx.dev) { extern void n48_s3_reg_boot_snapshot(const amdgpu::DeviceContext &); n48_s3_reg_boot_snapshot(*ctx.dev); }
	N48LOG("stages: ladder %s — reached %u (%s), result 0x%x", r == kIOReturnSuccess ? "complete" : "stopped",
	       (unsigned)ctx.reached, amdgpu::stage_name(ctx.reached), r);
}

// ---------------------------------------------------------------------------
// Userspace access
// ---------------------------------------------------------------------------

amdgpu::BringupContext *Navi48Bringup::bringupContext() { return &gBringup; }

void Navi48Bringup::fillCounters(Navi48Counters *out) {
	if (!out) return;
	out->irq_count        = irqCount;
	out->irq_entries      = irqEntries;
	out->irq_eop          = irqEop;
	out->irq_faults       = irqFaults;
	out->irq_cp_errors    = irqCpError;
	out->irq_other        = irqOther;
	out->submits          = submits;
	out->fences_completed = fencesCompleted;
	out->fence_timeouts   = fenceTimeouts;
}

IOReturn Navi48Bringup::newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                      OSDictionary *properties, IOUserClient **handler) {
	if (!handler) return kIOReturnBadArgument;
	*handler = nullptr;
	if (!clockCaptureGate.publicAccess()) return kIOReturnNotReady;
	// NATIVE S1c: type 'N48N' is the native user client; every other type is the legacy Navi48UserClient, exactly as before.
	if (type == N48N_UC_TYPE) return IOAccelNavi48NativeClient::create(this, this, n48native::policy::kRouteBringup, owningTask, securityID, type, properties, handler);   // (G6) the Navi48Bringup route (WindowServer, root tools); the accelerator route is Navi48MetalNub's native_open
	auto *uc = OSTypeAlloc(Navi48UserClient);
	if (!uc) return kIOReturnNoMemory;
	if (!uc->initWithTask(owningTask, securityID, type, properties)) {
		uc->release(); return kIOReturnNotPermitted;
	}
	if (!uc->attach(this)) { uc->release(); return kIOReturnInternalError; }
	if (!uc->start(this))  { uc->detach(this); uc->release(); return kIOReturnInternalError; }
	*handler = uc;
	return kIOReturnSuccess;
}

// ---------------------------------------------------------------------------
// Interrupts
// ---------------------------------------------------------------------------
//
// The card is a PCIe device with MSI capability; macOS exposes each interrupt
// the device can raise as a numbered source on the IOPCIDevice, and
// getInterruptType() says which of them is message-signalled. We take the
// first messaged source — INTx on a modern Radeon is shared and level
// triggered, and acking it needs register knowledge we would rather not
// depend on during bring-up.
//
// The handler runs on our own work loop (IOInterruptEventSource dispatches
// there, not in primary interrupt context), so draining the ring, reading
// registers and logging are all legal.
//
// Acking: IH v7 rearms through IH_RB_RPTR, which ih_process() already writes
// at the end of every drain (RPTR_REARM is set when enable_cpu_intr is on).
// So "handle" == "drain the ring", and an empty drain is harmless.

void Navi48Bringup::interruptTrampoline(OSObject *owner, IOInterruptEventSource *src, int count) {
	// Static per-ring admission precedes even the owner cast. Late/stale source
	// callbacks cannot dereference a detached service or act on a new epoch.
	amdgpu::IHLease callback(gBringup.ih, owner, src);
	if (!callback) return;
	auto *self = OSDynamicCast(Navi48Bringup, owner);
	if (self) self->handleInterrupt(count);
}

void Navi48Bringup::handleInterrupt(int count) {
	amdgpu::BringupContext &ctx = gBringup;
	amdgpu::IHLease callback(ctx.ih, dev);
	if (!callback || ctx.dev != &dev || !ctx.ih.inited) return;
	irqCount++;

	amdgpu::IHEntry e[32];
	uint32_t total = 0;
	// MILESTONE 3 step 1: did this drain see an end-of-pipe entry? If so, and if
	// the bridge is armed, Apple's own retire runs once after the drain (not once
	// per entry — checkTimestamps walks every channel, so one call covers them
	// all). r38 measured EOP as client 0x14 / src 0xb5 (181); the client id is
	// recorded rather than used as a gate, so a different client still fires the
	// bridge and the log says which one it was.
	bool sawEop = false;
	uint32_t eopClient = 0;
	// The SDMA trap. live1 saw one `client 10 src 49 ring 1` entry per drained SDMA frame.
	bool sawTrap = false;
	uint32_t trapClient = 0;
	// Drain until the ring reports empty; a single MSI can cover many entries.
	for (int pass = 0; pass < 16; pass++) {
		uint32_t n = amdgpu::ih_poll(dev, ctx.ih, e, 32, 0);
		if (n == 0) break;
		total += n;
		for (uint32_t i = 0; i < n; i++) {
			// DCE (display) entries first, by CLIENT id: the DCN source ids overlap nothing in the
			// switch below, but a DCE entry must be recognised by client AND source together
			// (dcn41_ih_to_irq returns NONE for any other client). n48dcn classifies it, acknowledges
			// it the way amdgpu_dm_irq_handler does — ack before anything else — counts it by kind and
			// instance, and keeps its own small log budget, so these never land in irqOther.
			// Already latched by common drain, even beyond this diagnostic array.
			if (amdgpu::ih_thermal_kind(e[i]) != amdgpu::IHThermalKind::None) continue;
			if (n48dcn::ihEntry(e[i].client_id, e[i].src_id, e[i].src_data[0])) continue;
			switch (e[i].src_id) {
			case 181: irqEop++;
				sawEop = true; eopClient = e[i].client_id;
				amdgpu::n1c_userq_eop((uint8_t)e[i].ring_id, e[i].src_data[0]);   // roadmap-4k160 0.0.819 (C5 / K1): counted only while the user-queue experiment runs
				break;   // CP end-of-pipe
			case 49:  irqOther++;
				if (e[i].client_id == 0x0a) { sawTrap = true; trapClient = e[i].client_id; }
				break;   // SDMA trap (SUSPECTED id, ): counted as before, and bridged below
			case 0:   irqFaults++;  break;   // UTCL2 / VM fault
			case 183: case 184: case 185: irqCpError++; break;
			default:  irqOther++;   break;
			}
			// Src 0 (UTCL2 / VM fault) gets its OWN budget and its OWN line.
			// Class A's walk is 43 entries on arm5/7/8/9 and 102 on arm6; the shared 32 above could
			// not carry one whole walk, and the two-dword line dropped src_data[2..3] (the element
			// count) and the timestamp, which is how the stride and the interleave have to be read.
			// dw1-3 are RECONSTRUCTED from the decode (amdgpu_ih.h: DW1 = timestamp_lo, DW2 =
			// timestamp_hi in [15:0], DW3 = pasid | node_id << 16). ih_v7_0.cpp's decoder does not
			// keep DW2 bit 31 (timestamp_src) or DW2[30:16], so dw2 here is the timestamp's high
			// half only - stated rather than implied, because a reconstructed dword that silently
			// differs from the wire is exactly the class of instrument this project has been burned by.
			if (e[i].src_id == 0) {
				// roadmap-4k160 0.0.817 (C3d): decode the UTCL2 / VMC fault and charge it to the session that holds the VMID.
				if (n48vmf::is_fault(e[i].client_id, e[i].src_id))
					amdgpu::n1c_vm_fault(e[i].client_id, e[i].vmid, e[i].vmid_src, e[i].src_data[0], e[i].src_data[1]);
				if (irqSrc0LogBudget > 0) {
					irqSrc0LogBudget--;
					const uint32_t dw1 = (uint32_t)(e[i].timestamp & 0xFFFFFFFFull);
					const uint32_t dw2 = (uint32_t)((e[i].timestamp >> 32) & 0xFFFFull);
					const uint32_t dw3 = (uint32_t)e[i].pasid | ((uint32_t)e[i].node_id << 16);
					N48LOG("irq: src0 fault client %u ring %u vmid %u vmidsrc %u data %08x %08x %08x %08x; "
					       "dw1 %08x dw2 %08x dw3 %08x (ts %#llx, pasid %#x, node %u)",
					       e[i].client_id, e[i].ring_id, e[i].vmid, e[i].vmid_src,
					       e[i].src_data[0], e[i].src_data[1], e[i].src_data[2], e[i].src_data[3],
					       dw1, dw2, dw3, (unsigned long long)e[i].timestamp, e[i].pasid, e[i].node_id);
				}
			} else if (irqLogBudget > 0) {
				irqLogBudget--;
				N48LOG("irq: client %u src %u ring %u vmid %u data %08x %08x",
				       e[i].client_id, e[i].src_id, e[i].ring_id, e[i].vmid,
				       e[i].src_data[0], e[i].src_data[1]);
			}
		}
	}
	irqEntries += total;
	// The completion bridge. Inert unless armed; it refuses on its own
	// guards if Apple's objects are not there, and it is capped per boot. This
	// runs on our work loop, not in primary interrupt context, so calling into
	// Apple's scheduler here is legal.
	if (sawEop) amdgpu::n1c_fence_wake();   // roadmap-4k160 0.0.816 (C3c-2): a native fence wrote its seqno: wake the napping waits
	if (sawEop) amdgpu::idle_poke_kick();   // roadmap-4k160 902 (idlex bit 9): a frame has just finished: look at the core now, not at the next tick
	if (sawEop) n48::hw_hook_eop_bridge_fire(eopClient);
	else if (sawTrap) n48::hw_hook_sdma_trap_bridge_fire(trapClient);   // one checkTimestamps covers every channel
	(void)count;
}

bool Navi48Bringup::armInterrupts() {
	if (intArmed) return true;
	if (!pciDevice) return false;

	int msiIndex = -1;
	for (int i = 0; i < 8; i++) {
		int type = 0;
		if (pciDevice->getInterruptType(i, &type) != kIOReturnSuccess) break;
		N48LOG("irq: source %d type %#x%s", i, type,
		       (type & kIOInterruptTypePCIMessaged) ? " (message-signalled)" : " (level/INTx)");
		if (type & kIOInterruptTypePCIMessaged) { msiIndex = i; break; }
	}
	if (msiIndex < 0) {
		N48LOG("irq: no message-signalled interrupt source — staying on the polled path");
		return false;
	}

	workLoop = IOWorkLoop::workLoop();
	if (!workLoop) { N48LOG("irq: no work loop"); return false; }
	intSource = IOInterruptEventSource::interruptEventSource(
		this, &Navi48Bringup::interruptTrampoline, pciDevice, msiIndex);
	if (!intSource) {
		N48LOG("irq: interruptEventSource(index %d) failed", msiIndex);
		workLoop->release(); workLoop = nullptr; return false;
	}
	if (workLoop->addEventSource(intSource) != kIOReturnSuccess) {
		N48LOG("irq: addEventSource failed");
		intSource->release(); intSource = nullptr;
		workLoop->release(); workLoop = nullptr; return false;
	}
	if (!amdgpu::ih_bind_interrupt(gBringup.ih, this, intSource)) {
		workLoop->removeEventSource(intSource);
		intSource->release(); intSource = nullptr;
		workLoop->release(); workLoop = nullptr;
		N48LOG("irq: IH registration busy/closed lifecycle not joined");
		return false;
	}
	intSource->enable();
	intArmed = true;
	irqLogBudget = 32;
	irqSrc0LogBudget = kIrqSrc0LogLines;   // Src-0 entries get their own, wider budget
	N48LOG("irq: armed on MSI source %d — IH ring will run with ENABLE_INTR=1", msiIndex);
	// A SEPARATE line, deliberately: the line above is 0.0.384's verbatim, so nothing that reads it moves.
	N48LOG("irq: src-0 (UTCL2 / VM fault) entries have their OWN log budget of %u line(s) this boot and print "
	       "dw1-3 and src_data[2..3] (: class A's walk is 43-102 entries and the shared 32 could not "
	       "carry one). Worst case %u extra line(s) for the whole boot; a fault-free boot prints none of them.",
	       irqSrc0LogBudget, kIrqSrc0LogLines);
	return true;
}

void Navi48Bringup::disarmInterrupts() {
	// Do not assume disable/removeEventSource waits for callbacks. Admission
	// closes and joins first; self-close leaves every owner/source resource alive.
	if (!amdgpu::ih_close(gBringup.ih)) {
		N48LOG("irq: detach refused: IH callbacks active; resources retained");
		return;
	}
	if (intSource) {
		intSource->disable();
		if (workLoop) workLoop->removeEventSource(intSource);
		intSource->release(); intSource = nullptr;
	}
	if (workLoop) { workLoop->release(); workLoop = nullptr; }
	intArmed = false;
}

void Navi48Bringup::publishInterruptCounters() {
	if (!intArmed) return;
	setProperty("Navi48,IRQArmed", true);
	setProperty("Navi48,IRQCount", irqCount, 64);
	setProperty("Navi48,IRQEntries", irqEntries, 64);
	setProperty("Navi48,IRQEop", irqEop, 64);
	setProperty("Navi48,IRQFaults", irqFaults, 64);
	setProperty("Navi48,IRQCPErrors", irqCpError, 64);
	setProperty("Navi48,IRQOther", irqOther, 64);
	N48LOG("irq: %llu interrupts, %llu entries (eop %llu, faults %llu, cp-errors %llu, other %llu)",
	       irqCount, irqEntries, irqEop, irqFaults, irqCpError, irqOther);
}

// ---------------------------------------------------------------------------
// IOService lifecycle
// ---------------------------------------------------------------------------

// S3 step 0 (0.1.11, platform check): NVRAM navi48-s3probe=1 = ONE boot in which this driver does not attach to the card at all
// ("identify only"), so the machine's own S3 (AM5 board, USB, Wi-Fi / Bluetooth) can be measured without our GPU code in the way.
// The switch is latched once and DISARMED here (written to 0 + forced sync; on this machine a deleted variable comes back, a written
// one persists - nb/nbguard.sh), before anything it selects happens: the next boot is a normal one whatever this one ends in.
// A switch that cannot be disarmed is not run (916's rule). The latch is published on the PCI device ("Navi48,S3Probe"): RDNA4FB
// 0.0.37 drops its system sleep veto and its idle sleep assertion ONLY when it finds that property, never from NVRAM itself, so
// RDNA4FB can never be without its veto while this driver is running. Absent / 0 = exactly 0.1.10.
// (0.1.17+: in the late-start modes the driver DOES start in such a boot; the witness then takes the veto and an idle-sleep
// assertion over before it has the driver matched: s3_witness.inc afterWakeFire.)
// S3 step 1 (0.1.12, evidence): the value 2 is the same identify-only boot PLUS the witness of s3_witness.inc on the PCI device: it
// records the power messages of a real S3 in order and with their times, reads two PCI configuration words and writes nothing to
// the card. Any other value = no probe boot.
namespace { bool nb_nvram_read(const char *name, bool defaultOn = false); uint32_t nb_nvram_u32(const char *name); }
// (S3 experiment "late start") navi48-s3probe=3 = the identify-only boot with the witness, and 8 s after the wake the
// witness sets this and has the card's PCI device matched again: the driver then attaches for the FIRST time in this boot, on a
// card exactly as the wake from S3 left it, and runs its normal start: does the boot ladder work on such a card? No "second run"
// question is involved (nothing of the ladder ran before). The native desktop is forced off for that start (nb_nvram_on).
static volatile uint32_t gS3LateStart;
// (S3 step 2, increment 1) navi48-s3probe=5 = the late start with the COLD LIGHT. The witness keeps what the display code
// takes from the firmware-lit state (dcn/navi48_bootcap.h: the VBIOS window, a read-only register census) while that state still
// exists, and NVRAM navi48-s3light=<level> says how far the cold light may go in this one boot (1 = start our DAL firmware on the
// zeroed DMCUB and stop). Both switches are one-boot switches, written back to 0 when they are read.
#include "dcn/navi48_bootcap.h"
#include "dcn/navi48_roleswap_pure.h"
namespace n48bootcap { Store gStore; }
static uint32_t gS3LightLevel;          // 0 = no cold light (every other mode); set once, before the witness starts
void n48_coldlight_after_dal(Navi48Bringup *drv, uint32_t rc, uint32_t stage);   // defined next to the DMUB boot op
void n48_coldlight_before_dal(Navi48Bringup *drv);
void n48_coldlight_aux(Navi48Bringup *drv);
#include "s3_witness.inc"
static uint32_t n48_s3probe_latched() {      // 0 = normal boot, 1 = identify-only, 2 = identify-only + witness
	static uint32_t latched = 0;   // 0 = not read yet, 1 = off, 2 = mode 1, 3 = mode 2, 4 = mode 3
	if (__atomic_load_n(&gS3LateStart, __ATOMIC_ACQUIRE) != 0u) return 0u;   // The late start: this probe attaches
	if (latched == 0) {
		const uint32_t v = nb_nvram_u32("navi48-s3probe");
		const bool want = v >= 1u && v <= 5u;      // 4 = the late start WITH the native desktop activation; 0.1.20: 5 = the same with the boot capture and the cold light
		bool disarmed = false;
		if (want) {
			if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
				if (OSData *zero = OSData::withBytes("0", 1)) {
					const bool wr = options->setProperty("navi48-s3probe", zero);
					const bool syn = options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", "navi48-s3probe");
					zero->release();
					// The force-sync answers false this early (first try, 25 Nov 2026 12:12: "NOT disarmed", yet the variable read 0
					// after the boot = the write itself had worked; xnu IODTNVRAM::syncInternal returns the backing store's sync() result).
					// Disarmed = the write was taken AND reads back as 0. An unsynced 0 reaches the flash at the boot guard's own sync
					// (~90 s in, nbguard nsync), at probe-run.sh's `nvram -s` or at a clean shutdown; a reset before that only gives one
					// more identify-only boot (the safe mode: nothing of ours touches the card), which then syncs it the same way.
					const bool back0 = nb_nvram_u32("navi48-s3probe") == 0u && !nb_nvram_read("navi48-s3probe");
					disarmed = wr && back0;
					N48LOG("s3probe: disarm write %s, read back %s, force-sync %s", wr ? "taken" : "REFUSED", back0 ? "0" : "STILL SET",
					       syn ? "done" : "refused (this early in the boot; the guard's sync or a clean shutdown commits it)");
				}
				options->release();
			}
			N48LOG("s3probe: NVRAM navi48-s3probe=%u read and %s", v, disarmed ? "written back to 0: this boot is identify-only" : "NOT disarmed (the write was refused): ignored, normal boot");
		}
		latched = want && disarmed ? v + 1u : 1u;
		if (latched == 6u) {      // The cold-light level of this one boot; disarmed like the switch itself
			gS3LightLevel = nb_nvram_u32("navi48-s3light");
			if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
				if (OSData *zero = OSData::withBytes("0", 1)) { (void)options->setProperty("navi48-s3light", zero); zero->release(); }
				options->release();
			}
			if (gS3LightLevel < 1u || gS3LightLevel > 7u) { N48LOG("s3probe: navi48-s3light=%u is not a level this build knows: level 1 is used", gS3LightLevel); gS3LightLevel = 1u; }
			N48LOG("s3probe: cold light level %u for this boot (navi48-s3light written back to 0)", gS3LightLevel);
		}
	}
	return latched - 1u;
}

// (S3 resume, R2) NVRAM navi48-s3=1 = in THIS boot the driver brings the card back after a system sleep itself. Read once,
// written back to 0 at once (one boot, like navi48-s3probe); the answer is published on the PCI device as "Navi48,S3Resume" so that
// RDNA4FB (>= 0.0.38) and Navi48Framebuffer (Navi48Accel >= 0.0.18) drop their system-sleep veto in this boot only.
static uint32_t gS3Resume;      // 1 = armed for this boot
bool n48_s3_armed() { return gS3Resume != 0u; }
// PERMANENT sleep. NVRAM navi48-s3=2 = every boot allows the system sleep (not written back). Safety net: the save writes 3
// ("asleep"), a finished resume writes 2 again. A boot that reads 3 = the last boot ended inside a sleep or a resume (black screen,
// forced restart): this boot keeps the sleep veto (safe), and 2 is written again so the next boot sleeps.
static uint32_t gS3Permanent;   // 1 = navi48-s3=2 in this boot
static bool n48_s3_nvram_put(const char *v) {
	bool ok = false;
	if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
		if (OSData *d = OSData::withBytes(v, (unsigned)strlen(v))) {
			ok = options->setProperty("navi48-s3", d);
			(void)options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", "navi48-s3");
			d->release();
		}
		options->release();
	}
	return ok;
}
void n48_s3_mark(bool asleep) {
	if (!gS3Permanent) return;
	const bool ok = n48_s3_nvram_put(asleep ? "3" : "2");
	N48LOG("s3resume: permanent mode: navi48-s3=%s %s (%s)", asleep ? "3" : "2", ok ? "written" : "NOT written",
	       asleep ? "a forced restart before the resume ends gives one boot without sleep" : "the resume ended: every boot sleeps again");
}
static bool n48_s3resume_latched() {
	static uint32_t latched = 0;
	if (latched == 0) {
		const uint32_t sv = nb_nvram_u32("navi48-s3");
		if (sv == 2u) {
			gS3Permanent = 1u; latched = 2u;
			N48LOG("s3resume: NVRAM navi48-s3=2 (permanent): this boot allows the system sleep and resumes the card itself");
			gS3Resume = 1u;
			return true;
		}
		if (sv == 3u) {
			const bool ok = n48_s3_nvram_put("2");
			latched = 1u;
			N48LOG("s3resume: NVRAM navi48-s3=3: the last boot ended inside a sleep or a resume: THIS boot keeps the sleep veto; navi48-s3=2 %s for the next boot",
			       ok ? "written" : "NOT written");
			gS3Resume = 0u;
			return false;
		}
		bool want = sv == 1u, disarmed = false;
		if (want) if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
			if (OSData *zero = OSData::withBytes("0", 1)) {
				disarmed = options->setProperty("navi48-s3", zero) && nb_nvram_u32("navi48-s3") == 0u;
				zero->release();
			}
			options->release();
		}
		latched = want && disarmed ? 2u : 1u;
		if (want) N48LOG("s3resume: NVRAM navi48-s3=1 read and %s", disarmed ? "written back to 0: this boot allows the system sleep and resumes the card itself" : "NOT written back: ignored");
	}
	gS3Resume = latched == 2u ? 1u : 0u;
	return latched == 2u;
}
IOService *Navi48Bringup::probe(IOService *provider, SInt32 *score) {
	if (const uint32_t s3probe = n48_s3probe_latched()) {
		if (provider) provider->setProperty("Navi48,S3Probe", s3probe == 5u ? "identify-only + S3 witness + boot capture + late start with the COLD LIGHT after the wake: Navi48Bringup 0.1.104 did not attach (NVRAM navi48-s3probe=5, one boot)"
		                                                    : s3probe == 4u ? "identify-only + S3 witness + late start WITH the native desktop after the wake: Navi48Bringup 0.1.104 did not attach (NVRAM navi48-s3probe=4, one boot)"
		                                                    : s3probe == 3u ? "identify-only + S3 witness + late start after the wake: Navi48Bringup 0.1.104 did not attach (NVRAM navi48-s3probe=3, one boot)"
		                                                    : s3probe == 2u ? "identify-only + S3 witness: Navi48Bringup 0.1.104 did not attach (NVRAM navi48-s3probe=2, one boot)"
		                                                                    : "identify-only: Navi48Bringup 0.1.104 did not attach (NVRAM navi48-s3probe=1, one boot)");
		N48LOG("probe: identify-only boot (navi48-s3probe=%u): not attaching", s3probe);
		if (s3probe >= 2u) n48_s3_witness_start(provider, s3probe >= 3u, s3probe >= 4u, s3probe == 5u);
		return nullptr;
	}
	uint32_t on = 0;
	if (!PE_parse_boot_argn("navi48bringup", &on, sizeof(on)) || on == 0) return nullptr;
	if (!super::probe(provider, score)) return nullptr;
	if (n48_s3resume_latched() && provider)
		provider->setProperty("Navi48,S3Resume", gS3Permanent ? "the kernel driver brings the card back after a system sleep (NVRAM navi48-s3=2, every boot)" : "the kernel driver brings the card back after a system sleep in this boot (NVRAM navi48-s3=1, one boot)");
	auto *pci = OSDynamicCast(IOPCIDevice, provider);
	if (!pci) return nullptr;
	uint32_t vendorDevice = pci->configRead32(kIOPCIConfigVendorID);
	uint16_t device = static_cast<uint16_t>(vendorDevice >> 16);
	// UNI: one kext, a table of cards (amd/card_profile.h). Navi 48 = the 0.0.969 path unchanged; Navi 44 = survey only unless navi48-n44.
	const amdgpu::CardProfile *prof = (vendorDevice & 0xffff) == 0x1002 ? amdgpu::card_profile_for_device(device) : nullptr;
	if (!prof) {
		N48LOG("probe: 0x%08x not an RDNA4 card this driver knows, ignoring", vendorDevice); return nullptr;
	}
	static amdgpu::CardKind claimed = amdgpu::CardKind::Unknown;   // one card kind per boot: the profile is driver-wide
	if (claimed != amdgpu::CardKind::Unknown && claimed != prof->kind) {
		N48LOG("probe: %s (0x%04x) ignored: this boot already drives a %s", prof->chip, device, amdgpu::card().chip); return nullptr;
	}
	claimed = prof->kind;
	amdgpu::card_profile_select(prof);
	if (prof->kind == amdgpu::CardKind::Navi48)
		N48LOG("probe: Navi 48 %s (0x%04x) — bring-up enabled", device == 0x7550 ? "RX 9070/XT" : "R9700", device);
	else
		N48LOG("probe: %s (0x%04x, %s) — profile not yet proven on a card: survey only unless boot-arg navi48-n44=<stage>", prof->chip, device, prof->gfx);
	return this;
}

#include "service_boot_capture.inc"
#include "Navi48BringupSensors.inc"

namespace { bool nb_nvram_on(); bool nb_rates_on(); bool nb_dp2_on(); }   // 844 (N1) / 851 (N3) / 858 (C3 M-B2): defined with nativeBoot() below
// HDMI40-BEGIN
namespace { uint32_t nb_nvram_u32(const char *name); }
// HDMI40-END
bool Navi48Bringup::start(IOService *provider) {
	n48captureboot::StartScope startup(clockCaptureGate,reinterpret_cast<uintptr_t>(current_thread()));
	if (!startup) return false;
	if (!super::start(provider)) return false;
	if (gS3Resume && (s3WatchCall = thread_call_allocate(s3WatchFire, this))) {      // Not armed 5 minutes after start = this driver vetoes the sleep itself
		uint64_t deadline = 0; clock_interval_to_deadline(300, kSecondScale, &deadline); thread_call_enter_delayed(s3WatchCall, deadline);
	}
	publishBootSwitches();   // FIRST, before any nub exists: Navi48Accel reads "Navi48,BootDefaults" from here
	// RDNA4FB (>= 0.0.52) offers macOS the 4K's hardware cursor only when this kernel clears CM_BYPASS on the cursor pipes:
	// without it the sprite is programmed but never reaches the screen. 1 = cleared; absent / 0 = not (NVRAM navi48-nocmfix=1).
	setProperty("Navi48,CursorCm", ::navi48_nvram_u32("navi48-nocmfix") == 1u ? 0ull : 1ull, 32);
	if (!getProperty("Navi48,CursorCmHold")) setProperty("Navi48,CursorCmHold", 0ull, 32);   // RDNA4FB 0.0.54 reads it (present = obey)
// VTGVA-BEGIN
	gGvaLatched = ::navi48_nvram_u32("navi48-gva")==1u;
// VTGVA-END
// HDMI47-BEGIN
	n48dcn::hdmiRetimeLatch(::navi48_nvram_u32("navi48-hdmirate")==1u);   // same-clock HDMI rate trial: latched once, no IO here
// HDMI47-END
// VCN43-BEGIN
// VCN49-BEGIN
// VCN50-BEGIN
	// VCN power/clock window is admitted only by the retained-owner
	// runtime path. Startup latches policy; it performs no VCN operation.
	const uint32_t vcn49Mode = ::navi48_nvram_u32("navi48-vcnrt");
	if(vcn49Mode==2u){
		n48vcn50::latchMode(2u);
		setProperty("Navi48,VCN50", "enabled: retained 160Hz owner; baseline-relative DML; reviewer card validation required");
	}else n48vcnrt::latch(vcn49Mode==1u);
#if 0
// VCN50-END
	// Fail-closed checkpoint: the DID-only proof does not cover the retained
	// 313 MHz FCLK state (see VCN49_REPORT.md and the real-DML host regression).
	// Read once as before. Mode 1 keeps 927; mode 2 admits neither runtime nor
	// the legacy boot experiment, even if navi48-vcn was left set separately.
	const uint32_t vcn49Mode = ::navi48_nvram_u32("navi48-vcnrt");
	n48vcnrt::latch(vcn49Mode==1u);
	if(vcn49Mode==2u)setProperty("Navi48,VCN49", "closed: 313MHz FCLK watermark coverage and bounded recovery unqualified");
// VCN50-BEGIN
#endif
// VCN50-END
#if 0
// VCN49-END
	n48vcnrt::latch(::navi48_nvram_u32("navi48-vcnrt")==1u);
// VCN49-BEGIN
#endif
// VCN49-END
// VCN48-BEGIN
	if(n48vcnrt::enabled())setProperty("Navi48,VCNService",1u,32);
// VCN48-END
// VCN49-BEGIN
	if (vcn49Mode!=2u && !n48vcnrt::enabled()) {
#if 0
// VCN49-END
	if (!n48vcnrt::enabled()) {
// VCN49-BEGIN
#endif
// VCN49-END
// VCN43-END
	// 909: latched once. No VCN work (including reporting) on the default path.
	// 911: or the NVRAM variable navi48-vcn (set with `nvram navi48-vcn=N`, no EFI config change). A boot-arg, also navi48-vcn=0,
	// always wins (the escape hatch when the variable is set). Read once, here; user space clears the variable after its boot.
	if (!PE_parse_boot_argn("navi48-vcn", &vcnStage, sizeof(vcnStage))) {
		vcnStage = ::navi48_nvram_u32("navi48-vcn");
		// 916: a one-shot switch read from NVRAM DISARMS ITSELF here, before anything it selects can run: boot K (914, navi48-vcn=4)
		// panicked on every boot because the variable was still there on the next one. Delete + forced sync through the /options
		// properties `nvram -d` / `nvram -s` use (IONVRAM-DELETE-PROPERTY, IONVRAM-FORCESYNCNOW-PROPERTY). A boot-arg is not touched.
		if (vcnStage) {
			bool gone = false;
			if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
				const bool del = options->setProperty("IONVRAM-DELETE-PROPERTY", "navi48-vcn");
				const bool syn = options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", "navi48-vcn");
				gone = del && syn && options->getProperty("navi48-vcn") == nullptr;
				options->release();
			}
			N48LOG("vcn: NVRAM navi48-vcn=%u read and %s for the next boot", vcnStage, gone ? "DELETED" : "NOT deleted (the delete was refused)");
			setProperty("Navi48,VCNSwitchDisarmed", gone ? "yes" : "no");
			if (!gone) vcnStage = 0;   // a switch that cannot be disarmed is not run
		}
	}
// VCN43-BEGIN
	} // runtime mode never runs the legacy boot VCN stages
// VCN43-END
	// Candidate identity only; no startup probe or clock mutation. A one-shot
	// userspace clock tool must see this exact marker before opening a client.
	setProperty("Navi48,ClockRecoveryCandidate", "773-clock-recovery-v1");
	if (!gVramMmLock) gVramMmLock = IOLockAlloc();   // never freed: a verb may hold it at stop
	if (!gScanoutLock) gScanoutLock = IOLockAlloc(); // Never freed, same reason
	if (!gFmLock) gFmLock = IOLockAlloc();           // (switch 74, flip mode) never freed, same reason
	if (!gSfLock) gSfLock = IOLockAlloc();           // (`scanout full`'s published capture) never freed, same reason
	if (!amdgpu::gTlb83Lock) amdgpu::gTlb83Lock = IOLockAlloc();   // (switch 83's leaf lock) never freed, same reason
	pciDevice = OSDynamicCast(IOPCIDevice, provider);
	gBringupPci = pciDevice;
	gBringupSelf = this;
	navi48_fbwc_boot();   // Boot-arg navi48-fbwc=1 only; otherwise returns at once
	// The host-page range guard's RAM top, derived once from the EFI memory map. HERE because it
	// must run exactly once, single-threaded, before any hook exists and therefore long before gfxc_read can be called; it
	// reads boot_args only, touches no register, and on every failure path leaves the guard at 0.0.385's constant.
	n48::hw_hook_ramtop_init();
	{   // 915: evidence only (see hw_hook_arv_probe): what boot.efi forwarded for the authenticated root, before this driver touches anything
		static char arv[400];
		n48::hw_hook_arv_probe(arv, sizeof arv);
		N48LOG("arv at start: %s", arv);
		setProperty("Navi48,ArvAtStart", arv);
	}
	n48::hw_hook_arv_watch_start();      // 918: the ARV watch (its own thread); what the previous boot left is published now
	N48LOG("arv watch: breadcrumb of the previous boot: %s", n48::hw_hook_arv_prev());
	setProperty("Navi48,ArvCrumbPrevious", n48::hw_hook_arv_prev());
	if (!pciDevice) { N48LOG("start: no PCI provider"); return false; }
	pciDevice->setMemoryEnable(true);
	latchPciBars(pciDevice);   // (review item A) every BAR's FULL base and size, once, for BoImportHost's device-page refusal

	if (!mapRegisters()) { N48LOG("start: BAR5 unavailable — aborting"); return false; }
	if (!probeMemSize())  { N48LOG("start: MMIO not usable — aborting"); unmapRegisters(); return false; }
	if (!loadOnDieDiscovery()) {
		N48LOG("start: IP discovery unavailable — MMIO works, but no register map");
	} else if (!cardConfirmed()) {
		// UNI: the discovery table does not confirm the PCI ID's profile, or the card is a not-yet-proven one (Navi 44) and the
		// tester did not allow a step: read-only survey, then stay attached with the registry properties and nothing else.
		surveyIPs();
		surveyPSP();
		N48LOG("start: %s survey done — no engine, display or firmware step on this boot", amdgpu::card().chip);
		return true;
	} else {
		resolvePortSwap();   // 841: BEFORE the first display register read (the surveys, the DCN bind, every engine)
		{   // 844 (N1): say EARLY that the kernel will activate the displays itself, so the userland service waits instead of starting its own activation
			uint32_t safeX = 0;
			(void)nb_rates_on();   // 851: latch the boot-rates switch before the guard can clear it
			(void)nb_dp2_on();     // 858: ... and the second-DisplayPort-display switch
// HDMI40-BEGIN
			n48dcn::hdmiEdidLatch(nb_nvram_u32("navi48-hdmiedid"));
// HDMI40-END
			// 888: ... and the GFX clock gating switch. 887 read it after the ladder, seconds after "pending" below: the guard had
			// already written it back to 0 and the step never ran.
			gGfxCgSwitch = ::navi48_nvram_u32("navi48-gfxcg") == 1u ? 2u : 1u;
			// 890: ... and the IOSurface row-alignment switch (one boot per arming, like clock gating)
			gNavi48SurfAlignSwitch = ::navi48_nvram_u32("navi48-surfalign") == 1u ? 2u : 1u;
			// 891: ... and the GFX clock switch (one boot per arming): told to the SMU setup before the ladder runs
			gGfxMaxSwitch = ::navi48_nvram_u32("navi48-gfxmax") == 1u ? 2u : 1u;
			amdgpu::smu_boot_clamp_waive(gGfxMaxSwitch == 2u);
			// 906: ... and the GFX soft minimum (one boot per arming; only together with the waived maximum)
			amdgpu::smu_boot_gfx_min(gGfxMaxSwitch == 2u ? n48idlex::gfx_min_mhz(::navi48_nvram_u32("navi48-gfxmin")) : 0u);
			// REVIEW 958: ... and the FCLK soft minimum (NVRAM navi48-fclkmin in MHz; absent = no request, the firmware scales FCLK by activity)
			amdgpu::smu_boot_fclk_min(n48idlex::fclk_min_mhz(::navi48_nvram_u32("navi48-fclkmin")));
			// ... and the RX 9060 XT memory floor (NVRAM navi48-n44mem: bit 0 UCLK, bit 1 FCLK). The SMU setup sends it only on a
			// Navi 44 card. 0.1.96: absent / 0 = UCLK (the default: 3 Dec 2026 the tester's card acknowledged the 1258 MHz hard minimum and
			// the top-of-screen flicker was gone); 1..3 as before; 4 = no request (the firmware switches the memory clock by load again).
			{ const uint32_t nm = ::navi48_nvram_u32("navi48-n44mem"); amdgpu::smu_boot_n44_mem_floor(nm == 0u ? 1u : nm <= 3u ? nm : 0u); }
			// ... and the RX 9060 XT p-state trial for VCN power requests (NVRAM navi48-n44vcn: 1 = allow forced for the request,
			// 3 = and kept; 0.1.105: absent / 0 = automatic (forced and kept only while a lit display's blank is shorter than the UCLK
			// p-state watermark), 4 = off). amd/vcn_runtime_dcn.inc.
			n48dcn::vcnrtPstateTrial(::navi48_nvram_u32("navi48-n44vcn"));
			{   // ... and the RX 9060 XT display clock trial (NVRAM navi48-n44disp: 1 = ranges asked, 2 = and the 600 MHz floors).
				// Value 2 changes a clock under a lit display and nothing in this driver has seen that on this card: like navi48-vcn (916)
				// it DISARMS ITSELF here, before anything it selects runs, and is not run when it cannot be deleted.
				uint32_t nd = ::navi48_nvram_u32("navi48-n44disp");
				// Absent / 0 = value 3 (every boot) by default: the setting the tester's RX 9060 XT ran with since 0.1.101 (75 Hz kept
				// across restarts, no flicker, hardware video with the p-state guard). The SMU setup sends it on a Navi 44 card only; 4 = nothing.
				const bool dispDefault = nd == 0u;
				if (dispDefault) nd = 3u;
				// Value 3 = the same request on EVERY boot (no disarm). The request ran on a tester's RX 9060 XT with value 2 (3 Dec 2026, kernel
				// DAL hard minimum 600 MHz acknowledged for both clocks, 272727 -> 620689 kHz, 75 Hz selected and measured).
				const bool everyBoot = nd == 3u;
				if (everyBoot) { nd = 2u; if (!dispDefault) { setProperty("Navi48,N44DisplayClockDisarmed", "not asked (navi48-n44disp=3: every boot)"); N48LOG("display clock: NVRAM navi48-n44disp=3: the 600 MHz floors are asked on every boot"); } }
				if (nd > 2u) nd = 0u;
				if (nd == 2u && !everyBoot) {
					// Written back to 0 and judged by the read-back, as navi48-s3probe is since 0.1.13. 0.1.97 deleted it and wanted the
					// forced sync to succeed too: this early the sync answers false, so on the tester's card (3 Dec 2026) the trial was
					// taken for not disarmed and only the ranges were asked (DISPCLK / DPPCLK 147 .. 2000 MHz, answered).
					bool wr = false, syn = false;
					if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
						if (OSData *zero = OSData::withBytes("0", 1)) {
							wr = options->setProperty("navi48-n44disp", zero);
							syn = options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", "navi48-n44disp");
							zero->release();
						}
						options->release();
					}
					const bool gone = wr && ::navi48_nvram_u32("navi48-n44disp") == 0u;
					N48LOG("display clock trial: NVRAM navi48-n44disp=2 read; disarm write %s, read back %s, force-sync %s: %s", wr ? "taken" : "REFUSED",
					       gone ? "0" : "STILL SET", syn ? "done" : "refused (this early; the guard's sync or a clean shutdown commits it)",
					       gone ? "the floors are asked in this boot only" : "NOT disarmed: only the ranges are asked");
					setProperty("Navi48,N44DisplayClockDisarmed", gone ? (syn ? "yes (synced)" : "yes (sync later)") : "no");
					if (!gone) nd = 1u;
				}
				amdgpu::smu_boot_n44_disp_trial(nd);
				{   // The floor asked (NVRAM navi48-n44dispmhz 600 .. 750, absent = 600): 165 Hz of a 2560x1440 monitor needs 666.667 MHz of display clock
					const uint32_t wantMhz = ::navi48_nvram_u32("navi48-n44dispmhz");
					if (wantMhz) { amdgpu::smu_boot_n44_disp_want(wantMhz); N48LOG("display clock: NVRAM navi48-n44dispmhz=%u: the floors asked on a Navi 44 card are %u MHz", wantMhz, amdgpu::smu_boot_n44_disp_want_mhz()); setProperty("Navi48,N44DisplayClockWanted", (unsigned long long)amdgpu::smu_boot_n44_disp_want_mhz(), 32); }
				}
			}
			// 908: ... and the media power-down (one boot per arming)
			amdgpu::smu_boot_mm_off(::navi48_nvram_u32("navi48-mmoff") == 1u);
			{   // REVIEW 959: the PCIe links' ASPM state as found, and NVRAM navi48-noaspm=1 (one boot per arming) switches it off
				char pl[320];
				n48_pcie_describe(pciDevice, pl, sizeof(pl));
				setProperty("Navi48,PcieLinkAtStart", pl);
				N48LOG("pcie: links at start: %s", pl);
				if (::navi48_nvram_u32("navi48-noaspm") == 1u) {
					const unsigned changed = n48_pcie_aspm_off(pciDevice);
					n48_pcie_describe(pciDevice, pl, sizeof(pl));
					setProperty("Navi48,PcieAspmPolicy", changed ? "switched off (navi48-noaspm)" : "switch on, nothing was enabled");
					setProperty("Navi48,PcieLinkAfterSwitch", pl);
					N48LOG("pcie: ASPM switched off on %u hop(s): %s", changed, pl);
				} else setProperty("Navi48,PcieAspmPolicy", "left as found (no request)");
			}
			{   // REVIEW 960: what the SMU is told for the time the VCN is powered (amd/vcn_hint_pure.h): NVRAM navi48-vcnhint = up to
				// four "0x" + hexadecimal words separated by commas (the registry key's form; 0.0.961: a list); absent / "0" / any other
				// shape = no hint (the behaviour up to 0.0.959). The root-only registry key Navi48VcnPowerHint replaces it for the boot.
				char hw[64];
				uint32_t words[n48vhint::kMaxHints] = {};
				const size_t hl = nb_nvram_text("navi48-vcnhint", hw, sizeof(hw));
				const int count = hl ? n48vhint::parse_list(hw, (unsigned)hl, words) : -1;
				if (count > 0) amdgpu::vcn50HintSet(words, (unsigned)count);
				char ht[960];
				amdgpu::vcn50HintDescribe(ht, sizeof(ht));
				setProperty("Navi48,VcnPowerHintAtStart", ht);
				N48LOG("vcn power hint at start: %s", ht);
			}
			// 912: ... and, for VCN stage 3 only, one PowerUpVcn of instance 0 in the same place of the SMU boot sequence
			amdgpu::smu_boot_vcn_on(vcnStage >= 3u && vcnStage <= 4u);   // 914: stage 4 = stage 3 + the IB test, same bracket
			// 913: ... and stage 3 itself (firmware LOAD, DPG start through PSP, ring test, DPG stop) runs INSIDE that sequence,
			// between its PowerUpVcn and its PowerDownVcn: the block is off again before any display work. No user client, no
			// round and no other PSP user exists at that point, which is what `established` stood for at the late call site.
			if (vcnStage >= 3u && vcnStage <= 4u) amdgpu::smu_boot_vcn_hook([](void *p) {
				auto *self = static_cast<Navi48Bringup *>(p);
				n48vcn::runStages(*self, self->vcnStage, self->onDieDisc, n48::kDiscTmrSize, &self->dev, &gBringup.psp, true, &gBringup);
			}, this);
			// 893: ... and the idle experiment bits (one boot per arming; amd/n48_idlex_pure.h), before the ladder reaches the scheduler
			amdgpu::idlex_set(n48idlex::bits_from_nvram(::navi48_nvram_u32("navi48-idlex")));
			// 903: ... and the user-queue off switch (one boot per arming): application sessions stay on the shared kernel ring
			if (::navi48_nvram_u32("navi48-nouserq") == 1u) amdgpu::mes_userq_force_off();
			setProperty("Navi48,UserQ", amdgpu::mes_userq_forced_off() ? "off for this boot (NVRAM navi48-nouserq=1): the boot-arg navi48-userq is ignored" :
			            amdgpu::tester_desktop() ? "tester desktop step: every application session on its own queue (mode 3) unless the boot-arg navi48-userq says otherwise" : "as the boot-arg navi48-userq says");
			{   // WindowServer first (amd/mes_v12_1.cpp mes_ws_prio). NVRAM navi48-wsprio: 1 = top priority for the kernel ring,
				// 3 = also preemptible application IBs; THIS boot only (deleted here before anything it selects runs). +16 = every boot.
				const uint32_t wp = ::navi48_nvram_u32("navi48-wsprio");
				uint32_t bits = wp & 3u;
				if (bits && !(wp & 16u)) {
					bool gone = false;
					if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
						const bool del = options->setProperty("IONVRAM-DELETE-PROPERTY", "navi48-wsprio");
						const bool syn = options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", "navi48-wsprio");
						gone = del && syn && options->getProperty("navi48-wsprio") == nullptr;
						options->release();
					}
					N48LOG("wsprio: NVRAM navi48-wsprio=%u read and %s for the next boot", wp, gone ? "DELETED" : "NOT deleted (the experiment does not run)");
					if (!gone) bits = 0u;
				}
				amdgpu::mes_ws_prio_set(bits);
				setProperty("Navi48,WsPrio", bits == 0u ? "off" : bits == 1u ? ((wp & 16u) ? "on: WindowServer's ring at the top queue priority (every boot)" : "on for this boot: WindowServer's ring at the top queue priority")
				            : ((wp & 16u) ? "on: WindowServer's ring at the top queue priority + preemptible application IBs (every boot)" : "on for this boot: WindowServer's ring at the top queue priority + preemptible application IBs"));
			}
			{   // 945: the "wide" user-queue experiment. 1 = THIS boot only: the variable is deleted here, before anything it selects can run
				// (916's rule: a one-shot switch that cannot be disarmed is not run). 2 = every boot, until the variable is removed.
				const uint32_t uqw = ::navi48_nvram_u32("navi48-uqwide");
				bool wide = uqw == 2u;
				if (uqw == 1u) {
					if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
						const bool del = options->setProperty("IONVRAM-DELETE-PROPERTY", "navi48-uqwide");
						const bool syn = options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", "navi48-uqwide");
						wide = del && syn && options->getProperty("navi48-uqwide") == nullptr;
						options->release();
					}
					N48LOG("userq: NVRAM navi48-uqwide=1 read and %s for the next boot", wide ? "DELETED" : "NOT deleted (the experiment does not run)");
				}
				if (wide) amdgpu::mes_userq_set_wide();
				setProperty("Navi48,UserQWide", wide ? (uqw == 2u ? "on (NVRAM navi48-uqwide=2)" : "on for this boot (NVRAM navi48-uqwide=1)") : "off");
			}
			{   // The busy boost (amd/n48_boost_pure.h). 1 = THIS boot only: the variable is deleted here before it can act, so a boot
				// that turns out bad is followed by one without it (945's rule). 2 = every boot until the variable is removed.
				const uint32_t bst = ::navi48_nvram_u32("navi48-boost");
				bool boost = n48boost::nvram_always(bst);
				if (n48boost::nvram_once(bst)) {
					if (IORegistryEntry *options = IORegistryEntry::fromPath("/options", gIODTPlane)) {
						const bool del = options->setProperty("IONVRAM-DELETE-PROPERTY", "navi48-boost");
						const bool syn = options->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", "navi48-boost");
						boost = del && syn && options->getProperty("navi48-boost") == nullptr;
						options->release();
					}
					N48LOG("boost: NVRAM navi48-boost=1 read and %s for the next boot", boost ? "DELETED" : "NOT deleted (the boost does not run)");
				}
				amdgpu::idle_boost_set(boost);
				{ const uint32_t wsp = ::navi48_nvram_u32("navi48-wspoke"); const bool wsOn = wsp != 2u; amdgpu::idle_boost_wspoke_set(wsOn);
				  setProperty("Navi48,BoostWsPoke", wsOn ? "on: a stuck core is poked while WindowServer's ring has work, boost or not (NVRAM navi48-wspoke=2 turns it off)" : "off (NVRAM navi48-wspoke=2)"); }
				setProperty("Navi48,BusyBoost", boost ? (bst == 2u ? "on (NVRAM navi48-boost=2): no idle poke while application queues keep the GPU busy (12 ms in 100 ms, held 250 ms)"
				                                                   : "on for this boot (NVRAM navi48-boost=1): no idle poke while application queues keep the GPU busy (12 ms in 100 ms, held 250 ms)") : "off");
			}
			{   // 895: the application allow-list of the last verified boot (NVRAM navi48-applist; the guard clears it now and writes it again
				// after this boot is verified), so a program that opens the driver during login is not refused
				static char listText[n48applist::kMaxText]; static uint64_t listKeys[n48applist::kMaxKeys];
				const size_t len = nb_nvram_text("navi48-applist", listText, sizeof(listText));
				const uint32_t nKeys = len ? n48applist::parse(listText, len, listKeys) : 0u;
				const uint32_t onList = nKeys ? amdgpu::n1c_app_allow_preload(listKeys, nKeys) : 0u;
				char al[96];
				snprintf(al, sizeof(al), "%u key(s) read from NVRAM (%u bytes), %u on the allow-list at the start of the boot", nKeys, (unsigned)len, onList);
				setProperty("Navi48,AppListEarly", al);
				setProperty("Navi48,AppListEarlyMax", static_cast<unsigned long long>(n48applist::kMaxKeys), 32);   // Nb/applist.py writes this many keys
			}
			setProperty("Navi48,SurfaceRowAlign", gNavi48SurfAlignSwitch == 2u ? "armed (published when the accelerator config is filled)" : "off");
			if (nb_nvram_on() && !PE_parse_boot_argn("-x", &safeX, sizeof(safeX))) setProperty("Navi48,NativeBoot", "pending");
		}
		surveyIPs();
		surveyPSP();
		surveySMU();
		if (!PE_parse_boot_argn("navi48-stage", &targetStage, sizeof(targetStage)))   // 974: an unproven card climbs to its tester step by itself
			targetStage = gUnprovenStageCap != ~0u ? gUnprovenStageCap : 0;
		if (targetStage > gUnprovenStageCap) {   // UNI: an unproven card never climbs past the step its tester allowed
			N48LOG("stages: navi48-stage=%u capped to %u (navi48-n44) on %s", targetStage, gUnprovenStageCap, amdgpu::card().chip);
			targetStage = gUnprovenStageCap;
		}
		if (targetStage) N48LOG("stages: navi48-stage=%u (mac-amdgpu BringupStage numbering; 5 = PSP SOS)", targetStage);
		// Arm the host side before the ladder so stage 2 (IHInit) can bring the
		// ring up with ENABLE_INTR=1. The GPU cannot assert until then.
		// On by default as of 0.0.35: proven on hardware — the MSI
		// source arms, the IH ring runs with ENABLE_INTR=1, and the handler
		// drains and classifies (6 interrupts / 7 entries / 4 EOP / 3 faults on
		// a stage-17 run) with no storm. navi48-interrupts=0 falls back to the
		// polled path, which is unchanged.
		uint32_t wantIrq = 1;
		PE_parse_boot_argn("navi48-interrupts", &wantIrq, sizeof(wantIrq));
		if (wantIrq != 0) gBringup.wantInterrupts = armInterrupts();
		stagePSP();        // no-op unless navi48-psp=1 or navi48-stage>=5
		publishInterruptCounters();
	}
	captureBootClocks(); // sole callsite, still in the private start window
	capturePostEngineTelemetry(); // opt-in, bounded, after all engines/clock queries and before public clients
	// The read-only raster device the AGDC LINKCFG reply reads through
	// (n48dcn::liveRaster), built here - after stagePSP built the device context, before the Phase 4 block below can install
	// any hook that calls it. No register is read or written by attach; it arms nothing (bind() still does that, on verbs 74-77).
	n48dcn::attach(this);
	// ---- Phase 4 route experiment (navi48-accel-experiment=1) ----
	// Apple's accelerator personalities all carry IOPropertyMatch
	// { LoadAccelerator }, so the accelerator only attaches once something
	// declares the card ready — normally Apple's own framebuffer/wrangler,
	// which cannot drive DCN 4.0.1. Publishing the property ourselves is the
	// entire entry condition, and our Info.plist carries a second personality
	// offering AMDRadeonX6000_AMDNavi21GraphicsAccelerator our device ID.
	//
	// What this is for: measuring how far Apple's generation-agnostic
	// accelerator code (92 of its 131 classes) gets on GFX12 hardware before it
	// touches something GFX10-specific. See notes/PHASE4-ROUTES.md. It is
	// expected to fail — the question is WHERE.
	//
	// Off by default: Apple's driver will program this card believing it is a
	// Navi 21, and the display is on the same card.
	{
		uint32_t accelExp = 0;
		accelExperimentArmed = PE_parse_boot_argn("navi48-accel-experiment", &accelExp,
		                                          sizeof(accelExp)) && accelExp != 0;
		if (accelExperimentArmed) {
			// ARMED, NOT FIRED. Everything this experiment does now happens on
			// demand through the user client (`navi48test accel fire`).
			//
			// Firing at boot was the original design and it is unsafe unattended:
			// Apple's accelerator drives real hardware through our TTL, and if that
			// panics, a boot-time trigger panics again on every subsequent boot.
			// Recovery needs someone at the OpenCore picker. Fired from userspace
			// instead, the worst case is one reboot back to a clean machine.
			N48LOG("accel-experiment: ARMED (not fired). Run `navi48test accel fire` "
			       "to install the TTL hook and let Apple's accelerator match.");
			setProperty("Navi48,AccelExperiment", "armed — fire with navi48test accel fire");
		}
		// MILESTONE 3 step 1: the IH -> Apple completion bridge can be
		// armed at boot instead of by a verb, which is what makes it part of a
		// self-driving driver rather than an instrument. Arming is only a flag —
		// the bridge resolves Apple's scheduler at fire time and refuses on its
		// own guards until the accelerator exists — so this is safe at start().
		// Default OFF: a boot without the arg behaves exactly as 0.0.234.
		// MILESTONE 3 step 2: announce the exposure gate at start(), so a
		// boot log says what `fire` will decide before anything fires. The decision
		// itself is made in the fire path, where the self-test result is final.
		{
			uint32_t gate = 1;
			PE_parse_boot_argn("navi48-accel-gate", &gate, sizeof(gate));
			static const char *gateWhy[] = {
				"closed: LoadAccelerator will NEVER be published",
				"self-test: LoadAccelerator only after the stage-17 compute dispatch passes",
				"forced open: LoadAccelerator published without requiring the self-test",
			};
			N48LOG("accel-gate: navi48-accel-gate=%u — %s", gate,
			       gate <= 2 ? gateWhy[gate] : "unknown mode, treated as self-test");
			setProperty("Navi48,AccelGateMode", static_cast<uint64_t>(gate), 32);
		}
		// MILESTONE 3 step 3: the boot chain. A bitmask, default 0 = OFF,
		// so a boot that does not ask for it behaves exactly as 0.0.236 did and
		// every verb keeps working for diagnosis.
		{
			uint32_t chain = 0;
			PE_parse_boot_argn("navi48-boot-chain", &chain, sizeof(chain));
			n48::hw_hook_boot_chain_configure(chain);
			if (chain) {
				const uint64_t upUs = n48::hw_hook_uptime_us();
				N48LOG("boot-chain: [up %llu.%06llu s] navi48-boot-chain=%#x — %s%s%s%s%s. The accelerator-start "
				       "sequence will run in-kext with no ssh verb.", (unsigned long long)(upUs / 1000000ull),
				       (unsigned long long)(upUs % 1000000ull), chain,
				       (chain & 1) ? "phase A (accelerator-start chain)" : "phase A OFF",
				       (chain & 2) ? " + phase B (submission takeover)" : "",
				       (chain & 8) ? " + ringmap at arming (0.0.269)" : "",
				       (chain & 4) ? " + THE DRAIN (0.0.269: every SDMA submission translated before its doorbell)" : "",
				       (chain & 0x20) ? " + THE CONTEXT LATCH (no client VM context until every protection is live)" : "");
				setProperty("Navi48,BootChainMode", static_cast<uint64_t>(chain), 32);
			}
		}
		// MILESTONE 3 step 2: the shader cache. Arming is only a flag — the
		// blob is opened and validated on the first arm, and the substitution itself
		// cannot run until a residency copy happens — so this is safe at start().
		// Default OFF: a boot without the arg behaves exactly as 0.0.238.
		uint32_t shaderCache = 0;
		if (PE_parse_boot_argn("navi48-shader-cache", &shaderCache, sizeof(shaderCache)) && shaderCache) {
			navi48_shadercache_control(1, nullptr, 0);
			N48LOG("accel-experiment: navi48-shader-cache=1 — the hash-keyed shader cache is ARMED "
			       "from start(); every residency copy will be scanned and substituted.");
			setProperty("Navi48,ShaderCache", "armed-at-boot");
		}
		uint32_t eopBridge = 0;
		if (PE_parse_boot_argn("navi48-eop-bridge", &eopBridge, sizeof(eopBridge)) && eopBridge) {
			n48::hw_hook_eop_bridge_control(1, nullptr, 0);
			N48LOG("accel-experiment: navi48-eop-bridge=1 — the completion bridge is ARMED "
			       "from start(); end-of-pipe interrupts will drive Apple's own retire.");
			setProperty("Navi48,EopBridge", "armed-at-boot");
		}
	}

	N48LOG("start: done (VRAM %u MiB, %u IPs)", vramMB, ipDiscovery.isValid() ? ipDiscovery.ipCount() : 0);
	if (!getProperty("PSP,Stage")) setProperty("Navi48,Stage", "survey-readonly");
	if (!startup.publish()) return false;
	nativeBoot();   // 844 (N1): while this start() has not returned the PCI device stays busy and WindowServer configures no display
	uint32_t liveMetrics=0;
	setProperty("Navi48,LiveTelemetryVersion",static_cast<uint64_t>(NAVI48_LIVE_TELEMETRY_VERSION),32);
	setProperty("Navi48,LiveTelemetryArmed",PE_parse_boot_argn("navi48-live-metrics",&liveMetrics,sizeof(liveMetrics)) &&
	    liveMetrics==1 && clockCaptureGate.pinnedReadCurrent(&dev));
	// 909: AFTER the entire ladder and nativeBoot(), including adoption/arm
	// and boot-rate setup; BEFORE publishing this service. No earlier work moves.
	{   // 915: the same reading at the end of start: a different hash = the forwarded bytes changed while this driver started
		static char arv[400];
		n48::hw_hook_arv_probe(arv, sizeof arv);
		N48LOG("arv at end of start: %s", arv);
		setProperty("Navi48,ArvAtEnd", arv);
	}
	N48LOG("arv watch: %s", n48::hw_hook_arv_summary());      // 918
	setProperty("Navi48,ArvWatch", n48::hw_hook_arv_summary());
	if (vcnStage >= 3u && vcnStage <= 4u) {   // 913: ran inside the SMU boot sequence (or did not: say so); here only the power evidence
		char s[160];
		snprintf(s, sizeof s, "PowerUpVcn acked %u (response %#x), PowerDownVcn acked %u", amdgpu::smu_boot_vcn_on_acked(),
		         amdgpu::smu_boot_vcn_on_response(), amdgpu::smu_boot_vcn_off_acked());
		setProperty("Navi48,VCNBootPower", s);
		if (!getProperty("Navi48,VCNStatus")) setProperty("Navi48,VCNStatus", "VCN_STAGE=3 STOP reason=the-boot-sequence-hook-did-not-run (stage 3 / 4)");
	} else if (vcnStage) {
		auto *nativeState=OSDynamicCast(OSString,getProperty("Navi48,NativeBoot"));
		const bool established=nativeState && nativeState->isEqualTo("active") &&
		    gBringup.dev==&dev && gBringup.reached==amdgpu::BringupStage::ComputeDispatch;
		n48vcn::runStages(*this,vcnStage,onDieDisc,n48::kDiscTmrSize,&dev,&gBringup.psp,established,&gBringup);
	}
	armFinalReset();      // After the ladder, so the stage it reached is known
	armUsbQuiesce();      // Before registerService (the platform halt action is installed by it)
	registerService();
	return true;
}


#include "Navi48BringupNativeBoot.inc"

#include "Navi48BringupAccelExperiment.inc"

// Normal IOService termination defers completion while the HDMI executor owns
// mappings. This is deliberately dormant: no qualified hardware Ops register.
bool Navi48Bringup::configureHdmiWorker(void *context, const n48hdmiworker::Ops &ops) {
	if (hdmiLifetimeHeld || hdmiTerminationCall || !getProvider()) return false;
	hdmiTerminationCall = thread_call_allocate_with_options(finishHdmiTermination,
	    this, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
	if (!hdmiTerminationCall) return false;
	if (!hdmiWorker.init(context, ops)) {
		thread_call_free(hdmiTerminationCall); hdmiTerminationCall = nullptr;
		return false;
	}
	// Prevent freeing service/provider/context while recovery is outstanding.
	// A failed recovery deliberately retains these until reboot.
	hdmiProvider = getProvider(); hdmiProvider->retain(); retain();
	hdmiLifetimeHeld = true;
	return true;
}

bool Navi48Bringup::willTerminate(IOService *provider, IOOptionBits options) {
// VCN43-BEGIN
	if(n48vcnrt::enabled()&&!n48vcnrt::close())return false;
// VCN43-END
    if(gBringup.dev)n48dm::observe_close({reinterpret_cast<uintptr_t>(gBringup.dev),__atomic_load_n(&gBringup.dev->smuMetrics.generation,__ATOMIC_ACQUIRE)});
	if (!clockCaptureGate.closeForTeardown()) return false;
	if (amdgpu::smu_early_uclk_attempted()) {
		N48LOG("EARLY-UCLK termination refused: diagnostic claim retained until reboot");
		return false;
	}
	n48dcn::scanDpHoldClose();
	if (n48dcn::scanDpHoldBlocksStop()) return false;
	n48dcn::hdmiTrialClose();
	if (n48dcn::hdmiTrialBlocksStop()) return false;
	hdmiWorker.request_shutdown();
	return super::willTerminate(provider, options);
}

bool Navi48Bringup::didTerminate(IOService *provider, IOOptionBits options, bool *defer) {
// VCN43-BEGIN
	if(n48vcnrt::enabled()&&!n48vcnrt::close()){if(defer)*defer=true;return true;}
// VCN43-END
	if (!clockCaptureGate.closeForTeardown()) { if (defer) *defer = true; return true; }
	if (!hdmiWorker.initialized()) return super::didTerminate(provider, options, defer);
	// Never wait for hardware under IOKit's termination/arbitration locks.
	// This service does not open its provider; use the documented defer path.
	*defer = true;
	hdmiWorker.request_shutdown();
	if (__sync_bool_compare_and_swap(&hdmiTerminationQueued, 0u, 1u)) {
		hdmiTerminationOptions = options;
		retain(); // callback may synchronously trigger stop and release lifetime hold
		thread_call_enter(hdmiTerminationCall);
	}
	return true;
}

void Navi48Bringup::finishHdmiTermination(void *p, void *) {
	auto *self = static_cast<Navi48Bringup *>(p);
	if (self->hdmiWorker.drain_shutdown(10000)) {
		bool deferred = false;
		self->super::didTerminate(self->hdmiProvider, self->hdmiTerminationOptions, &deferred);
	} else {
		N48LOG("HDMI termination deferred: verified 60 Hz recovery incomplete; resources retained");
	}
	self->release(); // last access; normal stop may already have run
}

void Navi48Bringup::stop(IOService *provider) {
	if (sensorCall) {
		__atomic_store_n(&sensorClosing, true, __ATOMIC_RELEASE);
		thread_call_cancel_wait(sensorCall);
		// A running tick may have passed its closing check before cancellation.
		thread_call_cancel_wait(sensorCall);
		thread_call_free(sensorCall);
		sensorCall = nullptr;
	}
	s3Teardown();               // No sleep / wake message may reach this object past this point
	amdgpu::idle_poke_stop();   // 900: no tick may touch the device past this point
// VCN43-BEGIN
	if(n48vcnrt::enabled()&&!n48vcnrt::close())return;
// VCN43-END
    if(gBringup.dev)n48dm::observe_close({reinterpret_cast<uintptr_t>(gBringup.dev),__atomic_load_n(&gBringup.dev->smuMetrics.generation,__ATOMIC_ACQUIRE)});
	if (!clockCaptureGate.closeForTeardown()) {
		N48LOG("clock capture: diagnostic lifetime retained until reboot"); return;
	}
	if (amdgpu::smu_early_uclk_attempted()) {
		N48LOG("EARLY-UCLK stop refused: diagnostic claim and mappings retained until reboot");
		return;
	}
	n48dcn::vrrClose();
	n48dcn::dpWantClose();   // (A1b) no reconciler tick may run past this point
	n48dcn::mainRatesClose();
	n48dcn::scanDpHoldClose();
	if (n48dcn::scanDpHoldBlocksStop()) { N48LOG("DP stop refused: transaction buffers and mappings retained"); return; }
	n48dcn::hdmiTrialClose();
	if (n48dcn::hdmiTrialBlocksStop()) { N48LOG("HDMI144: stop refused after no-restore trial; mappings retained"); return; }
	// Normal termination reaches here only after the deferred join. Refuse local
	// teardown on any bypass; this does not make forced provider removal safe.
	if (hdmiWorker.initialized() && !hdmiWorker.fini()) {
		N48LOG("HDMI stop refused: executor/recovery unresolved; mappings retained");
		return;
	}
	// Join all source-controlled callbacks before teardown or any mapping free.
	// Ordinary lifecycle close joins; recursive stop from a callback refuses.
	if (!amdgpu::ih_close(gBringup.ih)) {
		N48LOG("stop refused: IH callbacks active; resources retained");
		return;
	}
	disarmInterrupts();
	// : never leave a patched className behind in a kext that is going away.
	n48fbname::restore_on_unload();
	// (native S2a) the console plane back and every scanout watchdog thread finished BEFORE anything is unmapped (both need the registers).
	n48dcn::scanShutdown();
	// (milestone #9) a published Metal nub (and the aux accelerator under it) goes before the GPU state does. No-op unless the nub was published.
	Navi48DisplayNub::shutdown();      // The framebuffer's nub first (no-op when never published)
	Navi48MetalNub::shutdown();
	// Quiesce the GPU before any of its memory goes away: a mapped MES queue
	// or a running CP would keep fetching from buffers IOFree is about to
	// reclaim. No-op if the ladder never ran.
	amdgpu::bringup_teardown(gBringup);
	if (bar2Map) { bar2Map->release(); bar2Map = nullptr; dev.bar2 = nullptr; dev.bar2Size = 0; }
	unmapVramAperture();
	unmapRegisters();
	if (finalResetTestCall) { thread_call_cancel_wait(finalResetTestCall); thread_call_free(finalResetTestCall); finalResetTestCall = nullptr; }
	if (finalResetNotifier) { finalResetNotifier->remove(); finalResetNotifier = nullptr; }
	disarmUsbQuiesce();
	super::stop(provider);
	if (hdmiLifetimeHeld) {
		hdmiLifetimeHeld = false;
		IOService *heldProvider = hdmiProvider; hdmiProvider = nullptr;
		heldProvider->release();
		release(); // last access: drop the startup lifetime hold
	}
}

void Navi48Bringup::free() {
	if (finalResetTestCall) { thread_call_cancel_wait(finalResetTestCall); thread_call_free(finalResetTestCall); finalResetTestCall = nullptr; }
	if (finalResetNotifier) { finalResetNotifier->remove(); finalResetNotifier = nullptr; }
	disarmUsbQuiesce();
	// thread_call_free is documented safe from its own running callback.
	// Lifetime hold prevents free while the HDMI worker still needs recovery.
	if (hdmiTerminationCall) { thread_call_free(hdmiTerminationCall); hdmiTerminationCall = nullptr; }
	if (onDieDisc) { IOFree(onDieDisc, n48::kDiscTmrSize); onDieDisc = nullptr; }
	super::free();
}

#include "Navi48BringupDmub.inc"

// roadmap-4k160 886: the NVRAM number reader for code outside this file (amd/kernel_smu_zero_rpm_probe.inc: navi48-zero-rpm).
uint32_t navi48_nvram_u32(const char *name) { return nb_nvram_u32(name); }
// UNI: the NVRAM text reader for the same code (amd/kernel_smu_zero_rpm_probe.inc: navi48-fan-zero, navi48-fan-curve).
size_t navi48_nvram_text(const char *name, char *out, size_t cap) { return nb_nvram_text(name, out, cap); }

#include "Navi48AuxOwner.h"
#include "Navi48DpCoord.h"
IOReturn Navi48Bringup::callPlatformFunction(const OSSymbol*fn,bool wait,void*p1,void*p2,void*p3,void*p4){
 const bool aux=fn&&fn->isEqualTo(N48_AUX_OWNER_FUNCTION);
 const bool coord=fn&&fn->isEqualTo(N48_DP_COORD_FUNCTION);
 if(!aux&&!coord)return super::callPlatformFunction(fn,wait,p1,p2,p3,p4);
 if(wait||p4||!p1||!p2||!p3)return kIOReturnBadArgument;
 auto*caller=OSDynamicCast(IOService,static_cast<OSObject*>(p1));
 const bool coordRel=coord&&n48dpcoord::valid_request(*static_cast<const n48dpcoord::Message*>(p2))&&
  static_cast<const n48dpcoord::Message*>(p2)->op==n48dpcoord::OpDpmsRelease;
 if(!caller||!caller->metaCast("RDNA4FB")||
    (!coordRel&&(caller->getProvider()!=getProvider()||caller->isInactive()||isInactive())))return kIOReturnNotPermitted;
 return coord?n48dcn::dpCoordPhase(caller,p2,p3):n48dcn::auxOwnerPhase(caller,p2,p3);
}

#include "s3_resume.inc"   // S3 resume, steps R3 + R4a
