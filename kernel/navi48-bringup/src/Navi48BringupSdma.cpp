//
//  Navi48BringupSdma.cpp — SDMA: SRBM probe, the external (user) queues and their ring slots, GART page reads/writes
//  Part of the Navi48Bringup service; split out of Navi48Bringup.cpp. Shared state: Navi48BringupInternal.hpp.
//
#include "amd/vcn50.h"
#include "amd/psp_owner.h"
#include "amd/vcn_runtime.h"
#include "dcn/navi48_hdmiretime.h"
#include "Navi48GvaABI.h"
#include "Navi48Bringup.hpp"
#include "apple/Navi48Ttl.hpp"
#include "apple/AppleTtlHook.hpp"
#include "apple/AppleHardwareHook.hpp"
#include "apple/pairing_policy.h"
#include "regs.hpp"
#include "amd/amdgpu_discovery.h"
#include "amd/vcn_stage.h"
#include "amd/amdgpu_init.h"
#include "amd/n48_vmfault_pure.h"
#include "amd/amdgpu_regs.h"
#include "amd/n48_ports_pure.h"
#include "amd/n48_role_pure.h"
#include "amd/n48_mainhdmi_pure.h"
#include "amd/amdgpu_sdma.h"
#include "amd/card_profile.h"
#include "fw/fw_table.h"
#include "Navi48MetalNub.hpp"
#include "Navi48DisplayNub.hpp"
#include "Navi48DmubPsp.h"
#include "Navi48DmubBoot.h"
#include "Navi48Dp2ABI.h"
#include "amd/display_memory_observer.h"
#include <libkern/c++/OSData.h>
#include "amd/native_s1b.h"
#include "amd/native_s1c.h"
#include "Navi48NativeClient.hpp"
#include "Navi48UserClient.hpp"
#include "dcn/navi48_dcn.hpp"
#include "dcn/navi48_hdmic_why.h"
#include "dcn/navi48_hdmiedid.hpp"
#include "dcn/navi48_scanout_pure.h"
#include "amd/native_disp.h"
#include "amd/native_disp_pure.h"
#include "amd/n48_kc_profile_pure.h"
#include <libkern/version.h>
#include "amd/native_agdc_pure.h"
#include "amd/native_g1_pure.h"
#include "amd/native_g5_pure.h"
#include "amd/native_g2_pure.h"
#include "amd/native_g4_pure.h"
#include "dcn/navi48_fbname.hpp"
#include <IOKit/IOLib.h>
#include "amd/amdgpu_smu.h"
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <sys/proc.h>
#include <sys/vnode.h>
#include <sys/fcntl.h>
#include <libkern/OSKextLib.h>
#include <IOKit/IODeviceTreeSupport.h>
#include "apple/gfx_clock88.h"
#include "apple/gfx_ks81.h"
#include "apple/gfx_sk82.h"
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include "Navi48BringupInternal.hpp"
#include "Navi48BringupInternal.hpp"

// Pulse CLEAR_PROTECTION_FAULT_STATUS_ADDR on both hubs. The status
// register is first-fault latched, so without this every measurement reads
// whichever fault happened first since boot.
bool navi48_vm_fault_clear(void) {
	if (!gBringup.dev || !gBringup.gmc.inited) return false;
	amdgpu::gmc_clear_vm_faults(*gBringup.dev, gBringup.gmc);
	return true;
}

// -- THE DISCRIMINATOR.
//
// Apple's submission 5 issues nine SRBM_WRITEs to GCVM registers and then polls
// an ACK. The engine demonstrably executes them (IB_OFFSET sits at the poll, past
// all nine) yet the target registers still read reset defaults. Two
// explanations remained: the GCVM block rejects those writes specifically, or
// SRBM_WRITE does nothing at all on this part.
//
// Apple's stream offers no positive control -- the opcode appears only in the IB
// that wedges. So drive it from a ring we own:
//
//   1. MMIO-write sentinelA. Proves the target register is writable and sticks.
//      If this fails the target is bad and nothing else is measured.
//   2. Emit SRBM_WRITE(reg, sentinelB) + FENCE on SDMA0 QUEUE0, kick, poll the fence.
//      The FENCE matters: without it a null result cannot distinguish "opcode
//      inert" from "engine never ran the packet".
//   3. Read back.
//
//   reads sentinelB -> the opcode WORKS; GCVM specifically rejects Apple's writes
//   reads sentinelA -> register writable, opcode INERT: Apple's VM programming can
//                      never work from the command stream at ANY numbering
//
// Operand form is the DWORD INDEX, which established on hardware:
// the reg<<2 targets all read 0xffffffff, i.e. unmapped. A mis-decode therefore
// lands in that same inert region rather than on a live register.
bool navi48_sdma_srbm_probe(uint32_t reg, uint32_t sentinelA, uint32_t sentinelB,
                            uint32_t sentinelC) {
	if (!gBringup.dev) { N48LOG("srbm-probe: no device context"); return false; }
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[0]) { N48LOG("srbm-probe: SDMA0 not present"); return false; }
	auto &inst = sdma.instance[0];
	if (!inst.inited) { N48LOG("srbm-probe: SDMA0 not inited"); return false; }

	const uint32_t before = amdgpu::RREG32(*gBringup.dev, reg);
	amdgpu::WREG32(*gBringup.dev, reg, sentinelA);
	const uint32_t afterMmio = amdgpu::RREG32(*gBringup.dev, reg);
	N48LOG("srbm-probe: reg %#06x was %#010x; MMIO wrote %#010x, reads %#010x -- %s",
	       reg, before, sentinelA, afterMmio,
	       afterMmio == sentinelA ? "WRITABLE" : "*** MMIO WRITE DID NOT STICK - bad target ***");
	if (afterMmio != sentinelA) return false;

	//: run BOTH operand encodings. Only the dword-index form was tested in
	// 0.0.152, so "did not land" could equally have meant the hardware expects
	// reg<<2 and our operand addressed something else. Both mis-decode targets are
	// measured UNMAPPED (0x810-0x812 and 0x8116-0x811a all read 0xffffffff), so
	// whichever form is wrong writes into dead space rather than a live register.
	const uint64_t fenceGpu = inst.wb_bus + amdgpu::kSDMAWBFenceOffset;
	uint32_t landed = 0;

	for (int form = 0; form < 2; form++) {
		const bool shifted   = (form == 1);
		const uint32_t operand = shifted ? (reg << 2) : reg;
		const uint32_t val     = shifted ? sentinelC : sentinelB;
		const uint32_t fenceVal = shifted ? 0x5A5AC0DFu : 0x5A5AC0DEu;
		const char *name = shifted ? "reg<<2 (upstream emit_wreg,)"
		                           : "dword index";

		amdgpu::sdma_wb_write32(*gBringup.dev, inst, amdgpu::kSDMAWBFenceOffset, 0);

		uint32_t pkt[7];
		pkt[0] = amdgpu::SDMA_PKT_HEADER_OP(amdgpu::SDMA_OP_SRBM_WRITE) |
		         amdgpu::SDMA_PKT_HEADER_BYTE_EN(0xf);
		pkt[1] = operand;
		pkt[2] = val;
		pkt[3] = amdgpu::SDMA_PKT_HEADER_OP(amdgpu::SDMA_OP_FENCE);
		pkt[4] = static_cast<uint32_t>(fenceGpu);
		pkt[5] = static_cast<uint32_t>(fenceGpu >> 32);
		pkt[6] = fenceVal;

		N48LOG("srbm-probe: form %d = %s: header %#010x operand %#06x val %#010x "
		       "(targets reg %#06x) wptr %llu", form, name, pkt[0], operand, val,
		       shifted ? reg : operand, (unsigned long long)inst.wptr);

		if (amdgpu::sdma_ring_write(*gBringup.dev, inst, pkt, 7) != 7) {
			N48LOG("srbm-probe: form %d ring_write failed - nothing kicked", form);
			return false;
		}
		if (amdgpu::sdma_kick_doorbell(*gBringup.dev, inst) != kIOReturnSuccess) {
			N48LOG("srbm-probe: form %d doorbell kick failed", form); return false;
		}

		uint32_t seen = 0, waited = 0;
		for (; waited < 200000; waited += 10) {
			seen = amdgpu::sdma_wb_read32(*gBringup.dev, inst, amdgpu::kSDMAWBFenceOffset);
			if (seen == fenceVal) break;
			IODelay(10);
		}
		const uint32_t after = amdgpu::RREG32(*gBringup.dev, reg);
		const bool hit = (after == val);
		if (hit) landed++;
		N48LOG("srbm-probe: form %d FENCE %s after ~%u us; reg %#06x now %#010x -- %s",
		       form, seen == fenceVal ? "FIRED" : "TIMEOUT", waited, reg, after,
		       hit ? "*** LANDED - this is the hardware's operand encoding ***"
		           : "did not land");
	}

	N48LOG("srbm-probe: VERDICT - %s",
	       landed ? "SRBM_WRITE WORKS; GCVM specifically rejects Apple's writes"
	              : "*** NEITHER encoding wrote the register: SRBM_WRITE cannot write "
	                "registers from the command stream on this part ***");
	return true;
}

// Write a GART range that may span pages. Mirror of the read, same per-page
// residency refusal.

bool navi48_gart_write_range(uint64_t gartAddr, const void *src, uint32_t len) {
	if (!src || len == 0 || len > 65536) return false;
	const uint8_t *in = static_cast<const uint8_t *>(src);
	uint32_t done = 0;
	while (done < len) {
		const uint64_t a   = gartAddr + done;
		const uint32_t off = (uint32_t)(a & 0xFFF);
		uint32_t chunk     = 4096u - off;
		if (chunk > len - done) chunk = len - done;
		if (!navi48_gart_write_page(a, in + done, chunk)) {
			N48LOG("gart-write-range: page %#llx of range %#llx+%u FAILED — the "
			       "range may now be PARTIALLY written",
			       (unsigned long long)(a & ~0xFFFULL),
			       (unsigned long long)gartAddr, len);
			return false;
		}
		done += chunk;
	}
	return true;
}

// Kick the EXTERNAL (QUEUE1) doorbell with a wptr Apple owns.
//
// WHY THIS IS A SEPARATE STEP FROM PROGRAMMING. sdma_program_external_queue
// deliberately resets RPTR/WPTR to 0 (step 2, and again in the MINOR_PTR_UPDATE
// handshake). So after `enablequeue` the QUEUE1 block reads RB_ENABLE=1 with
// RPTR=0 WPTR=0 — armed, and correctly seeing an EMPTY ring, because Apple's
// 128 dwords are described by a wptr the engine has never been told about.
// Measured, not assumed:
//     SDMA1 QUEUE1 [after]: RB_CNTL=0x00841821 RB_BASE=0:0x84002200
//                           RPTR=0 WPTR=0 DOORBELL=0x10000000 OFF=0x00000858
// This is the call that actually makes the engine fetch.
//
// No residency re-check here on purpose: programming already validated the ring
// page AND the writeback page, and nothing has been remapped since. Re-testing
// on a different premise would risk the failure mode the programming bridge
// warns about — a guard that fails closed on a false premise is still a bug.
// Read-only dump of the QUEUE1 register block.
//
// WHY THIS EXISTS. Until now the only way to see QUEUE1's RPTR/WPTR was to run
// `enablequeue`, because sdma_program_external_queue logs them before and after.
// But that call RESETS RPTR/WPTR to 0 — so the only available instrument
// destroyed the state it was measuring. sdma_log_external_queue_regs is eight
// RREG32s and no writes; exposing it directly makes the queue observable without
// disturbing it.
bool navi48_sdma_log_external_queue(const char *tag) {
	if (!gBringup.gfxhubReady || !gBringup.dev) return false;
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[1]) return false;
	auto &inst = sdma.instance[1];
	if (!inst.inited) return false;
	amdgpu::sdma_log_external_queue_regs(*gBringup.dev, inst, tag ? tag : "peek");
	return true;
}

// QUEUE1's live read pointer, for's getHead instrumentation. Reads only, and
// guarded exactly like the dump above so a torn-down device fails closed.
bool navi48_sdma_read_external_rptr(uint32_t *rptrRegOut, uint32_t *wbRptrOut) {
	if (!gBringup.gfxhubReady || !gBringup.dev) return false;
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[1]) return false;
	auto &inst = sdma.instance[1];
	if (!inst.inited) return false;
	uint32_t wb = 0;
	const uint32_t reg = amdgpu::sdma_read_external_rptr(*gBringup.dev, inst, &wb);
	if (rptrRegOut) *rptrRegOut = reg;
	if (wbRptrOut)  *wbRptrOut  = wb;
	return true;
}

bool navi48_sdma_kick_external_doorbell(uint32_t wptrDwords, uint32_t doorbellIndex) {
	if (!gBringup.gfxhubReady || !gBringup.dev) return false;
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[1]) {
		N48LOG("ext-kick: SDMA instance 1 is not present — refusing");
		return false;
	}
	auto &inst = sdma.instance[1];
	if (!inst.inited || inst.wb_bus == 0) {
		N48LOG("ext-kick: SDMA1 not inited (inited=%d wb_bus=%#llx) — refusing",
		       (int)inst.inited, (unsigned long long)inst.wb_bus);
		return false;
	}
	if (wptrDwords == 0) {
		N48LOG("ext-kick: wptr is 0 — nothing to fetch, refusing");
		return false;
	}
	return amdgpu::sdma_kick_external_doorbell(*gBringup.dev, inst, wptrDwords,
	                                           doorbellIndex) == kIOReturnSuccess;
}

bool navi48_sdma_program_external_queue(uint64_t ringGpuVa, uint32_t ringSizeDwords,
                                        uint32_t doorbellIndex, bool enableRing) {
	if (!gBringup.gfxhubReady || !gBringup.dev) return false;
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[1]) {
		N48LOG("ext-queue: SDMA instance 1 is not present — refusing");
		return false;
	}
	auto &inst = sdma.instance[1];
	if (!inst.inited || inst.wb_bus == 0) {
		N48LOG("ext-queue: SDMA1 not inited (inited=%d wb_bus=%#llx) — refusing",
		       (int)inst.inited, (unsigned long long)inst.wb_bus);
		return false;
	}
	// The engine WRITES the rptr into the writeback page once RB_ENABLE=1, so
	// that page has to be reachable by the GPU before we ever enable. dumpring
	// only inspects addresses embedded in the ring, so this one has never been
	// checked.
	//
	// Branch on wb_in_vram, NOT on the address range. The writeback page has two
	// allocation paths (sdma_v7_0.cpp): sysmem + gmc_bind_existing, where wb_bus
	// is a GART MC address and a PTE must exist; or a VRAM fallback, where wb_bus
	// is an FB-aperture address with no GART PTE at all. Demanding a PTE in the
	// second case would refuse a perfectly valid setup — a guard that fails
	// closed on a false premise is still a bug.
	const uint64_t extRptr = inst.wb_bus + amdgpu::kSDMAWBExtRptrOffset;
	const uint64_t extWptr = inst.wb_bus + amdgpu::kSDMAWBExtWptrOffset;
	if (inst.wb_in_vram) {
		N48LOG("ext-queue: WB page is in VRAM (mc=%#llx, FB aperture) — no GART "
		       "PTE expected; rptr_wb=%#llx wptr_poll=%#llx",
		       (unsigned long long)inst.wb_bus,
		       (unsigned long long)extRptr, (unsigned long long)extWptr);
	} else {
		// Both offsets (0x100/0x140) lie in the same 4 KiB page as wb_bus, so one
		// PTE covers both.
		const uint64_t page = extRptr & ~0xFFFULL;
		uint64_t pte = 0;
		if (!navi48_gart_read_pte(page, pte)) {
			N48LOG("ext-queue: cannot read the PTE for the WB page %#llx — REFUSING",
			       (unsigned long long)page);
			return false;
		}
		if (!(pte & 1ULL) || !(pte & (1ULL << 63))) {
			N48LOG("ext-queue: WB page %#llx PTE %#llx is NOT RESIDENT "
			       "(needs VALID|IS_PTE) — the engine would write the rptr into an "
			       "unmapped page. Run `accel synctables` first — REFUSING",
			       (unsigned long long)page, (unsigned long long)pte);
			return false;
		}
		N48LOG("ext-queue: WB page %#llx PTE %#llx phys %#llx RESIDENT "
		       "(rptr_wb=%#llx wptr_poll=%#llx, GART-backed)",
		       (unsigned long long)page, (unsigned long long)pte,
		       (unsigned long long)(pte & 0xFFFFFFF000ULL),
		       (unsigned long long)extRptr, (unsigned long long)extWptr);
	}

	return amdgpu::sdma_program_external_queue(*gBringup.dev, inst, ringGpuVa,
	                                           ringSizeDwords, doorbellIndex,
	                                           enableRing) == kIOReturnSuccess;
}

// ---- 0.0.185 "sdmamap" — SDMA **instance 0** QUEUE1 ----------------------
//
// Everything below is instance 0, deliberately:'s decision is that our own
// SDMA0 QUEUE0 keeps running as the control while QUEUE1 on the same engine
// takes Apple's ring. The bridge above stays on instance 1 so the two
// experiments cannot collide.

uint32_t navi48_sdma_q1_doorbell_index(void) {
	return amdgpu::kSDMAQ1AppleDoorbellIndex;
}

bool navi48_sdma_q1_doorbell_ptr(uint32_t index, void **ptrOut, uint64_t *byteOffOut) {
	if (ptrOut) *ptrOut = nullptr;
	if (byteOffOut) *byteOffOut = 0;
	if (!gBringup.dev || !gBringup.dev->bar2) return false;
	const auto &dev = *gBringup.dev;
	const auto &ix  = dev.doorbell.index;
	const uint64_t off = (uint64_t)index * 4ull;
	if (off + 8 > dev.bar2Size) {
		N48LOG("sdma-q1-doorbell: dword index %#x (byte %#llx) is outside the "
		       "%llu KiB BAR2 aperture - REFUSING", index,
		       (unsigned long long)off, (unsigned long long)(dev.bar2Size >> 10));
		return false;
	}
	// Refuse anything our own map assigns. The generic navi48_doorbell_dword_ptr
	// refuses the whole range at and above sdma_engine[0]<<1; here the four SDMA
	// engines' own QUEUE0 doorbells are named individually instead, because the
	// takeover's whole point is to use a FREE index inside that range.
	for (unsigned e = 0; e < 4; e++) {
		const uint32_t owned = ix.sdma_engine[e] << 1;
		if (index == owned || index == owned + 1) {
			N48LOG("sdma-q1-doorbell: dword index %#x is SDMA%u QUEUE0's own "
			       "doorbell (%#x) - REFUSING", index, e, owned);
			return false;
		}
	}
	if (index == ix.mes_ring0 || index == ix.mes_ring1 || index == ix.ih ||
	    index == ix.kiq || index == ix.hiq || index == ix.diq ||
	    (index >= ix.mec_ring[0] && index <= ix.mec_ring[7]) ||
	    (index >= ix.mes_aggregated[0] && index <= ix.mes_aggregated[4] + 1)) {
		N48LOG("sdma-q1-doorbell: dword index %#x belongs to one of OUR engines "
		       "- REFUSING", index);
		return false;
	}
	if (ptrOut) *ptrOut = (void *)(dev.bar2 + off);
	if (byteOffOut) *byteOffOut = off;
	N48LOG("sdma-q1-doorbell: dword index %#x -> BAR2 + %#llx (%p). This is the "
	       "word AMDRTRing::writeTail will store the wptr into.",
	       index, (unsigned long long)off, (void *)(dev.bar2 + off));
	return true;
}

bool navi48_sdma_q1_read_regs(Navi48SdmaQ1Regs *out) {
	if (!out) return false;
	*out = Navi48SdmaQ1Regs {};
	if (!gBringup.gfxhubReady || !gBringup.dev) return false;
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[0]) return false;
	auto &inst = sdma.instance[0];
	if (!inst.inited) return false;
	amdgpu::SDMAQueue1Regs r {};
	amdgpu::sdma_read_external_queue_regs(*gBringup.dev, inst, &r);
	out->rb_cntl = r.rb_cntl;               out->rb_base = r.rb_base;
	out->rb_base_hi = r.rb_base_hi;         out->rb_rptr = r.rb_rptr;
	out->rb_rptr_hi = r.rb_rptr_hi;         out->rb_wptr = r.rb_wptr;
	out->rb_wptr_hi = r.rb_wptr_hi;
	out->rb_rptr_addr_lo = r.rb_rptr_addr_lo;
	out->rb_rptr_addr_hi = r.rb_rptr_addr_hi;
	out->ib_cntl = r.ib_cntl;               out->doorbell = r.doorbell;
	out->doorbell_offset = r.doorbell_offset;
	out->wptr_poll_lo = r.wptr_poll_lo;     out->wptr_poll_hi = r.wptr_poll_hi;
	out->minor_ptr_update = r.minor_ptr_update;
	return true;
}

bool navi48_sdma_q1_fallback_rptr_addr(uint64_t *addrOut) {
	if (addrOut) *addrOut = 0;
	if (!gBringup.dev) return false;
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[0]) return false;
	auto &inst = sdma.instance[0];
	if (!inst.inited || inst.wb_bus == 0) return false;
	if (addrOut) *addrOut = inst.wb_bus + amdgpu::kSDMAWBExtRptrOffset;
	return true;
}

bool navi48_sdma_q1_disable(void) {
	if (!gBringup.dev) return false;
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[0]) return false;
	auto &inst = sdma.instance[0];
	if (!inst.inited) return false;
	return amdgpu::sdma_disable_external_queue(*gBringup.dev, inst) == kIOReturnSuccess;
}

uint32_t navi48_sdma_q1_test_result(void) {
	const auto &t = gBringup.sdmaQ1Test;
	if (!t.ran)         return 0;
	if (t.doorbell_ok)  return 1;
	if (t.mmio_ok)      return 2;
	return 3;
}

// ---- 0.0.196: the N-ring generalisation ----------------------------------
//
// One table (amdgpu::kSDMAExtSlots) names every hardware queue the takeover may
// spend and the doorbell dword it comes with; everything below is a thin,
// bounds-checked view of it, so the Apple side never computes a register offset
// or a doorbell index of its own.

uint32_t navi48_sdma_slot_count(void) { return amdgpu::kSDMAExtSlotCount; }

// The SDMA instance behind a slot, or nullptr when the slot cannot be used on
// this boot. Never returns an instance whose QUEUE0 resume did not run: QUEUE1+
// borrow that resume's MCU unhalt and UTCL1/WATCHDOG setup.
static amdgpu::SDMAInstance *sdma_slot_instance(uint32_t slot) {
	if (slot >= amdgpu::kSDMAExtSlotCount) return nullptr;
	if (!gBringup.gfxhubReady || !gBringup.dev) return nullptr;
	const amdgpu::SDMAExtQueueSlot &sl = amdgpu::kSDMAExtSlots[slot];
	if (sl.instance >= amdgpu::kSDMAInstanceCount) return nullptr;
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[sl.instance]) return nullptr;
	auto &inst = sdma.instance[sl.instance];
	if (!inst.inited || inst.wb_bus == 0) return nullptr;
	return &inst;
}

bool navi48_sdma_slot_info(uint32_t slot, uint32_t *instOut, uint32_t *queueOut,
                           uint32_t *doorbellOut, bool *usableOut) {
	if (instOut) *instOut = 0;
	if (queueOut) *queueOut = 0;
	if (doorbellOut) *doorbellOut = 0;
	if (usableOut) *usableOut = false;
	if (slot >= amdgpu::kSDMAExtSlotCount) return false;
	const amdgpu::SDMAExtQueueSlot &sl = amdgpu::kSDMAExtSlots[slot];
	if (instOut) *instOut = sl.instance;
	if (queueOut) *queueOut = sl.queue;
	if (doorbellOut) *doorbellOut = sl.doorbell_dword;
	if (usableOut) *usableOut = (sdma_slot_instance(slot) != nullptr);
	return true;
}

uint32_t navi48_sdma_slot_test_result(uint32_t slot) {
	if (slot >= amdgpu::kSDMAExtSlotCount) return 0;
	const auto &t = gBringup.sdmaQnTest[slot];
	if (t.ran) {
		if (t.doorbell_ok) return 1;
		if (t.mmio_ok)     return 2;
		return 3;
	}
	// Slot 0 is (SDMA0, QUEUE1, 0x202) — exactly what the older
	// navi48-sdma-q1-test=1 proves, so its verdict stands in when only the
	// original boot-arg was given.
	if (slot == 0) return navi48_sdma_q1_test_result();
	return 0;
}

bool navi48_sdma_slot_read_regs(uint32_t slot, Navi48SdmaQ1Regs *out) {
	if (!out) return false;
	*out = Navi48SdmaQ1Regs {};
	amdgpu::SDMAInstance *inst = sdma_slot_instance(slot);
	if (!inst) return false;
	amdgpu::SDMAQueue1Regs r {};
	amdgpu::sdma_read_external_queue_regs(*gBringup.dev, *inst, &r,
	                                      amdgpu::kSDMAExtSlots[slot].queue);
	out->rb_cntl = r.rb_cntl;               out->rb_base = r.rb_base;
	out->rb_base_hi = r.rb_base_hi;         out->rb_rptr = r.rb_rptr;
	out->rb_rptr_hi = r.rb_rptr_hi;         out->rb_wptr = r.rb_wptr;
	out->rb_wptr_hi = r.rb_wptr_hi;
	out->rb_rptr_addr_lo = r.rb_rptr_addr_lo;
	out->rb_rptr_addr_hi = r.rb_rptr_addr_hi;
	out->ib_cntl = r.ib_cntl;               out->doorbell = r.doorbell;
	out->doorbell_offset = r.doorbell_offset;
	out->wptr_poll_lo = r.wptr_poll_lo;     out->wptr_poll_hi = r.wptr_poll_hi;
	out->minor_ptr_update = r.minor_ptr_update;
	return true;
}

bool navi48_sdma_slot_disable(uint32_t slot) {
	amdgpu::SDMAInstance *inst = sdma_slot_instance(slot);
	if (!inst) return false;
	return amdgpu::sdma_disable_external_queue(*gBringup.dev, *inst,
	           amdgpu::kSDMAExtSlots[slot].queue) == kIOReturnSuccess;
}

bool navi48_sdma_slot_fallback_rptr_addr(uint32_t slot, uint64_t *addrOut) {
	if (addrOut) *addrOut = 0;
	amdgpu::SDMAInstance *inst = sdma_slot_instance(slot);
	if (!inst) return false;
	// One write-back page per INSTANCE, so two slots on the same instance must
	// not share the external rptr slot. Step the per-slot address by 8 inside
	// the instance's WB page, keyed on the queue number.
	const uint32_t q = amdgpu::kSDMAExtSlots[slot].queue;
	if (addrOut)
		*addrOut = inst->wb_bus + amdgpu::kSDMAWBExtRptrOffset + (uint64_t)(q - 1) * 8ull;
	return true;
}

bool navi48_sdma_map_external_ring_slot(uint32_t slot, uint64_t ringGpuVa,
                                        uint32_t ringSizeDwords, uint64_t rptrAddr,
                                        uint64_t wptrPollAddr, uint32_t *failStepOut) {
	if (failStepOut) *failStepOut = 1;
	amdgpu::SDMAInstance *instp = sdma_slot_instance(slot);
	if (!instp) {
		N48LOG("sdma-map: slot %u is not usable on this boot (instance absent or "
		       "not inited) — REFUSING", slot);
		return false;
	}
	auto &inst = *instp;
	const amdgpu::SDMAExtQueueSlot &sl = amdgpu::kSDMAExtSlots[slot];
	if (!inst.enabled)
		N48LOG("sdma-map: NOTE — SDMA%u QUEUE0 reads not-enabled. QUEUE%u borrows "
		       "this instance's MCU unhalt and UTCL1/WATCHDOG setup from QUEUE0's "
		       "resume, so this is worth reading in the log above.",
		       sl.instance, sl.queue);

	// Step 1: program with the ring DISABLED. Nothing is fetched yet.
	if (failStepOut) *failStepOut = 2;
	kern_return_t r = amdgpu::sdma_program_external_queue_ex(
	    *gBringup.dev, inst, ringGpuVa, ringSizeDwords, sl.doorbell_dword,
	    rptrAddr, wptrPollAddr, /*enable_ring=*/false, sl.queue);
	if (r != kIOReturnSuccess) {
		N48LOG("sdma-map: SDMA%u QUEUE%u programming refused %#x (ring %#llx, %u "
		       "dwords) — nothing enabled", sl.instance, sl.queue, r,
		       (unsigned long long)ringGpuVa, ringSizeDwords);
		return false;
	}

	// Step 2: read back and compare against what we asked for. Same gate as the
	// single-queue path, RB_WPTR still logged and never judged.
	if (failStepOut) *failStepOut = 3;
	amdgpu::SDMAQueue1Regs g {};
	amdgpu::sdma_read_external_queue_regs(*gBringup.dev, inst, &g, sl.queue);
	uint32_t want_size = 0;
	while ((1u << want_size) < ringSizeDwords) want_size++;
	const uint32_t got_size   = (g.rb_cntl >> 1) & 0x1Fu;
	const uint32_t want_base  = (uint32_t)(ringGpuVa >> 8);
	const uint32_t want_bhi   = (uint32_t)(ringGpuVa >> 40);
	const uint32_t want_doff  = ((uint32_t)sl.doorbell_dword << 2) & 0x0FFFFFFCu;
	const bool ok = (g.rb_base == want_base) && (g.rb_base_hi == want_bhi) &&
	                (got_size == want_size) &&
	                ((g.doorbell & 0x10000000u) != 0) &&
	                ((g.doorbell_offset & 0x0FFFFFFCu) == want_doff) &&
	                (g.rb_rptr == 0);
	N48LOG("sdma-map: SDMA%u QUEUE%u read-back RB_CNTL=%#010x (RB_SIZE=%u, want %u) "
	       "RB_BASE=%#010x:%#010x (want %#010x:%#010x) RPTR=%#010x WPTR=%#010x "
	       "DOORBELL=%#010x OFF=%#010x (want %#010x) RPTR_ADDR=%#010x:%#010x "
	       "WPTR_POLL=%#010x:%#010x -> %s",
	       sl.instance, sl.queue, g.rb_cntl, got_size, want_size, g.rb_base_hi,
	       g.rb_base, want_bhi, want_base, g.rb_rptr, g.rb_wptr, g.doorbell,
	       g.doorbell_offset, want_doff, g.rb_rptr_addr_hi, g.rb_rptr_addr_lo,
	       g.wptr_poll_hi, g.wptr_poll_lo, ok ? "MATCHES" : "*** MISMATCH ***");
	if (!ok) {
		N48LOG("sdma-map: SDMA%u QUEUE%u did not read back what we wrote — "
		       "REFUSING to enable. RB_ENABLE stays 0.", sl.instance, sl.queue);
		(void)amdgpu::sdma_disable_external_queue(*gBringup.dev, inst, sl.queue);
		return false;
	}

	// Step 3: HDP flush, then enable.
	if (failStepOut) *failStepOut = 4;
	(void)navi48_hdp_flush_now();
	r = amdgpu::sdma_program_external_queue_ex(
	    *gBringup.dev, inst, ringGpuVa, ringSizeDwords, sl.doorbell_dword,
	    rptrAddr, wptrPollAddr, /*enable_ring=*/true, sl.queue);
	if (r != kIOReturnSuccess) {
		N48LOG("sdma-map: enabling SDMA%u QUEUE%u failed %#x", sl.instance, sl.queue, r);
		(void)amdgpu::sdma_disable_external_queue(*gBringup.dev, inst, sl.queue);
		return false;
	}
	if (failStepOut) *failStepOut = 0;
	N48LOG("sdma-map: SDMA%u QUEUE%u is ENABLED on ring %#llx (%u dwords), doorbell "
	       "dword index %#x. Nothing is rung here — the next writeTail does that.",
	       sl.instance, sl.queue, (unsigned long long)ringGpuVa, ringSizeDwords,
	       sl.doorbell_dword);
	return true;
}

// Program SDMA0 QUEUE1 for somebody else's ring, VERIFY the read-back, and only
// then enable it. The verify is the gate the design memo asks for at its step 4:
// RB_BASE, RB_SIZE, the doorbell enable bit and DOORBELL_OFFSET all have to read
// back as written before one dword can be fetched.
bool navi48_sdma_map_external_ring(uint64_t ringGpuVa, uint32_t ringSizeDwords,
                                   uint64_t rptrAddr, uint64_t wptrPollAddr,
                                   uint32_t doorbellIndex, uint32_t *failStepOut) {
	if (failStepOut) *failStepOut = 1;
	if (!gBringup.gfxhubReady || !gBringup.dev) return false;
	auto &sdma = gBringup.sdma;
	if (!sdma.instance_present[0]) {
		N48LOG("sdma-map: SDMA instance 0 is not present — REFUSING");
		return false;
	}
	auto &inst = sdma.instance[0];
	if (!inst.inited || inst.wb_bus == 0) {
		N48LOG("sdma-map: SDMA0 not inited (inited=%d wb_bus=%#llx) — REFUSING",
		       (int)inst.inited, (unsigned long long)inst.wb_bus);
		return false;
	}
	if (!inst.enabled)
		N48LOG("sdma-map: NOTE — SDMA0 QUEUE0 reads not-enabled. QUEUE1 borrows "
		       "this instance's MCU unhalt and UTCL1/WATCHDOG setup from QUEUE0's "
		       "resume, so this is worth reading in the log above.");

	// Step 1: program with the ring DISABLED. Nothing is fetched yet.
	if (failStepOut) *failStepOut = 2;
	kern_return_t r = amdgpu::sdma_program_external_queue_ex(
	    *gBringup.dev, inst, ringGpuVa, ringSizeDwords, doorbellIndex,
	    rptrAddr, wptrPollAddr, /*enable_ring=*/false);
	if (r != kIOReturnSuccess) {
		N48LOG("sdma-map: sdma_program_external_queue_ex refused %#x "
		       "(ring %#llx, %u dwords) — nothing enabled",
		       r, (unsigned long long)ringGpuVa, ringSizeDwords);
		return false;
	}

	// Step 2: read back and compare against what we asked for.
	if (failStepOut) *failStepOut = 3;
	amdgpu::SDMAQueue1Regs g {};
	amdgpu::sdma_read_external_queue_regs(*gBringup.dev, inst, &g);
	uint32_t want_size = 0;
	while ((1u << want_size) < ringSizeDwords) want_size++;
	const uint32_t got_size   = (g.rb_cntl >> 1) & 0x1Fu;
	const uint32_t want_base  = (uint32_t)(ringGpuVa >> 8);
	const uint32_t want_bhi   = (uint32_t)(ringGpuVa >> 40);
	const uint32_t want_doff  = (doorbellIndex << 2) & 0x0FFFFFFCu;
	const bool ok = (g.rb_base == want_base) && (g.rb_base_hi == want_bhi) &&
	                (got_size == want_size) &&
	                ((g.doorbell & 0x10000000u) != 0) &&
	                ((g.doorbell_offset & 0x0FFFFFFCu) == want_doff) &&
	                (g.rb_rptr == 0);
	// RB_WPTR is deliberately NOT compared. r13 read 0x10 back after writing 0 -
	// with WPTR polling on, the register tracks the poll word / the last doorbell, not our
	// write - and refusing on it left the queue disabled. It is logged, not judged.
	N48LOG("sdma-map: QUEUE1 read-back RB_CNTL=%#010x (RB_SIZE=%u, want %u) "
	       "RB_BASE=%#010x:%#010x (want %#010x:%#010x) RPTR=%#010x WPTR=%#010x "
	       "DOORBELL=%#010x OFF=%#010x (want %#010x) RPTR_ADDR=%#010x:%#010x "
	       "WPTR_POLL=%#010x:%#010x -> %s",
	       g.rb_cntl, got_size, want_size, g.rb_base_hi, g.rb_base,
	       want_bhi, want_base, g.rb_rptr, g.rb_wptr, g.doorbell,
	       g.doorbell_offset, want_doff, g.rb_rptr_addr_hi, g.rb_rptr_addr_lo,
	       g.wptr_poll_hi, g.wptr_poll_lo, ok ? "MATCHES" : "*** MISMATCH ***");
	if (!ok) {
		N48LOG("sdma-map: the QUEUE1 block did not read back what we wrote — "
		       "REFUSING to enable. RB_ENABLE stays 0 and the engine fetches "
		       "nothing.");
		(void)amdgpu::sdma_disable_external_queue(*gBringup.dev, inst);
		return false;
	}

	// Step 3: HDP flush, then enable. From here the engine will fetch on the
	// next wptr update that reaches it.
	if (failStepOut) *failStepOut = 4;
	(void)navi48_hdp_flush_now();
	r = amdgpu::sdma_program_external_queue_ex(
	    *gBringup.dev, inst, ringGpuVa, ringSizeDwords, doorbellIndex,
	    rptrAddr, wptrPollAddr, /*enable_ring=*/true);
	if (r != kIOReturnSuccess) {
		N48LOG("sdma-map: enabling QUEUE1 failed %#x", r);
		(void)amdgpu::sdma_disable_external_queue(*gBringup.dev, inst);
		return false;
	}
	if (failStepOut) *failStepOut = 0;
	N48LOG("sdma-map: SDMA0 QUEUE1 is ENABLED on ring %#llx (%u dwords), doorbell "
	       "dword index %#x. Nothing is rung here — the next writeTail does that. "
	       "Escape hatch: `accel sdmastate` reports it, and RB_ENABLE=0 stops it.",
	       (unsigned long long)ringGpuVa, ringSizeDwords, doorbellIndex);
	return true;
}

// Read bytes out of a GART-mapped page that somebody else owns.
//
//: the ring's INDIRECT packet points at an IB whose 85 dwords have never
// been decoded, and the engine will FOLLOW it. Unlike the ring there is no
// ring->0x40-style CPU pointer for it (ring->0xd0 is a control block in GART
// page 0, not the IB), so the only way to look is through the physical page the
// PTE names.
//
// Tightly bounded on purpose: one page at a time, read-only (kIODirectionIn),
// and ONLY for an address whose PTE already reads VALID|IS_PTE — so this can
// never be pointed at an arbitrary physical address, only at a page our own
// page table already maps for the GPU.
bool navi48_gart_read_page(uint64_t gartAddr, void *dst, uint32_t len) {
	if (!dst || len == 0 || len > 4096) return false;
	const uint64_t page = gartAddr & ~0xFFFULL;
	const uint32_t off  = (uint32_t)(gartAddr & 0xFFF);
	if (off + len > 4096) return false;            // no cross-page reads

	uint64_t pte = 0;
	if (!navi48_gart_read_pte(page, pte)) return false;
	if (!(pte & 1ULL) || !(pte & (1ULL << 63))) {
		N48LOG("gart-read: page %#llx is not resident (PTE %#llx) — refusing",
		       (unsigned long long)page, (unsigned long long)pte);
		return false;
	}
	const uint64_t phys = (pte & 0xFFFFFFF000ULL) + off;
	if (amdgpu::iommu_active()) {   // VT-d: the PTE target is an IOVA, withPhysicalAddress would map the wrong RAM
		static bool sLogged;
		if (!sLogged) { sLogged = true; N48LOG("navi48_gart_read_page: skipped, VT-d on: PTE targets are IOVAs"); }
		return false;
	}

	IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
	    (IOPhysicalAddress)phys, (IOByteCount)len, kIODirectionIn);
	if (!md) { N48LOG("gart-read: withPhysicalAddress(%#llx) failed",
	                  (unsigned long long)phys); return false; }
	bool ok = false;
	if (md->prepare(kIODirectionIn) == kIOReturnSuccess) {
		IOMemoryMap *map = md->map();
		if (map) {
			const void *src = (const void *)map->getVirtualAddress();
			if (src) { memcpy(dst, src, len); ok = true; }
			map->release();
		}
		md->complete(kIODirectionIn);
	}
	md->release();
	if (!ok) N48LOG("gart-read: map/copy failed for %#llx", (unsigned long long)phys);
	return ok;
}

// The VRAM (local memory) aperture as the bring-up driver measured it, NOT as
// anything guessed: vram_start comes from the live MMHUB FB_LOCATION_BASE and is
// never reprogrammed. Needed by the IB rebase, which has to turn an
// address in Apple's VM context into one inside the FB aperture.
//: the BAR0 HOST-PHYSICAL aperture, for code that needs an IOMemoryDescriptor
// over VRAM. navi48_vram_aperture below reports the GPU/MC base (0x8000000000),
// which IOMemoryDescriptor::withPhysicalAddress cannot use. Defined adjacent so the
// two are never confused again. BAR0 is genuinely all of VRAM the CPU can reach on
// this card, so a 256 MiB length is the truth, not a limitation.
bool navi48_bar0_aperture(uint64_t &phys, uint64_t &size) {
	if (!gBringup.dev) return false;
	if (gBringup.dev->bar0Phys == 0 || gBringup.dev->bar0Size == 0) return false;
	phys = gBringup.dev->bar0Phys;
	size = (uint64_t)gBringup.dev->bar0Size;
	return true;
}

bool navi48_vram_aperture(uint64_t &start, uint64_t &size) {
	if (!gBringup.dev) return false;
	if (gBringup.gmc.vram_start == 0 || gBringup.dev->vramSizeBytes == 0) return false;
	start = gBringup.gmc.vram_start;
	size  = gBringup.dev->vramSizeBytes;
	return true;
}

// The device-only hi pool, for `vmroots` (52). Reports the same three
// numbers navi48_vram_apple_dest_check decides on, so a reservation proposed in the
// tail ABOVE this pool can be shown to leave bytes_used() at zero and the residency
// copy (and with it milestone 1) untouched. Read-only.
bool navi48_vram_hi_pool(uint64_t &base, uint64_t &size, uint64_t &used) {
	if (!gBringup.dev || !gBringup.gmc.inited) return false;
	auto &g = gBringup.gmc;
	if (!g.vram_alloc_hi.is_inited() || g.vram_hi_size == 0) return false;
	base = g.vram_hi_base;
	size = g.vram_hi_size;
	used = g.vram_alloc_hi.bytes_used();
	return true;
}

// The per-VMID TLB / walker-cache invalidate, reachable from src/apple/.
//
// CORRECTION to  and to an internal review note.3, which both say the
// apple/ layer needs a NEW accessor for the HDP flush. It does not, and this file is
// where that is checkable: navi48_hdp_flush_now() is defined above, is declared in
// apple/Navi48Ttl.hpp, and AppleHardwareHook.cpp already calls it. It also does the
// sysmem_wmb() that a freshly written wrapper would have left out. So exactly ONE
// accessor was missing rather than two, and this is it - gmc_flush_gpu_tlb is declared
// in amd/amdgpu_gmc.h, which apple/ does not include.
//
// Engine 17 across the whole address space (hub_program_invalidation arms all 18
// engines with range 0xFFFFFFFF / 0x1F), invalidating L2_PTES + L2_PDE0/1/2 + L1_PTES
// for one VMID, with a bounded 100 ms ACK poll and a clean timeout return. This is
// deliberately NOT Apple's AMDHWVMM::invalidateVM, which funnels into the vtable slot
// patch_vmm replaces with a hook that returns 0 and writes nothing - calling Apple's
// would invalidate nothing at all, silently (review.1).
//
// Nothing calls this yet. It exists because it cannot be discovered at run time and
// must be in place before any mapping of ours is ever pointed at.
bool navi48_gmc_flush_tlb_vmid(uint32_t vmid, uint32_t flush_type) {
	if (!gBringup.dev || !gBringup.gmc.inited) return false;
	if (!gBringup.gmc.gfxhub.inited) return false;
	if (vmid > 15) return false;
	const kern_return_t r = amdgpu::gmc_flush_gpu_tlb(*gBringup.dev, gBringup.gmc,
	                                                  gBringup.gmc.gfxhub, vmid,
	                                                  flush_type);
	if (r != kIOReturnSuccess)
		N48LOG("gmc-flush-tlb: GFXHUB vmid %u type %u returned %#x - the TLB was NOT "
		       "invalidated", vmid, flush_type, r);
	return r == kIOReturnSuccess;
}

// Write up to one page INTO a GART-mapped buffer. Exact mirror of
// navi48_gart_read_page, including its residency refusal — the guard is the point:
// this writes into memory another driver owns, so an unmapped or non-resident page
// must be refused, never faulted on.
bool navi48_gart_write_page(uint64_t gartAddr, const void *src, uint32_t len) {
	if (!src || len == 0 || len > 4096) return false;
	const uint64_t page = gartAddr & ~0xFFFULL;
	const uint32_t off  = (uint32_t)(gartAddr & 0xFFF);
	if (off + len > 4096) return false;            // no cross-page writes

	uint64_t pte = 0;
	if (!navi48_gart_read_pte(page, pte)) return false;
	if (!(pte & 1ULL) || !(pte & (1ULL << 63))) {
		N48LOG("gart-write: page %#llx is not resident (PTE %#llx) — refusing",
		       (unsigned long long)page, (unsigned long long)pte);
		return false;
	}
	const uint64_t phys = (pte & 0xFFFFFFF000ULL) + off;
	if (amdgpu::iommu_active()) {   // VT-d: the PTE target is an IOVA, withPhysicalAddress would map the wrong RAM
		static bool sLogged;
		if (!sLogged) { sLogged = true; N48LOG("navi48_gart_write_page: skipped, VT-d on: PTE targets are IOVAs"); }
		return false;
	}

	IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress(
	    (IOPhysicalAddress)phys, (IOByteCount)len, kIODirectionOut);
	if (!md) { N48LOG("gart-write: withPhysicalAddress(%#llx) failed",
	                  (unsigned long long)phys); return false; }
	bool ok = false;
	if (md->prepare(kIODirectionOut) == kIOReturnSuccess) {
		IOMemoryMap *map = md->map();
		if (map) {
			void *dst = (void *)map->getVirtualAddress();
			if (dst) { memcpy(dst, src, len); ok = true; }
			map->release();
		}
		md->complete(kIODirectionOut);
	}
	md->release();
	if (!ok) N48LOG("gart-write: map/copy failed for %#llx", (unsigned long long)phys);
	return ok;
}

bool navi48_gart_aperture(uint64_t &start, uint64_t &size) {
	if (!gBringup.gfxhubReady) return false;          // GART not enabled yet
	if (gBringup.gmc.gart_size == 0) return false;
	start = gBringup.gmc.gart_start;
	size  = gBringup.gmc.gart_size;
	return true;
}
