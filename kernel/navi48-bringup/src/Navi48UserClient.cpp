//
//  Navi48UserClient.cpp — see the header for what this is and is not.
//
// VCN43-BEGIN
#include "amd/vcn_runtime.h"
// VCN43-END
#include "amd/card_profile.h"   // Navi 44 read hazard (doRegRead)
// HDMI47-BEGIN
#include "dcn/navi48_hdmiretime.h"
// VTGVA-BEGIN
#include "Navi48GvaABI.h"
// VTGVA-END
// HDMI47-END
#include "Navi48DmubPsp.h"
#include "Navi48DmubBoot.h"
#include "Navi48DpTimingKeys.h"
#include "Navi48Dp2ABI.h"
#include "Navi48ThermalABI.h"   // roadmap-4k160 885: selector 35
uint32_t navi48_dp2_call(uint32_t op, uint64_t magic, struct Navi48Dp2Report *out);   // Navi48Bringup.cpp
#include "Navi48UserClient.hpp"
#include "Navi48Bringup.hpp"
#include "amd/amdgpu_init.h"
#include "amd/native_s1b.h"   // native_s1b_refuse
#include "amd/native_disp.h"    // The display verbs 83..87 open only with boot-arg navi48-metal-disp=1
#include "amd/native_disp_pure.h"
#include "amd/native_s1c.h"   // N1c_refuse_legacy
#include "amd/native_g1_pure.h"   // (G1) the hang-recovery verbs 100..102 open only with boot-arg navi48-g1=1
#include "amd/native_g2_pure.h"   // (G2) the session stat verb 103 opens only with boot-arg navi48-multisession=1
#include "amd/native_g4_pure.h"   // (G4) the allow-list verb 104 opens only with boot-args navi48-apps=1 + navi48-multisession=1
#include "amd/amdgpu_cp.h"
#include "amd/amdgpu_gmc.h"
#include "amd/amdgpu_pm4.h"
#include "amd/n48cap.h"      // The binary capture ring
#include "amd/cp_pm4_gfx12.h"
#include "amd/compute_test.h"
#include "amd/n48log.h"
#include "amd/amdgpu_smu.h"
#include "amd/smu_dal.h"
#include "dcn/navi48_dcn.hpp"   // N48dcn::dp120LinkTest (selector 21)
#include "amd/vcn_hint_pure.h"   // REVIEW 960: the VCN power hint key (setProperties)
namespace amdgpu { void vcn50HintSet(const uint32_t *, unsigned); void vcn50HintDescribe(char *, size_t); }
#include <IOKit/IOLib.h>

#define UCLOG(fmt, ...) IOLog("Navi48UC: " fmt "\n", ##__VA_ARGS__)

OSDefineMetaClassAndStructors(Navi48UserClient, IOUserClient)

namespace {
// The legacy client is a privileged diagnostic interface, but its opaque
// actions still have to drain before the display owner begins. In particular,
// "read" diagnostics may use shared indirect registers or send firmware mail.
class LegacyWriterAdmission {
	bool needed_, admitted_;
public:
	explicit LegacyWriterAdmission(bool needed = true)
	    : needed_(needed), admitted_(!needed || n48dcn::hdmiWriterEnter()) {}
	~LegacyWriterAdmission() { if (needed_ && admitted_) n48dcn::hdmiWriterLeave(); }
	explicit operator bool() const { return admitted_; }
	LegacyWriterAdmission(const LegacyWriterAdmission &) = delete;
	LegacyWriterAdmission &operator=(const LegacyWriterAdmission &) = delete;
};
// Also records legacy Apple accelerator exposure/async producers: their writes
// have no acknowledged pause/drain contract. The name remains ABI-local only.
uint32_t gLegacyScanoutMappingIssued = 0;
}

bool navi48_legacy_scanout_mapping_issued() {
	return __atomic_load_n(&gLegacyScanoutMappingIssued, __ATOMIC_ACQUIRE) != 0;
}
void navi48_note_external_vram_mapping() {
	// Includes scanout/full-BAR aliases and unknown asynchronous Apple writers.
	__atomic_store_n(&gLegacyScanoutMappingIssued, 1u, __ATOMIC_RELEASE);
}

IOMemoryDescriptor *navi48_scanout_descriptor(bool viaFramebuffer);   // DisplayPipeGuard.cpp
uint32_t navi48_scanfull_read(uint64_t off, void *dst, uint32_t max, uint64_t *total, uint64_t *seq);   // Navi48Bringup.cpp

IOReturn Navi48UserClient::clientMemoryForType(UInt32 type, IOOptionBits *options, IOMemoryDescriptor **memory) {
	if (!memory) return kIOReturnBadArgument;
	*memory = nullptr;
	LegacyWriterAdmission admission;
	if (!admission) return kIOReturnBusy;
	if (type != 0x46425343u && type != 0x46425652u) {
		const IOReturn rc = super::clientMemoryForType(type, options, memory);
		if (rc == kIOReturnSuccess && *memory)
			navi48_note_external_vram_mapping();
		return rc;
	}
	IOMemoryDescriptor *md = navi48_scanout_descriptor(type == 0x46425652u);
	N48LOG("scanout-map: client memory type %#x (%s) -> descriptor %p, caller options %#x", (unsigned)type,
	       type == 0x46425343u ? "fresh device range" : "RDNA4FB getVRAMRange", md, options ? (unsigned)*options : 0u);
	if (!md) return kIOReturnNotFound;
	// A descriptor may remain writable after this method returns or this client
	// closes. No unmap protocol proves those aliases gone: fail closed for the
	// rest of this boot. Set before returning it, while admission is retained.
	navi48_note_external_vram_mapping();
	*memory = md;   // the caller's reference; IOUserClient::mapClientMemory64 releases it after mapping
	return kIOReturnSuccess;
}

bool Navi48UserClient::initWithTask(task_t owningTask, void *securityID,
                                    UInt32 type, OSDictionary *properties) {
	if (!super::initWithTask(owningTask, securityID, type, properties)) return false;
	// Root only. Everything below writes GPU registers and hands the command
	// processor addresses; it is a debugging interface, not a public one.
	if (clientHasPrivilege(securityID, kIOClientPrivilegeAdministrator) != kIOReturnSuccess) {
		UCLOG("open refused: caller is not privileged");
		return false;
	}
	task = owningTask;
	return true;
}

bool Navi48UserClient::start(IOService *provider) {
	owner = OSDynamicCast(Navi48Bringup, provider);
	if (!owner) return false;
	if (!super::start(provider)) return false;
	opened = true;
	UCLOG("client opened (ABI %u)", NAVI48_UC_ABI_VERSION);
	return true;
}

void Navi48UserClient::stop(IOService *provider) {
	LegacyWriterAdmission admission;
	if (!admission) {
		// The allocator and any associated device memory remain owned by the
		// display transaction. Retain allocations rather than free during it.
		UCLOG("client close retained legacy allocations: display transition owns admission");
		opened = false;
		super::stop(provider);
		return;
	}
	// Release anything the client left behind — a crashed test tool must not
	// leak VRAM for the life of the boot.
	auto *ctx = owner ? owner->bringupContext() : nullptr;
	uint32_t leaked = 0;
	for (uint32_t i = 0; i < kMaxAllocs; i++) {
		if (!slots[i].inUse) continue;
		if (!ctx) { slots[i].inUse = false; leaked++; continue; }
		auto &pool = slots[i].hi ? ctx->gmc.vram_alloc_hi : ctx->gmc.vram_alloc;
		if (pool.is_inited()) pool.free(slots[i].a);
		slots[i].inUse = false;
		leaked++;
	}
	if (leaked) UCLOG("client closed with %u allocation(s) still held — freed", leaked);
	opened = false;
	super::stop(provider);
}

IOReturn Navi48UserClient::clientClose() {
	if (opened) terminate();
	return kIOReturnSuccess;
}

bool Navi48UserClient::rangeIsOurs(uint64_t gpu_va, uint64_t len) const {
	if (len == 0) return false;
	for (uint32_t i = 0; i < kMaxAllocs; i++) {
		if (!slots[i].inUse) continue;
		const uint64_t base = slots[i].a.gpu_va;
		const uint64_t end  = base + slots[i].a.size;
		if (gpu_va >= base && gpu_va + len <= end && gpu_va + len > gpu_va) return true;
	}
	return false;
}

// ---------------------------------------------------------------------------

IOReturn Navi48UserClient::doGetInfo(IOExternalMethodArguments *args) {
	if (!args->structureOutput || args->structureOutputSize < sizeof(Navi48Info))
		return kIOReturnBadArgument;
	auto *ctx = owner->bringupContext();
	auto *dev = owner->deviceContext();
	if (!ctx || !dev) return kIOReturnNotReady;

	Navi48Info info {};
	info.abi_version   = NAVI48_UC_ABI_VERSION;
	info.stage_reached = (uint32_t)ctx->reached;
	info.stage_result  = (uint32_t)ctx->lastResult;
	const amdgpu::IPVersion v = dev->ip.getVersion(amdgpu::IPBlock::GC);
	info.gc_version    = ((uint32_t)v.major << 16) | ((uint32_t)v.minor << 8) | v.rev;
	info.vram_total_bytes = dev->vramSizeBytes;
	info.vram_free_bytes  = ctx->gmc.vram_alloc.is_inited() ? ctx->gmc.vram_alloc.bytes_free() : 0;
	info.vram_hi_total_bytes = ctx->gmc.vram_hi_size;
	info.vram_hi_free_bytes  = ctx->gmc.vram_alloc_hi.is_inited()
	                              ? ctx->gmc.vram_alloc_hi.bytes_free() : 0;
	info.vram_start_mc    = ctx->gmc.vram_start;
	info.doorbell_gfx_ring0   = ctx->cp.doorbell_index;
	info.cp_ring_size_dwords  = ctx->cp.ring_size_dwords;
	if (ctx->cp.inited && ctx->cp.fetch_proven)     info.flags |= kNavi48FlagCPReady;
	if (ctx->mes.pipe[0].enabled)                   info.flags |= kNavi48FlagMESReady;
	if (ctx->sdma.instance[0].inited)               info.flags |= kNavi48FlagSDMAReady;
	if (owner->interruptsArmed())                   info.flags |= kNavi48FlagIRQArmed;
	if (ctx->computePassed)                         info.flags |= kNavi48FlagComputeOK;

	memcpy(args->structureOutput, &info, sizeof(info));
	args->structureOutputSize = sizeof(info);
	return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doAllocVRAM(IOExternalMethodArguments *args) {
	if (amdgpu::n1c_refuse_legacy(amdgpu::kN1cSiteAllocVRAM)) return kIOReturnNotPermitted;   // NATIVE S1c: refused once the native VM self-test ran
	if (args->scalarInputCount < 2 || args->scalarOutputCount < 2) return kIOReturnBadArgument;
	auto *ctx = owner->bringupContext();
	if (!ctx || !ctx->gmc.vram_alloc.is_inited()) return kIOReturnNotReady;

	const uint64_t size  = args->scalarInput[0];
	uint64_t       align = args->scalarInput[1];
	const uint32_t flags = args->scalarInputCount >= 3 ? (uint32_t)args->scalarInput[2] : 0u;
	const bool     hi    = (flags & kNavi48AllocDeviceOnly) != 0;
	// The low pool is the BAR0 window (~168 MiB); the device-only pool is the
	// rest of the card, so it gets a much larger ceiling.
	const uint64_t cap = hi ? (8ull << 30) : (256ull << 20);
	if (size == 0 || size > cap) return kIOReturnBadArgument;
	if (align == 0) align = 4096;
	if (align & (align - 1)) return kIOReturnBadArgument;

	auto &pool = hi ? ctx->gmc.vram_alloc_hi : ctx->gmc.vram_alloc;
	if (!pool.is_inited()) return kIOReturnNotReady;

	uint32_t slot = 0;
	for (uint32_t i = 1; i < kMaxAllocs; i++) if (!slots[i].inUse) { slot = i; break; }
	if (slot == 0) return kIOReturnNoResources;

	amdgpu::VRAMAllocation a {};
	if (!pool.alloc(size, align, &a)) return kIOReturnNoMemory;
	slots[slot].inUse = true;
	slots[slot].hi    = hi;
	slots[slot].a     = a;
	args->scalarOutput[0] = a.gpu_va;
	args->scalarOutput[1] = slot;
	return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doFreeVRAM(IOExternalMethodArguments *args) {
	if (amdgpu::n1c_refuse_legacy(amdgpu::kN1cSiteFreeVRAM)) return kIOReturnNotPermitted;   // NATIVE S1c: refused once the native VM self-test ran
	if (args->scalarInputCount < 1) return kIOReturnBadArgument;
	const uint64_t h = args->scalarInput[0];
	if (h == 0 || h >= kMaxAllocs || !slots[h].inUse) return kIOReturnBadArgument;
	auto *ctx = owner->bringupContext();
	if (ctx) {
		auto &pool = slots[h].hi ? ctx->gmc.vram_alloc_hi : ctx->gmc.vram_alloc;
		if (pool.is_inited()) pool.free(slots[h].a);
	}
	slots[h].inUse = false;
	return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doWriteVRAM(IOExternalMethodArguments *args) {
	if (amdgpu::n1c_refuse_legacy(amdgpu::kN1cSiteWriteVRAM)) return kIOReturnNotPermitted;   // NATIVE S1c: refused once the native VM self-test ran
	if (args->scalarInputCount < 1 || !args->structureInput) return kIOReturnBadArgument;
	const uint64_t gpu_va = args->scalarInput[0];
	const uint32_t len    = args->structureInputSize;
	if (len == 0 || len > NAVI48_UC_MAX_XFER) return kIOReturnBadArgument;
	if (!rangeIsOurs(gpu_va, len)) return kIOReturnNotPermitted;
	auto *ctx = owner->bringupContext();
	auto *dev = owner->deviceContext();
	if (!ctx || !dev) return kIOReturnNotReady;

	amdgpu::vram_memcpy(*dev, gpu_va - ctx->gmc.vram_start, args->structureInput, len);
	amdgpu::gmc_hdp_flush(*dev);
	return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doReadVRAM(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 2 || !args->structureOutput) return kIOReturnBadArgument;
	const uint64_t gpu_va = args->scalarInput[0];
	const uint64_t len    = args->scalarInput[1];
	if (len == 0 || len > NAVI48_UC_MAX_XFER || len > args->structureOutputSize)
		return kIOReturnBadArgument;
	if ((len & 3) != 0) return kIOReturnBadArgument;
	if (!rangeIsOurs(gpu_va, len)) return kIOReturnNotPermitted;
	auto *ctx = owner->bringupContext();
	auto *dev = owner->deviceContext();
	if (!ctx || !dev) return kIOReturnNotReady;

	// Read through the MM_INDEX window: that is the GPU's own view of VRAM,
	// so what comes back is what a shader would see, not a stale CPU copy.
	const uint64_t off = gpu_va - ctx->gmc.vram_start;
	auto *out = static_cast<uint32_t *>(args->structureOutput);
	for (uint64_t i = 0; i < len / 4; i++)
		out[i] = amdgpu::RVRAM32_via_mm(*dev, off + i * 4);
	args->structureOutputSize = (uint32_t)len;
	return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doSubmitIB(IOExternalMethodArguments *args) {
	if (amdgpu::native_s1b_refuse(1)) return kIOReturnNotPermitted;   // NATIVE S1b: refused once the VM self-test ran
	if (args->scalarInputCount < 3 || args->scalarOutputCount < 1) return kIOReturnBadArgument;
	const uint64_t gpu_va  = args->scalarInput[0];
	const uint32_t len_dw  = (uint32_t)args->scalarInput[1];
	const uint32_t vmid    = (uint32_t)args->scalarInput[2];
	if (len_dw == 0 || len_dw > 0x10000u) return kIOReturnBadArgument;
	if (!rangeIsOurs(gpu_va, (uint64_t)len_dw * 4)) return kIOReturnNotPermitted;
	auto *ctx = owner->bringupContext();
	auto *dev = owner->deviceContext();
	if (!ctx || !dev || !ctx->cp.inited) return kIOReturnNotReady;

	uint32_t fence = 0;
	kern_return_t r = amdgpu::cp_submit_ib(*dev, ctx->cp, gpu_va, len_dw, vmid, &fence);
	if (r == kIOReturnSuccess) owner->noteSubmit();
	args->scalarOutput[0] = fence;
	return r;
}

IOReturn Navi48UserClient::doWaitFence(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 2 || args->scalarOutputCount < 2) return kIOReturnBadArgument;
	const uint32_t fence      = (uint32_t)args->scalarInput[0];
	uint64_t       timeout_us = args->scalarInput[1];
	if (timeout_us == 0 || timeout_us > 10000000ull) timeout_us = 2000000ull;
	auto *ctx = owner->bringupContext();
	if (!ctx || !ctx->cp.inited) return kIOReturnNotReady;

	uint64_t observed = 0, elapsed = 0;
	kern_return_t r = amdgpu::cp_wait_fence(ctx->cp, fence, timeout_us, &observed, &elapsed);
	owner->noteFence(r == kIOReturnSuccess);
	args->scalarOutput[0] = observed;
	args->scalarOutput[1] = elapsed;
	return r;
}

IOReturn Navi48UserClient::doRegRead(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 1 || args->scalarOutputCount < 1) return kIOReturnBadArgument;
	auto *dev = owner->deviceContext();
	if (!dev) return kIOReturnNotReady;
	// 841: bit 31 of the address asks for the REAL register (no connector exchange); the census tools use it to see the hardware as it is.
	const uint32_t reg = (uint32_t)args->scalarInput[0];
	// Navi 44 (RX 9060 XT): a READ of ODM_MEM_PWR_CTRL2 (absolute register 0x52ef) freezes the card (RX4Darwin PR #17, BSD 3-Clause,
	// (c) 2026 Sunneva N. Mariu; carried by Garnet, MIT). The register tool answers all ones for it instead of touching the card.
	if (amdgpu::card().kind == amdgpu::CardKind::Navi44 && (reg & 0x7fffffffu) == 0x52efu) { args->scalarOutput[0] = 0xFFFFFFFFu; return kIOReturnSuccess; }
	args->scalarOutput[0] = (reg & 0x80000000u) ? amdgpu::RREG32_raw(*dev, reg & 0x7fffffffu) : amdgpu::RREG32(*dev, reg);
	return kIOReturnSuccess;
}

// The stress tests run entirely in the kernel: a hundred thousand round trips
// through IOConnectCallMethod would measure IOKit, not the GPU.
IOReturn Navi48UserClient::doSelfTest(IOExternalMethodArguments *args) {
	if (amdgpu::n1c_refuse_legacy(amdgpu::kN1cSiteSelfTest)) return kIOReturnNotPermitted;   // NATIVE S1c: refused once the native VM self-test ran
	if (!args->structureInput || args->structureInputSize < sizeof(Navi48SelfTestIn))
		return kIOReturnBadArgument;
	if (!args->structureOutput || args->structureOutputSize < sizeof(Navi48SelfTestOut))
		return kIOReturnBadArgument;
	Navi48SelfTestIn in {};
	memcpy(&in, args->structureInput, sizeof(in));
	auto *ctx = owner->bringupContext();
	auto *dev = owner->deviceContext();
	if (!ctx || !dev || !ctx->cp.inited) return kIOReturnNotReady;
	if (in.iterations == 0 || in.iterations > 1000000u) return kIOReturnBadArgument;
	uint64_t timeout = in.timeout_us ? in.timeout_us : 1000000ull;

	Navi48SelfTestOut out {};
	out.test_id = in.test_id;

	// The compute test owns its own buffers and verification; run it as many
	// times as asked. This is how a shader change gets exercised without a new
	// kext: rebuild the blob, reload, run test 3.
	if (in.test_id == kNavi48TestCompute) {
		for (uint32_t i = 0; i < in.iterations; i++) {
			amdgpu::ComputeTestResult cr {};
			kern_return_t r = amdgpu::compute_dispatch_test(*dev, ctx->gmc, ctx->cp, &cr, ctx->hsaAbi);
			out.last_observed = cr.observed[0];
			out.last_fence    = cr.fence_expected;
			out.elapsed_us   += cr.elapsed_us;
			owner->noteSubmit();
			owner->noteFence(cr.fence_landed);
			if (r != kIOReturnSuccess || cr.lanes_mismatched != 0) {
				out.failures++;
				if (out.kr == 0) { out.kr = (uint32_t)(r ? r : kIOReturnIOError); out.first_failure_iter = i; }
				break;
			}
			out.iterations_run++;
		}
		UCLOG("selftest compute: %u/%u ok, %u failures, last lane0 %#010x",
		      out.iterations_run, in.iterations, out.failures, out.last_observed);
		memcpy(args->structureOutput, &out, sizeof(out));
		args->structureOutputSize = sizeof(out);
		return kIOReturnSuccess;
	}

	// One scratch page + one IB page for the whole run.
	amdgpu::VRAMAllocation ib {}, target {};
	if (!ctx->gmc.vram_alloc.alloc(4096, 4096, &ib)) return kIOReturnNoMemory;
	if (!ctx->gmc.vram_alloc.alloc(4096, 4096, &target)) {
		ctx->gmc.vram_alloc.free(ib);
		return kIOReturnNoMemory;
	}
	const uint64_t ib_off  = ib.gpu_va - ctx->gmc.vram_start;
	const uint64_t tgt_off = target.gpu_va - ctx->gmc.vram_start;

	uint64_t elapsed_total = 0;
	for (uint32_t i = 0; i < in.iterations; i++) {
		uint32_t dw[8];
		uint32_t n = 0;
		uint32_t magic = 0;
		switch (in.test_id) {
		case kNavi48TestNopSubmit:
			dw[n++] = amdgpu::cp_p3_nop1();
			dw[n++] = amdgpu::cp_p3_nop1();
			break;
		case kNavi48TestWriteData:
		case kNavi48TestFenceBurst:
			magic = 0xA5A50000u + i;
			dw[n++] = amdgpu::cp_p3(amdgpu::kP3_WRITE_DATA, 3);
			dw[n++] = amdgpu::pm4_write_data_control(amdgpu::kPM4WriteDataEngineME,
			                                         amdgpu::kPM4WriteDataDstSelMemory, true);
			dw[n++] = (uint32_t)(target.gpu_va & 0xFFFFFFFFu);
			dw[n++] = (uint32_t)(target.gpu_va >> 32);
			dw[n++] = magic;
			break;
		default:
			ctx->gmc.vram_alloc.free(target); ctx->gmc.vram_alloc.free(ib);
			return kIOReturnUnsupported;
		}

		amdgpu::bar0_memcpy_to_vram(*dev, ib_off, dw, n * 4);
		amdgpu::gmc_hdp_flush(*dev);

		uint32_t fence = 0;
		kern_return_t r = amdgpu::cp_submit_ib(*dev, ctx->cp, ib.gpu_va, n, 0, &fence);
		if (r != kIOReturnSuccess) {
			out.failures++;
			if (out.kr == 0) { out.kr = (uint32_t)r; out.first_failure_iter = i; }
			break;
		}
		owner->noteSubmit();
		out.last_fence = fence;

		// FenceBurst does not wait every iteration — it lets fences pile up and
		// checks only at the end, which is what exercises the ring's wrap and
		// the CP's ability to stay ahead of the host.
		if (in.test_id != kNavi48TestFenceBurst || i + 1 == in.iterations) {
			uint64_t observed = 0, el = 0;
			r = amdgpu::cp_wait_fence(ctx->cp, fence, timeout, &observed, &el);
			elapsed_total += el;
			owner->noteFence(r == kIOReturnSuccess);
			if (r != kIOReturnSuccess) {
				out.failures++;
				if (out.kr == 0) { out.kr = (uint32_t)r; out.first_failure_iter = i; }
				break;
			}
			if (in.test_id != kNavi48TestNopSubmit) {
				const uint32_t got = amdgpu::RVRAM32_via_mm(*dev, tgt_off);
				out.last_observed = got;
				if (got != magic) {
					out.failures++;
					if (out.kr == 0) { out.kr = (uint32_t)kIOReturnIOError; out.first_failure_iter = i; }
					break;
				}
			}
		}
		out.iterations_run++;
	}
	out.elapsed_us = elapsed_total;

	ctx->gmc.vram_alloc.free(target);
	ctx->gmc.vram_alloc.free(ib);

	UCLOG("selftest %u: %u/%u iterations, %u failures (first at %u), kr=%#x, %llu us",
	      out.test_id, out.iterations_run, in.iterations, out.failures,
	      out.first_failure_iter, out.kr, out.elapsed_us);
	memcpy(args->structureOutput, &out, sizeof(out));
	args->structureOutputSize = sizeof(out);
	return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doGetCounters(IOExternalMethodArguments *args) {
	if (!args->structureOutput || args->structureOutputSize < sizeof(Navi48Counters))
		return kIOReturnBadArgument;
	Navi48Counters c {};
	owner->fillCounters(&c);
	memcpy(args->structureOutput, &c, sizeof(c));
	args->structureOutputSize = sizeof(c);
	return kIOReturnSuccess;
}

// The driver's own log ring (n48log.h) — independent of macOS logging, which
// stopped carrying these lines once the kext moved into the boot collection.
IOReturn Navi48UserClient::doReadLog(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 1 || !args->structureOutput) return kIOReturnBadArgument;
	if (args->scalarOutputCount < 1) return kIOReturnBadArgument;
	const uint32_t offset = (uint32_t)args->scalarInput[0];
	uint32_t max = args->structureOutputSize;
	if (max > NAVI48_UC_MAX_XFER) max = NAVI48_UC_MAX_XFER;
	uint32_t total = 0;
	const uint32_t got = amdgpu::n48_log_read(offset, args->structureOutput, max, &total);
	args->structureOutputSize = got;
	args->scalarOutput[0] = total;
	return kIOReturnSuccess;
}

// Live telemetry from PMFW. Refuses rather than guessing if the firmware's
// driver-interface version is not the one our table layout was written for.
//: drop the log. The buffer stops appending when full (by design -- the
// FIRST failure matters most), so without this every later measurement is
// invisible while `log` still returns a complete-looking 512 KiB.
IOReturn Navi48UserClient::doLogReset(IOExternalMethodArguments *args) {
	(void)args;
	amdgpu::n48_log_reset();
	return kIOReturnSuccess;
}

// The streaming reader's consume. Removes only bytes the reader says it has copied.
IOReturn Navi48UserClient::doLogConsume(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 1 || args->scalarOutputCount < 4) return kIOReturnBadArgument;
	uint64_t consumed = 0, dropped = 0;
	const uint32_t held = amdgpu::n48_log_consume((uint32_t)args->scalarInput[0], &consumed, &dropped);
	args->scalarOutput[0] = held;
	args->scalarOutput[1] = consumed;
	args->scalarOutput[2] = dropped;
	args->scalarOutput[3] = amdgpu::n48_log_overflowed() ? 1u : 0u;
	return kIOReturnSuccess;
}

// The binary capture ring, read and consumed exactly as the log is.
IOReturn Navi48UserClient::doReadCap(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 1 || !args->structureOutput) return kIOReturnBadArgument;
	if (args->scalarOutputCount < 1) return kIOReturnBadArgument;
	const uint32_t offset = (uint32_t)args->scalarInput[0];
	uint32_t max = args->structureOutputSize;
	if (max > NAVI48_UC_MAX_XFER) max = NAVI48_UC_MAX_XFER;
	uint32_t total = 0;
	const uint32_t got = amdgpu::n48_cap_read(offset, args->structureOutput, max, &total);
	args->structureOutputSize = got;
	args->scalarOutput[0] = total;
	return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doCapConsume(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 1 || args->scalarOutputCount < 4) return kIOReturnBadArgument;
	uint64_t consumed = 0, dropped = 0, records = 0;
	const uint32_t held = amdgpu::n48_cap_consume((uint32_t)args->scalarInput[0], &consumed, &dropped, &records);
	args->scalarOutput[0] = held;
	args->scalarOutput[1] = consumed;
	args->scalarOutput[2] = dropped;
	args->scalarOutput[3] = records;
	return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doPpsmcUclkProbe(IOExternalMethodArguments *args) {
    if (args->scalarInputCount != 2 || args->structureInputSize || !args->structureOutput ||
        args->structureOutputSize != sizeof(Navi48PpsmcUclkProbe) || args->scalarInput[0] > 1 ||
        args->scalarInput[1] != (args->scalarInput[0] ? NAVI48_PPSMC_UCLK_PROBE_MAGIC : 0))
        return kIOReturnBadArgument;
    auto *dev = owner->deviceContext();
    if (!dev) return kIOReturnNotReady;
    Navi48PpsmcUclkProbe out{};
    auto rc = amdgpu::dal_ppsmc_uclk_probe(*dev, (uint32_t)args->scalarInput[0], &out);
    if (rc != kIOReturnSuccess) return rc;
    memcpy(args->structureOutput, &out, sizeof(out));
    args->structureOutputSize = sizeof(out);
    return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doPpsmcTableProbe(IOExternalMethodArguments *args) {
    if (args->scalarInputCount != 3 || args->structureInputSize ||
        args->scalarOutputCount || !args->structureOutput || args->scalarInput[0] > 2)
        return kIOReturnBadArgument;
    const auto op = (uint32_t)args->scalarInput[0];
    if (args->scalarInput[1] != (op == 1 ? NAVI48_PPSMC_TABLE_PROBE_MAGIC : 0))
        return kIOReturnBadArgument;
    if (op == 2) {
        if (args->scalarInput[2] > NAVI48_PPSMC_TABLE_BYTES - NAVI48_PPSMC_TABLE_CHUNK_BYTES ||
            args->scalarInput[2] % NAVI48_PPSMC_TABLE_CHUNK_BYTES ||
            args->structureOutputSize != NAVI48_PPSMC_TABLE_CHUNK_BYTES)
            return kIOReturnBadArgument;
        return amdgpu::dal_ppsmc_table_chunk((uint32_t)args->scalarInput[2],
                                            args->structureOutput, args->structureOutputSize);
    }
    if (args->scalarInput[2] || args->structureOutputSize != sizeof(Navi48PpsmcTableProbe))
        return kIOReturnBadArgument;
    auto *dev = owner->deviceContext();
    if (!dev) return kIOReturnNotReady;
    Navi48PpsmcTableProbe out{};
    auto rc = amdgpu::dal_ppsmc_table_probe(*dev, op, &out);
    if (rc != kIOReturnSuccess) return rc;
    memcpy(args->structureOutput, &out, sizeof(out));
    args->structureOutputSize = sizeof(out);
    return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doLateDalProbe(IOExternalMethodArguments *args) {
    static_assert(sizeof(Navi48LateDalMessage)==112, "late DAL row ABI");
    static_assert(sizeof(Navi48LateDalProbe)==800, "late DAL report ABI");
    if (args->scalarInputCount != 2 || args->structureInputSize || args->scalarOutputCount ||
        !args->structureOutput || args->structureOutputSize != sizeof(Navi48LateDalProbe) ||
        args->scalarInput[0] > 1 ||
        args->scalarInput[1] != (args->scalarInput[0] ? NAVI48_LATE_DAL_PROBE_MAGIC : 0))
        return kIOReturnBadArgument;
    auto *dev=owner->deviceContext();
    if (!dev) return kIOReturnNotReady;
    Navi48LateDalProbe out{};
    const auto rc=amdgpu::dal_late_dal_probe(*dev,(uint32_t)args->scalarInput[0],&out);
    if (rc != kIOReturnSuccess) return rc;
    memcpy(args->structureOutput,&out,sizeof(out));
    args->structureOutputSize=sizeof(out);
    return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doLiveTelemetry(IOExternalMethodArguments *args) {
    if(!args || args->scalarInputCount || args->structureInputSize || args->scalarOutputCount ||
       args->structureInputDescriptor || args->structureOutputDescriptor || args->asyncWakePort ||
       args->asyncReferenceCount || args->structureVariableOutputData ||
       !args->structureOutput || args->structureOutputSize!=sizeof(Navi48LiveTelemetry))
        return kIOReturnBadArgument;
    if(!owner)return kIOReturnNotReady;
    Navi48LiveTelemetry out{};
    owner->sampleLiveTelemetry(out);
    memcpy(args->structureOutput,&out,sizeof(out));args->structureOutputSize=sizeof(out);
    return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doDpmDiag(IOExternalMethodArguments *args) {
    if (args->scalarInputCount || args->structureInputSize || !args->structureOutput ||
        args->structureOutputSize!=sizeof(Navi48DpmDiag)) return kIOReturnBadArgument;
    auto *dev=owner->deviceContext();
    if(!dev)return kIOReturnNotReady;
    Navi48DpmDiag out{};
    auto rc=amdgpu::dal_read_dpm_diag(*dev,&out);
    if(rc!=kIOReturnSuccess)return rc;
    memcpy(args->structureOutput,&out,sizeof(out)); args->structureOutputSize=sizeof(out);
    return kIOReturnSuccess;
}

// The one-shot DP 4K120 link test. in: op, magic; out: Navi48Dp120Report. All gates (boot-arg, once per boot, preconditions,
// the go magic) are in n48dcn::dp120LinkTest; this only checks the call shape.
IOReturn Navi48UserClient::doDp120LinkTest(IOExternalMethodArguments *args) {
    if (args->scalarInputCount != 2 || args->structureInputSize || !args->structureOutput ||
        args->structureOutputSize != sizeof(Navi48Dp120Report) || args->scalarInput[0] > 3) return kIOReturnBadArgument;
    Navi48Dp120Report out{};
    if (n48dcn::dp120LinkTest((uint32_t)args->scalarInput[0], args->scalarInput[1], &out) != 0) return kIOReturnError;
    memcpy(args->structureOutput, &out, sizeof(out)); args->structureOutputSize = sizeof(out);
    return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doClockDiag(IOExternalMethodArguments *args) {
    if (args->scalarInputCount || args->structureInputSize ||
        !args->structureOutput || args->structureOutputSize != sizeof(Navi48ClockDiag))
        return kIOReturnBadArgument;
    auto *dev = owner->deviceContext();
    if (!dev) return kIOReturnNotReady;
    Navi48ClockDiag out{};
    auto rc = amdgpu::smu_read_clock_diag(*dev, &out);
    if (rc != kIOReturnSuccess) return rc;
    memcpy(args->structureOutput, &out, sizeof(out));
    args->structureOutputSize = sizeof(out);
    return kIOReturnSuccess;
}

IOReturn Navi48UserClient::doMetrics(IOExternalMethodArguments *args) {
	if (!args->structureOutput || args->structureOutputSize < sizeof(Navi48Metrics))
		return kIOReturnBadArgument;
	auto *dev = owner->deviceContext();
	if (!dev) return kIOReturnNotReady;

	amdgpu::SmuMetricsResult res {};
	amdgpu::SmuSeq smuSeq;   // The whole table-transfer sequence under the shared mailbox lock (PPSMC and DAL)
	kern_return_t r = amdgpu::smu_read_metrics(*dev, &res);
	if (r != kIOReturnSuccess) return r;
	if (!res.counter_advanced) return kIOReturnNotReady;
	amdgpu::smu_log_metrics(res);
	const amdgpu::SmuMetrics &m = res.metrics;

	Navi48Metrics out {};
	out.if_version      = res.if_version;
	out.layout_verified = res.layout_verified ? 1u : 0u;
	out.values_plausible = res.values_plausible ? 1u : 0u;
	out.gfxclk_mhz       = m.CurrClock[amdgpu::SMUClk::GFXCLK];
	out.socclk_mhz       = m.CurrClock[amdgpu::SMUClk::SOCCLK];
	out.uclk_mhz         = m.CurrClock[amdgpu::SMUClk::UCLK];
	out.fclk_mhz         = m.CurrClock[amdgpu::SMUClk::FCLK];
	out.temp_edge_c      = m.AvgTemperature[amdgpu::SMUTemp::EDGE];
	out.temp_hotspot_c   = m.AvgTemperature[amdgpu::SMUTemp::HOTSPOT];
	out.temp_mem_c       = m.AvgTemperature[amdgpu::SMUTemp::MEM];
	out.socket_power_w   = m.AverageSocketPower;
	out.board_power_w    = m.AverageTotalBoardPower;
	out.gfx_activity_pct = m.AverageGfxActivity;
	out.mem_activity_pct = m.AverageUclkActivity;
	out.fan_rpm          = m.AvgFanRpm;
	out.fan_pwm_pct      = m.AvgFanPwm;
	out.pcie_gen         = m.PcieRate;
	out.pcie_width       = m.PcieWidth;
	out.metrics_counter  = m.MetricsCounter;
	memcpy(args->structureOutput, &out, sizeof(out));
	args->structureOutputSize = sizeof(out);
	return kIOReturnSuccess;
}

// Clamp the GFX clock. Only PPCLK_GFXCLK is touched, so display scanout
// (DISPCLK/DCFCLK) is unaffected.
IOReturn Navi48UserClient::doPowerState(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 1) return kIOReturnBadArgument;
	const uint32_t state = (uint32_t)args->scalarInput[0];
	if (state > 4) return kIOReturnBadArgument;
	auto *dev = owner->deviceContext();
	if (!dev) return kIOReturnNotReady;
	amdgpu::SmuSeq smuSeq;   // Both clock messages of the power state under the shared mailbox lock
	return amdgpu::smu_set_power_state(*dev, state);
}


// (apple/scanout_full.h) a slice of the published full-res scanout capture. Read-only; like ReadCap, at most
// NAVI48_UC_MAX_XFER bytes per call. kIOReturnNotFound when nothing is published.
IOReturn Navi48UserClient::doReadScanFull(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 1 || !args->structureOutput || args->scalarOutputCount < 2) return kIOReturnBadArgument;
	uint32_t max = args->structureOutputSize;
	if (max > NAVI48_UC_MAX_XFER) max = NAVI48_UC_MAX_XFER;
	uint64_t total = 0, seq = 0;
	const uint32_t got = navi48_scanfull_read(args->scalarInput[0], args->structureOutput, max, &total, &seq);
	args->structureOutputSize = got;
	args->scalarOutput[0] = total;
	args->scalarOutput[1] = seq;
	return total ? kIOReturnSuccess : kIOReturnNotFound;
}

// Fire (or just report on) the Phase 4 accelerator experiment. See
// kNavi48SelAccelExperiment in the ABI header for why this is on demand.
// VTGVA2-BEGIN
bool navi48_gva_latched();
static IOService *gGvaAlias;   // REVIEW 957: see setProperties
IOReturn Navi48UserClient::setProperties(OSObject *properties) {
	if (!properties) return kIOReturnNotPermitted;
	// The dictionary's class object is taken from an instance: no new link-time symbol.
	OSDictionary *probe = OSDictionary::withCapacity(1);
	if (!probe) return kIOReturnNoMemory;
	OSDictionary *d = static_cast<OSDictionary *>(OSMetaClassBase::safeMetaCast(properties, probe->getMetaClass()));
	probe->release();
	if (!d) return kIOReturnBadArgument;
	if (d->getObject("Navi48M6Reset")) { n48disp_m6_request_reset(); return kIOReturnSuccess; }   // local patch: the display helper, after a hardware mirror ended
	if (!navi48_gva_latched()) return kIOReturnNotPermitted;
	OSDictionary *m = IOService::serviceMatching("Navi48Accelerator");
	IOService *acc = m ? IOService::copyMatchingService(m) : nullptr;
	if (m) m->release();
	if (!acc) return kIOReturnNotFound;
	// + IOGVAXDecode (the registry key VideoToolbox's VP9 decoder plug-in requires: AppleGVAVPXDecoder's
	// IORegistryRequiredKey) and IOGVAScaler.
	static const char *const keys[] = { "IOGVAHEVCDecode", "IOGVAHEVCDecodeCapabilities", "IOGVAVP9Decode", "IOGVAVP9DecodeCapabilities",
	                                    "IOGVAXDecode", "IOGVAXDecodeCapabilities", "IOGVAScaler",
	                                    // REVIEW 956: hardware ENCODE keys (VideoToolbox's HEVC hardware encoder registration
	                                    // and the encoder ratings AppleGVA reads).
	                                    "IOGVAHEVCEncode", "IOGVAHEVCEncodeCapabilities", "IOGVAH264EncodeCapabilities" };
	unsigned n = 0;
	for (const char *k : keys) { OSObject *v = d->getObject(k); if (v) { acc->setProperty(k, v); if (gGvaAlias) gGvaAlias->setProperty(k, v); n++; } }
	// REVIEW 957-BEGIN: Apple's HEVC hardware-encoder plug-in (AppleGVAHEVCEncoder.bundle) does not ask AppleGVA for the GPU: it
	// looks for a registered service by NAME from a fixed list (IntelAccelerator, AMDRadeonX4000_... / X5000_... / X6000_AMDNavi10 ..
	// Navi23GraphicsAccelerator), then reads IOGVACodec (must contain "AMD"), IOGVAHEVCEncode and IOVARendererID on that entry.
	//  "Navi48GvaAlias"  = a name: ONE inert IOService with that registry name under Navi48Accelerator, carrying copies of those
	//                      properties (a plain IOService object: no new class, no driver matches it by our doing);
	//  "Navi48GvaRename" = a name: the accelerator's own registry name becomes it (fallback, should a reader need the
	//                      accelerator entry itself). Class-based matching ("Navi48Accelerator") is not affected by either.
	// Both names: "AMDRadeonX" + up to 53 characters of [A-Za-z0-9_]. Gone at a restart.
	for (unsigned which = 0; which < 2; which++) {
		OSObject *v = d->getObject(which ? "Navi48GvaRename" : "Navi48GvaAlias");
		OSString *str = v ? static_cast<OSString *>(OSMetaClassBase::safeMetaCast(v, OSString::metaClass)) : nullptr;
		if (!str) continue;
		const char *name = str->getCStringNoCopy();
		const unsigned len = str->getLength();
		bool ok = name && len > 10 && len < 64 && !strncmp(name, "AMDRadeonX", 10);
		for (unsigned i = 0; ok && i < len; i++) {
			const char c = name[i];
			ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
		}
		if (!ok) continue;
		if (which) { acc->setName(name); n++; continue; }
		if (gGvaAlias) { n++; continue; }   // one alias a boot
		const OSSymbol *cls = OSSymbol::withCString("IOService");
		const OSMetaClass *mc = cls ? OSMetaClass::getMetaClassWithName(cls) : nullptr;
		if (cls) cls->release();
		IOService *nub = mc ? static_cast<IOService *>(mc->alloc()) : nullptr;
		if (nub && !nub->init()) { nub->release(); nub = nullptr; }
		if (!nub) continue;
		nub->setName(name);
		static const char *const copied[] = { "IOGVACodec", "IOVARendererID", "IOGVAHEVCEncode", "IOGVAHEVCEncodeCapabilities" };
		for (const char *k : copied) { OSObject *p = acc->copyProperty(k); if (p) { nub->setProperty(k, p); p->release(); } }
		if (nub->attach(acc)) { nub->registerService(); gGvaAlias = nub; n++; }
		else nub->release();
	}
	// REVIEW 957-END
	// REVIEW 960-BEGIN: "Navi48VcnPowerHint" = a string: up to four "0x" + hexadecimal words separated by commas, each one entry
	// of amd/vcn_hint_pure.h (soft minimums, workload mask, or one suspended idle feature while VCN is powered). "0x0" = no
	// hint. A text of any other shape, an entry outside its limits or a kind named twice: the key is refused and nothing changes.
	// Takes effect at the next VCN power-up; the accelerator's "Navi48,VcnPowerHint" shows the request and the firmware's last
	// answers (publish the key again to refresh it). Gone at a restart.
	{
		OSObject *v = d->getObject("Navi48VcnPowerHint");
		OSString *str = v ? static_cast<OSString *>(OSMetaClassBase::safeMetaCast(v, OSString::metaClass)) : nullptr;
		uint32_t words[n48vhint::kMaxHints] = {};
		const int count = str ? n48vhint::parse_list(str->getCStringNoCopy(), str->getLength(), words) : -1;
		if (count >= 0) {
			amdgpu::vcn50HintSet(words, (unsigned)count);
			char text[960];
			amdgpu::vcn50HintDescribe(text, sizeof text);
			acc->setProperty("Navi48,VcnPowerHint", text);
			n++;
		}
	}
	// REVIEW 960-END
	acc->release();
	return n ? kIOReturnSuccess : kIOReturnBadArgument;
}
// REVIEW 957: the alias loses its copies when the GVA properties are withdrawn (action 112).
void navi48_gva_alias_withdraw() {
	if (!gGvaAlias) return;
	static const char *const copied[] = { "IOGVACodec", "IOVARendererID", "IOGVAHEVCEncode", "IOGVAHEVCEncodeCapabilities" };
	for (const char *k : copied) gGvaAlias->removeProperty(k);
}
// VTGVA2-END
IOReturn Navi48UserClient::doAccelExperiment(IOExternalMethodArguments *args) {
	if (args->scalarInputCount < 1) return kIOReturnBadArgument;
	const uint32_t action = (uint32_t)args->scalarInput[0];
	// Rule 12: the action BOUND is the fifth site a new verb needs. Miss it and
	// the verb returns 0xe00002c2 with no log output at all, which looks exactly
	// like a hook that ran and refused. 34 = kiqstamp, 35 = kiqchan,
	// 36 = gfxmap, 37 = gfxstate, 38 = sdmamap, 39 = sdmastate,
	// 40 = faultclear, 41 = vmstate, 42 = vmib, 43 = ringib, 44 = pagecopy, 45 = flushdrop,
	// 46 = kernsub, 47 = vmpage, 48 = renderxlat,
	// 49 = eopbridge (0.0.235, milestone 3 step 1),
	// 50 = bootchain (0.0.237, milestone 3 step 3, read-only),
	// 51 = shadercache (0.0.239, milestone 3 step 2, the hash-keyed substitution),
	// 52 = vmroots (0.0.242, milestone 3 step 4, read-only),
	// 53 = ringmap (0.0.244, milestone 3 step 4 increments (i)/(ii); it writes only
	//      our OWN page-directory block, never Apple's page table),
	// 54 = vmctx (0.0.247, milestone 3 step 4, the OBSERVE BOOT of the root-write
	//      review.1: VMM slots 40/41 in observe-only mode, READ-ONLY throughout),
	// 55 = rootwrite (0.0.250, milestone 3 step 4 increment (iii): the single 8-byte
	//      root PDE write into a live Apple VM context, plus the withdrawal on
	//      AMDHWVMContext::pageOffPD. Default argument 0 REPORTS ONLY; 1 performs it).
	// 56 = rearmdrain (0.0.261,: re-assert the root PDE AFTER Apple's deferred
	//      clearWithDMA - queued by prepareVmBlockForUpdate inside the very mapVA our
	//      arm writes in - has drained through our own sdmamap takeover, plus instrument
	//      D, an UNFILTERED dump of every pending packet touching the root page. The
	//      re-arm reuses rootwrite_arm_context and adds no write machinery.
	//      Default argument 0 REPORTS ONLY; 1 performs the re-arm.
	// 57 = pairing (0.0.267, : the display-pairing stamp is OPT-IN; 0 read,
	//      1 enable before fire, 2 disable or withdraw our keys. Registry only).
	// 58 = drain (0.0.269, : READ-ONLY state and counters of the boot-chain drain,
	//      which translates every Apple SDMA submission before its doorbell).
	// 59 = flushhook (0.0.272, : the per-surface externalMethod hook of route c' wall 3; 0 read,
	//      1 log-only, 3 log + copy into the scanout, 2 pass-through).
	// 60 = scanout (0.0.272: 0 geometry read, 1 the positive-control copy into a scanout rectangle with a
	//      full BAR0 readback, 2 restore the rectangle).
	// 61 = gfxcensus (0.0.276, : READ-ONLY GFX frame/IB census + 2D-context observe hook; 1 arm, 2 disarm, 0 read).
	// 62 = gfxneuter (0.0.278, : VMID-2 INDIRECT_BUFFERs NOPed in Apple's GFX ring before the doorbell; 1 arm, 2 disarm, 0 read).
	// 63 = finishread (0.0.279, : the 2D context's set_surface/finish/blit counters per process; read-only).
	// 64 = gfxcapture (0.0.282, : READ-ONLY capture of each GFX submission at the source hook into the binary
	//      capture ring - IBs, programs, descriptor tables, pointed-to memory; 1 arm, 2 disarm, 0 read).
	// 65 = gfxprobe (0.0.283, : the copy-back probe; writes SecurityAgent's own VRAM drawable only; 1 arm, 2 disarm, 0 read).
	// 66 = pipeguard, 67 = agdc, 68 = fbbench, 69 = fbwc (0.0.286, : the display-pipe safety core, the AGDC nub,
	//      the in-kernel framebuffer write benchmark, the write-combining framebuffer mapping).
	// 70 = pipeshim, 71 = pipemode (0.0.288, an internal review note: the vendor-slot shim that participates
	//      in the transaction lifecycle, and route B readiness that sets pipe+0x298 without running AMD's binding code).
	// 72 = emcensus (0.0.291, : the event-machine census policy toggle - 1 arm, 2 disarm, 0/none read - that
	//      disarms only the accel+0x380 pass-through counters to isolate cause 2 of).
	// 82 = sdmadcc (0.0.417, an internal design note, D1: SDMA0_DCC_CNTL's no-PTE read decompression /
	//      write compression - 0 read SDMA0+SDMA1, 1 capture-then-clear SDMA0 only, 2 restore; other args refused).
	//      83..87 = pipeadopt / pipearm / pipestat / pipestamps / pipeshortcut, 88 = pipeagdc, 89 = pipevbl, 90 = pipereload (0.0.613, #11 11h.2: the display pipe; OPEN only with boot-arg navi48-metal-disp=1 latched, else the bound is 82 as before).
	//      91 = ddcread, 92 = dmubring, 93 = dispcensus (0.0.622, multi-monitor stage M1: HDMI DDC EDID read, DMUB state / ring decode, display register census; same latch, same bound n48disp::kLastAction).
	//      94 = region4read (0.0.624, stage M1.5: READ-ONLY dump of the DMUB REGION4 window in VRAM through the MM_INDEX reader; same latch, same bound).
	//      95 = dmubsend, 96 = dmubmode, 97 = dmubctx (0.0.625, stages M2 / M3: the first verbs that SEND to the display firmware; same latch and bound, and each refuses N48DR_CMD_OFF unless boot-arg navi48-dmubcmd=1 as well).
	//      98 = disp2 (0.0.631, stage M4d: OTG1 -> DIG2 test pattern; same latch and bound, and it refuses N48D2_OFF unless boot-arg navi48-disp2=1 as well).
	//      99 = scdcread (0.0.633, multi-monitor: READ-ONLY SCDC status read from the HDMI sink over the DC_I2C engine; same latch and bound n48disp::kLastAction).
	//      100..102 = hangtest / hangrecover / hangstat (0.0.623, GPU-apps G1: OPEN only with boot-arg navi48-g1=1 latched; amd/native_g1_pure.h). Every other action meets the bound below unchanged.
	//      103 = sessstat (0.0.627, GPU-apps G2: OPEN only with boot-arg navi48-multisession=1 latched; amd/native_g2_pure.h; read-only).
	//      108 = vramstat (0.0.663, ReBAR + Stage 2 review S3: same latch as 83..90 and 106/107 - n48disp::action_admitted; READ-ONLY allocator / BAR0 report).
	//      104 = appallow (0.0.640, GPU-apps G4: OPEN only with boot-args navi48-apps=1 AND navi48-multisession=1 latched; amd/native_g4_pure.h; this client is root-only).
// VCN43-BEGIN
	if(action==n48vcnrt::Action) { /* own gate; switch-off returns words without IO */ } else
// VTGVA-BEGIN
	if(action==n48gva::Action) { /* own gate (navi48-gva); registry properties only */ } else
// VTGVA-END
// HDMI47-BEGIN
	if(action==n48dcn::kHdmiRetimeAction) { /* own gate (navi48-hdmirate) and its own admission */ } else
// HDMI47-END
// VCN43-END
	if (n48native::g4::action_admitted(amdgpu::n1c_apps_enabled(), action)) {
		// 104 is admitted: it skips the old bound below (the verb's own argument check is n48native::g4::native_exempt in accelExperiment)
	} else
	if (!n48native::g1::action_admitted(amdgpu::n1c_g1_latched_on(), action) && !n48native::g2::action_admitted(amdgpu::n1c_multi_latched_on(), action)) {
	if (action > 82 && !n48disp::action_admitted(n48disp_latched_on(), action)) return kIOReturnBadArgument;   // 0 status, 1 fire, 2 memenable, 3 synctables, 4 enablerings, 5 startengines
	}
	uint64_t installed = 0, calls = 0, firstUnsup = 0;
	uint64_t extra[Navi48Bringup::kAccelExtraScalars] = { 0 };
	// scalarInput[1] is an optional verb argument (vmib's VA). An older
	// navi48test sends only the action, which lands here as 0 — every verb that
	// reads it treats 0 as "use the default".
	const uint64_t argScalar = (args->scalarInputCount >= 2) ? args->scalarInput[1] : 0;
	IOReturn kr = owner->accelExperiment(action, &installed, &calls, &firstUnsup, extra,
	                                     argScalar);
	if (args->scalarOutputCount >= 3) {
		args->scalarOutput[0] = installed;
		args->scalarOutput[1] = calls;
		args->scalarOutput[2] = firstUnsup;
	}
	// Verb-specific results ride back as scalars so no log flood can erase them
	// (rule 14). An older navi48test asking for only 3 outputs simply misses them.
	for (unsigned i = 0; i < Navi48Bringup::kAccelExtraScalars; i++)
		if (args->scalarOutputCount >= 4 + i) args->scalarOutput[3 + i] = extra[i];
	return kr;
}

IOReturn Navi48UserClient::externalMethod(uint32_t selector,
                                          IOExternalMethodArguments *args,
                                          IOExternalMethodDispatch *dispatch,
                                          OSObject *target, void *reference) {
	if (!owner || !args) return kIOReturnNotReady;
	// Selector 21 acquires/closes/drains this same barrier itself. Holding an
	// ordinary admission around it would prevent its own lease becoming ready.
	// ReadLog only copies the persistent RAM log under its own spinlock.  It
	// neither consumes that log nor touches firmware/MMIO/scanout, so retained
	// display ownership must not hide the diagnostics for its first failure.
	// LateDalProbe uses its own DAL/SMU admission and never writes scanout. Its
	// cached report must remain readable after its firmware reservation is kept.
	// Every other selector, including LogReset/LogConsume and unknown superclass
	// routes, remains writer-gated.
	// roadmap-4k160 790: RegRead is one MMIO read (root only, fixed-list census tools). It writes nothing, so a retained
	// display owner (live 160 Hz after op 6) must not hide the register state from a read-only census.
	// roadmap-4k160 803: accel 103 (sessstat) / 104 (appallow) act on kext data only (n48native::g4::writer_gate_exempt), so a retained
	// display owner must not turn them into kIOReturnBusy. Every other accel action stays writer-gated exactly as before.
	const bool listVerb = n48native::g4::writer_gate_exempt(selector == kNavi48SelAccelExperiment,
	                                                         args->scalarInput != nullptr && args->scalarInputCount >= 1,
	                                                         args->scalarInput != nullptr && args->scalarInputCount >= 1 ? args->scalarInput[0] : 0);
// VCN43-BEGIN
	const bool vcnVerb=selector==kNavi48SelAccelExperiment&&
	    args->scalarInput&&args->scalarInputCount&&args->scalarInput[0]==n48vcnrt::Action;
	if(vcnVerb)return doAccelExperiment(args); // independent owner, including read-only status at high rate
// VTGVA-BEGIN
	if(selector==kNavi48SelAccelExperiment&&args->scalarInput&&args->scalarInputCount&&args->scalarInput[0]==n48gva::Action)
		return doAccelExperiment(args); // registry properties only, own switch
// VTGVA-END
// HDMI47-BEGIN
	if(selector==kNavi48SelAccelExperiment&&args->scalarInput&&args->scalarInputCount&&args->scalarInput[0]==n48dcn::kHdmiRetimeAction)
		return doAccelExperiment(args); // own switch + dpOperationAcquire admission
// HDMI47-END
// VCN43-END
	LegacyWriterAdmission admission(!listVerb &&
	                                selector != kNavi48SelDp120LinkTest &&
	                                selector != kNavi48SelRegRead &&
	                                selector != kNavi48SelDp160Trial &&
	                                selector != kNavi48SelReadLog &&
	                                selector != kNavi48SelLateDalProbe &&
	                                selector != kNavi48SelOwnershipDiagnostic &&
	                                selector != kNavi48SelOwnedClockDiagnostic &&
	                                selector != kNavi48SelDpCopySelfTest &&   // E12b: own private buffers, no scanout
	                                selector != kNavi48SelDpTransportReadiness &&   // E13: read-only
	                                selector != kNavi48SelDmubPspLoad &&   // D2: PSP ring only, no scanout/DCN write
	                                selector != kNavi48SelDmubBoot &&   // D3: DMCUB windows/mailbox only, no scanout
	                                selector != kNavi48SelDpTimingKeys &&   // 795: two IORegistry properties, register reads only
	                                selector != kNavi48SelVrr &&   // OTG0 V total range only (scan lock)
	                                selector != kNavi48SelCursorTest &&   // Cursor planes only (own locks)
	                                selector != kNavi48SelThermalRead &&   // 885: read-only reading under the retained DisplayPort owner (its own single flight)
	                                selector != kNavi48SelDp2);   // 853: its own single flight (the transition flag); must work while the DisplayPort owner is retained
	if (!admission) return kIOReturnBusy;
	switch (selector) {
	case kNavi48SelOwnershipDiagnostic: return doOwnershipDiagnostic(args);
	case kNavi48SelOwnedClockDiagnostic: return doOwnedClockDiagnostic(args);
	case kNavi48SelDpTransportReadiness: {
		if (args->scalarInputCount || args->structureInputSize || args->scalarOutputCount ||
		    !args->structureOutput || args->structureOutputSize != sizeof(Navi48DpReadinessReport)) return kIOReturnBadArgument;
		Navi48DpReadinessReport out {};
		if (n48dcn::dp160TransportReadiness(&out)) return kIOReturnBadArgument;
		memcpy(args->structureOutput, &out, sizeof(out)); args->structureOutputSize = sizeof(out);
		return kIOReturnSuccess;
	}
	case kNavi48SelVrr: {
		if (args->scalarInputCount != 4 || args->structureInputSize || args->scalarOutputCount != 8) return kIOReturnBadArgument;
		uint64_t out[8] = {};
		const uint32_t bad = n48dcn::vrrExperiment(static_cast<uint32_t>(args->scalarInput[0]), static_cast<uint32_t>(args->scalarInput[1]),
		                                           static_cast<uint32_t>(args->scalarInput[2]), static_cast<uint32_t>(args->scalarInput[3]), out);
		for (int i = 0; i < 8; i++) args->scalarOutput[i] = out[i];
		return bad == 0u ? kIOReturnSuccess : bad == 2u ? kIOReturnNotReady : bad == 3u ? kIOReturnBusy : kIOReturnBadArgument;
	}
	case kNavi48SelCursorTest: {
		if (args->scalarInputCount != 2 || args->structureInputSize || args->scalarOutputCount != 2 || args->scalarInput[0] > 1 ||
		    (args->scalarInput[0] == 1 && (args->scalarInput[1] < 1 || args->scalarInput[1] > 10))) return kIOReturnBadArgument;
		uint64_t out[2] = {};
		n48dcn::cursorTest(static_cast<uint32_t>(args->scalarInput[0]), static_cast<uint32_t>(args->scalarInput[1]), out);
		args->scalarOutput[0] = out[0]; args->scalarOutput[1] = out[1];
		return kIOReturnSuccess;
	}
	case kNavi48SelThermalRead: {   // roadmap-4k160 885
		if (args->scalarInputCount || args->structureInputSize || args->scalarOutputCount ||
		    !args->structureOutput || args->structureOutputSize != sizeof(Navi48ThermalReading)) return kIOReturnBadArgument;
		Navi48ThermalReading out {};
		if (n48dcn::thermalMonitorRead(&out)) return kIOReturnBadArgument;
		memcpy(args->structureOutput, &out, sizeof(out)); args->structureOutputSize = sizeof(out);
		return kIOReturnSuccess;
	}
	case kNavi48SelDp2: {
		if (args->scalarInputCount != 2 || args->structureInputSize || args->scalarOutputCount ||
		    !args->structureOutput || args->structureOutputSize != sizeof(Navi48Dp2Report) ||
		    args->scalarInput[0] > N48DP2_OP_LAST) return kIOReturnBadArgument;
		Navi48Dp2Report *out = IONew(Navi48Dp2Report, 1);   // not on the kernel stack
		if (!out) return kIOReturnNoMemory;
		const uint32_t bad = navi48_dp2_call(static_cast<uint32_t>(args->scalarInput[0]), args->scalarInput[1], out);   // 856: through the owner (the plane ops need its allocator context)
		if (!bad) { memcpy(args->structureOutput, out, sizeof(*out)); args->structureOutputSize = sizeof(*out); }
		IODelete(out, Navi48Dp2Report, 1);
		return bad ? kIOReturnBadArgument : kIOReturnSuccess;
	}
	case kNavi48SelDpTimingKeys: {
		if (args->scalarInputCount != 2 || args->structureInputSize || args->scalarOutputCount ||
		    !args->structureOutput || args->structureOutputSize != sizeof(Navi48DpTimingKeysReport) ||
		    args->scalarInput[0] > 4) return kIOReturnBadArgument;
		Navi48DpTimingKeysReport out {};
		if (n48dcn::dpTimingKeys(static_cast<uint32_t>(args->scalarInput[0]), args->scalarInput[1], &out)) return kIOReturnBadArgument;
		memcpy(args->structureOutput, &out, sizeof(out)); args->structureOutputSize = sizeof(out);
		return kIOReturnSuccess;
	}
	case kNavi48SelDmubBoot: {
		if (args->scalarInputCount != 2 || args->structureInputSize || args->scalarOutputCount ||
		    !args->structureOutput || args->structureOutputSize != sizeof(Navi48DmubBootReport) ||
		    args->scalarInput[0] > 2) return kIOReturnBadArgument;
		Navi48DmubBootReport out {};
		if (!navi48_dmub_boot(static_cast<uint32_t>(args->scalarInput[0]), args->scalarInput[1], &out)) return kIOReturnBadArgument;
		memcpy(args->structureOutput, &out, sizeof(out)); args->structureOutputSize = sizeof(out);
		return kIOReturnSuccess;
	}
	case kNavi48SelDmubPspLoad: {
		if (args->scalarInputCount != 2 || args->structureInputSize || args->scalarOutputCount ||
		    !args->structureOutput || args->structureOutputSize != sizeof(Navi48DmubPspReport) ||
		    args->scalarInput[0] > 1) return kIOReturnBadArgument;
		Navi48DmubPspReport out {};
		if (!navi48_dmub_psp_load(static_cast<uint32_t>(args->scalarInput[0]), args->scalarInput[1], &out)) return kIOReturnBadArgument;
		memcpy(args->structureOutput, &out, sizeof(out)); args->structureOutputSize = sizeof(out);
		return kIOReturnSuccess;
	}
	case kNavi48SelDpCopySelfTest: {
		if (args->scalarInputCount != 2 || args->structureInputSize || args->scalarOutputCount ||
		    !args->structureOutput || args->structureOutputSize != sizeof(Navi48DpCopySelfTestReport) ||
		    args->scalarInput[0] > 1) return kIOReturnBadArgument;
		Navi48DpCopySelfTestReport out {};
		if (!navi48_dp_copy_selftest(static_cast<uint32_t>(args->scalarInput[0]), args->scalarInput[1], &out)) return kIOReturnBadArgument;
		memcpy(args->structureOutput, &out, sizeof(out)); args->structureOutputSize = sizeof(out);
		return kIOReturnSuccess;
	}
	case kNavi48SelGetInfo:     return doGetInfo(args);
	case kNavi48SelAllocVRAM:   return doAllocVRAM(args);
	case kNavi48SelFreeVRAM:    return doFreeVRAM(args);
	case kNavi48SelWriteVRAM:   return doWriteVRAM(args);
	case kNavi48SelReadVRAM:    return doReadVRAM(args);
	case kNavi48SelSubmitIB:    return doSubmitIB(args);
	case kNavi48SelWaitFence:   return doWaitFence(args);
	case kNavi48SelRegRead:     return doRegRead(args);
	case kNavi48SelSelfTest:    return doSelfTest(args);
	case kNavi48SelGetCounters: return doGetCounters(args);
	case kNavi48SelReadLog:     return doReadLog(args);
	case kNavi48SelLogReset:    return doLogReset(args);
	case kNavi48SelLogConsume:  return doLogConsume(args);
	case kNavi48SelReadCap:     return doReadCap(args);
	case kNavi48SelCapConsume:  return doCapConsume(args);
	case kNavi48SelReadScanFull: return doReadScanFull(args);   // `scanout full`
	case kNavi48SelClockDiag:   return doClockDiag(args);
	case kNavi48SelDpmDiag:     return doDpmDiag(args);
	case kNavi48SelLateDalProbe: return doLateDalProbe(args);
	case kNavi48SelLiveTelemetry: return doLiveTelemetry(args);
    case kNavi48SelDp160Trial: {
        if(args->scalarInputCount!=2 || args->structureInputSize || args->scalarOutputCount ||
           !args->structureOutput || args->structureOutputSize!=sizeof(Navi48Dp160TrialReport) ||
           args->scalarInput[0]>9) return kIOReturnBadArgument;   // 789: op 6 = stay live at 160; 799: op 7 = return to 60; 825: op 8 = read-only round status (824 added it in the engine but left this check at 7)
        Navi48Dp160TrialReport out{};
        const auto result=n48dcn::dp160Trial(static_cast<uint32_t>(args->scalarInput[0]),args->scalarInput[1],&out);
        if(result) return kIOReturnBadArgument;
        memcpy(args->structureOutput,&out,sizeof(out));args->structureOutputSize=sizeof(out);
        return kIOReturnSuccess;
    }
	case kNavi48SelPpsmcUclkProbe: return doPpsmcUclkProbe(args);
	case kNavi48SelPpsmcTableProbe: return doPpsmcTableProbe(args);
	case kNavi48SelDp120LinkTest: return doDp120LinkTest(args);
	case kNavi48SelMetrics:     return doMetrics(args);
	case kNavi48SelPowerState:  return doPowerState(args);
	case kNavi48SelAccelExperiment: return doAccelExperiment(args);
	default: break;
	}
	return super::externalMethod(selector, args, dispatch, target, reference);
}

#include "ownership_userclient.inc"

#include "owned_clock_userclient.inc"
