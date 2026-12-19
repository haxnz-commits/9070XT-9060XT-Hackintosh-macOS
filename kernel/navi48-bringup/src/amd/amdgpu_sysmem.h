//
//  amdgpu_sysmem.h — DMA-able system memory for the GPU (kernel IOKit).
//  Replaces the reference's IOBufferMemoryDescriptor::Create + IODMACommand
//  pairs: one physically contiguous, zeroed buffer with a CPU pointer and the
//  device address the GPU uses. VT-d (19 Dec 2026): `bus` / pages[] are DEVICE addresses: the host physical
//  address with no IOMMU (DisableIoMapper=true, as before), the system mapper's IOVA when macOS uses VT-d.
//
#pragma once
#include <stdint.h>
#include <IOKit/IOReturn.h>

class IOBufferMemoryDescriptor;

namespace amdgpu {

// True when macOS installed a system IOMapper (VT-d on). Device addresses are then IOVAs, not host physical:
// code that turns a device address back into a CPU mapping (withPhysicalAddress of a PTE target) must not run.
bool iommu_active();
// Device address (GART/GPUVM PTE target) -> host physical, for code that maps a PTE target for the CPU. Identity without
// an IOMMU; under VT-d the system mapper's lookup. 0 = not a live mapping (refuse).
uint64_t dev_to_cpu(uint64_t dev);

struct SysMem {
    IOBufferMemoryDescriptor *md { nullptr };
    void     *cpu  { nullptr };   // kernel virtual address
    uint64_t  bus  { 0 };         // GPU-visible address (48-bit)
    uint64_t  size { 0 };         // bytes (page-rounded)
    bool valid() const { return md != nullptr && cpu != nullptr && bus != 0; }
};

// Allocate `size` bytes, physically contiguous, aligned to `align` (>= 4096,
// power of two), zero-filled. Returns kIOReturnSuccess or an error.
kern_return_t sysmem_alloc(SysMem &m, uint64_t size, uint64_t align = 4096);
// roadmap-4k160 808: the same, but NOT physically contiguous: `size` (a page multiple) in 4 KiB pages anywhere below 2^48,
// zero-filled and wired (prepare()d). pages[0 .. size/4096) receives each page's device address (see top). m.bus stays 0 (there is
// no single bus address): only callers that map page by page may use it. sysmem_free releases it like any SysMem.
kern_return_t sysmem_alloc_pages(SysMem &m, uint64_t size, uint64_t *pages, uint64_t npages);
void          sysmem_free (SysMem &m);

// Make CPU writes visible to the device / device writes visible to the CPU.
// Memory is mapped uncached-coherent on x86; these are compiler+store fences.
static inline void sysmem_wmb() { __asm__ __volatile__("sfence" ::: "memory"); }
static inline void sysmem_rmb() { __asm__ __volatile__("lfence" ::: "memory"); }

} // namespace amdgpu
