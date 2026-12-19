#include "amdgpu_sysmem.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMapper.h>

namespace amdgpu {

bool iommu_active() { IOMapper::checkForSystemMapper(); return IOMapper::gSystem != nullptr; }

uint64_t dev_to_cpu(uint64_t dev) {
    if (!iommu_active()) return dev;
    const uint64_t pa = IOMapper::gSystem->mapToPhysicalAddress(dev & ~4095ull);
    return pa ? (pa & ~4095ull) | (dev & 4095ull) : 0;
}

// Device address of md at off: getPhysicalSegment with mapper option 0 is the system mapper's IOVA under VT-d and the
// host physical address without one, so the no-IOMMU result is unchanged. The first such call maps the whole descriptor
// (unlocked), which is why both allocators make it here, once, before the buffer is shared.
static addr64_t dev_addr(IOBufferMemoryDescriptor *md, uint64_t off, IOByteCount *seg) { return md->getPhysicalSegment(off, seg, 0); }

kern_return_t sysmem_alloc(SysMem &m, uint64_t size, uint64_t align) {
    sysmem_free(m);
    if (size == 0) return kIOReturnBadArgument;
    if (align < 4096) align = 4096;
    if (align & (align - 1)) return kIOReturnBadArgument;
    // physical mask: 48-bit addresses, low bits force alignment
    const mach_vm_address_t mask = 0x0000FFFFFFFFFFFFULL & ~(align - 1);
    IOBufferMemoryDescriptor *md = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task, kIODirectionInOut | kIOMemoryPhysicallyContiguous,
        size, mask);
    if (!md) return kIOReturnNoMemory;
    if (md->prepare() != kIOReturnSuccess) { md->release(); return kIOReturnNoMemory; }
    IOByteCount seg = 0;
    addr64_t phys = dev_addr(md, 0, &seg);
    void *cpu = md->getBytesNoCopy();
    if (!phys || !cpu || seg < size) { md->complete(); md->release(); return kIOReturnNoMemory; }
    bzero(cpu, (size_t)size);
    m.md = md; m.cpu = cpu; m.bus = phys; m.size = md->getLength();
    return kIOReturnSuccess;
}

kern_return_t sysmem_alloc_pages(SysMem &m, uint64_t size, uint64_t *pages, uint64_t npages) {
    sysmem_free(m);
    if (size == 0 || (size & 4095ull) != 0 || pages == nullptr || npages != size / 4096ull) return kIOReturnBadArgument;
    const mach_vm_address_t mask = 0x0000FFFFFFFFF000ULL;   // 48-bit, page aligned; no contiguity asked
    IOBufferMemoryDescriptor *md = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, kIODirectionInOut, size, mask);
    if (!md) return kIOReturnNoMemory;
    if (md->prepare() != kIOReturnSuccess) { md->release(); return kIOReturnNoMemory; }
    void *cpu = md->getBytesNoCopy();
    if (!cpu || md->getLength() < size) { md->complete(); md->release(); return kIOReturnNoMemory; }
    for (uint64_t i = 0; i < npages; i++) {
        IOByteCount seg = 0;
        const addr64_t pa = dev_addr(md, i * 4096ull, &seg);
        if (pa == 0 || (pa & 4095ull) != 0 || pa >= (1ull << 48) || seg < 4096) { md->complete(); md->release(); return kIOReturnNoMemory; }
        pages[i] = pa;
    }
    bzero(cpu, (size_t)size);
    m.md = md; m.cpu = cpu; m.bus = 0; m.size = md->getLength();
    return kIOReturnSuccess;
}

void sysmem_free(SysMem &m) {
    if (m.md) { m.md->complete(); m.md->release(); }
    m.md = nullptr; m.cpu = nullptr; m.bus = 0; m.size = 0;
}

} // namespace amdgpu
