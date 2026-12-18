// VCN48-BEGIN
#pragma once
#include "vcn_service_pure.h"
#include "vcn_runtime.h"
#include <IOKit/IOReturn.h>
class Navi48Bringup;
namespace amdgpu {struct VRAMAllocation;struct N1cRef;}
namespace n48vcn48 {
// The native session slots a service owner can come from (owner = slot << 32 | session id). native_s1c.cpp asserts it is
// n48native::g2::kMaxSessions.
constexpr unsigned kNativeSlots=64;   // = n48native::g2::kMaxSessions
// Native adapter retains the session lock for these CPU transfers only. The
// service never caches them and firmware cannot address either caller BO.
// Aligned scalar aperture reads; no SIMD/FPU, no new mapping. Callers prove bounds.
inline void apertureRead(const volatile uint8_t*src,uint8_t*dst,uint32_t n){
 while(n&&(reinterpret_cast<uintptr_t>(src)&7)){*dst++=*src++;--n;}
 while(n>=8){uint64_t v=*reinterpret_cast<const volatile uint64_t*>(src);
  for(unsigned i=0;i<8;++i)dst[i]=uint8_t(v>>(8*i));src+=8;dst+=8;n-=8;}
 while(n--)*dst++=*src++;
}
// The caller's surface for N48V_OUT_SURFACE, wired by native() on the caller's thread before the service call: its physical
// pages (4 KiB each), the range length and the layout the pages were wired for (the backend uses it only when they match the request).
struct SurfaceOut {const uint64_t*pages;uint32_t n,pitch,chroma;uint64_t bytes;uint64_t address=0; /* 0.1.0: the luma address the pages were wired for */
 uint64_t*mapMc=nullptr;uint32_t*mapFirst=nullptr,*mapGran=nullptr; /* 0.1.2: a cached surface's own GART range (0 = none yet); written in the service context only */
 mutable bool unsafe=false; /* review 999 #1: the decoder may still reach the pages (no fence, or the window was not restored): never unwire them */
 mutable bool windowFailed=false; /* the slot GART window restore failed: cannot safely unwire even after a ring stop */
 mutable bool retire=false; /* decode failed but the ring stop is proven and the window is clean: unmap/unwire and evict */};
struct Transfer {void*ctx;uint64_t inputBytes,outputBytes;
 bool(*read)(void*,uint64_t,void*,uint32_t);bool(*write)(void*,uint64_t,const void*,uint32_t);
 uint64_t outputMc; /* REVIEW 927: VMID-0 address of the caller's output BO (native resolution), 0 = copy path */
 const SurfaceOut*surf=nullptr; /* 0.0.999 */};
void surfaceRetire(amdgpu::BringupContext&,bool powered);   // Service context: unmap and release the cached surfaces waiting for it
bool surfaceUnmap(amdgpu::BringupContext&,uint32_t first,uint32_t granules,bool powered);   // Service context (backend)
void surfaceWake();   // Run the service timer soon (a surface waits to be unmapped)
void surfaceStop();   // 0.1.1 review M1: the surface cache timer is cancelled (service teardown)
void surfaceDrop(uint64_t owner,uint32_t handle);   // The wired-surface cache entries of a client (handle 0) or one of its sessions; its native session lock is held
bool decodeHeight(uint64_t owner,uint32_t handle,uint32_t&height,uint64_t&cap);   // The live decoder session's picture height (0 = none) and its surface size cap (0.1.170)
bool surfaceEvict(amdgpu::BringupContext&,const uint64_t*keep);   // 0.1.170, service context: unmap the least recently used cached surface's range (not keep's)
uint32_t outputFlags(); /* REVIEW 927: 16 = the last decode wrote the caller BO directly */
IOReturn native(Navi48Bringup&,const amdgpu::N1cRef&,uint32_t,const void*,uint64_t,n48v_reply*);
IOReturn request(IOService&,amdgpu::BringupContext&,const uint8_t*,size_t,uint64_t,uint32_t,const void*,uint64_t,const Transfer&,n48v_reply&);
void retirementWake();
void close(uint64_t); // idempotent; no caller BO is retained; busy close queues retirement
// Backend functions called ONLY by the runtime busy holder, with PSP held for IO.
unsigned active();bool pending();bool retained();bool faulted();
// local vcn-recover: a session start was soft-recovered; the runtime powers the VCN down once so the next CREATE starts cold.
bool takePowerCycle();
// 0.1.171: the live-session line (Navi48,VCNSessions) and the all-slots-live refusal, logged now (it was silent).
const char*sessionTable();void slotsFull(const n48v_create&);
// VCNYIELD-BEGIN: a display change (hot-plug) needs the display owner the VCN bracket holds. yieldStop() stops the ring with
// sessions open (decoder sessions are kept for a replay of their firmware CREATE at their next DECODE; encoder sessions are
// closed: their firmware state cannot be carried over); replayPending() = some decoder session waits for that replay.
bool yieldStop(amdgpu::BringupContext&);bool replayPending();
// v3: inFirmware() = live sessions the running firmware knows; (v5: a refused replay power-up is retried with a backoff in serviceCall.)
unsigned inFirmware();   // v5: replayDrop removed (a refused replay is retried with a backoff instead)
// VCNYIELD-END
n48vcnrt::Code backend(amdgpu::BringupContext&,const uint8_t*,size_t,uint64_t,uint32_t,const void*,uint64_t,const Transfer&,n48v_reply&);
bool drain(amdgpu::BringupContext&);
n48vcnrt::Code allocate(amdgpu::BringupContext&,const Layout&,bool requireVisArena4,amdgpu::VRAMAllocation*,int*outBadArena=nullptr);
inline n48vcnrt::Code allocate(amdgpu::BringupContext&ctx,const Layout&l,amdgpu::VRAMAllocation*a){return allocate(ctx,l,true,a,nullptr);}
void release(amdgpu::BringupContext&,amdgpu::VRAMAllocation*);
}
// VCN48-END
