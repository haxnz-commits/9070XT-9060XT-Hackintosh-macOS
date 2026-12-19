// VCN48-BEGIN
// Global scope after native_s1c.cpp. Lock order is native session -> runtime busy
// -> pool OR PSP (never both). Close queues identity before releasing any BO.
namespace n48vcn48 {
struct NativeTransfer {amdgpu::DeviceContext&dev;amdgpu::Bo*input;amdgpu::Bo*output;};
static bool nativeRead(void*p,uint64_t off,void*out,uint32_t n){
 auto&t=*static_cast<NativeTransfer*>(p);if(!t.input||!span(off,n,t.input->size))return false;
 apertureRead(t.dev.bar0+t.input->mc-t.dev.vramMcBase+off,static_cast<uint8_t*>(out),n);return true;
}
static bool nativeWrite(void*p,uint64_t off,const void*in,uint32_t n){
 auto&t=*static_cast<NativeTransfer*>(p);if(!t.output||!span(off,n,t.output->size))return false;
 amdgpu::bar0_memcpy_to_vram(t.dev,t.output->mc-t.dev.vramMcBase+off,in,n);return true;
}
// The wired-surface cache (N48V_OUT_SURFACE). A decoder writes into a small pool of picture surfaces over and over; wiring a
// surface's pages and walking them for every picture cost more than the copy this path replaced (card, 24 Nov 2026: 4K 171 fps
// against 195 with the copy). An entry keeps one surface of one session wired (its prepare()d descriptor and page list) until the
// session is destroyed, its client closes, or it was not used for kSurfIdleNs (the pool dropped it).
//  - An entry belongs to (client, session handle, task, page-aligned address, bytes). Its use and creation happen in the owner's
//    native() (under that client's session lock); its release (DESTROY, client close, stale, 2 s unused by the entry's own timer) goes
//    through one claim protocol (surfTryRelease) that never frees an entry a decode is using.
//  - Before a cached entry is used, the caller's address is asked again for its first and last page. The entry holds every page of
//    the range it wired, so none of them can have been given to anything else: if the address now shows other pages (the surface
//    was freed and the address reused), the first and last differ and the entry is released. A caller that remaps the middle only
//    makes the decoder write pages the entry still holds, i.e. memory that caller had; nobody else's.
//  - Pages the decoder may still reach (SurfaceOut.unsafe) are never released and never used again: the entry is condemned.
struct SurfEntry{uint64_t owner;uint32_t handle;task_t task;uint64_t va,bytes;IOMemoryDescriptor*md;uint64_t*pages;uint32_t n;uint64_t used;
 uint32_t inUse;      // review 0.1.1 M1: decodes using the entry (a COUNTER, only fetch_add / fetch_sub: re-review M1, a stray +1/-1 of a
                      // lookup that lost the race to a re-claim must not clear another client's mark); Dekker with the claim below
 uint32_t condemned;  // the decoder may still reach the pages: never released, never matched
 // The surface's own GART range (0 = none). Written in the service context only: set during a decode that holds inUse,
 // cleared by surfaceRetire. retire = released by its claimant but still mapped: the service context unmaps, then frees.
 uint64_t gartMc;uint32_t gartFirst,gartGran;uint32_t retire;
};
constexpr unsigned kSurfCache=64u;constexpr uint64_t kSurfIdleNs=2000000000ull,kSurfCondemned=~0ull,kSurfClaimed=~1ull;
static SurfEntry gSurf[kSurfCache]={};
static uint64_t gSurfBytes=0,gSurfHits=0,gSurfKept=0,gSurfStale=0,gSurfDropped=0,gSurfCondemnedN=0,gSurfCondemnedBytes=0;
static thread_call_t gSurfCall=nullptr;static uint32_t gSurfArmed=0,gSurfStopping=0;
static void cnt(uint64_t&c){__atomic_fetch_add(&c,1ull,__ATOMIC_RELAXED);}
// Review 0.1.1 M1: release is not tied to the owner's lock any more. Whoever releases an entry first CLAIMS it (owner key -> kSurfClaimed,
// one CAS: only one releaser wins), then looks at inUse; the owner's decode sets inUse and then looks at owner (both sequentially
// consistent), so either the decode sees the claim (and does not use the entry) or the releaser sees inUse (and puts the owner back).
static void surfFree(SurfEntry&e){   // the caller won the claim and inUse was 0
 if(e.md){e.md->complete();e.md->release();}
 if(e.pages)IOFree(e.pages,size_t(e.n)*sizeof(uint64_t));
 __atomic_fetch_sub(&gSurfBytes,e.bytes,__ATOMIC_ACQ_REL);
 e.md=nullptr;e.pages=nullptr;e.n=0;e.va=0;e.bytes=0;e.handle=0;e.task=nullptr;__atomic_store_n(&e.used,0ull,__ATOMIC_RELAXED);
 e.gartMc=0;e.gartFirst=0;e.gartGran=0;__atomic_store_n(&e.retire,0u,__ATOMIC_RELAXED);
 __atomic_store_n(&e.condemned,0u,__ATOMIC_RELAXED);   // inUse is not touched: a counter (re-review M1)
 __atomic_store_n(&e.owner,0ull,__ATOMIC_RELEASE);
}
// Abandon a condemned entry after winning its claim (inUse == 0): keep e.md prepared/retained
// for DMA safety, free the unused page-list array and reclaim the cache slot, while keeping
// e.bytes permanently charged in gSurfBytes so cached + condemned wired RAM never exceeds 1 GiB.
static void surfAbandonCondemned(SurfEntry&e){
 if(e.pages)IOFree(e.pages,size_t(e.n)*sizeof(uint64_t));
 __atomic_fetch_add(&gSurfCondemnedBytes,e.bytes,__ATOMIC_ACQ_REL);
 e.md=nullptr;e.pages=nullptr;e.n=0;e.va=0;e.bytes=0;e.handle=0;e.task=nullptr;__atomic_store_n(&e.used,0ull,__ATOMIC_RELAXED);
 e.gartMc=0;e.gartFirst=0;e.gartGran=0;__atomic_store_n(&e.retire,0u,__ATOMIC_RELAXED);
 __atomic_store_n(&e.condemned,0u,__ATOMIC_RELAXED);
 __atomic_store_n(&e.owner,0ull,__ATOMIC_RELEASE);
}
static bool surfReserveBytes(uint64_t bytes){
 uint64_t cur=__atomic_load_n(&gSurfBytes,__ATOMIC_ACQUIRE);
 for(;;){
  if(!surf_budget_admits(cur,bytes,kSurfCacheBytes))return false;
  if(__atomic_compare_exchange_n(&gSurfBytes,&cur,cur+bytes,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))return true;
 }
}
static bool surfTryRelease(SurfEntry&e,uint64_t key){
 if(!key||key>=kSurfClaimed)return false;
 uint64_t exp=key;
 if(!__atomic_compare_exchange_n(&e.owner,&exp,kSurfClaimed,false,__ATOMIC_SEQ_CST,__ATOMIC_SEQ_CST))return false;
 // re-review L1: inUse first, then condemned (a decode condemns before it lets go of inUse, so inUse 0 here means its mark is visible)
 if(__atomic_load_n(&e.inUse,__ATOMIC_SEQ_CST)){__atomic_store_n(&e.owner,key,__ATOMIC_RELEASE);return false;}                   // a decode has it
 if(__atomic_load_n(&e.condemned,__ATOMIC_SEQ_CST)){surfAbandonCondemned(e);return false;}   // descriptor stays wired for DMA safety; slot reclaimed
 // A mapped surface is unwired only after its GART range points elsewhere, which is the service context's work: the entry
 // stays claimed (nobody matches or reuses it), marked for surfaceRetire, and the service timer is asked to run.
 if(e.gartMc){__atomic_store_n(&e.retire,1u,__ATOMIC_SEQ_CST);surfaceWake();return true;}
 surfFree(e);return true;
}
static uint64_t gSurfRetired=0;
// Service context (one at a time). An entry with retire set is claimed by its releaser and used by nobody.
void surfaceRetire(amdgpu::BringupContext&ctx,bool powered){
 for(auto&e:gSurf){
  if(__atomic_load_n(&e.owner,__ATOMIC_ACQUIRE)!=kSurfClaimed)continue;
  const uint32_t tries=__atomic_load_n(&e.retire,__ATOMIC_SEQ_CST);
  if(surf_retire_step(tries,powered)!=SurfRetireStep::UnmapNow)continue;
  if(!e.gartGran&&!__atomic_load_n(&e.gartMc,__ATOMIC_ACQUIRE)){cnt(gSurfRetired);surfFree(e);continue;}   // 0.1.170: surfaceEvict unmapped it already
  if(surfaceUnmap(ctx,e.gartFirst,e.gartGran,powered)){cnt(gSurfRetired);surfFree(e);continue;}
  const auto action=surf_retire_on_fail(tries,powered);
  if(action==SurfRetireFail::Retry)__atomic_store_n(&e.retire,tries+1u,__ATOMIC_SEQ_CST);
  else if(action==SurfRetireFail::DeferPowerDown){
   __atomic_store_n(&e.retire,kSurfRetireDeferPowerDown,__ATOMIC_SEQ_CST);
   static uint32_t saidDefer=0;
   if(saidDefer++<8)N1C_LOG("vcn: surface cache: GART unmap missed %u TLB acks while powered; deferring %u pages until VCN powers down",kSurfRetireMaxActiveTries,e.n);
  }else{
   cnt(gSurfCondemnedN);
   N1C_LOG("vcn: surface cache: GART range could not be unmapped while powered down: %u pages stay wired (%llu condemned, %llu MiB)",
    e.n,(unsigned long long)gSurfCondemnedN,(unsigned long long)((__atomic_load_n(&gSurfCondemnedBytes,__ATOMIC_RELAXED)+e.bytes)>>20));
   surfAbandonCondemned(e);
  }
 }
}
// 0.1.170, service context (a huge session's surface needs arena room): the least recently used cached surface that has a range, is
// not `keep` (the entry being mapped), not condemned and not claimed gives its range back. Its PTEs go back to the dummy page and the
// TLB invalidation must be acked before its fields are cleared (only then may a releaser free its pages). Every decode runs in this
// context one at a time, so no decoder job is using that range now; the entry's own next decode maps it again (*mapMc == 0).
// A releaser that read gartMc before it was cleared hands the entry to surfaceRetire, which then frees it without an unmap (gartGran 0).
bool surfaceEvict(amdgpu::BringupContext&ctx,const uint64_t*keep){
 SurfEntry*v=nullptr;uint64_t oldest=~0ull;
 for(auto&e:gSurf){
  if(&e.gartMc==keep||!e.gartGran||!__atomic_load_n(&e.gartMc,__ATOMIC_ACQUIRE))continue;
  const uint64_t o=__atomic_load_n(&e.owner,__ATOMIC_ACQUIRE);
  if(!o||o>=kSurfClaimed||__atomic_load_n(&e.condemned,__ATOMIC_ACQUIRE))continue;
  const uint64_t u=__atomic_load_n(&e.used,__ATOMIC_ACQUIRE);
  if(u<oldest){oldest=u;v=&e;}
 }
 if(!v||!surfaceUnmap(ctx,v->gartFirst,v->gartGran,true))return false;
 __atomic_store_n(&v->gartMc,0ull,__ATOMIC_SEQ_CST);v->gartFirst=0;v->gartGran=0;
 return true;
}
static void surfCondemn(SurfEntry*e){   // inUse is held by this decode
 if(!e)return;
 if(__atomic_exchange_n(&e->condemned,1u,__ATOMIC_SEQ_CST))return;
 cnt(gSurfCondemnedN);
 N1C_LOG("vcn: surface cache: a decode did not end cleanly: %u cached surface pages stay wired and are never used again (%llu such entries)",e->n,(unsigned long long)gSurfCondemnedN);
}
static uint64_t surfProbe(uint64_t va){   // the page now behind a caller address (wired for the moment of the question), 0 = none
 uint64_t pa=0;
 IOMemoryDescriptor*md=IOMemoryDescriptor::withAddressRange(mach_vm_address_t(va&~4095ull),4096,kIODirectionInOut,current_task());
 if(md){if(md->prepare()==kIOReturnSuccess){IOByteCount seg=0;pa=uint64_t(md->getPhysicalSegment(0,&seg,kIOMemoryMapperNone));md->complete();}md->release();}
 return pa&~0xFFFull;
}
// The CPU physical page at `off` of a cached (wired) surface: compared with surfProbe, as e.pages holds IOVAs under VT-d.
static uint64_t surfCpu(IOMemoryDescriptor*md,uint64_t off){IOByteCount seg=0;return uint64_t(md->getPhysicalSegment(IOByteCount(off),&seg,kIOMemoryMapperNone))&~0xFFFull;}
// Review 0.1.1 M1: every entry not used for kSurfIdleNs is released by a timer of its own, whether or not its client decodes again (a
// paused player's freed surfaces otherwise stayed wired, and XNU's object reaper waits for such a wiring to end). Armed when an entry is
// kept or used, never pushed later while pending, re-armed while entries remain.
static bool surfSweepAll(uint64_t now){
 bool left=false;
 for(auto&e:gSurf){
  const uint64_t o=__atomic_load_n(&e.owner,__ATOMIC_ACQUIRE);
  if(o==kSurfClaimed){
   const uint32_t r=__atomic_load_n(&e.retire,__ATOMIC_ACQUIRE);
   if(surf_needs_wake(r)){left=true;surfaceWake();}
   continue;
  }
  if(!o||o>=kSurfClaimed)continue;
  const uint64_t u=__atomic_load_n(&e.used,__ATOMIC_ACQUIRE);
  if(!__atomic_load_n(&e.inUse,__ATOMIC_ACQUIRE)&&now>u&&now-u>kSurfIdleNs&&surfTryRelease(e,o)){cnt(gSurfDropped);continue;}
  left=true;
 }
 return left;
}
static void surfArm(){
 if(!gSurfCall||__atomic_load_n(&gSurfStopping,__ATOMIC_ACQUIRE))return;
 uint32_t z=0;
 if(!__atomic_compare_exchange_n(&gSurfArmed,&z,1u,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))return;
 uint64_t deadline=0;clock_interval_to_deadline(uint32_t(kSurfIdleNs/1000000ull)+250u,kMillisecondScale,&deadline);
 thread_call_enter_delayed(gSurfCall,deadline);
}
static void surfTick(thread_call_param_t,thread_call_param_t){
 __atomic_store_n(&gSurfArmed,0u,__ATOMIC_RELEASE);
 if(__atomic_load_n(&gSurfStopping,__ATOMIC_ACQUIRE))return;   // re-review L2: a tick queued after the teardown does nothing
 if(surfSweepAll(amdgpu::now_ns()))surfArm();
}
static void surfDone(SurfEntry*e){   // end of the decode that used the entry
 __atomic_store_n(&e->used,amdgpu::now_ns(),__ATOMIC_RELEASE);
 __atomic_fetch_sub(&e->inUse,1u,__ATOMIC_SEQ_CST);
 surfArm();
}
static SurfEntry*surfFind(uint64_t owner,uint32_t handle,uint64_t base,uint64_t bytes){
 for(auto&e:gSurf){
  if(__atomic_load_n(&e.owner,__ATOMIC_ACQUIRE)!=owner||__atomic_load_n(&e.condemned,__ATOMIC_ACQUIRE)||e.handle!=handle||e.va!=base||e.bytes!=bytes)continue;
  __atomic_fetch_add(&e.inUse,1u,__ATOMIC_SEQ_CST);
  if(__atomic_load_n(&e.owner,__ATOMIC_SEQ_CST)!=owner||!e.md||!e.pages||!e.n){__atomic_fetch_sub(&e.inUse,1u,__ATOMIC_SEQ_CST);return nullptr;}   // being released: a miss
  if(e.task==current_task()&&surfProbe(base)==surfCpu(e.md,0)&&surfProbe(base+bytes-4096ull)==surfCpu(e.md,bytes-4096ull)){cnt(gSurfHits);return &e;}
  __atomic_fetch_sub(&e.inUse,1u,__ATOMIC_SEQ_CST);
  cnt(gSurfStale);(void)surfTryRelease(e,owner);return nullptr;   // the address shows other memory now
 }
 return nullptr;
}
static SurfEntry*surfKeep(uint64_t owner,uint32_t handle,uint64_t base,uint64_t bytes,IOMemoryDescriptor*md,uint64_t*pages,uint32_t n,uint64_t now,bool alreadyReserved=false){
 if(!owner||owner>=kSurfClaimed||!md||!pages||!n||uint64_t(n)*4096ull!=bytes||__atomic_load_n(&gSurfStopping,__ATOMIC_ACQUIRE))return nullptr;
 if(!gSurfCall){thread_call_t c=thread_call_allocate(surfTick,nullptr);thread_call_t none=nullptr;
  if(c&&!__atomic_compare_exchange_n(&gSurfCall,&none,c,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))thread_call_free(c);}
 if(!gSurfCall)return nullptr;   // no timer, no cache: the 0.1.0 path
 if(!alreadyReserved&&!surfReserveBytes(bytes))return nullptr;
 for(auto&e:gSurf){
  uint64_t free=0;
  if(!__atomic_compare_exchange_n(&e.owner,&free,kSurfClaimed,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))continue;
  e.handle=handle;e.task=current_task();e.va=base;e.bytes=bytes;e.md=md;e.pages=pages;e.n=n;e.gartMc=0;e.gartFirst=0;e.gartGran=0;
  __atomic_store_n(&e.used,now,__ATOMIC_RELAXED);__atomic_store_n(&e.condemned,0u,__ATOMIC_RELAXED);__atomic_fetch_add(&e.inUse,1u,__ATOMIC_SEQ_CST);
  __atomic_store_n(&e.owner,owner,__ATOMIC_RELEASE);
  if(!__atomic_fetch_add(&gSurfKept,1ull,__ATOMIC_RELAXED))N1C_LOG("vcn: surface cache: a picture surface stays wired between decodes (%u pages); up to %u surfaces, %llu MiB, released after %llu ms unused",
   n,kSurfCache,(unsigned long long)(kSurfCacheBytes>>20),(unsigned long long)(kSurfIdleNs/1000000ull));
  return &e;
 }
 if(!alreadyReserved)__atomic_fetch_sub(&gSurfBytes,bytes,__ATOMIC_ACQ_REL);
 return nullptr;
}
// The client's native session lock is held (native() at DESTROY, n1c_close): none of its decodes is running. handle 0 = every session.
// An entry the timer has claimed at this moment is released by the timer.
void surfaceDrop(uint64_t owner,uint32_t handle){
 if(!owner||owner>=kSurfClaimed)return;
 unsigned n=0;
 for(auto&e:gSurf)if(__atomic_load_n(&e.owner,__ATOMIC_ACQUIRE)==owner&&(!handle||e.handle==handle)&&surfTryRelease(e,owner))++n;
 if(n){static uint32_t said=0;if(said++<6)N1C_LOG("vcn: surface cache: %u surfaces released with their session (kept %llu, hits %llu, stale %llu, idle drops %llu, %llu MiB wired now)",n,
   (unsigned long long)gSurfKept,(unsigned long long)gSurfHits,(unsigned long long)gSurfStale,(unsigned long long)gSurfDropped,(unsigned long long)(__atomic_load_n(&gSurfBytes,__ATOMIC_ACQUIRE)>>20));
  static uint32_t said2=0;if(said2++<6)N1C_LOG("vcn: surface cache: unmapped and unwired by the service so far %llu, condemned %llu",(unsigned long long)gSurfRetired,(unsigned long long)gSurfCondemnedN);}
 // (0.1.2: the count includes surfaces handed to the service context for unmapping; their memory is unwired there, a moment later)
}
// Service teardown: no timer after this returns (entries still wired stay so: the service is retained in that case anyway).
void surfaceStop(){
 __atomic_store_n(&gSurfStopping,1u,__ATOMIC_RELEASE);
 if(gSurfCall)thread_call_cancel_wait(gSurfCall);
}
IOReturn native(Navi48Bringup&owner,const amdgpu::N1cRef&ref,uint32_t op,const void*in,uint64_t handle,n48v_reply*out){
 using namespace amdgpu;
 if(!n48vcnrt::enabled())return kIOReturnUnsupported;
 if(!out)return kIOReturnBadArgument;
 n48vcnrt::yieldWait(op);   // VCNYIELD v3: before any lock
 amdgpu::Session*s=sess_lock(ref,true);if(!s)return kIOReturnNotReady;
 struct Unlock {amdgpu::Session*s;~Unlock(){sess_unlock(s);}} unlock{s};
 if(gpu_gate(s)!=kOk)return kIOReturnNotReady;
 auto&dev=*gCtx->dev;NativeTransfer tr{dev,nullptr,nullptr};
 if(op==N48V_DECODE){
  const auto&d=*static_cast<const n48v_decode*>(in);
  if(!id_live(s->boUsed,N48N_MAX_BOS-1,d.bitstream_bo)||!id_live(s->boUsed,N48N_MAX_BOS-1,d.output_bo))return kIOReturnBadArgument;
  tr.input=&s->bo[d.bitstream_bo];tr.output=&s->bo[d.output_bo];
  // Visible VRAM only, no scanout buffers, retained ranges or unconfirmed GFX work.
  Bo* bos[2]={tr.input,tr.output};
  for(auto*b:bos)if(b->kind!=kBoVis||b->pinMask||b->pinMask1||b->pinMask2||b->pinLeak||
    b->mc<dev.vramMcBase||!span(b->mc-dev.vramMcBase,b->size,dev.bar0Size))return kIOReturnBadArgument;
  if(retired_now(emitted_now())<s->emitted)return kIOReturnBusy;
 }
 Transfer t{&tr,tr.input?tr.input->size:0,tr.output?tr.output->size:0,nativeRead,nativeWrite,tr.output?tr.output->mc:0};   // REVIEW 927
 // N48V_OUT_SURFACE. The caller's surface pages are wired HERE, on its own thread and before any service lock or PSP (prepare()
 // may fault pages in and sleep), for the layout the request names; the backend uses them only when they still match, points the
 // session's GART window at them for this decode and back at the view before the call returns. Any failure here = no surface: the
 // picture goes to the view and the caller copies it as before. Device pages (a BAR, above DRAM) are never taken.
 SurfaceOut so{};
 struct Wired{IOMemoryDescriptor*md=nullptr;uint64_t*pages=nullptr;uint64_t reservedBytes=0;uint32_t n=0;bool leak=false;
  ~Wired(){
   if(pages)IOFree(pages,size_t(n)*sizeof(uint64_t));
   if(md&&!leak){md->complete();md->release();}
   if(reservedBytes){
    if(leak&&md){cnt(gSurfCondemnedN);__atomic_fetch_add(&gSurfCondemnedBytes,reservedBytes,__ATOMIC_ACQ_REL);}
    else __atomic_fetch_sub(&gSurfBytes,reservedBytes,__ATOMIC_ACQ_REL);
   }
  }}wired;
 SurfEntry*cached=nullptr;   // The request's pages are a cache entry's (stay wired after the call)
 struct InUse{SurfEntry*&e;~InUse(){if(e)surfDone(e);}}inUse{cached};   // review 0.1.1 M1: the entry is free to go when native() returns
 const uint64_t surfOwner=(uint64_t(ref.slot)<<32)|ref.id;
 if(op==N48V_DECODE){
  const auto&d=*static_cast<const n48v_decode*>(in);uint32_t h=0;uint64_t cap=kSurfaceMaxBytes;
  if((d.reserved&5u)==5u&&decodeHeight(surfOwner,d.handle,h,cap)){
   n48v_create c{};c.height=h;
   const uint64_t bytes=surfaceBytes(c,d),base=d.output_offset&~4095ull;
   // The luma plane may start inside its first page: the range wired starts at that page (surfaceBytes counts the in-page part).
   if(surfaceShape(h,d,cap)&&bytes&&bytes+surfaceMargin(d)<=cap){   // 0.1.170: cap = 124 MiB for a huge (8K) session
    // A surface this session decoded into before is still wired: no wiring, no page walk. Card 24 Nov: wiring 3038
    // pages and walking them twice for every 4K picture cost more than the copy it replaced.
    cached=surfFind(surfOwner,d.handle,base,bytes);
    if(cached){so={cached->pages,cached->n,d.output_pitch,d.output_chroma_offset,bytes,d.output_offset};so.mapMc=&cached->gartMc;so.mapFirst=&cached->gartFirst;so.mapGran=&cached->gartGran;}
    else{
     bool reserved=surfReserveBytes(bytes);
     if(!reserved){(void)surfSweepAll(now_ns());reserved=surfReserveBytes(bytes);}
     if(reserved){
      wired.reservedBytes=bytes;
      IOMemoryDescriptor*md=IOMemoryDescriptor::withAddressRange(mach_vm_address_t(base),mach_vm_size_t(bytes),kIODirectionInOut,current_task());
      if(md&&md->prepare()==kIOReturnSuccess){
       wired.md=md;wired.n=uint32_t(bytes/4096ull);
       wired.pages=static_cast<uint64_t*>(IOMalloc(size_t(wired.n)*sizeof(uint64_t)));
       DescSeg seg{md,kIOMemoryMapperNone};
       if(wired.pages&&collect_pages(seg,bytes,wired.pages,wired.n)==kOk){
        const bool barsOk=__atomic_load_n(&gBarsState,__ATOMIC_ACQUIRE)==1u;
        if(import_first_refused(wired.pages,wired.n,barsOk?gBars:nullptr,barsOk?gNBars:0u,::n48::hw_hook_ramtop_derived_or_zero())>=wired.n&&device_pages(md,bytes,wired.pages,wired.n)==kOk){
         so={wired.pages,wired.n,d.output_pitch,d.output_chroma_offset,bytes,d.output_offset};
         // keep it for the session's next pictures in this surface (the entry takes the descriptor, page list, and reserved byte charge)
         cached=surfKeep(surfOwner,d.handle,base,bytes,wired.md,wired.pages,wired.n,now_ns(),true);
         if(cached){wired.md=nullptr;wired.pages=nullptr;wired.reservedBytes=0;wired.n=0;so.pages=cached->pages;so.mapMc=&cached->gartMc;so.mapFirst=&cached->gartFirst;so.mapGran=&cached->gartGran;}
        }
       }
      }else if(md)md->release();
     }
    }
   }
   if(!so.pages){static uint32_t said=0;if(said++<4)N1C_LOG("vcn: surface output: the caller's range %#llx (+%llu KiB) could not be wired for writing: this decoder uses the view",
     (unsigned long long)d.output_offset,(unsigned long long)(bytes>>10));}
   else t.surf=&so;
  }
 }
 (void)n48dcn::bind(&owner);
// VCN50-BEGIN
 if(n48vcn50::mode2()&&n48vcn50::window()){
  const auto rc=request(owner,*gCtx,owner.vcnRuntimeDiscovery(),n48::kDiscTmrSize,(uint64_t(ref.slot)<<32)|ref.id,op,in,handle,t,*out);
  if(n48vcn50::requested()){if(tr.input)tr.input->pinLeak=true;if(tr.output)tr.output->pinLeak=true;wired.leak=true;if(cached)surfCondemn(cached);}   // Nor the surface pages
  if(so.unsafe){wired.leak=true;if(cached)surfCondemn(cached);}   // review 999 #1: the decoder may still reach them: they stay wired for ever
  else if(so.retire&&cached){SurfEntry*ret=cached;cached=nullptr;surfDone(ret);(void)surfTryRelease(*ret,surfOwner);}
  if(op==N48V_DESTROY)surfaceDrop(surfOwner,uint32_t(handle));   // 0.1.1
  return rc;
 }
// VCN50-END
 const auto rc=request(owner,*gCtx,owner.vcnRuntimeDiscovery(),n48::kDiscTmrSize,(uint64_t(ref.slot)<<32)|ref.id,op,in,handle,t,*out);
 if(so.unsafe){wired.leak=true;if(cached)surfCondemn(cached);}   // review 999 #1 (re-review: a refusal before job() never pointed the window: the pages are released)
 else if(so.retire&&cached){SurfEntry*ret=cached;cached=nullptr;surfDone(ret);(void)surfTryRelease(*ret,surfOwner);}
 if(op==N48V_DESTROY)surfaceDrop(surfOwner,uint32_t(handle));   // The session's cached surfaces go with it
 if((wired.leak||(cached&&so.unsafe))&&so.pages){static uint32_t said=0;if(said++<8)N1C_LOG("vcn: surface output: a decode did not end cleanly: the caller's %u surface pages stay wired (never reused)",so.n);}
 return rc;
}
n48vcnrt::Code allocate(amdgpu::BringupContext&ctx,const Layout&l,bool requireVisArena4,amdgpu::VRAMAllocation*a,int*outBadArena){
 using namespace amdgpu;using n48vcnrt::Code;
 if(outBadArena)*outBadArena=kArenaPlaced;
 if(!n48vcnrt::enabled()||!native_s1b_latched()||!ctx.dev||!ctx.gmc.vram_alloc.is_inited())return Code::Resources;
// REVIEW 935-BEGIN
 if(!n48psp::allowOuter(n48psp::Outer::Allocator)||!n48vcn_pool_trylock())return Code::Owner;
#if 0
// REVIEW 935-END
 if(!n48psp::allowOuter(n48psp::Outer::Allocator)||!gCliLock||!IOLockTryLock(gCliLock))return Code::Owner;
// REVIEW 935-BEGIN
#endif
// REVIEW 935-END
 uint64_t sz[6];arenaSizes(l,sz);
 auto&v=ctx.gmc.vram_alloc;auto&h=ctx.gmc.vram_alloc_hi;
 auto(&arr)[6]=*reinterpret_cast<VRAMAllocation(*)[6]>(a);
 int bad=kArenaPlaced;
 const bool ok=placeArenas(
  l,requireVisArena4,arr,
  [&](uint64_t tot,uint64_t minVis){return reserve_video_ok(tot,minVis);},
  [&](uint64_t extra){
   const bool multi=multi_on();
   return !multi||n48native::reserve::vis_ok(multi,false,v.bytes_free(),extra,n48native::reserve::vis_keep(v.size(),wsreserve_floor()));
  },
  [&](uint64_t bytes,VRAMAllocation*out){
   if(!v.alloc(bytes,16384,out))return false;
   if(out->gpu_va>=ctx.dev->vramMcBase&&span(out->gpu_va-ctx.dev->vramMcBase,out->size,ctx.dev->bar0Size))return true;
   v.free(*out);*out={};return false;
  },
  [&](const VRAMAllocation&m){v.free(m);},
  [&](){return v.bytes_free();},
  [&](){return h.is_inited();},
  [&](uint64_t bytes,VRAMAllocation*out){return h.alloc(bytes,16384,out);},
  [&](const VRAMAllocation&m){return h.is_inited()&&m.gpu_va>=h.base()&&m.gpu_va-h.base()<h.size();},
  [&](const VRAMAllocation&m){h.free(m);},
  &bad,nullptr);
 if(outBadArena)*outBadArena=bad;
 // 0.1.92 / 0.1.179: log actual arena placement failures (bad >= 0), kept distinct from reserve-check rejections (bad == -2).
 if(!ok&&bad>=0){static uint32_t said=0;if(said++<24){
  N1C_LOG("vcn: create refused: arena %d (%llu KiB) did not fit (reqVis4=%u): visible pool free %llu KiB (largest %llu KiB of %llu), device-only pool %s free %llu KiB (largest %llu KiB), BAR0 %llu MiB; arenas KiB %llu/%llu/%llu/%llu/%llu/%llu",
   bad,(unsigned long long)(unsigned(bad)<6u?sz[bad]>>10:0),(unsigned)requireVisArena4,
   (unsigned long long)(v.bytes_free()>>10),(unsigned long long)(v.largest_free()>>10),(unsigned long long)(v.size()>>10),
   h.is_inited()?"on":"off",(unsigned long long)(h.is_inited()?h.bytes_free()>>10:0),(unsigned long long)(h.is_inited()?h.largest_free()>>10:0),(unsigned long long)(ctx.dev->bar0Size>>20),
   (unsigned long long)(sz[0]>>10),(unsigned long long)(sz[1]>>10),(unsigned long long)(sz[2]>>10),(unsigned long long)(sz[3]>>10),(unsigned long long)(sz[4]>>10),(unsigned long long)(sz[5]>>10));}}
 IOLockUnlock(gCliLock);return ok?Code::Ok:Code::Resources;
}
void release(amdgpu::BringupContext&ctx,amdgpu::VRAMAllocation*a){
 using namespace amdgpu;
 // Called only before any publication, or after DESTROY+fence and any final stop.
 // PSP has been released. Never invoked on uncertain storage.
 // REVIEW 940: each piece goes back to the pool its address belongs to.
 IOLockLock(gCliLock);
 for(unsigned i=0;i<6;++i){
  if(a[i].size){
   auto&hi=ctx.gmc.vram_alloc_hi;
   if(hi.is_inited()&&a[i].gpu_va>=hi.base()&&a[i].gpu_va-hi.base()<hi.size())hi.free(a[i]);else ctx.gmc.vram_alloc.free(a[i]);
  }
  a[i]={};
 }
 IOLockUnlock(gCliLock);
}
}
// VCN48-END
