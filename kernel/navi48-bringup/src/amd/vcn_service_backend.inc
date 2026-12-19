// VCN48-BEGIN
// Included after namespace n48vcnrt in vcn_runtime45.cpp. Shares its proven
// RingIO/PSP/VMID0 backend. All state except closedOwner is under runtime busy.
namespace n48vcn48 {
static Sessions sessions{};
static amdgpu::VRAMAllocation arena[kDecodeSlots][6]{};
// One entry per native session slot (kNativeSlots, vcn_service.h).
static uint64_t closedOwner[kNativeSlots]={};
static uint64_t allocatedBytes=0,totalOf[kDecodeSlots]={};
static uint64_t allocatedVisible=0,visibleOf[kDecodeSlots]={};   // CPU-visible pool bytes, all sessions / per session slot
static uint32_t sessionOutMask[kDecodeSlots]={};                 // 0.1.179: confirmed output contract per live session slot
static_assert(uint32_t(n48vcnrt::Code::Resources)==N48V_REASON_RESOURCES,"ABI Code::Resources");
static uint32_t scratch[1024]={},wptr=0,sequence=0;
// 0.1.91 AV1: the kernel's copy of the caller's AV1 frame record and of its segment / film-grain buffer (also the staging buffer of
// the default frame contexts at CREATE). Every service call is serialized, so one of each.
static n48vcn46::rvcn_dec_message_av1_t av1Msg={};
static uint8_t av1Buf[N48V_AV1_FG_BYTES]={};
static_assert(sizeof av1Buf>=Av1Frame&&!(Av1Frame&4095u),"AV1 staging buffer");
static bool running=false,uncertain=false;
static uint32_t softRecoveries=0;
static bool powerCycle=false;   // local vcn-recover: set by a soft recovery, taken by serviceCall (both under runtime busy)
bool takePowerCycle(){const bool p=powerCycle;powerCycle=false;return p;}
static bool replay[kDecodeSlots]={};   // VCNYIELD: decoder sessions whose firmware CREATE must be replayed (the ring was stopped under them)
// VCNYIELD v3: sessions that can never run again (an encoder the ring was stopped under; a kept decoder whose VCN could not be
// powered up again after the display change). They keep their memory and the application's view mapped (unmapping it under a
// running application would fault its next write) until their DESTROY / the owner's close; every other call answers Closing.
static bool lost[kDecodeSlots]={};
unsigned active(){return sessions.count();}
// VCNYIELD v3: live sessions the running firmware knows (not waiting for a replay, not lost): the ring stop and the idle
// power-down follow these, so a parked session never keeps the VCN (and the display bracket) up.
unsigned inFirmware(){unsigned n=0;for(unsigned i=0;i<kDecodeSlots;++i)if(sessions.s[i].live&&!replay[i]&&!lost[i])++n;return n;}
bool faulted(){return uncertain;}
bool retained(){return uncertain||running||active();}
void close(uint64_t owner){
 if(!n48vcnrt::enabled())return;
 const unsigned slot=unsigned(owner>>32);
 if(slot<kNativeSlots){uint64_t old=__atomic_load_n(&closedOwner[slot],__ATOMIC_ACQUIRE);
  while(old<owner&&!__atomic_compare_exchange_n(&closedOwner[slot],&old,owner,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)){}
 }
 retirementWake(); // also schedules metadata retirement after quarantine
}
bool pending(){for(auto&v:closedOwner)if(__atomic_load_n(&v,__ATOMIC_ACQUIRE))return true;return false;}
static n48vcn::RingIO ringIO(n48vcnrt::Backend&b){
 using namespace n48vcnrt;
 return {&b,power,current,current,unusedRoutes,read,write,shared,mode,words,unusedPublish,flush,delay,table,words,fence};
}
static bool stop(amdgpu::BringupContext&ctx,n48vcnrt::Report&r){
 using namespace n48vcnrt;if(!running)return !uncertain;
 Backend b{*ctx.dev,ctx.psp,r};auto io=ringIO(b);
 resource.keepRunning=false;resource.stopOnly=true;
 r.test.ring=n48vcn::startDpgAndTest(resource,io);resource.stopOnly=false;
 if(!r.test.ring.stopped){uncertain=true;return false;}running=false;return true;
}
// REVIEW 936-BEGIN: system-memory picture output (see vcn_service_abi.h). One 16 MiB wired page list per session slot,
// bound into GART once (the range is never returned: the buffer is kept and reused by the slot's later sessions, zeroed
// at each CREATE); the caller's read-only view is created at CREATE and removed with the session.
static const uint64_t SysBytes=32ull<<20;   // REVIEW 942: was 16 MiB; a 3840x2160 P010 picture is 25 MiB
static_assert(SysBytes==kViewPictureBytes,"the view's picture part (vcn_service_pure.h)");
// REVIEW 942: where the caller's bitstream tail sits in the view: after 16 MiB for a picture that fits there (every session of
// the earlier kernels and bridges), after 32 MiB for a larger picture (flag N48V_FLAG_BIG_VIEW). The buffer always has both.
static uint64_t inOffset(const Layout&l){return l.output>N48V_IN_OFFSET?uint64_t(N48V_IN_OFFSET_BIG):uint64_t(N48V_IN_OFFSET);}
static amdgpu::SysMem sysMem[kDecodeSlots]{};
static IOMemoryMap*sysMap[kDecodeSlots]={};
static uint64_t sysMc[kDecodeSlots]={},sysPages[10240]={};
static uint64_t*sysView[kDecodeSlots]={};   // The view window's own pages (8192), for putting the window back without a page walk
static bool sysBroken[kDecodeSlots]={};   // review 999 #1: the window could not be put back on the view: no system output on this slot for the boot
// REVIEW 940-BEGIN: system-memory bitstream. Card (16 Nov, YouTube VP9): a DECODE cost 0.13 us per bitstream byte (a 500 KB
// frame = 65 ms) of which the decoder took a fifth: the rest was this kernel reading the caller's VRAM BO back through BAR0.
// Now the caller's view is InBytes longer than the picture (that tail is NOT bound into GART: the decoder never sees it) and
// writable; a DECODE with reserved bit N48V_IN_SYSTEM takes the frame from there. The kernel still makes its own snapshot,
// into a private per-slot system buffer bound into GART that the decoder reads directly (no BAR0 traffic at all); without
// that buffer the snapshot goes to the VRAM arena as before.
static const uint64_t InBytes=N48V_MAX_BITSTREAM;
static amdgpu::SysMem bsMem[kDecodeSlots]{};
static uint64_t bsMc[kDecodeSlots]={};
static bool bsTried[kDecodeSlots]={};
static bool bsBind(amdgpu::BringupContext&ctx,unsigned idx){
 using namespace amdgpu;
 if(bsMc[idx])return true;
 if(bsTried[idx])return false;
 bsTried[idx]=true;
 uint64_t off=0;
 if(sysmem_alloc_pages(bsMem[idx],InBytes,sysPages,2048)!=KERN_SUCCESS||!bsMem[idx].md||!bsMem[idx].cpu){sysmem_free(bsMem[idx]);return false;}
 if(n48vcnrt::gartReserve(ctx,InBytes,&off)!=n48vcnrt::Code::Ok){sysmem_free(bsMem[idx]);bsTried[idx]=false;return false;}
 for(unsigned i=0;i<2048;++i){
  const uint64_t pte=(sysPages[i]&~0xFFFull)|PTEFlags::SYSMEM_RW;
  bar0_memcpy_to_vram(*ctx.dev,ctx.gmc.gart_pt_vram_offset+(off/4096ull+i)*8ull,&pte,sizeof pte);
 }
 amdgpu_hdp_flush(*ctx.dev);
 bsMc[idx]=ctx.gmc.gart_start+off;
 return true;
}
// REVIEW 940-END
static bool sysTried[kDecodeSlots]={};
static void sysUnmap(unsigned idx){
 if(idx<kDecodeSlots&&sysMap[idx]){sysMap[idx]->unmap();sysMap[idx]->release();sysMap[idx]=nullptr;}
}
static uint64_t sysUser(unsigned idx){return idx<kDecodeSlots&&sysMap[idx]?uint64_t(sysMap[idx]->getAddress()):0;}
static bool sysBind(amdgpu::BringupContext&ctx,unsigned idx){
 using namespace amdgpu;
 if(sysMc[idx])return true;
 if(sysTried[idx])return false;   // one attempt per slot and boot: a failed one never bumps the GART twice
 sysTried[idx]=true;
 uint64_t off=0;
 if(sysmem_alloc_pages(sysMem[idx],SysBytes+InBytes,sysPages,10240)!=KERN_SUCCESS||!sysMem[idx].md||!sysMem[idx].cpu){sysmem_free(sysMem[idx]);return false;}   // REVIEW 940: + the caller's bitstream tail
 if(n48vcnrt::gartReserve(ctx,SysBytes,&off)!=n48vcnrt::Code::Ok){sysmem_free(sysMem[idx]);sysTried[idx]=false;return false;}
 for(unsigned i=0;i<unsigned(SysBytes/4096ull);++i){
  const uint64_t pte=(sysPages[i]&~0xFFFull)|PTEFlags::SYSMEM_RW;
  bar0_memcpy_to_vram(*ctx.dev,ctx.gmc.gart_pt_vram_offset+(off/4096ull+i)*8ull,&pte,sizeof pte);
 }
 amdgpu_hdp_flush(*ctx.dev);
 sysMc[idx]=ctx.gmc.gart_start+off;
 // Remember the window's pages (never freed: the buffer and its GART range live for the boot)
 if((sysView[idx]=static_cast<uint64_t*>(IOMalloc(size_t(SysBytes/4096ull)*sizeof(uint64_t)))))memcpy(sysView[idx],sysPages,size_t(SysBytes/4096ull)*sizeof(uint64_t));
 return true;
}
static void sysOpen(amdgpu::BringupContext&ctx,unsigned idx,const Layout&l){
 sysUnmap(idx);
 // 0.1.170: a huge decoder session (picture over SysBytes) still gets the view: for its bitstream tail (at SysBytes) and scaling lists only
 if(idx>=kSysSlots||(l.output>SysBytes&&l.enc)||sysBroken[idx]/* review 999: a broken window gives no view */||!sysBind(ctx,idx))return;   // 0.0.986: later slots keep the BO output (no GART)
 bzero(sysMem[idx].cpu,size_t(SysBytes+InBytes));   // the previous session's last picture / bitstream never reaches the next caller
 sysMap[idx]=sysMem[idx].md->createMappingInTask(current_task(),0,kIOMapAnywhere);   // REVIEW 940: writable (the bitstream tail)
 (void)bsBind(ctx,idx);   // REVIEW 940: optional
}
// REVIEW 936-END
// (N48V_OUT_SURFACE) the session's GART window (sysMc[idx], SysBytes) points at the caller's surface pages for ONE decode
// and at the view's own pages again before the call returns (also on every failure). PTEs are written through BAR0 as sysBind does;
// the window was in use before, so after each rewrite the HDP is flushed and MMHUB's VMID-0 TLB (the decoder's hub) invalidated. A
// failed invalidation leaves the window on the view (restore) and the decode takes the view as before.
// Review 999 #5: upstream gmc_v12_0_flush_vm_hub takes the engine's invalidate semaphore on MMHUB (acks can be lost across MMHUB power
// gating) around the request; engine 17 = the GART engine, as gmc_flush_gpu_tlb uses. The private MMHUB L2 invalidation upstream adds
// (vm_l2_bank_select_reserved_cid2) has no register in this kext's hub table: not done.
static bool mmhubFlush0(amdgpu::BringupContext&ctx){
 using namespace amdgpu;
 auto&dev=*ctx.dev;const auto&h=ctx.gmc.mmhub;
 if(!h.inited||!dev.ip.isResolved(h.ip)||!h.vm_invalidate_eng0_sem)return false;
 const uint32_t sem=SOC15_REG_OFFSET_BIDX(dev,h.ip,h.base_idx,h.vm_invalidate_eng0_sem)+17u*h.eng_distance;
 bool got=false;for(unsigned i=0;i<100000u&&!got;++i){if(RREG32(dev,sem)&1u)got=true;else IODelay(1);}
 if(!got)return false;
 const bool ok=gmc_flush_gpu_tlb(dev,ctx.gmc,h,0,0)==kIOReturnSuccess;
 WREG32(dev,sem,0u);
 return ok;
}
static bool gartWindow(amdgpu::BringupContext&ctx,unsigned idx,const uint64_t*pages,uint32_t n){
 using namespace amdgpu;
 if(idx>=kDecodeSlots||!sysMc[idx]||!n||uint64_t(n)*4096ull>SysBytes||sysMc[idx]<ctx.gmc.gart_start)return false;
 const uint64_t first=(sysMc[idx]-ctx.gmc.gart_start)/4096ull;
 uint64_t chunk[512];
 for(uint32_t i=0;i<n;i+=512){
  const uint32_t k=n-i<512u?n-i:512u;
  for(uint32_t j=0;j<k;++j){
   uint64_t pa=0;
   if(pages)pa=pages[i+j];
   else if(sysView[idx])pa=sysView[idx][i+j];   // 0.1.1
   else{IOByteCount seg=0;pa=uint64_t(sysMem[idx].md?sysMem[idx].md->getPhysicalSegment(IOByteCount(uint64_t(i+j)*4096ull),&seg,0):0);}   // device address (IOVA under VT-d)
   if(!pa)return false;
   chunk[j]=(pa&~0xFFFull)|PTEFlags::SYSMEM_RW;
  }
  bar0_memcpy_to_vram(*ctx.dev,ctx.gmc.gart_pt_vram_offset+(first+i)*8ull,chunk,size_t(k)*8u);
 }
 amdgpu_hdp_flush(*ctx.dev);
 return mmhubFlush0(ctx);
}
static uint64_t gSurfaceDecodes=0,gSurfaceFallbacks=0;
// The surface arena. Card, 24 Nov 2026: pointing the slot's window at the surface and back cost 0.27 us per page and
// decode (PTE writes through BAR0: 0.8 ms for a 4K picture, as much as the copy at 1080p). A cached surface now gets its OWN GART range,
// written once, and a decode only names its address. The arena is one reservation of the (bump) GART, cut into 1 MiB granules; all of
// its state is touched in the service context only (one service call or timer tick at a time). A range holds the surface's pages and,
// up to its last granule, the GMC's dummy page: whatever the decoder writes past the surface (surfaceReach) lands there.
static const uint64_t ArenaGranule=1ull<<20;
static uint64_t arenaOff=0,arenaBytes=0,arenaBits[8]={},gArenaMaps=0,gArenaUnmaps=0,gArenaFull=0;
static void arenaReserve(amdgpu::BringupContext&ctx){   // CREATE path, no PSP held (as sysBind)
 if(arenaBytes)return;
 // the system-memory slots not bound yet keep their share of the bump GART (a view + a bitstream buffer each) and 16 MiB stay free
 uint64_t keep=16ull<<20;for(unsigned i=0;i<kSysSlots;++i){if(!sysMc[i])keep+=SysBytes;if(!bsMc[i])keep+=InBytes;}
 const uint64_t used=ctx.gmc.gart_bump_offset,size=ctx.gmc.gart_size;
 for(const uint64_t want=arenaWant(size,used,keep);want;){   // 0.1.171: one try, as much as is left (arenaWant)
  uint64_t off=0;
  if(n48vcnrt::gartReserve(ctx,want,&off)!=n48vcnrt::Code::Ok)return;   // busy allocator: the next CREATE tries again
  arenaOff=off;arenaBytes=want;
  AMDGPU_LOG("vcnrt","surface arena: %llu MiB of GART at +%#llx for cached picture surfaces (GART %llu MiB, %llu MiB kept for the slots)",(unsigned long long)(want>>20),(unsigned long long)off,(unsigned long long)(size>>20),(unsigned long long)(keep>>20));
  return;
 }
 static bool said=false;if(!said){said=true;
  AMDGPU_LOG("vcnrt","surface arena: none: GART %llu MiB, %llu MiB used, %llu MiB kept for the slots (each picture goes through its slot's window)",
   (unsigned long long)(size>>20),(unsigned long long)(used>>20),(unsigned long long)(keep>>20));}
}
static bool arenaTake(uint32_t gran,uint32_t&first){
 const uint32_t total=uint32_t(arenaBytes/ArenaGranule);
 if(!gran||gran>total||total>512u)return false;
 for(uint32_t at=0;at+gran<=total;++at){
  uint32_t k=0;while(k<gran&&!(arenaBits[(at+k)>>6]&(1ull<<((at+k)&63u))))++k;
  if(k==gran){for(k=0;k<gran;++k)arenaBits[(at+k)>>6]|=1ull<<((at+k)&63u);first=at;return true;}
  at+=k;
 }
 return false;
}
static void arenaGive(uint32_t first,uint32_t gran){for(uint32_t k=0;k<gran;++k)arenaBits[(first+k)>>6]&=~(1ull<<((first+k)&63u));}
// PTEs of granules [first, first+gran): `pages` (n of them) first, the dummy page for the rest; then the TLB.
static bool arenaWrite(amdgpu::BringupContext&ctx,uint32_t first,uint32_t gran,const uint64_t*pages,uint32_t n,bool flush=true){
 using namespace amdgpu;
 const uint32_t total=gran*uint32_t(ArenaGranule/4096ull);
 if(!arenaBytes||!ctx.gmc.dummy_page_bus||uint64_t(first+gran)*ArenaGranule>arenaBytes||n>total)return false;
 const uint64_t pte0=(arenaOff+uint64_t(first)*ArenaGranule)/4096ull,sink=(ctx.gmc.dummy_page_bus&~0xFFFull)|PTEFlags::SYSMEM_RW;
 uint64_t chunk[512];
 for(uint32_t i=0;i<total;i+=512){
  const uint32_t k=total-i<512u?total-i:512u;
  for(uint32_t j=0;j<k;++j){const uint64_t pa=(pages&&i+j<n)?pages[i+j]:0;if(pages&&i+j<n&&!pa)return false;chunk[j]=pa?((pa&~0xFFFull)|PTEFlags::SYSMEM_RW):sink;}
  bar0_memcpy_to_vram(*ctx.dev,ctx.gmc.gart_pt_vram_offset+(pte0+i)*8ull,chunk,size_t(k)*8u);
 }
 amdgpu_hdp_flush(*ctx.dev);
 return flush?mmhubFlush0(ctx):true;
}
// The first decode into a cached surface: its own range. false = none (arena full / no flush): the caller uses the slot's window.
static uint64_t gArenaEvicted=0;
static bool surfaceMap(amdgpu::BringupContext&ctx,const SurfaceOut&so,uint64_t reach,bool hugeS){
 static bool arenaBroken=false;   // review 0.1.2: the hub acked neither the mapping nor its withdrawal once: no more ranges this boot
 if(arenaBroken||!ctx.gmc.dummy_page_bus)return false;
 if(!so.mapMc||!so.mapFirst||!so.mapGran||*so.mapMc||!arenaBytes||!reach||reach>(hugeS?kSurfaceHugeMaxBytes:kSurfaceMaxBytes)+ArenaGranule)return false;
 const uint32_t gran=uint32_t((reach+ArenaGranule-1)/ArenaGranule);uint32_t first=0;
 if(uint64_t(so.n)*4096ull>uint64_t(gran)*ArenaGranule)return false;
 // 0.1.170: a huge session's surface has no window to fall back on: the ranges of the least recently used other cached surfaces are
 // given back (dummy PTEs, TLB acked) until it fits; each of them maps again at its own next decode.
 bool took=arenaTake(gran,first);
 while(!took&&hugeS&&surfaceEvict(ctx,so.mapMc)){took=arenaTake(gran,first);if(++gArenaEvicted<=2u)AMDGPU_LOG("vcnrt","surface arena: room made for an 8K surface by unmapping an older cached surface (%llu so far)",(unsigned long long)gArenaEvicted);}
 if(!took){if(!gArenaFull++)AMDGPU_LOG("vcnrt","surface arena: full (%llu MiB): further surfaces go through the slot's window",(unsigned long long)(arenaBytes>>20));return false;}
 if(!arenaWrite(ctx,first,gran,so.pages,so.n)){
  // not acked: nothing may rely on these translations. Dummy pages again; the range is given back only if THAT is acked.
  if(arenaWrite(ctx,first,gran,nullptr,0))arenaGive(first,gran);
  else{arenaBroken=true;AMDGPU_LOG("vcnrt","surface arena: a range could be neither mapped nor withdrawn (no TLB acknowledgement): %u MiB stay taken and no further surface gets a range this boot",gran);}
  return false;
 }
 *so.mapFirst=first;*so.mapGran=gran;*so.mapMc=ctx.gmc.gart_start+arenaOff+uint64_t(first)*ArenaGranule;
 if(!gArenaMaps++)AMDGPU_LOG("vcnrt","surface arena: a cached surface has its own GART range (%u pages in %u MiB at %#llx): decodes into it write no page table",so.n,gran,(unsigned long long)*so.mapMc);
 return true;
}
// Service context, before the pages are unwired: the range points at the dummy page again and the TLB has forgotten the surface.
// false = not acked: the caller never unwires those pages and the range is never used again.
// powered = the VCN is up: the invalidation is asked for and must be acked. With the VCN powered down (a display change parks the
// sessions within the 2 s a surface stays cached) the decoder cannot write at all and its hub may not answer; the range then only gets
// its dummy PTEs, and whoever takes the range next cannot use it before ITS invalidation is acked (surfaceMap), so no translation of
// this surface is ever used again.
bool surfaceUnmap(amdgpu::BringupContext&ctx,uint32_t first,uint32_t gran,bool powered){
 if(!gran||!arenaBytes||uint64_t(first+gran)*ArenaGranule>arenaBytes)return false;
 if(!arenaWrite(ctx,first,gran,nullptr,0,powered))return false;
 arenaGive(first,gran);++gArenaUnmaps;return true;
}
static uint32_t lastOutputFlags=0;   // REVIEW 927
uint32_t outputFlags(){return lastOutputFlags;}
// native() sizes the wiring of a N48V_OUT_SURFACE range before the service call (no lock: the backend checks again).
bool decodeHeight(uint64_t owner,uint32_t handle,uint32_t&height,uint64_t&cap){
 height=0;cap=kSurfaceMaxBytes;const Session*s=sessions.find(owner,handle);if(!s||enc(s->config))return false;height=s->config.height;cap=surfaceCap(s->config);return height!=0;
}

static bool put(amdgpu::DeviceContext&d,unsigned idx,unsigned a,uint32_t off,const void*src,uint32_t n){
 using namespace n48vcnrt;const auto&m=arena[idx][a];
 if(!current(nullptr)||!src||!span(off,n,m.size)||m.gpu_va<d.vramMcBase||!span(m.gpu_va-d.vramMcBase,m.size,d.bar0Size))return false;
 amdgpu::bar0_memcpy_to_vram(d,m.gpu_va-d.vramMcBase+off,src,n);return true;
}
// 10 Dec (a cable move with a video playing): what the last decoder job did, for one log line written AFTER the PSP is released
// (decReport()), only when it failed. kind 0 session start (also a replay), 1 one picture, 2 session close.
// stage: 1 preconditions, 3 message + IB + cleared fence in memory, 4 ring packet written, 5 WPTR written (in flight), 6 fence seen,
// 7 status registers read, 9 done. okSinceRing = pictures decoded since the ring last started (a restart after a yield included).
static struct DecDiag {int kind;uint32_t stage,seq,seen,waited,us,status[4],wptr;bool ok,fresh,afterReplay;} decDiag={};
static uint32_t decOkSinceRing=0,decOkBoot=0,decDiagBad=0,decStop=0/* the ring stop after the failure: 0 not tried, 1 proven, 2 NOT proven */;static bool decAfterReplay=false;
static void decReport(){
 if(!decDiag.fresh)return;decDiag.fresh=false;
 if(decDiag.ok||decDiagBad>=16u)return;++decDiagBad;
 AMDGPU_LOG("vcnrt","decoder job FAILED: kind %d stage %u, fence %u seen %u after %u us (%u us in all); %u picture(s) decoded since the ring started%s, %u this boot",
  decDiag.kind,decDiag.stage,decDiag.seq,decDiag.seen,decDiag.waited,decDiag.us,decOkSinceRing,decDiag.afterReplay?" (a ring restarted after a display change)":"",decOkBoot);
 AMDGPU_LOG("vcnrt","decoder job registers: UVD_STATUS %x POWER_STATUS %x VCPU_CNTL %x RB_RPTR %u, wptr %u; the ring stop after it: %s",
  decDiag.status[0],decDiag.status[1],decDiag.status[2],decDiag.status[3],decDiag.wptr,decStop==1u?"proven":decStop==2u?"NOT proven":"not tried");
 decStop=0;
}
// 0.1.174: the fence wait of a decoder / encoder job (was: HDP flush + IODelay(100) for up to 1 s, a CPU core busy the whole time).
// Stage 1: kFenceSpinPolls polls 10 us apart (100 us) reading the fence word only (BAR0 reads need no HDP flush). Stage 2: 250 us timed
// naps on a lock of its own (nobody wakes it: a nap ends at its deadline; the core is free meanwhile), each followed by an HDP flush
// and a read. At the 1 s deadline: one more HDP flush and read before giving up. The caller holds only mutexes (native session, turn,
// runtime busy, PSP), so blocking here is no new context: the service turn queue already naps on the same path.
static const uint32_t kFenceSpinPolls=10u,kFenceSpinUs=10u,kFenceWaitUs=1000000u;
static const uint64_t kFenceNapNs=250000ull;
static IOLock*fenceLock=nullptr;   // made on the first stage-2 nap, never freed
static uint32_t fenceEvent=0;
static void fenceNap(){
 IOLock*l=__atomic_load_n(&fenceLock,__ATOMIC_ACQUIRE);
 if(!l){
  IOLock*made=IOLockAlloc();IOLock*seen=nullptr;
  if(made&&!__atomic_compare_exchange_n(&fenceLock,&seen,made,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)){IOLockFree(made);made=seen;}
  l=made;
 }
 if(!l){IODelay(unsigned(kFenceNapNs/1000ull));return;}   // no lock (allocation failed): the old busy wait
 uint64_t now=0,nap=0;clock_get_uptime(&now);nanoseconds_to_absolutetime(kFenceNapNs,&nap);
 IOLockLock(l);(void)IOLockSleepDeadline(l,&fenceEvent,now+nap,THREAD_UNINT);IOLockUnlock(l);
}
// fenceAt = the fence word's BAR0 offset. True once it reads seq; false on a foreign value, a lost owner, an emergency stop or the deadline.
static bool fenceWait(n48vcnrt::Backend&b,uint64_t fenceAt,uint32_t seq,uint32_t&seen,uint32_t&waited){
 using namespace n48vcnrt;
 const uint64_t submittedUs=time46(nullptr);
 for(uint32_t polls=0;;++polls){
  if(polls<kFenceSpinPolls?!current(&b):!flush(&b))return false;
  uint32_t value=amdgpu::RBAR0_32(b.dev,fenceAt);
  seen=value;waited=uint32_t(time46(nullptr)-submittedUs);
  if(value==seq)return true;
// VCN50-BEGIN
  if(n48vcn50::fenceExpired())return false;
// VCN50-END
  if(value)return false;
  if(waited>=kFenceWaitUs){
   if(!flush(&b))return false;
   value=amdgpu::RBAR0_32(b.dev,fenceAt);seen=value;
   return value==seq;
  }
  if(polls<kFenceSpinPolls)delay(nullptr,kFenceSpinUs);else fenceNap();
 }
}
static bool jobRun(amdgpu::BringupContext&ctx,Session&s,unsigned idx,int kind,const n48v_decode*d,const Transfer&t,n48v_reply&o,n48vcnrt::Report&r){
 using namespace n48vcnrt;
 Backend b{*ctx.dev,ctx.psp,r};auto&dev=b.dev;const auto l=layout(s.config);
 const bool hugeS=huge(s.config);   // 0.1.170: surface output only (N48V_FLAG_HUGE)
 const uint64_t start=time46(nullptr);
 if(!running||sequence==UINT32_MAX)return false;
 decDiag.stage=1;
 // REVIEW 940: where the frame comes from (the caller's view) and where the snapshot goes (private system buffer).
 const bool inSys=kind==1&&d&&(d->reserved&2u)&&sysMap[idx]&&sysMem[idx].cpu;
 // N48V_OUT_SURFACE asked (with a view); the window goes back to the view when this function returns, whatever happens.
 const bool surfWanted=kind==1&&d&&(d->reserved&5u)==5u&&sysMc[idx]&&sysMap[idx]&&!sysBroken[idx]&&(l.output<=SysBytes||hugeS);
 if(kind==1&&d&&(d->reserved&4u)&&!surfWanted){o.reason=uint32_t(Code::Argument);return false;}   // review 999 #4 (request() refuses it first)
 bool surf=false;uint32_t surfAddr=0;   // The in-page part of the caller's luma address, when the target address carries it
 uint64_t surfMc=0;   // The cached surface's own GART range (0 = the slot's window)
 // Review 999 #1: when the job ends, the window goes back to the view. The caller's pages may be unwired only if the decoder can no
 // longer reach them: the window restored (and its TLB invalidation acked) AND either nothing was submitted or its fence was reached.
 struct Window{amdgpu::BringupContext&ctx;unsigned idx;uint32_t n;bool armed;bool submitted;bool fenced;const SurfaceOut*so;bool mapped=false;
  ~Window(){if(mapped&&so&&submitted&&!fenced)so->unsafe=true;   // Its own range: no window to put back, the same rule for the pages
   if(!armed)return;
   const bool back=gartWindow(ctx,idx,nullptr,n);
   if(!back){sysBroken[idx]=true;if(so)so->windowFailed=true;static uint32_t said=0;if(said++<4)AMDGPU_LOG("vcnrt","surface output: restoring the view's GART window FAILED: slot %u gives no system output for the rest of the boot",idx);}
   if(so&&(!back||(submitted&&!fenced)))so->unsafe=true;}}window{ctx,idx,0,false,false,false,t.surf};
 const bool bsSys=kind==1&&bsMc[idx]&&bsMem[idx].cpu;
 if(kind==1&&d&&(d->reserved&2u)&&!inSys){o.reason=uint32_t(Code::Argument);return false;}
 // REVIEW 941-BEGIN: HEVC scaling lists: the kernel's own copy of the caller's side page, taken before anything is submitted.
 static n48vcn46::rvcn_dec_hevc_its_t hevcIts;
 const bool lists=kind==1&&d&&hevc(s.config)&&(reinterpret_cast<const n48v_hevc*>(&d->pic)->flags&1u);
 if(lists){
  if(!inSys){o.reason=uint32_t(Code::Argument);return false;}
  memcpy(&hevcIts,static_cast<const uint8_t*>(sysMem[idx].cpu)+inOffset(l)+N48V_SIDE_OFFSET,sizeof hevcIts);
  const auto*q=reinterpret_cast<const uint8_t*>(&hevcIts);
  for(unsigned i=0;i<sizeof hevcIts;++i)if(!q[i]){o.reason=uint32_t(Code::Argument);return false;}
 }
 HevcAnnexB annexHevc;
 // REVIEW 941-END
 // 0.1.91 AV1: the kernel's own copy of the caller's side area (rvcn_dec_message_av1_t + segment / film-grain buffer), taken before
 // anything in it is looked at; only the copy is checked (av1SideValid) and only the copy reaches the firmware.
 const bool av1Pic=kind==1&&d&&av1(s.config);
 if(av1Pic){
  if(!inSys){o.reason=uint32_t(Code::Argument);return false;}
  const uint8_t*side=static_cast<const uint8_t*>(sysMem[idx].cpu)+inOffset(l)+N48V_AV1_SIDE_OFFSET;
  memcpy(&av1Msg,side,sizeof av1Msg);memcpy(av1Buf,side+N48V_AV1_FG_OFFSET,N48V_AV1_FG_BYTES);
  if(!av1SideValid(*d,av1Msg)){o.reason=uint32_t(Code::Argument);return false;}
 }
 if(kind==1){
  AnnexB annex;
  // Copy before publishing. Tail is zero; caller can race its mapping but can
  // never modify a submitted firmware message, address, or bitstream snapshot.
  for(uint32_t off=0;off<align(d->bitstream_bytes,128);off+=4096){
   for(auto&v:scratch)v=0;
   const uint32_t n=d->bitstream_bytes-off<4096?d->bitstream_bytes-off:4096;
   if(inSys)memcpy(scratch,static_cast<const uint8_t*>(sysMem[idx].cpu)+inOffset(l)+d->bitstream_offset+off,n);   // REVIEW 940, 942
   else
   if(!t.read(t.ctx,d->bitstream_offset+off,scratch,n))return false;
   // REVIEW 939-BEGIN: a VP9 frame is not Annex B. Its first byte must be a profile 0 frame header that decodes a frame
   // (no show_existing_frame) and agrees with the caller's frame type and error-resilient bits.
   if(vp9(s.config)){
    if(!off){const unsigned b0=*reinterpret_cast<const uint8_t*>(scratch),f=reinterpret_cast<const n48v_vp9*>(&d->pic)->flags;
     if((b0&0xf8u)!=(vp9_10(s.config)?0x90u:0x80u)/* 0.0.998: profile 2 = 10 0 1 0 */||((b0>>2)&1u)!=((f>>1)&1u)||(b0&1u)!=((f>>2)&1u)){o.reason=uint32_t(Code::Argument);return false;}}
   }else if(hevc(s.config))annexHevc.feed(reinterpret_cast<const uint8_t*>(scratch),n);   // REVIEW 941
   else if(av1(s.config)){}   // AV1 tile data (no start codes): each tile is located by the checked tile_info alone
   else
   // REVIEW 939-END
   annex.feed(reinterpret_cast<const uint8_t*>(scratch),n,d->pic.flags);
   if(bsSys)memcpy(static_cast<uint8_t*>(bsMem[idx].cpu)+off,scratch,4096);   // REVIEW 940
   else
   if(!put(dev,idx,1,off,scratch,4096))return false;
  }
  if(hevc(s.config)&&!annexHevc.valid()){o.reason=uint32_t(Code::Argument);return false;}   // REVIEW 941
  if(!vp9(s.config)&&!hevc(s.config)&&!av1(s.config)/* 0.1.91 */&&!annex.valid()){o.reason=uint32_t(Code::Argument);return false;}   // REVIEW 939: H.264 only
  if(!message(s,*d,scratch,arena[idx][3].gpu_va,av1Pic?&av1Msg:nullptr)){o.reason=uint32_t(Code::Argument);return false;}   // REVIEW 939: VP9 names its reference areas in the message; 0.1.91: AV1 from the kernel's copy
  // N48V_OUT_SURFACE: the pages native() wired, for exactly this request's layout, take the window; the message names them.
  if(surfWanted&&t.surf&&t.surf->pages&&t.surf->pitch==d->output_pitch&&t.surf->chroma==d->output_chroma_offset&&t.surf->address==d->output_offset&&
     t.surf->bytes==surfaceBytes(s.config,*d)&&uint64_t(t.surf->n)*4096ull==t.surf->bytes&&surfaceValid(s.config,*d)){
   // A cached surface is mapped once into its own GART range (at its first decode) and later decodes only name it.
   if(t.surf->mapMc){
    const uint64_t reach=surfaceReach(s.config,*d);
    if(!*t.surf->mapMc)(void)surfaceMap(ctx,*t.surf,reach,hugeS);
    if(*t.surf->mapMc&&t.surf->mapGran&&reach<=uint64_t(*t.surf->mapGran)*ArenaGranule){
     const uint32_t lo=surfaceLumaOff(*d);const bool planes=(d->reserved&8u)!=0;
     surf=true;surfMc=*t.surf->mapMc;surfAddr=planes?0u:lo;window.mapped=true;
     messageSurface(s,scratch,d->output_pitch,d->output_chroma_offset,uint32_t(t.surf->bytes)-(planes?0u:lo),planes?lo:0u);
     ++gSurfaceDecodes;
    }
   }
   if(!surf&&hugeS){   // 0.1.170: the window is SysBytes: a huge picture never goes through it. Nothing was submitted.
    static uint32_t said=0;if(said++<6)AMDGPU_LOG("vcnrt","surface output: an 8K surface (%u pages) got no GART range of its own (arena %llu MiB): picture refused",t.surf->n,(unsigned long long)(arenaBytes>>20));
    o.reason=uint32_t(Code::Argument);return false;
   }
   if(!surf){
   window.n=t.surf->n;window.armed=true;
   if(gartWindow(ctx,idx,t.surf->pages,t.surf->n)){
    // The luma plane starts surfaceLumaOff bytes into the first wired page: told in the target address, or as plane offsets.
    const uint32_t lo=surfaceLumaOff(*d);const bool planes=(d->reserved&8u)!=0;
    surf=true;surfAddr=planes?0u:lo;messageSurface(s,scratch,d->output_pitch,d->output_chroma_offset,uint32_t(t.surf->bytes)-(planes?0u:lo)/* review 0.1.0 L2: the size from the target address */,planes?lo:0u);
    static uint32_t saidShape=0;static uint64_t lastShape=0;const uint64_t shape=(uint64_t(d->output_pitch)<<32)|(uint64_t(lo)<<4)|(planes?1u:0u)|(uint64_t(d->output_chroma_offset)<<48);
    ++gSurfaceDecodes;
    if(shape!=lastShape&&saidShape<12){++saidShape;lastShape=shape;AMDGPU_LOG("vcnrt","surface output: the decoder writes the picture straight into the caller's surface (pitch %u, second plane at %u, luma %u bytes into its page given as %s, %u pages)",d->output_pitch,d->output_chroma_offset,lo,planes?"plane offsets":"target address",t.surf->n);}}
   else{   // review 999 #3: put the window back BEFORE anything is submitted; only an acked restore lets this picture use the view
    window.armed=false;
    if(!gartWindow(ctx,idx,nullptr,t.surf->n)){sysBroken[idx]=true;t.surf->windowFailed=true;t.surf->unsafe=true;
     AMDGPU_LOG("vcnrt","surface output: the GART window could neither be pointed nor restored: slot %u gives no system output for the rest of the boot",idx);
     return false;}
    static uint32_t said=0;if(said++<4)AMDGPU_LOG("vcnrt","surface output: the GART window could not be pointed at the caller's surface: this picture goes to the view");
   }
   }   // !surf (the slot's window)
  }
  if(surfWanted&&!surf)++gSurfaceFallbacks;
  if(lists)memcpy(reinterpret_cast<uint8_t*>(scratch)+HevcIts,&hevcIts,sizeof hevcIts);   // REVIEW 941
 }else sessionMessage(s,kind==2,scratch);
 if(!put(dev,idx,0,0,scratch,kind==1?4096:56))return false;
 // 0.1.91 AV1: the segment / film-grain buffer (the kernel's copy) after the message page: the probability table the IB names.
 if(av1Pic)for(uint32_t at=0;at<N48V_AV1_FG_BYTES;at+=4096){
  const uint32_t n=N48V_AV1_FG_BYTES-at<4096u?N48V_AV1_FG_BYTES-at:4096u;
  if(!put(dev,idx,0,Av1Probs+at,av1Buf+at,n))return false;
 }
 n48vcn46::Resources rr{arena[idx][0].gpu_va,arena[idx][1].gpu_va,arena[idx][2].gpu_va,arena[idx][3].gpu_va,arena[idx][4].gpu_va,arena[idx][5].gpu_va,resource.ring};
 // REVIEW 927 (card 15 Nov: firmware ~0.7 ms per 1080p picture, the CPU copy over BAR ~334 ms): when the caller's output BO holds exactly the
 // canonical target layout this session's message already describes (pitch, chroma offset, full coded-height storage, page alignment), the
 // decoder writes it directly. The BO is visible VRAM resolved by the native client, not scanout / retained, and the native session lock held
 // for this whole synchronous call excludes its free / close; the firmware is done with it at the fence. Otherwise: the private target + copy.
 const bool direct=kind==1&&d&&t.outputMc&&d->output_pitch==l.pitch&&d->output_chroma_offset==l.chroma&&
   span(d->output_offset,l.output,t.outputBytes)&&!((t.outputMc+d->output_offset)&4095)&&t.outputMc>=dev.vramMcBase&&
   span(t.outputMc-dev.vramMcBase+d->output_offset,l.output,dev.bar0Size);
 // REVIEW 936: the caller asked for the session's system-memory picture and it is mapped: the decoder writes it there.
 const bool sys=kind==1&&d&&(d->reserved&1u)&&sysMc[idx]&&sysMap[idx]&&!sysBroken[idx]/* review 999 #1 */&&(l.output<=SysBytes||(hugeS&&surf&&surfMc));
 // 0.1.170: a huge picture goes into a mapped surface or a caller BO that holds it; never into the view nor the private target + copy
 if(kind==1&&hugeS&&!sys&&!direct){o.reason=uint32_t(Code::Argument);return false;}
 if(bsSys){rr.bitstream=bsMc[idx];amdgpu::sysmem_wmb();}   // REVIEW 940: the decoder reads the snapshot through GART
 // REVIEW 943 / 0.1.179: the CPU copy out of the private target requires both confirmed OUT_CPU contract and BAR0 residency.
 if(kind==1&&!sys&&!direct&&(!(sessionOutMask[idx]&N48V_OPENED_OUT_CPU)||rr.output<dev.vramMcBase||!span(rr.output-dev.vramMcBase,l.output,dev.bar0Size))){o.reason=uint32_t(Code::Argument);return false;}
 if(sys)rr.output=(surf&&surfMc)?surfMc+surfAddr/* 0.1.2: its own range */:sysMc[idx]+(surf?surfAddr:0u);   // 0.1.0
 else if(direct)rr.output=t.outputMc+d->output_offset;
 lastOutputFlags=(sys?48u:direct?16u:0u)|(surf&&sys?N48V_FLAG_SURFACE:0u);   // 0.0.999
 const unsigned len=n48vcn46::ib(rr,kind==1,scratch,kind==1&&vp9(s.config)?Vp9Probs:kind==1&&av1(s.config)?Av1Probs/* 0.1.91 */:0u,kind==1&&hevc(s.config)?HevcIts:0u);uint32_t value=0;   // REVIEW 939, 941
 if(!put(dev,idx,5,0,scratch,256)||!put(dev,idx,5,0x800,&value,4)||!flush(&b))return false;
 value=amdgpu::RBAR0_32(dev,rr.control-dev.vramMcBase+0x800);decDiag.seen=value;if(value)return false;
 const uint32_t seq=++sequence;decDiag.stage=3;decDiag.seq=seq;
 n48vcn::ibPacket(scratch,0,rr.control,len,rr.control+0x800,seq);
 // One in flight; prior fence means the previous ring packet has retired.
 // Hardware read/write pointers wrap at the 1024-dword ring size.
 if(!words(&b,rr.ring+uint64_t(wptr)*4,scratch,64)||!flush(&b))return false;
 wptr=(wptr+64)&1023;uint32_t reg=0;decDiag.stage=4;
// VCN50-BEGIN
 if(!n48vcn50::flightBegin())return false;
 struct Flight50 {~Flight50(){n48vcn50::flightEnd();}}flight50;
// VCN50-END
 window.submitted=true;   // review 999 #1: from here the decoder may run
 if(!n48vcn::registerAddress(resource.bases[regUVD_RB_WPTR_BASE_IDX],regUVD_RB_WPTR,resource.mmioBytes,reg)||!write(&b,reg,wptr))return false;
 decDiag.stage=5;
// VCN50-BEGIN
 // VCN50 flight is armed below before WPTR; its destructor retires the CPU poll.
// VCN50-END
 uint32_t waited=0;
 if(!fenceWait(b,rr.control-dev.vramMcBase+0x800,seq,decDiag.seen,waited)){decDiag.waited=waited;return false;}   // 0.1.174
 decDiag.waited=waited;
 decDiag.stage=6;
// VCN50-BEGIN
 n48vcn50::flightEnd();
 if(n48vcn50::requested())return false;
// VCN50-END
 o.firmware_fence=seq;o.wait_us=waited;window.fenced=true;   // review 999 #1: the decoder is done with the target
 if(!status46(&b,o.status))return false;
 decDiag.stage=7;
 if(kind==1&&(direct||sys)){if(!flush(&b))return false;completed(s,*d);o.fence=d->fence;}   // REVIEW 927: already in the caller's BO; REVIEW 936: or in the system-memory picture
 else if(kind==1){
  // Copy visible samples only, row by row. No target address reaches firmware.
  for(unsigned plane=0;plane<2;++plane)for(unsigned y=0;y<(plane?s.config.height/2:s.config.height);++y){
// VCN50-BEGIN
   if(n48vcn50::requested())return false; // fence retired; stop the CPU copy before its next row
// VCN50-END
   const uint64_t from=rr.output-dev.vramMcBase+(plane?l.chroma:0)+uint64_t(y)*l.pitch;
   auto*p=reinterpret_cast<uint8_t*>(scratch);
   // REVIEW 942: a row is rowBytes() long (twice the width for P010) and may exceed the 4096-byte scratch: in pieces.
   for(uint32_t at=0,row=rowBytes(s.config);at<row;at+=4096){
    const uint32_t n=row-at<4096?row-at:4096;
    apertureRead(dev.bar0+from+at,p,n);
    if(!t.write(t.ctx,d->output_offset+(plane?d->output_chroma_offset:0)+uint64_t(y)*d->output_pitch+at,p,n))return false;
   }
  }
  if(!flush(&b))return false;
  completed(s,*d);o.fence=d->fence;
 }
 o.elapsed_us=time46(nullptr)-start;decDiag.stage=9;return true;
}
static bool job(amdgpu::BringupContext&ctx,Session&s,unsigned idx,int kind,const n48v_decode*d,const Transfer&t,n48v_reply&o,n48vcnrt::Report&r){
 using namespace n48vcnrt;
 const uint64_t start=time46(nullptr);
 decDiag={};decDiag.kind=kind;decDiag.afterReplay=decAfterReplay;
 const bool ok=jobRun(ctx,s,idx,kind,d,t,o,r);
 decDiag.ok=ok;decDiag.fresh=true;decDiag.wptr=wptr;decDiag.us=uint32_t(time46(nullptr)-start);
 if(ok){if(kind==1){++decOkSinceRing;++decOkBoot;}}
 // A job that failed in flight: the registers as they stand (the block is still powered: the stop comes after this), unless the
 // runtime asked for the emergency way down meanwhile. A refused picture (reason Argument) is not a failure of the decoder.
 else if(o.reason==uint32_t(Code::Argument))decDiag.fresh=false;
 else if(decDiag.stage>=5u&&decDiag.stage<7u&&!n48vcn50::requested()){Backend b{*ctx.dev,ctx.psp,r};(void)status46(&b,decDiag.status);}
 return ok;
}
// REVIEW 955-BEGIN: hardware encode. One job = one firmware task in its own IB (arena 0, 16 KiB) with its own fence:
// kind 0 session start, 1 one picture, 2 session close, 3 rate control (re)start. The input picture is the session's
// system-memory buffer (the caller's view, bound into GART), the firmware writes the bitstream into the slot's private
// system buffer (GART) and its feedback words into the control arena; the kernel copies the frame to the view's tail.
// A picture the firmware answers without a usable frame is NOT a service fault: reason Argument, the session lives.
static uint32_t encIb[EncIbWords]={},encTask=0,encFeedback[EncFeedbackWords]={},encSoft=0,encSoftLogged=0;
// REVIEW 956: what the last encoder job did, for one log line written AFTER the PSP is released (encReport()).
// stage: 1 preconditions, 2 IB built, 3 IB + cleared fence in memory, 4 ring packet written, 5 WPTR written (in flight),
// 6 fence seen, 7 status registers read, 8 feedback words read, 9 done.
static struct EncDiag {int kind;uint32_t stage,words,task,seq,seen,waited,us,status[4],wptr,bytes;bool ok,fresh;} encDiag={};
static uint32_t encDiagOk=0,encDiagBad=0;
static void encReport(){
 if(!encDiag.fresh)return;encDiag.fresh=false;
 if(encDiag.ok){if(encDiagOk>=16u)return;++encDiagOk;}else{if(encDiagBad>=32u)return;++encDiagBad;}
 AMDGPU_LOG("vcnrt","encoder job %s: kind %d stage %u, %u words, task %u, fence %u seen %u after %u us (%u us in all), %u bytes",
  encDiag.ok?"ok":"FAILED",encDiag.kind,encDiag.stage,encDiag.words,encDiag.task,encDiag.seq,encDiag.seen,encDiag.waited,encDiag.us,encDiag.bytes);
 AMDGPU_LOG("vcnrt","encoder job registers: UVD_STATUS %x POWER_STATUS %x VCPU_CNTL %x RB_RPTR %u, wptr %u; feedback %x %x %x %x %x %x %x %x %x",
  encDiag.status[0],encDiag.status[1],encDiag.status[2],encDiag.status[3],encDiag.wptr,
  encFeedback[0],encFeedback[1],encFeedback[2],encFeedback[3],encFeedback[4],encFeedback[5],encFeedback[6],encFeedback[7],encFeedback[8]);
}
static bool encJobRun(amdgpu::BringupContext&ctx,Session&s,unsigned idx,int kind,const n48v_encode*e,n48v_reply&o,n48vcnrt::Report&r){
 using namespace n48vcnrt;
 Backend b{*ctx.dev,ctx.psp,r};auto&dev=b.dev;const auto l=layout(s.config);
 const uint64_t start=time46(nullptr);
 if(!running||sequence==UINT32_MAX||!sysMc[idx]||!bsMc[idx]||!sysMem[idx].cpu||!bsMem[idx].cpu||(kind!=0&&kind!=2&&!e))return false;
 encDiag.stage=1;
 const auto&ib=arena[idx][0];const auto&control=arena[idx][5];
 if(ib.size<EncIbBytes||control.size<4096||control.gpu_va<dev.vramMcBase||!span(control.gpu_va-dev.vramMcBase,control.size,dev.bar0Size))return false;
 const EncAddr a{arena[idx][2].gpu_va,sysMc[idx],arena[idx][3].gpu_va,bsMc[idx],control.gpu_va+EncFeedback};
 const uint32_t task=++encTask;
 const unsigned len=kind==0?encCreateIb(s.config,a,task,encIb,EncIbWords):kind==2?encDestroyIb(a,task,encIb,EncIbWords):
   kind==3?encRateIb(*e,a,task,encIb,EncIbWords):encEncodeIb(s.config,*e,a,s.encRecon^1u,task,encIb,EncIbWords);
 if(!len||len*4u>EncIbBytes)return false;
 encDiag.stage=2;encDiag.words=len;encDiag.task=task;
 uint32_t value=0;
 if(!put(dev,idx,0,0,encIb,len*4u)||!put(dev,idx,5,0x800,&value,4))return false;
 if(kind==1){for(auto&v:encFeedback)v=0;if(!put(dev,idx,5,EncFeedback,encFeedback,sizeof encFeedback))return false;amdgpu::sysmem_wmb();}
 if(!flush(&b))return false;
 value=amdgpu::RBAR0_32(dev,control.gpu_va-dev.vramMcBase+0x800);encDiag.seen=value;if(value)return false;
 encDiag.stage=3;
 const uint32_t seq=++sequence;encDiag.seq=seq;
 n48vcn::ibPacket(scratch,0,ib.gpu_va,len,control.gpu_va+0x800,seq);
 if(!words(&b,resource.ring+uint64_t(wptr)*4,scratch,64)||!flush(&b))return false;
 wptr=(wptr+64)&1023;uint32_t reg=0;
 encDiag.stage=4;
// VCN50-BEGIN
 if(!n48vcn50::flightBegin())return false;
 struct Flight50 {~Flight50(){n48vcn50::flightEnd();}}flight50;
// VCN50-END
 if(!n48vcn::registerAddress(resource.bases[regUVD_RB_WPTR_BASE_IDX],regUVD_RB_WPTR,resource.mmioBytes,reg)||!write(&b,reg,wptr))return false;
 encDiag.stage=5;
 uint32_t waited=0;
 if(!fenceWait(b,control.gpu_va-dev.vramMcBase+0x800,seq,encDiag.seen,waited)){encDiag.waited=waited;return false;}   // 0.1.174
 encDiag.waited=waited;
 encDiag.stage=6;
// VCN50-BEGIN
 n48vcn50::flightEnd();
 if(n48vcn50::requested())return false;
// VCN50-END
 o.firmware_fence=seq;o.wait_us+=waited;
 if(!status46(&b,o.status))return false;
 encDiag.stage=7;
 if(kind==1){
  if(!flush(&b))return false;
  const uint64_t at=control.gpu_va-dev.vramMcBase+EncFeedback;
  for(unsigned i=0;i<EncFeedbackWords;++i)encFeedback[i]=amdgpu::RBAR0_32(dev,at+4u*i);
  encDiag.stage=8;
  // Mesa radv_query.c: word 1 = the firmware produced a frame, word 5 = its offset in the buffer, words 6 - 8 = its bytes.
  const uint32_t bytes=encFeedback[6]-encFeedback[8],offset=encFeedback[5];
  if(!encFeedback[1]||encFeedback[6]<encFeedback[8]||!bytes||bytes>N48V_ENC_MAX_OUTPUT||offset>N48V_ENC_MAX_OUTPUT-bytes){
   ++encSoft;encodeFailed(s,*e);o.reason=uint32_t(Code::Argument);return false;
  }
  memcpy(static_cast<uint8_t*>(sysMem[idx].cpu)+inOffset(l),static_cast<const uint8_t*>(bsMem[idx].cpu)+offset,bytes);
  encodeCompleted(s,*e,bytes);o.fence=e->fence;encDiag.bytes=bytes;
 }
 encDiag.stage=9;
 o.elapsed_us=time46(nullptr)-start;return true;
}
static bool encJob(amdgpu::BringupContext&ctx,Session&s,unsigned idx,int kind,const n48v_encode*e,n48v_reply&o,n48vcnrt::Report&r){
 using namespace n48vcnrt;
 const uint64_t start=time46(nullptr);
 encDiag={};encDiag.kind=kind;
 if(kind!=1)for(auto&v:encFeedback)v=0;
 const bool ok=encJobRun(ctx,s,idx,kind,e,o,r);
 encDiag.ok=ok;encDiag.fresh=true;encDiag.wptr=wptr;encDiag.us=uint32_t(time46(nullptr)-start);
 if(ok)for(unsigned i=0;i<4;++i)encDiag.status[i]=o.status[i];
 // A job that failed in flight: the registers as they stand (the block is still powered: the stop comes after this),
 // unless the runtime asked for the emergency way down meanwhile.
 else if(encDiag.stage>=5u&&encDiag.stage<7u&&!n48vcn50::requested()){Backend b{*ctx.dev,ctx.psp,r};(void)status46(&b,encDiag.status);}
 return ok;
}
// REVIEW 955-END
static void fill(const Session*s,n48v_reply&o){
 o.version=1;o.active_sessions=active();
 if(!s)return;const auto l=layout(s->config);o.handle=s->handle;o.width=s->config.width;o.height=s->config.height;
 o.pitch=l.pitch;o.chroma_offset=l.chroma;o.output_bytes=l.enc?s->encBytes/* REVIEW 955: the last frame (CREATE: the largest one) */:l.output;o.fence=s->lastFence;
 const uint64_t view=s->live?sysUser(unsigned(s-sessions.s)):0;o.reserved[0]=uint32_t(view);o.reserved[1]=uint32_t(view>>32);   // REVIEW 936
}
// 0.1.171: the live sessions as one line (published as Navi48,VCNSessions by the user client; read with ioreg, no sudo): per slot its
// codec, size, profile, whether it has the view, and the owner's low bits; then the CREATEs refused because all slots were live.
static char gTable[1024]={};static uint32_t gFullRefusals=0;
static void tableSay(){
 char t[sizeof gTable];int n=snprintf(t,sizeof t,"%u of %u live, %u refused full:",active(),kDecodeSlots,gFullRefusals);
 for(unsigned i=0;i<kDecodeSlots&&n>0&&size_t(n)<sizeof t;++i){const auto&v=sessions.s[i];if(!v.live)continue;
  n+=snprintf(t+n,sizeof t-size_t(n)," [%u %s %ux%u p%u %s o%04x]",i,enc(v.config)?"enc":v.config.codec==N48V_CODEC_HEVC?"hevc":
   v.config.codec==N48V_CODEC_VP9?"vp9":v.config.codec==N48V_CODEC_AV1?"av1":"h264",unsigned(v.config.width),unsigned(v.config.height),
   unsigned(v.config.profile),sysMap[i]?"view":"bo",unsigned(v.owner&0xffffu));}
 t[sizeof t-1]=0;memcpy(gTable,t,sizeof t);
}
const char*sessionTable(){return gTable;}
void slotsFull(const n48v_create&c){
 ++gFullRefusals;tableSay();
 static uint32_t said=0;if(said++>=24)return;
 AMDGPU_LOG("vcnrt","create refused (all %u session slots live): codec %u %ux%u; %s",kDecodeSlots,unsigned(c.codec),unsigned(c.width),unsigned(c.height),gTable);
}
static void freeSession(amdgpu::BringupContext&ctx,unsigned idx){
 sysUnmap(idx);   // REVIEW 936
 release(ctx,arena[idx]);
 allocatedBytes=allocatedBytes>=totalOf[idx]?allocatedBytes-totalOf[idx]:0ull;
 allocatedVisible=allocatedVisible>=visibleOf[idx]?allocatedVisible-visibleOf[idx]:0ull;
 totalOf[idx]=0;visibleOf[idx]=0;sessionOutMask[idx]=0;sessions.s[idx]={};
 replay[idx]=false;lost[idx]=false;   // VCNYIELD
 tableSay();   // 0.1.171
}
static void markSessionsAfterSoftStop(unsigned failedIdx,bool failedFreed){
 for(unsigned i=0;i<kDecodeSlots;++i){
  auto&sess=sessions.s[i];
  if(!sess.live)continue;
  if(i==failedIdx&&failedFreed)continue;
  lost[i]=true;replay[i]=false;
 }
}
static bool destroy(amdgpu::BringupContext&ctx,Session&s,unsigned idx,n48v_reply&o,n48vcnrt::Report&r){
 Transfer t{};
 if(!(enc(s.config)?encJob(ctx,s,idx,2,nullptr,o,r)/* REVIEW 955 */:job(ctx,s,idx,2,nullptr,t,o,r)))return false;
 s.live=false;
 // Allocator never nests inside PSP ownership. The caller frees after release.
 return true;
}
// VCNYIELD-BEGIN
bool replayPending(){for(unsigned i=0;i<kDecodeSlots;++i)if(replay[i]&&sessions.s[i].live)return true;return false;}
// The caller holds the runtime (busy) and the VCN is powered: one bounded ring stop with sessions open. A proven stop means the
// firmware holds nothing of any session any more; their VRAM (references, recon, arenas, contexts) stays where it is.
bool yieldStop(amdgpu::BringupContext&ctx){
 if(uncertain)return false;
 if(!running)return true;
 if(!n48psp::acquire(true))return false;
 n48vcnrt::Report r{};
 const bool ok=stop(ctx,r);
 n48psp::release();
 if(!ok)return false;   // stop() left uncertain set: the ordinary quarantine path takes it from here
 unsigned dec=0,gone=0;
 for(unsigned i=0;i<kDecodeSlots;++i){auto&s=sessions.s[i];if(!s.live)continue;
  if(enc(s.config)){lost[i]=true;++gone;}   // v3: parked, not freed (the application's view stays mapped until its DESTROY)
  else{replay[i]=true;++dec;}}
 AMDGPU_LOG("vcnrt","yield: ring stopped for a display change: %u decoder session(s) kept for a replay, %u encoder session(s) ended (their next ENCODE fails)",dec,gone);
 return true;
}
// The ring start of the first CREATE, for a replay after a yield (the VCN has just been powered up again by the service call).
// v3: the caller ran resources() BEFORE the PSP acquire (allocator never inside PSP ownership, as in CREATE).
// 10 Dec (0.1.145): a restart under kept decoder sessions keeps the firmware's context and sends no CREATE again (see prepare()).
// false = the 0.1.144 way (context cleared, CREATE replayed), which hung the first picture on the card; kept for a comparison build.
static constexpr bool replayKeep(){return true;}
static n48vcnrt::Code ringRestart(amdgpu::BringupContext&ctx,const uint8_t*disc,size_t discBytes,n48vcnrt::Report&r){
 using namespace n48vcnrt;
 Code rc=prepare(ctx,disc,discBytes,r,replayKeep());   // 10 Dec: the firmware's context stays (see prepare())
 if(rc!=Code::Ok)return rc;
 Backend b{*ctx.dev,ctx.psp,r};auto io=ringIO(b);
 resource.ibArea=0;resource.keepRunning=true;resource.stopOnly=false;
 r.test.ring=n48vcn::startDpgAndTest(resource,io);resource.keepRunning=false;
 running=r.test.ring.error==n48vcn::RingError::Ok&&!r.test.ring.stopped;wptr=r.test.ring.wptr;
 decOkSinceRing=0;decAfterReplay=true;   // 10 Dec: for the failure line of a decoder job
 return running?Code::Ok:Code::RingFailed;
}
// VCNYIELD-END
// A refused CREATE says why (first 24 of a boot); before, only "resources-retained-failure" reached the log.
static void refusedSay(const char*why,const n48v_create&c,const Layout&l,unsigned idx){
 static uint32_t said=0;if(said++>=24)return;
 AMDGPU_LOG("vcnrt","create refused (%s): codec %u %ux%u, needs %llu KiB (%llu KiB CPU-visible); live sessions %u, allocated %llu KiB (%llu KiB visible); slot %d window %s tried %s",
  why,unsigned(c.codec),unsigned(c.width),unsigned(c.height),(unsigned long long)(bytes(l)>>10),(unsigned long long)(visibleBytes(l)>>10),active(),
  (unsigned long long)(allocatedBytes>>10),(unsigned long long)(allocatedVisible>>10),idx==~0u?-1:int(idx),
  idx<kDecodeSlots&&sysMc[idx]?"bound":"none",idx<kDecodeSlots&&sysTried[idx]?"yes":"no");
}
n48vcnrt::Code backend(amdgpu::BringupContext&ctx,const uint8_t*disc,size_t discBytes,uint64_t owner,uint32_t op,const void*in,uint64_t handle,const Transfer&t,n48v_reply&o){
 using namespace n48vcnrt;Report r{};Session*s=nullptr;
 if(op==N48V_STATUS){s=handle?sessions.find(owner,uint32_t(handle)):nullptr;if(handle&&!s)return Code::Argument;fill(s,o);return Code::Ok;}
 if(n48psp::poisoned())uncertain=true;
 if(uncertain)return Code::Quarantined;
 if(op==N48V_CREATE){
  const auto&c=*static_cast<const n48v_create*>(in);const auto l=layout(c);
  if(!createValid(c))return Code::Argument;
  if(!admits(active(),allocatedBytes,allocatedVisible,l,false)){refusedSay("budget",c,l,~0u);return Code::Resources;}   // deterministic pre-slot budget check
  s=sessions.claim(owner,c);if(!s){refusedSay("no free session slot",c,l,~0u);return Code::Resources;}const unsigned idx=unsigned(s-sessions.s);
  totalOf[idx]=0;visibleOf[idx]=0;sessionOutMask[idx]=0;
  // 0.1.179: bind/map the slot's system-memory view BEFORE allocate() so arena 4 only uses high VRAM when system/direct output is verified.
  sysOpen(ctx,idx,l);
  if(!l.enc&&sysMc[idx])arenaReserve(ctx);   // Once; needs the slot's own windows bound first (they come out of the same bump GART)
  // REVIEW 955: an encoder has no other path: the picture comes from the view and the frame goes to the GART bitstream buffer.
  if(l.enc&&(!sysMap[idx]||!sysMc[idx]||!bsMc[idx])){refusedSay("encoder: no system-memory window",c,l,idx);freeSession(ctx,idx);return Code::Resources;}
  // AV1 has no other path either: its frame record and tile data come through the writable view.
  if(av1(c)&&(!sysMap[idx]||!sysMc[idx]||!sysMem[idx].cpu)){refusedSay("AV1: no system-memory window",c,l,idx);freeSession(ctx,idx);return Code::Resources;}
  // 0.1.171: nor a huge decoder (its bitstream tail is in the view); without one it would get a session the caller then refuses.
  if(huge(c)&&(!sysMap[idx]||!sysMc[idx]||!bsMc[idx])){refusedSay("over 4096x2304: no system-memory window",c,l,idx);freeSession(ctx,idx);return Code::Resources;}
  const bool sysViewReady=l.enc?(sysMap[idx]&&sysMc[idx]&&bsMc[idx]&&sysMem[idx].cpu):
   (sysMap[idx]&&sysMc[idx]&&sysMem[idx].cpu&&!sysBroken[idx]&&(uint64_t(l.output)<=SysBytes||huge(c)));
  const bool reqVis4=requireVisibleArena4(c,l,sysViewReady);
  if(!admits(active()-1u,allocatedBytes,allocatedVisible,l,reqVis4)){refusedSay("visible budget",c,l,idx);freeSession(ctx,idx);return Code::Resources;}
  int badArena=kArenaPlaced;
  auto rc=allocate(ctx,l,reqVis4,arena[idx],&badArena);
  if(rc!=Code::Ok){freeSession(ctx,idx);return rc;}
  // What this session really took from the CPU-visible pool (the references too when the device-only pool had no
  // room); over the visible budget = refused, nothing kept.
  bool arena4Vis=false;
  {uint64_t vis=0;for(unsigned a=0;a<6;++a){const auto&m=arena[idx][a];
    const bool inBar=m.size&&m.gpu_va>=ctx.dev->vramMcBase&&span(m.gpu_va-ctx.dev->vramMcBase,m.size,ctx.dev->bar0Size);
    if(inBar){vis+=m.size;if(a==4u)arena4Vis=true;}}
   if(vis>VisibleBudget||allocatedVisible>VisibleBudget-vis){refusedSay("visible budget after allocation",c,l,idx);freeSession(ctx,idx);return Code::Resources;}
   const uint64_t tot=bytes(l);
   visibleOf[idx]=vis;allocatedVisible+=vis;
   totalOf[idx]=tot;allocatedBytes+=tot;}
  sessionOutMask[idx]=openedOutMask(c,l,arena4Vis,sysViewReady);
  if(!(sessionOutMask[idx]&N48V_OPENED_OUT_MASK)){refusedSay("no confirmed output path",c,l,idx);freeSession(ctx,idx);return Code::Resources;}
  rc=resources(ctx,r);
  if(rc!=Code::Ok){freeSession(ctx,idx);return rc;}
  if(!n48psp::acquire(true)){freeSession(ctx,idx);return Code::PspBusy;}
  if(!running){
   rc=prepare(ctx,disc,discBytes,r);
   if(rc==Code::Ok){Backend b{*ctx.dev,ctx.psp,r};auto io=ringIO(b);
    resource.ibArea=0;resource.keepRunning=true;resource.stopOnly=false;
    r.test.ring=n48vcn::startDpgAndTest(resource,io);resource.keepRunning=false;
    running=r.test.ring.error==n48vcn::RingError::Ok&&!r.test.ring.stopped;wptr=r.test.ring.wptr;
    if(!running)rc=Code::RingFailed;
   }
  }
  // Clear private firmware areas before first CREATE, including opaque DPB.
  // REVIEW 940: not the bitstream arena (every DECODE writes whole zero-padded pages up to the size the firmware is told) and
  // not reference storage that lives in the device-only pool (no CPU path; a reference always names a slot a DECODE of this
  // session has written, pictureValid): the creation of a session no longer pushes tens of megabytes through BAR0.
  if(rc==Code::Ok)for(unsigned a=0;a<6;++a){
   const auto&m=arena[idx][a];
   if(a==1||m.gpu_va<ctx.dev->vramMcBase||!span(m.gpu_va-ctx.dev->vramMcBase,m.size,ctx.dev->bar0Size))continue;
   for(uint64_t at=0;at<arena[idx][a].size;at+=4096)
// VCN50-BEGIN
  {if(n48vcn50::requested()){rc=Code::Quarantined;break;}
// VCN50-END
   if(!put(*ctx.dev,idx,a,uint32_t(at),zero,4096))rc=Code::Resources;
// VCN50-BEGIN
  }
// VCN50-END
  }   // REVIEW 940
  // REVIEW 939: a VP9 hardware context starts with the default probability table (Mesa vcn_init_session_buf).
  if(rc==Code::Ok&&vp9(c)){vp9Defaults(scratch);if(!put(*ctx.dev,idx,2,n48vcn46::SwContext,scratch,4096))rc=Code::Resources;}
  // An AV1 hardware context starts with Mesa's four default frame contexts (ac_vcn_av1_init_probs, VER_2), one per
  // coefficient q-context, Av1Frame bytes apart; written in 4 KiB pieces.
  if(rc==Code::Ok&&av1(c))for(unsigned i=0;i<4u&&rc==Code::Ok;++i){
   av1Defaults(i,av1Buf);
   for(uint32_t at=0;at<Av1Frame;at+=4096)if(!put(*ctx.dev,idx,2,n48vcn46::SwContext+i*Av1Frame+at,av1Buf+at,4096)){rc=Code::Resources;break;}
  }
  if(rc==Code::Ok&&!(l.enc?encJob(ctx,*s,idx,0,nullptr,o,r)/* REVIEW 955 */:job(ctx,*s,idx,0,nullptr,t,o,r)))rc=Code::DecodeFailed;
  if(rc==Code::Ok&&l.enc)s->encBytes=N48V_ENC_MAX_OUTPUT;   // REVIEW 955: CREATE reply: the largest frame
  // REVIEW 956: an encoder session start that failed while it is the ONLY session, and a ring stop that is PROVEN afterwards
  // (the firmware took everything it was given and stopped): nothing of this session is known to a running firmware any
  // more. The session is freed and the service stays usable (no quarantine); every other case as before.
  if(rc!=Code::Ok){
   const bool hadRing=running;
   const bool stopped=stop(ctx,r);   // one bounded stop, as before
   if(!l.enc)decStop=stopped?1u:2u;
   // local vcn-recover: what the failed ring start saw (it was a bare "reply-unavailable" in the bridge before).
   if(rc==Code::RingFailed)
    AMDGPU_LOG("vcnrt","ring start FAILED at CREATE: error %u, waited %u us, rptr %x->%x wptr %x, bootReady %u, power start/test/stop %x/%x/%x, status %x, stop rptr %x, stop %s",
     unsigned(r.test.ring.error),r.test.ring.waitedUs,r.test.ring.rptrBefore,r.test.ring.rptrAfter,r.test.ring.wptr,unsigned(r.test.ring.bootReady),
     r.test.ring.powerAfterStart,r.test.ring.powerAfterTest,r.test.ring.powerAfterStop,r.test.ring.statusAfterTest,r.test.ring.stopRptr,r.test.ring.stopped?"proven":"NOT proven");
   // local vcn-recover: a decoder's FIRST ring start that failed, with the hardware stop of that start proven (startDpgAndTest
   // runs the stop sequence after every failed start and reports it in stopped), while this is the only session: no firmware
   // ever ran anything of any session. Free it, keep the service, power the VCN down so the next CREATE starts cold (as
   // amdgpu does after a failed ring test) instead of quarantining video until reboot. Shares the bounded recovery budget.
   // A ring test that timed out with the read pointer never moved (also not by the stop) is proven idle the other way: the
   // firmware never fetched a dword, so nothing it was given can be in flight; the stop's rptr==wptr wait can never pass then
   // (seen 19 Dec on the RX 9060 XT: error 7, rptr 0->0, stop rptr 0, "stop NOT proven").
   const bool neverFetched=r.test.ring.error==n48vcn::RingError::RingTimeout&&r.test.ring.bootReady&&
    r.test.ring.rptrAfter==r.test.ring.rptrBefore&&r.test.ring.stopRptr==r.test.ring.rptrBefore;
   const bool ringRecoverable=rc==Code::RingFailed&&!l.enc&&active()==1u&&!hadRing&&!running&&(r.test.ring.stopped||neverFetched)&&
    can_soft_recover(true,uncertain,n48vcn50::requested(),n48psp::poisoned(),softRecoveries);
   const bool recoverable=ringRecoverable||(rc==Code::DecodeFailed&&active()==1u&&hadRing&&
    can_soft_recover(stopped,uncertain,n48vcn50::requested(),n48psp::poisoned(),softRecoveries));
   if(recoverable){
    ++softRecoveries;powerCycle=true;
    n48psp::release();if(l.enc)encReport();else decReport();
    AMDGPU_LOG("vcnrt","%s: session start failed, the ring stop is proven: session freed, service kept (%u/%u recoveries)",
     l.enc?"encoder":"decoder",softRecoveries,kMaxSoftRecoveries);
    freeSession(ctx,idx);fill(nullptr,o);lastOutputFlags=0;return rc;
   }
   s->uncertain=true;uncertain=true;
  }
  if(rc==Code::Ok){
   if(l.enc)lastOutputFlags=N48V_FLAG_SYSTEM_INPUT|(l.output>N48V_IN_OFFSET?N48V_FLAG_BIG_VIEW:0u)|sessionOutMask[idx];
   else lastOutputFlags=(sysMap[idx]?(N48V_FLAG_SYSTEM_INPUT|N48V_FLAG_SMALL_OUTPUT_BO|N48V_FLAG_SURFACE/* 0.0.999 */|N48V_FLAG_SURFACE_ANY/* 0.1.0 */|N48V_FLAG_SURFACE_CACHE/* 0.1.1 */|(huge(s->config)?N48V_FLAG_HUGE/* 0.1.170 */:0u)|(l.output>N48V_IN_OFFSET?N48V_FLAG_BIG_VIEW:0u)):0u)|sessionOutMask[idx];
  }else lastOutputFlags=0u;
  n48psp::release();fill(s,o);if(l.enc)encReport();else decReport();   // REVIEW 956; 10 Dec: the decoder's failure line
  tableSay();   // 0.1.171
  return rc;
 }
 s=sessions.find(owner,uint32_t(handle));if(!s)return Code::Argument;
 const unsigned idx=unsigned(s-sessions.s);
 // VCNYIELD-BEGIN: a decoder session the ring was stopped under (yieldStop). DESTROY before any replay: nothing of it is in a
 // running firmware, so it is freed without a firmware message. DECODE: restart the ring if needed (the service call powered the
 // VCN up), replay the session's CREATE message (its contexts and references are still in VRAM), then decode as usual.
 // v3: DESTROY frees a parked session whether a ring runs or not (a ring started since then never knew it: a firmware DESTROY
 // would name a session it does not have); a lost session answers Closing to everything else.
 if(lost[idx]){
  if(op==N48V_DESTROY){s->live=false;fill(s,o);freeSession(ctx,idx);return Code::Ok;}
  fill(s,o);return Code::Closing;
 }
 if(replay[idx]){
  if(op==N48V_DESTROY){s->live=false;fill(s,o);freeSession(ctx,idx);return Code::Ok;}
  if(op==N48V_DECODE){
   if(!running){const Code rr=resources(ctx,r);if(rr!=Code::Ok){fill(s,o);return rr;}}   // v3: before the PSP acquire
   if(!n48psp::acquire(true))return Code::PspBusy;
   Code rc=running?Code::Ok:ringRestart(ctx,disc,discBytes,r);
   // 10 Dec: with the firmware's context kept the session is still in it: no CREATE message.
   const bool keep=replayKeep();
   if(rc==Code::Ok&&!keep&&!job(ctx,*s,idx,0,nullptr,t,o,r))rc=Code::DecodeFailed;
   if(rc!=Code::Ok){
    AMDGPU_LOG("vcnrt","yield: replay of decoder session %u FAILED (code %u)",idx,uint32_t(rc));
    s->uncertain=true;uncertain=true;decStop=stop(ctx,r)?1u:2u;n48psp::release();decReport();fill(s,o);return rc;
   }
   n48psp::release();replay[idx]=false;
   AMDGPU_LOG("vcnrt","yield: decoder session %u %s after a display change",idx,keep?"goes on in the kept firmware context (no CREATE message)":"replayed");
  }
 }
 // VCNYIELD-END
 // REVIEW 940: a frame in the view is bounded by the view's bitstream tail, not by the bitstream BO.
 // REVIEW 943: the output BO's size matters only when a picture can end up in it: not when the caller asks for the
 // system-memory picture and this session has one (job() then never takes the BO paths).
 // REVIEW 955-BEGIN: an encoder session takes ENCODE (and DESTROY), a decoder session never does.
 if(op==N48V_ENCODE){
  const auto&e=*static_cast<const n48v_encode*>(in);
  if(!enc(s->config)||!encodeValid(*s,e))return Code::Argument;
  if(!n48psp::acquire(true))return Code::PspBusy;
  const uint32_t softBefore=encSoft;
  bool ok=!(e.flags&N48V_ENC_RATE)||encJob(ctx,*s,idx,3,&e,o,r);
  if(ok)ok=encJob(ctx,*s,idx,1,&e,o,r);
  if(!ok&&o.reason==uint32_t(Code::Argument)){
   n48psp::release();encReport();   // REVIEW 956
   if(encSoft!=softBefore&&encSoftLogged<16u){++encSoftLogged;
    AMDGPU_LOG("vcnrt","encoder: the firmware returned no frame (picture refused, session kept; %u so far): feedback %x %x %x %x %x %x %x %x %x",encSoft,
     encFeedback[0],encFeedback[1],encFeedback[2],encFeedback[3],encFeedback[4],encFeedback[5],encFeedback[6],encFeedback[7],encFeedback[8]);}
   return Code::Argument;
  }
  if(!ok){
   const bool stopped=stop(ctx,r);
   if(can_soft_recover(stopped,uncertain,n48vcn50::requested(),n48psp::poisoned(),softRecoveries)){
    ++softRecoveries;markSessionsAfterSoftStop(idx,false);
    AMDGPU_LOG("vcnrt","encoder: job failed, the ring stop is proven: session %u parked, service kept (%u/%u recoveries)",
     idx,softRecoveries,kMaxSoftRecoveries);
   }else{s->uncertain=true;uncertain=true;}
  }
  n48psp::release();fill(s,o);lastOutputFlags=0;encReport();   // REVIEW 956
  return ok?Code::Ok:Code::DecodeFailed;
 }
 if(enc(s->config)&&op==N48V_DECODE)return Code::Argument;
 // REVIEW 955-END
 const bool sysOut=op==N48V_DECODE&&(static_cast<const n48v_decode*>(in)->reserved&1u)&&sysMc[idx]&&sysMap[idx]&&!sysBroken[idx]/* review 999 #1 */&&
   (layout(s->config).output<=SysBytes||(huge(s->config)&&(static_cast<const n48v_decode*>(in)->reserved&4u)));   // 0.1.170: huge = surface only
 if(op==N48V_DECODE&&(static_cast<const n48v_decode*>(in)->reserved&4u)&&(!sysOut||sysBroken[idx]))return Code::Argument;   // review 999 #4
 if(op==N48V_DECODE&&!pictureValid(*s,*static_cast<const n48v_decode*>(in),(static_cast<const n48v_decode*>(in)->reserved&2u)?InBytes:t.inputBytes,sysOut?~0ull:t.outputBytes))return Code::Argument;
 if(!n48psp::acquire(true))return Code::PspBusy;
 bool ok=op==N48V_DECODE?job(ctx,*s,idx,1,static_cast<const n48v_decode*>(in),t,o,r):destroy(ctx,*s,idx,o,r);
 if(!ok&&o.reason==uint32_t(Code::Argument)){n48psp::release();return Code::Argument;}
 bool softDestroy=false;
 if(!ok){
  const bool stopped=stop(ctx,r);
  if(!enc(s->config))decStop=stopped?1u:2u;
  if(op==N48V_DECODE&&t.surf&&surf_recoverable_after_stop(stopped,t.surf->windowFailed,n48vcn50::requested())){
   t.surf->unsafe=false;t.surf->retire=true;
  }
  if(can_soft_recover(stopped,uncertain,n48vcn50::requested(),n48psp::poisoned(),softRecoveries)){
   ++softRecoveries;
   if(op==N48V_DESTROY){
    s->live=false;softDestroy=true;markSessionsAfterSoftStop(idx,true);
    AMDGPU_LOG("vcnrt","%s: destroy failed, the ring stop is proven: session %u freed, service kept (%u/%u recoveries)",
     enc(s->config)?"encoder":"decoder",idx,softRecoveries,kMaxSoftRecoveries);
   }else{
    markSessionsAfterSoftStop(idx,false);
    AMDGPU_LOG("vcnrt","decoder: job failed, the ring stop is proven: session %u parked, service kept (%u/%u recoveries)",
     idx,softRecoveries,kMaxSoftRecoveries);
   }
  }else{s->uncertain=true;uncertain=true;}
 }
 if(ok&&!inFirmware())ok=stop(ctx,r);   // v3: parked sessions are not in the firmware
 n48psp::release();if(!enc(s->config))decReport();fill(s,o);
 if(enc(s->config))encReport();   // REVIEW 956
 if((ok||softDestroy)&&op==N48V_DESTROY)freeSession(ctx,idx);
 return (ok||softDestroy)?Code::Ok:Code::DecodeFailed;
}
bool drain(amdgpu::BringupContext&ctx){
 if(n48psp::poisoned())uncertain=true;
 for(unsigned k=0;k<kNativeSlots;++k){const auto owner=__atomic_load_n(&closedOwner[k],__ATOMIC_ACQUIRE);if(!owner)continue;
  for(unsigned i=0;i<kDecodeSlots;++i){auto&s=sessions.s[i];if(!s.live||(s.owner>>32)!=(owner>>32)||uint32_t(s.owner)>uint32_t(owner))continue;
   if(uncertain){s.uncertain=true;s.live=false;sysUnmap(i);continue;}   // REVIEW 936: the closed owner's view goes with it
   if(replay[i]||lost[i]){s.live=false;freeSession(ctx,i);continue;}   // VCNYIELD v3: in no running firmware: no DESTROY message
   if(!n48psp::acquire(true))return false;
   n48vcnrt::Report r{};n48v_reply o{};bool ok=destroy(ctx,s,i,o,r);
   bool softDrain=false;
   if(!ok){
    const bool stopped=stop(ctx,r);
    if(can_soft_recover(stopped,uncertain,n48vcn50::requested(),n48psp::poisoned(),softRecoveries)){
     ++softRecoveries;s.live=false;softDrain=true;markSessionsAfterSoftStop(i,true);
     AMDGPU_LOG("vcnrt","drain: destroy failed, the ring stop is proven: session %u freed, service kept (%u/%u recoveries)",
      i,softRecoveries,kMaxSoftRecoveries);
    }else{s.uncertain=true;uncertain=true;s.live=false;sysUnmap(i);} // one bounded stop; retain uncertain memory
   }else if(!inFirmware())ok=stop(ctx,r);   // v3
   n48psp::release();encReport();/* REVIEW 956 */if(ok||softDrain)freeSession(ctx,i);
  }
  // A later close in this native slot must not be erased by an older drain.
  uint64_t expected=owner;__atomic_compare_exchange_n(&closedOwner[k],&expected,0ull,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE);
 }
 return !uncertain;
}
}
// VCN48-END
