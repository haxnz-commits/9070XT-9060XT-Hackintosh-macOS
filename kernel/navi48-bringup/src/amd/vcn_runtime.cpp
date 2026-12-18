// VCN50-BEGIN
#include <kern/thread.h>
#include "vcn50.h"
// VCN50-END
// VCN48-BEGIN
#include "vcn_service.h"
#include "vcn_fairq_pure.h"   // 0.0.950
#include "vcn_admission.h"
// VCN48-END
#include "vcn_runtime.h"
// VCN45-BEGIN
#include "vcn_runtime45.h"
// VCN46-BEGIN
#include "vcn_runtime46.h"
// VCN46-END
// VCN45-END
#include "vcn_discovery.h"
#include "vcn_firmware.h"
#include "vcn_regs_5_0_0.h"
#include "amdgpu_init.h"
#include "amdgpu_smu.h"
#include "smu_live_telemetry_api.h"
#include "amdgpu_psp.h"
#include "amdgpu_log.h"
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
extern "C" { extern const uint8_t fw_vcn_5_0_0[]; extern const size_t fw_vcn_5_0_0_size; }
void n48disp_m6_request_reset_after_ms(uint32_t ms);   // local patch (m6-routing C), amd/native_disp.cpp (global scope: declared outside the namespace)
namespace n48vcnrt {
static State state{}; // accessed only by busy holder
// VCNYIELD: a display change asked the VCN to end its power bracket (vcnDisplayYield); since when (us)
static uint32_t gYield=0;static uint64_t gYieldSince=0;
static uint64_t gYieldReleasedUs=0;   // v5: when the display side released the last yield (0 = never)
// VCN45-BEGIN
static TestState testState{};
// VCN45-END
static uint32_t on=0,latched=0,busy=0,blocked=0,closing=0,observedFlags=0;
static thread_call_t idleCall=nullptr;
static IOLock*gTurnLock=nullptr;   // The decoder service turn queue (vcn_service_runtime.inc); made once in latch(), never freed
static IOService *service=nullptr;
static amdgpu::BringupContext *context=nullptr;
static const uint8_t *disc=nullptr;
static size_t discBytes=0;
static uint64_t nowUs(){uint64_t t=0,n=0;clock_get_uptime(&t);absolutetime_to_nanoseconds(t,&n);return n/1000ull;}
void latch(bool value) {
 if(__atomic_exchange_n(&latched,1u,__ATOMIC_ACQ_REL))return;
 state.enabled=value;__atomic_store_n(&observedFlags,value?1u:0u,__ATOMIC_RELEASE);
 if(value&&!gTurnLock)gTurnLock=IOLockAlloc();   // Before `on` is set, so before any service call
 __atomic_store_n(&on,value?1u:0u,__ATOMIC_RELEASE);
}
bool enabled(){return __atomic_load_n(&on,__ATOMIC_ACQUIRE)!=0;}
// VCN48-BEGIN
bool powerReserved(){return __atomic_load_n(&blocked,__ATOMIC_ACQUIRE)!=0;}
// REVIEW 934-BEGIN
bool keptOwnerReservation(){return __atomic_load_n(&blocked,__ATOMIC_ACQUIRE)==2u;}
// REVIEW 934-END
bool reserved(){return n48dcn::vcnrtDisplayHeld();}
#if 0
// VCN48-END
bool reserved(){return __atomic_load_n(&blocked,__ATOMIC_ACQUIRE)!=0;}
// VCN48-BEGIN
#endif
// VCN48-END
// VCN45-BEGIN
static bool enter(){return tryOperation(busy);}
#if 0
// VCN45-END
static bool enter(){uint32_t zero=0;return __atomic_compare_exchange_n(&busy,&zero,1u,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE);}
// VCN45-BEGIN
#endif
// VCN45-END
// VCN45-BEGIN
static void leave(){leaveOperation(busy);}
#if 0
// VCN45-END
static void leave(){__atomic_store_n(&busy,0u,__ATOMIC_RELEASE);}
// VCN45-BEGIN
#endif
// VCN45-END
// The ordinary video owner can remain powered for two minutes after a frame.
// Borrow its turn only between operations. Keep the power reservation and idle
// deadline intact, and never enter a retained display-clock transaction.
void sampleN44Sensors(const amdgpu::DeviceContext &dev, const n48captureboot::ReadTicket &ticket,
                      Navi48LiveTelemetry &out) {
    out.status = N48LiveBusy;
    out.reason = N48LiveOwner;
    if (!enter()) return;
    struct Exit { ~Exit() { leave(); } } exit;
    if (__atomic_load_n(&closing, __ATOMIC_ACQUIRE) || __atomic_load_n(&gYield, __ATOMIC_ACQUIRE) ||
        state.quarantined || n48vcn50::window() || n48vcn50::requested() || keptOwnerReservation() || reserved()) return;
    if (state.powered != powerReserved() || state.reserved != state.powered) return;
    if (state.powered && (!context || context->dev != &dev || !amdgpu::vcnrtOwnerHeld() ||
                          n48vcn48::pending() || n48vcn48::faulted())) return;
    amdgpu::dal_n44_sensors(dev, ticket, out);
}

static void idleTick(thread_call_param_t,thread_call_param_t);
static bool timerReady() {
 if(!idleCall)idleCall=thread_call_allocate(idleTick,nullptr);
 return idleCall!=nullptr;
}
static void armTimer() {
 if(!idleCall||__atomic_load_n(&closing,__ATOMIC_ACQUIRE))return;
 uint64_t deadline=0;clock_interval_to_deadline(250,kMillisecondScale,&deadline);
 thread_call_enter_delayed(idleCall,deadline);
}
// VCNYIELD-BEGIN
static void armTimerIn(uint32_t ms) {
 if(!idleCall||__atomic_load_n(&closing,__ATOMIC_ACQUIRE))return;
 uint64_t deadline=0;clock_interval_to_deadline(ms,kMillisecondScale,&deadline);
 thread_call_enter_delayed(idleCall,deadline);
}
static void armTimerSoon(){armTimerIn(5);}   // the first yield attempt
static void armTimerRetry(){armTimerIn(50);}  // a yield that could not finish yet
void yieldSet(bool enable){
 if(enable){
  if(!__atomic_exchange_n(&gYield,1u,__ATOMIC_ACQ_REL)){__atomic_store_n(&gYieldSince,nowUs(),__ATOMIC_RELEASE);AMDGPU_LOG("vcnrt","yield: requested by a display change");}
  armTimerSoon();
 }else if(__atomic_exchange_n(&gYield,0u,__ATOMIC_ACQ_REL)){__atomic_store_n(&gYieldReleasedUs,nowUs(),__ATOMIC_RELEASE);AMDGPU_LOG("vcnrt","yield: released");}
}
// VCNYIELD-END
struct Env {
 amdgpu::BringupContext &ctx;const uint8_t *data;size_t bytes;Report &report;
// VCN48-BEGIN
 Code displayAcquire(){return n48dcn::vcnrtDisplayAcquire();}
 void displayRelease(){n48dcn::vcnrtDisplayRelease();}
// VCN48-END
 uint64_t now(){return nowUs();}
 Code acquire() {
  Snapshot before{};
  const auto sampled=n48dcn::vcnrtDisplaySample(before,false);
  if(sampled!=Code::Ok)return sampled;
  const auto reason=displayReason(before);
  if(reason!=Code::Ok)return reason;
  if(!timerReady())return Code::Timer;
  if(!amdgpu::vcnrtOwnerAcquire())return Code::Owner;
  const auto c=n48dcn::vcnrtDisplayAcquire();
  if(c!=Code::Ok){amdgpu::vcnrtOwnerRelease();return c;}
  __atomic_store_n(&blocked,1u,__ATOMIC_RELEASE);return Code::Ok;
 }
 void release() {
  // Keep the public SMU reservation until both persistent owners are released.
  n48dcn::vcnrtDisplayRelease();amdgpu::vcnrtOwnerRelease();
  __atomic_store_n(&blocked,0u,__ATOMIC_RELEASE);
 }
 Code snapshot(Snapshot&s,bool measure) {
  auto*d=ctx.dev;
  if(!d||!d->rmmio||!d->smuOnline)return Code::Device;
  n48vcn::Discovery discovery{};
  if(n48vcn::discover(data,bytes,discovery))return Code::Discovery;
  const n48vcn::Instance *v=nullptr;
  for(unsigned i=0;i<discovery.count;++i)if(discovery.instance[i].ip.instance==0&&
      discovery.instance[i].harvest==n48vcn::Harvest::Active)v=&discovery.instance[i];
  if(!v||v->ip.major!=5||v->ip.minor||((v->ip.revision&63u)!=0)||v->ip.numBases<2)return Code::Discovery;
  report.discovery=(discovery.count<<24)|(uint32_t(v->ip.major)<<16)|(uint32_t(v->ip.minor)<<8)|(v->ip.revision&63u);
  n48vcn::Firmware fw{};
  report.firmware=n48vcn::validate(fw_vcn_5_0_0,fw_vcn_5_0_0_size,fw)==n48vcn::FirmwareError::Ok?1u:0u;
// VCN45-BEGIN
  if(__atomic_load_n(&ctx.psp.tmr_fw_addr_by_type[n48vcn::firmwareType(0)],__ATOMIC_ACQUIRE))report.firmware|=2u;
#if 0
// VCN45-END
  if(ctx.psp.tmr_fw_addr_by_type[n48vcn::firmwareType(0)])report.firmware|=2u;
// VCN45-BEGIN
#endif
// VCN45-END
  uint32_t power=0,statusReg=0,vcpu=0,ipx=0;
  if(!n48vcn::registerAddress(v->ip.bases[1],regUVD_POWER_STATUS,d->rmmioSize,power)||
     !n48vcn::registerAddress(v->ip.bases[1],regUVD_STATUS,d->rmmioSize,statusReg)||
     !n48vcn::registerAddress(v->ip.bases[1],regUVD_VCPU_CNTL,d->rmmioSize,vcpu)||
     !n48vcn::registerAddress(v->ip.bases[regUVD_IPX_DLDO_STATUS_BASE_IDX],regUVD_IPX_DLDO_STATUS,d->rmmioSize,ipx)||
     uint64_t(0x16e72u)*4+4>d->rmmioSize)return Code::Device;
  s.dfsF=amdgpu::RREG32(*d,0x16e6fu);s.dfsD=amdgpu::RREG32(*d,0x16e72u);s.pll=amdgpu::RREG32(*d,0x16e37u);
  s.power=amdgpu::RREG32(*d,power);s.status=amdgpu::RREG32(*d,statusReg);s.vcpu=amdgpu::RREG32(*d,vcpu);
  AMDGPU_LOG("vcnrt","VCNRT snapshot discovery=%x fw=%x inst=0 bases=%x/%x power=%x status=%x vcpu=%x ipx=%x DFS=%x/%x PLL=%x",
    report.discovery,report.firmware,v->ip.bases[0],v->ip.bases[1],s.power,s.status,s.vcpu,amdgpu::RREG32(*d,ipx),s.dfsF,s.dfsD,s.pll);
  if(s.dfsF==UINT32_MAX||s.dfsD==UINT32_MAX||s.pll==UINT32_MAX)return Code::Device;
  return n48dcn::vcnrtDisplaySample(s,measure);
 }
 Code send(bool up,uint32_t&response,uint32_t&sent){const uint32_t t=n48dcn::vcnrtPstateBegin();const Code c=amdgpu::vcnrtSend(*ctx.dev,up,response,sent);n48dcn::vcnrtPstateEnd(t);return c;}   // See vcnrtPstateBegin
// VCN45-BEGIN
 Code resources(){return n48vcnrt::resources(ctx,report);}
 Code pspAcquire(){return n48psp::acquire(true)?Code::Ok:n48psp::poisoned()?Code::PspUncertain:Code::PspBusy;}
 void pspRelease(){report.test.pspPoisoned=n48psp::poisoned();n48psp::release();}
 Code prepare(){return n48vcnrt::prepare(ctx,data,bytes,report);}
 Code test(bool ib){return n48vcnrt::test(ctx,ib,report);}
// VCN46-BEGIN
 Code decodeResources(){return n48vcnrt::decodeResources(ctx,report);}
 Code decodeTest(){return n48vcnrt::decodeTest(ctx,report);}
// VCN46-END
// VCN45-END
};
static void publish(IOService&s,Report&r,uint64_t*out) {
 // local patch (m6-routing C): a VCN power change makes WindowServer reallocate its display surfaces; some come back under IDs another display just
 // freed and the surface table routes one of a display's buffers to the wrong monitor (the flicker). Empty the table once it has settled (3 s), so
 // every buffer is relearned from its own pipe. Replaces the display guard script's reset on the same event.
 // (m6-routing C, restored after E2/E3) the login reallocation coincides with the VCN power-up; the early resets (E3) come before it, so this one is
 // the reset that settles the displays after login.
 if(r.op==Op::Up||r.op==Op::Down||r.op==Op::IdleDown)::n48disp_m6_request_reset_after_ms(3000u);
// VCN45-BEGIN
 if(enabled()){publish45(s,r,out);return;}
// VCN45-END
 if(out)pack(r,out);
 char line[384];
 snprintf(line,sizeof line,"VCNRT %s result=%u(%s) powered=%u quarantine=%u reserved=%u sent=%u response=%x main_mHz=%u activity=%x DFS=%x/%x->%x/%x PLL=%x->%x discovery=%x fw=%x lit=%x->%x",
   opName(r.op),uint32_t(r.code),name(r.code),(r.flags>>1)&1u,(r.flags>>2)&1u,(r.flags>>3)&1u,r.sent,r.response,
   r.after.mainMilliHz,r.after.activity,r.before.dfsF,r.before.dfsD,r.after.dfsF,r.after.dfsD,
   r.before.pll,r.after.pll,r.discovery,r.firmware,r.before.lit,r.after.lit);
 AMDGPU_LOG("vcnrt","%s",line);
 // Switch-off is a pure refusal: no property, timer, discovery, MMIO or SMU IO.
 if(enabled())s.setProperty("Navi48,VCNRuntime",line);
}
// VCN50-BEGIN
#include "vcn50_runtime.inc"
// VCN50-END
static void run(IOService&s,amdgpu::BringupContext&ctx,const uint8_t*data,size_t bytes,Op op,uint64_t*out) {
// VCN50-BEGIN
 if(run50(s,ctx,data,bytes,op,out))return;
// VCN50-END
 Report r{};
// VCN48-BEGIN
// VCN48-END
 Env env{ctx,data,bytes,r};
 // Try-lock is essential: the idle callback must not queue behind a display
 // round. Successful acquisition has the exact same gSmuOwner as SmuSeq.
 if(op==Op::Up||op==Op::Down||op==Op::IdleDown){
  amdgpu::SmuTrySeq seq;
  if(!seq.held){r.op=op;r.code=Code::Owner;flags(state,r);}
// VCN45-BEGIN
// VCN46-BEGIN
// VCN48-BEGIN
  else executePower48(state,op,env,r);
#if 0
// VCN48-END
  else execute46(state,testState,op,env,r);
// VCN48-BEGIN
#endif
// VCN48-END
 }else execute46(state,testState,op,env,r);
#if 0
// VCN46-END
  else execute45(state,testState,op,env,r);
 }else execute45(state,testState,op,env,r);
// VCN46-BEGIN
#endif
// VCN46-END
#if 0
// VCN45-END
  else execute(state,op,env,r);
 }else execute(state,op,env,r);
// VCN45-BEGIN
#endif
// VCN45-END
 __atomic_store_n(&observedFlags,r.flags&15u,__ATOMIC_RELEASE);
 publish(s,r,out);
 if(state.powered&&!state.quarantined){service=&s;context=&ctx;disc=data;discBytes=bytes;armTimer();}
}
// VCN48-BEGIN
#include "vcn_service_runtime.inc"
// VCN48-END
void control(IOService&s,amdgpu::BringupContext&ctx,const uint8_t*data,size_t bytes,uint64_t arg,uint64_t*out) {
// VCN46-BEGIN
// VCN60-BEGIN
 const Op op=(arg<=uint64_t(Op::Ib)||arg==uint64_t(Op::Decode)||
  (n48vcn50::mode2()&&arg==uint64_t(Op::Dry)))?Op(arg):Op(UINT32_MAX);
#if 0
// VCN60-END
 const Op op=(arg<=uint64_t(Op::Ib)||arg==uint64_t(Op::Decode))?Op(arg):Op(UINT32_MAX);
// VCN60-BEGIN
#endif
// VCN60-END
#if 0
// VCN46-END
 const Op op=arg<=uint64_t(Op::Ib)?Op(arg):Op(UINT32_MAX);
// VCN46-BEGIN
#endif
// VCN46-END
 if(!enabled()) {Report r{};r.op=op;r.code=Code::Disabled;publish(s,r,out);return;}
// VCN50-BEGIN
 if(n48vcn50::requested()){Report r{};r.op=op;r.code=Code::Quarantined;r.flags=__atomic_load_n(&observedFlags,__ATOMIC_ACQUIRE)|4u;publish(s,r,out);return;}
// VCN50-END
 if(!enter()){Report r{};r.op=op;r.code=Code::Busy;r.flags=__atomic_load_n(&observedFlags,__ATOMIC_ACQUIRE);publish(s,r,out);return;}
 if(__atomic_load_n(&closing,__ATOMIC_ACQUIRE)){
  Report r{};r.op=op;r.code=Code::Closing;flags(state,r);publish(s,r,out);
// VCN48-BEGIN
 }else if(n48vcn48::active()&&op!=Op::Status){
  Report r{};r.op=op;r.code=Code::Busy;flags(state,r);publish(s,r,out);
// VCN48-END
 }else run(s,ctx,data,bytes,op,out);
 leave();
}
static void idleTick(thread_call_param_t,thread_call_param_t) {
// VCN50-BEGIN
 if(n48vcn50::requested())return;
// VCN50-END
 if(__atomic_load_n(&closing,__ATOMIC_ACQUIRE))return;
 if(!enter()){if(__atomic_load_n(&gYield,__ATOMIC_ACQUIRE))armTimerRetry();else armTimer();return;}
// VCN48-BEGIN
 serviceDrain();
// VCN48-END
// VCNYIELD-BEGIN: end the bracket for a display change through the ORDINARY power-down (the hints go back there)
 if(__atomic_load_n(&gYield,__ATOMIC_ACQUIRE)){
  if(nowUs()-__atomic_load_n(&gYieldSince,__ATOMIC_ACQUIRE)>15000000ull){
   __atomic_store_n(&gYield,0u,__ATOMIC_RELEASE);AMDGPU_LOG("vcnrt","yield: expired after 15 s (never released by the display side)");
  }else if(service&&context&&state.powered&&!state.quarantined){
   if(n48vcn48::yieldStop(*context)){
    run(*service,*context,disc,discBytes,Op::Down,nullptr);
    if(!state.powered)serviceDrain();
    AMDGPU_LOG("vcnrt","yield: VCN powered %s after the display-change request",state.powered?"STILL UP (down refused)":"down");
   }else AMDGPU_LOG("vcnrt","yield: the ring could not be stopped now (PSP busy or uncertain); %s",n48vcn48::faulted()?"quarantine path":"retrying");
   if(state.powered&&!state.quarantined){armTimerRetry();leave();return;}
  }
 }
// VCNYIELD-END
// VCN48-BEGIN
 if(service&&context&&serviceIdleDue(state,n48vcn48::inFirmware()/* VCNYIELD v3 */,nowUs())){
#if 0
// VCN48-END
 if(service&&context&&idleDue(state,nowUs())){
// VCN48-BEGIN
#endif
// VCN48-END
  run(*service,*context,disc,discBytes,Op::IdleDown,nullptr);
  if(!state.powered)serviceDrain();
  // No firmware retries: a busy shared lock may be tried for at most one
  // second; a sent/failed request already quarantined the state machine.
  if(idleOverdue(state,nowUs())){   // kIdleUs + kIdleLateUs (was the literal 11 s beside a 10 s idle time)
   state.quarantined=true;Report r{};r.op=Op::IdleDown;r.code=Code::Owner;flags(state,r);__atomic_store_n(&observedFlags,r.flags&15u,__ATOMIC_RELEASE);publish(*service,r,nullptr);
  }
 }
 if(state.powered&&!state.quarantined)armTimer();
 leave();
}
bool close() {
// VCN50-BEGIN
 if(n48vcn50::requested())return false;
// VCN50-END
 if(!enabled())return true;
 if(!enter())return false;
 // No teardown can unmap a block whose power completion is still uncertain.
 if(state.reserved){leave();return false;}
// VCN45-BEGIN
// VCN48-BEGIN
 if(n48vcn48::retained()||n48vcn48::pending()){leave();return false;}
// VCN48-END
 if(retained()||n48psp::poisoned()){leave();return false;}
// VCN45-END
 __atomic_store_n(&closing,1u,__ATOMIC_RELEASE);leave();
 if(idleCall){thread_call_cancel_wait(idleCall);/* retained to avoid racing a repeated lifecycle close */}
 n48vcn48::surfaceStop();   // 0.1.1
// VCN50-BEGIN
 if(g50Call)thread_call_cancel_wait(g50Call);
// VCN50-END
 return true;
}
}
// VCN48-BEGIN
IOReturn n48vcn48::request(IOService&s,amdgpu::BringupContext&ctx,const uint8_t*data,size_t bytes,uint64_t owner,uint32_t op,const void*in,uint64_t handle,const Transfer&t,n48v_reply&o){
 return n48vcnrt::serviceCall(s,ctx,data,bytes,owner,op,in,handle,t,o);
}
// VCN48-END
// VCN48-BEGIN
void n48vcn48::retirementWake(){n48vcnrt::armTimer();}
void n48vcn48::surfaceWake(){n48vcnrt::armTimerIn(20);}   // 0.1.2
// VCN48-END
// VCNYIELD-BEGIN
namespace n48dcn { void vcnDisplayYield(bool on){ n48vcnrt::yieldSet(on); } }
// VCNYIELD-END
// VCN50-BEGIN
namespace n48vcn50 {
// VCN55-BEGIN
uint32_t replyFlags(){return __atomic_load_n(&n48vcnrt::observedFlags,__ATOMIC_ACQUIRE)&15u;}
// VCN55-END
bool mode2(){return __atomic_load_n(&n48vcnrt::g50Mode,__ATOMIC_ACQUIRE)==2u;}
void latchMode(uint32_t mode){
 if(mode!=2u){n48vcnrt::latch(mode==1u);return;}
 if(__atomic_exchange_n(&n48vcnrt::latched,1u,__ATOMIC_ACQ_REL))return;
 n48vcnrt::state.enabled=true;
 __atomic_store_n(&n48vcnrt::g50Mode,2u,__ATOMIC_RELEASE);
 __atomic_store_n(&n48vcnrt::observedFlags,1u,__ATOMIC_RELEASE);
 __atomic_store_n(&n48vcnrt::on,1u,__ATOMIC_RELEASE);
}
bool requested(){return mode2()&&__atomic_load_n(&n48vcnrt::g50Fault,__ATOMIC_ACQUIRE)!=0;}
void requestFault(uint32_t reason){
 if(!window()&&!amdgpu::vcn50Closing())return;
// VCN60-BEGIN
 if(amdgpu::vcn60Active()){
  if(amdgpu::vcn60NoSend()){
   // A completed frame measurement is not a clock sample: re-reading clocks
   // cannot repair it. Refuse before power, then close with ordinary proof.
   if(reason==uint32_t(n48vcnrt::Code::Frames)){
    amdgpu::vcn60CancelUnsent(n48vcn60::FrameSample,reason);return;
   }
   if(amdgpu::vcn60Defer(n48vcn60::FrameSample,reason))return;
  }
 }else
// VCN60-END
 amdgpu::vcn50RecordFault();
 uint64_t zeroTime=0;const auto now=n48vcnrt::nowUs();
 __atomic_compare_exchange_n(&n48vcnrt::g50RequestUs,&zeroTime,now,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE);
 uint32_t zero=0;__atomic_compare_exchange_n(&n48vcnrt::g50Fault,&zero,reason?reason:1u,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE);
 __atomic_fetch_or(&n48vcnrt::observedFlags,4u|8u,__ATOMIC_ACQ_REL);
}
bool pspEnter(){
 if(mode2()&&requested()&&__atomic_load_n(&n48vcnrt::g50ServiceThread,__ATOMIC_ACQUIRE)==reinterpret_cast<uintptr_t>(current_thread()))return false;
 if(!window()||__atomic_load_n(&n48vcnrt::g50ServiceThread,__ATOMIC_ACQUIRE)!=reinterpret_cast<uintptr_t>(current_thread()))return true;
 uint32_t cpu=1;
 if(requested()||!__atomic_compare_exchange_n(&n48vcnrt::g50Quiesced,&cpu,2u,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))return false;
 return true;
}
void pspExit(){
 if(!mode2()||__atomic_load_n(&n48vcnrt::g50ServiceThread,__ATOMIC_ACQUIRE)!=reinterpret_cast<uintptr_t>(current_thread()))return;
 uint32_t psp=2;__atomic_compare_exchange_n(&n48vcnrt::g50Quiesced,&psp,1u,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE);
}
bool cancelled(){return requested()&&!__atomic_load_n(&n48vcnrt::g50Flight,__ATOMIC_ACQUIRE);}
bool fenceExpired(){return requested()&&expired(__atomic_load_n(&n48vcnrt::g50RequestUs,__ATOMIC_ACQUIRE),n48vcnrt::nowUs(),FenceUs);}
bool flightBegin(){
 if(requested())return false;
 if(!window())return true;
 __atomic_store_n(&n48vcnrt::g50Flight,1u,__ATOMIC_RELEASE);return true;
}
void flightEnd(){if(mode2())__atomic_store_n(&n48vcnrt::g50Flight,0u,__ATOMIC_RELEASE);}
}
// VCN50-END
