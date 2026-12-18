// VCN48-BEGIN
// Inside n48vcnrt after run(). Native service shares busy with R1/R2/R3/R5/timer.
static void serviceDrain(){
// VCN50-BEGIN
 if(n48vcn50::requested())return;
// VCN50-END
 if(context)n48vcn48::surfaceRetire(*context,state.powered);   // review 0.1.2: a quarantined VCN is still powered: the invalidation must be acked   // 0.1.2: cached surfaces waiting to be unmapped (this context holds busy)
 if(!context||!n48vcn48::pending())return;
 const unsigned before=n48vcn48::active();
// VCN50-BEGIN
 service50BackendBegin();
// VCN50-END
 (void)n48vcn48::drain(*context);
// VCN50-BEGIN
 service50Park();
// VCN50-END
 if(n48vcn48::faulted())state.quarantined=true;
 if(before&&!n48vcn48::active())state.lastUs=nowUs();
 __atomic_store_n(&observedFlags,N48V_CAPS|(state.enabled?1u:0u)|(state.powered?2u:0u)|(state.quarantined?4u:0u)|(state.reserved?8u:0u),__ATOMIC_RELEASE);
}
// 0.0.950-BEGIN: the turn queue (rules: vcn_fairq_pure.h). A caller waits for its turn here instead of getting Busy; the
// waiter holds only its own native session lock (lock order: native session -> turn -> runtime busy -> pool OR PSP).
// Without the lock (allocation failed) everything is as before: no turn, Busy answers.
static n48vcnfq::Queue gTurn{};
static uint32_t gTurnNap=0;
static uint64_t gTurnWaited=0,gTurnGaveUp=0,gTurnFull=0,gTurnLongestUs=0;
static bool turnBegin(){
 if(!gTurnLock)return true;
 IOLockLock(gTurnLock);
 const uint64_t t=n48vcnfq::take(gTurn);
 if(t==n48vcnfq::kNoTicket){++gTurnFull;IOLockUnlock(gTurnLock);return false;}
 if(!n48vcnfq::my_turn(gTurn,t)){
  const uint64_t start=nowUs();
  while(!n48vcnfq::my_turn(gTurn,t)){
   if((nowUs()-start)*1000ull>=n48vcnfq::kTurnWaitNs){
    n48vcnfq::give_up(gTurn,t);const uint64_t n=++gTurnGaveUp;
    IOLockWakeup(gTurnLock,&gTurn,false);IOLockUnlock(gTurnLock);
    if(n<=8)AMDGPU_LOG("vcnrt","decoder service: a caller gave its turn ticket up after %u ms (%llu so far); it gets Busy",unsigned(n48vcnfq::kTurnWaitNs/1000000ull),(unsigned long long)n);
    return false;
   }
   AbsoluteTime deadline;clock_interval_to_deadline(n48vcnfq::kSliceMs,kMillisecondScale,&deadline);
   (void)IOLockSleepDeadline(gTurnLock,&gTurn,deadline,THREAD_UNINT);
  }
  const uint64_t us=nowUs()-start,n=++gTurnWaited;
  if(us>gTurnLongestUs)gTurnLongestUs=us;
  const uint64_t longest=gTurnLongestUs,gave=gTurnGaveUp;
  IOLockUnlock(gTurnLock);
  // 1st, 10th, 100th, ... waiting call: one line each.
  bool decade=false;for(uint64_t d=1;d<=n;d*=10)if(d==n)decade=true;
  if(decade)AMDGPU_LOG("vcnrt","decoder service: %llu call(s) waited for their turn (this one %llu us, longest %llu us, %llu gave up)",(unsigned long long)n,(unsigned long long)us,(unsigned long long)longest,(unsigned long long)gave);
  return true;
 }
 IOLockUnlock(gTurnLock);return true;
}
static void turnEnd(){
 if(!gTurnLock)return;
 IOLockLock(gTurnLock);n48vcnfq::done(gTurn);IOLockWakeup(gTurnLock,&gTurn,false);IOLockUnlock(gTurnLock);
}
// The turn is ours but the idle timer or a power step may hold the runtime for a moment: short naps, then Busy as before.
static bool turnEnter(){
 if(enter())return true;
 if(!gTurnLock)return false;
 for(uint32_t i=0;i<n48vcnfq::kEnterTries;++i){
  AbsoluteTime deadline;clock_interval_to_deadline(n48vcnfq::kEnterNapUs,kMicrosecondScale,&deadline);
  IOLockLock(gTurnLock);(void)IOLockSleepDeadline(gTurnLock,&gTurnNap,deadline,THREAD_UNINT);IOLockUnlock(gTurnLock);
  if(enter())return true;
 }
 return false;
}
// 0.0.950-END
// VCNYIELD-BEGIN (v3): a CREATE / DECODE / ENCODE that arrives while a display change holds the VCN off waits here, at the top
// of native() before the native session lock (nothing is held), until the display side releases the VCN: at most 10 s (the
// yield itself expires after 15 s). 969 answered Busy instead: the bridge retries Busy for about 2 s only and gave up in the
// middle of the cable change (32 failed VP9 pictures, a green video in Edge). STATUS / DESTROY never wait.
static uint64_t gReplayNextUs=0;static uint32_t gReplayBackoffMs=0,gReplayRefusals=0;static bool gReplaySettledAtRefusal=false;   // v5: replay power-up backoff (busy holder only)
void yieldWait(uint32_t op){
 if(op==N48V_STATUS||op==N48V_DESTROY)return;
 // v5: also right after a release, until the second display is settled (live + presented, or parked), at most 8 s after the
 // release: 971 re-powered 0 ms after the release while macOS still held the unplugged display's scan -> Held, decoder lost.
 const auto recent=[](){const uint64_t r=__atomic_load_n(&gYieldReleasedUs,__ATOMIC_ACQUIRE);return r&&nowUs()-r<8000000ull;};
 if(!__atomic_load_n(&gYield,__ATOMIC_ACQUIRE)&&!(recent()&&!n48dcn::vcn55Pipe1Settled()))return;
 uint32_t ms=0,settle=0;
 while(ms<10000u&&__atomic_load_n(&gYield,__ATOMIC_ACQUIRE)&&!__atomic_load_n(&closing,__ATOMIC_ACQUIRE)){IOSleep(2);ms+=2;}
 while(settle<9000u&&!__atomic_load_n(&gYield,__ATOMIC_ACQUIRE)&&recent()&&!n48dcn::vcn55Pipe1Settled()&&
       !__atomic_load_n(&closing,__ATOMIC_ACQUIRE)){IOSleep(5);settle+=5;}
 AMDGPU_LOG("vcnrt","yield: a call (op %u) waited %u ms for the display change + %u ms for the second display to settle (%s, parked bits 0x%x)%s",
  op,ms,settle,n48dcn::vcn55Pipe1Settled()?"settled":"NOT settled",n48dcn::vcn55ParkedBits(),
  __atomic_load_n(&gYield,__ATOMIC_ACQUIRE)?" and goes on to the Busy answer":"");
}
// VCNYIELD-END
static IOReturn serviceCall(IOService&s,amdgpu::BringupContext&ctx,const uint8_t*data,size_t bytes,uint64_t owner,uint32_t op,const void*in,uint64_t handle,const n48vcn48::Transfer&t,n48v_reply&o){
 o={};o.version=1;
// VCN55-BEGIN
 if(n48vcn50::mode2()){
  o.flags=__atomic_load_n(&observedFlags,__ATOMIC_ACQUIRE);
  if(n48vcn50::requested()){o.reason=uint32_t(Code::Quarantined);return kIOReturnNotReady;}
  if(!owner||op<N48V_CREATE||op>N48V_ENCODE/* REVIEW 955 */||handle>UINT32_MAX||
     (op==N48V_CREATE&&(!in||!n48vcn48::createValid(*static_cast<const n48v_create*>(in))))||
     ((op==N48V_DECODE||op==N48V_ENCODE)&&!in)){o.reason=uint32_t(Code::Argument);return kIOReturnBadArgument;}
  o.reason=uint32_t(Code::Busy); // enter() may refuse before backend fills a reply
 }
// VCN55-END
 if(!enabled())return kIOReturnUnsupported;
// VCN50-BEGIN
 if(n48vcn50::requested())return kIOReturnNotReady;
// VCN50-END
// VCNYIELD-BEGIN: while a display change holds the VCN off, every call but STATUS / DESTROY answers Busy with the reason the
// bridge retries (Owner, quarantine bit clear): about 2 s of silent retries in the bridge, enough for a cable change.
 if(__atomic_load_n(&gYield,__ATOMIC_ACQUIRE)&&op!=N48V_STATUS&&op!=N48V_DESTROY){o.reason=uint32_t(Code::Owner);o.flags&=~4u;return kIOReturnBusy;}
// VCNYIELD-END
 if(!owner||op<N48V_CREATE||op>N48V_ENCODE/* REVIEW 955 */||handle>UINT32_MAX)return kIOReturnBadArgument;
 if(op==N48V_CREATE&&(!in||!n48vcn48::createValid(*static_cast<const n48v_create*>(in))))return kIOReturnBadArgument;
 if((op==N48V_DECODE||op==N48V_ENCODE)&&!in)return kIOReturnBadArgument;
 // Wait for the turn instead of answering Busy; the turn ends after the runtime is left.
 if(!turnBegin())return kIOReturnBusy;
 if(!turnEnter()){turnEnd();return kIOReturnBusy;}
 struct Exit {~Exit(){serviceDrain();leave();turnEnd();}} exit;
 serviceDrain();Code c=Code::Ok;
 if(__atomic_load_n(&closing,__ATOMIC_ACQUIRE))c=Code::Closing;
 else if(state.quarantined&&op!=N48V_STATUS)c=Code::Quarantined;
 else if(op==N48V_CREATE&&n48vcn48::active()>=n48vcn48::kDecodeSlots){n48vcn48::slotsFull(*static_cast<const n48v_create*>(in));c=Code::Resources;}   // 0.1.171: was silent
 else {
  if((op==N48V_CREATE||(op==N48V_DECODE&&n48vcn48::replayPending()))&&!state.powered){   // VCNYIELD: a replay powers up too
   // v5: a refused replay power-up is retried with a backoff (0.5 s doubling to 8 s); in between the pictures fail at once
   // (Closing, no power-up, no evidence line). The kept decoder stays kept: once the layout qualifies again (the cable is back,
   // or the parked state is reached) the next picture replays and the video recovers without a page reload (971: it never did).
   // A change of the second display's settled state (cable back, parked reached) ends the wait at once.
   if(op==N48V_DECODE&&gReplayNextUs&&nowUs()<gReplayNextUs&&n48dcn::vcn55Pipe1Settled()==gReplaySettledAtRefusal)c=Code::Closing;
   else{
   uint64_t words[Words]={};run(s,ctx,data,bytes,Op::Up,words);c=Code(words[0]&0xffff);
   if(op==N48V_DECODE&&c==Code::Ok){
    if(gReplayBackoffMs)AMDGPU_LOG("vcnrt","yield: the VCN powered up again for the kept decoder after %u refused attempt(s)",gReplayRefusals);
    gReplayBackoffMs=0;gReplayNextUs=0;gReplayRefusals=0;
   }
   // VCNYIELD v5: a replay whose power-up is refused (not Busy / Owner / PspBusy, which the bridge retries): logged with the
   // refusal info, then retried after the backoff; this picture fails (Closing).
   if(c!=Code::Ok&&op==N48V_DECODE&&c!=Code::Busy&&c!=Code::Owner&&c!=Code::PspBusy){
    ++gReplayRefusals;
    if(gReplayRefusals<=3||!(gReplayRefusals&15u))   // v5: the first refusals, then every 16th
     AMDGPU_LOG("vcnrt","yield: re-power for the kept decoder refused (code %u, %s, attempt %u): refusal info 0x%08x (acquire step << 24 | capture step << 16 | parked bits); next try in %u ms",
      uint32_t(c),name(c),gReplayRefusals,n48dcn::vcn50RefuseInfo(),gReplayBackoffMs?(gReplayBackoffMs*2u>8000u?8000u:gReplayBackoffMs*2u):500u);
    gReplayBackoffMs=gReplayBackoffMs?(gReplayBackoffMs*2u>8000u?8000u:gReplayBackoffMs*2u):500u;
    gReplayNextUs=nowUs()+uint64_t(gReplayBackoffMs)*1000ull;gReplaySettledAtRefusal=n48dcn::vcn55Pipe1Settled();
    c=Code::Closing;   // the picture fails; the session stays kept for the next try
   }
   }
  }
// VCN50-BEGIN
  service50BackendBegin();
// VCN50-END
  if(c==Code::Ok)c=n48vcn48::backend(ctx,data,bytes,owner,op,in,handle,t,o);
// VCN50-BEGIN
  service50Park();
// VCN50-END
  if(n48vcn48::faulted())state.quarantined=true;
  // local vcn-recover: a soft-recovered session start leaves nothing in the firmware; power the VCN down now through the
  // ordinary power-down (the idle timer's path, same display checks) so the next CREATE powers it up cold. A refused
  // power-down only leaves it up: the next CREATE retries the ring start, the idle timer powers it down later.
  if(n48vcn48::takePowerCycle()&&state.powered&&!state.quarantined&&!n48vcn48::active()&&!n48vcn50::window()){
   run(s,ctx,data,bytes,Op::Down,nullptr);
   if(!state.powered)serviceDrain();
   AMDGPU_LOG("vcnrt","session start recovered: VCN powered %s for a cold retry",state.powered?"STILL UP (power-down refused)":"down");
  }
// VCN50-BEGIN
  if(n48vcn50::window()){
   if(state.quarantined)n48vcn50::requestFault(uint32_t(c));
   if(c==Code::Ok&&op==N48V_DECODE&&!g50First){g50First=true;evidence50(2,true,true);}
   service50Park();
   if(n48vcn50::requested())c=Code::Quarantined;
  }
// VCN50-END
  if(c==Code::Ok&&op!=N48V_STATUS)state.lastUs=nowUs();
 }
 o.flags=N48V_CAPS/* REVIEW 941, 0.1.91, REVIEW 955, 0.1.179: HEVC + AV1 + encode + output contract */|(enabled()?1u:0u)|(state.powered?2u:0u)|(state.quarantined?4u:0u)|(c==Code::Ok&&(op==N48V_DECODE||op==N48V_CREATE)?n48vcn48::outputFlags():0u)   /* REVIEW 940: CREATE reports N48V_FLAG_SYSTEM_INPUT + sessionOutMask */;o.reason=uint32_t(c);o.active_sessions=n48vcn48::active();
 __atomic_store_n(&observedFlags,o.flags|(state.reserved?8u:0u),__ATOMIC_RELEASE);
 if(state.powered&&!state.quarantined)armTimer();
 if(c==Code::Ok)return kIOReturnSuccess;
 if(c==Code::Argument)return kIOReturnBadArgument;
 if(c==Code::PspBusy||c==Code::Owner||c==Code::Busy)return kIOReturnBusy;
 if(c==Code::Resources)return kIOReturnNoResources;
 return kIOReturnNotReady;
}
// VCN48-END
