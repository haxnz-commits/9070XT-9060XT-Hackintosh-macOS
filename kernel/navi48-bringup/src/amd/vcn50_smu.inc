// VCN50-BEGIN
// REVIEW 960-BEGIN: the power hints of the VCN power transaction (vcn_hint_pure.h; 0.0.961: a list of up to four). The request
// list is set from the NVRAM switch at start and from the root-only registry key; the "rest" list and the answers are written
// only inside the owned transaction below.
// Publish a complete registry update in one operation. x86_64 macOS supports CMPXCHG16B.
struct alignas(16) V50HintList { uint32_t words[n48vhint::kMaxHints]; };
static V50HintList gV50Hint;
static_assert(__atomic_always_lock_free(sizeof(V50HintList), &gV50Hint), "atomic hint list must be inline");
static uint32_t gV50HintRest[n48vhint::kMaxHints];      // entries a power-up applied: the next power-down takes them back (0 = none)
static uint32_t gV50HintAnswer[2][n48vhint::kMaxHints]; // [up / down][slot]: parameter << 8 | answer
static uint32_t gV50HintCycles[2];                      // power-up / power-down transactions that reached their messages
// Each sampled low word occupies bits 63:32. Bit 31 marks a clean reply,
// bits 30:8 give the selected mask, and bits 7:0 give the firmware response.
static uint64_t gV50FeatureQuery, gV50FeatureCheck[2];
void vcn50HintSet(const uint32_t*words,unsigned count){
 V50HintList list{};
 for(unsigned i=0;i<n48vhint::kMaxHints;++i)
  if(words&&i<count&&n48vhint::entry_ok(words[i]))list.words[i]=words[i];
 __atomic_store(&gV50Hint,&list,__ATOMIC_RELEASE);
}
void vcn50HintWords(uint32_t*out){
 V50HintList list;
 __atomic_load(&gV50Hint,&list,__ATOMIC_ACQUIRE);
 for(unsigned i=0;i<n48vhint::kMaxHints;++i)out[i]=list.words[i];
}
void vcn50HintDescribe(char*text,size_t bytes){
 if(!text||!bytes)return;
 size_t used=0;text[0]=0;
 auto room=[&]()->size_t{return used<bytes?bytes-used:0;};
 auto took=[&](int n){if(n>0)used+=size_t(n);if(used>=bytes)used=bytes-1;};
 unsigned requests=0;
 V50HintList list;
 __atomic_load(&gV50Hint,&list,__ATOMIC_ACQUIRE);
 for(unsigned i=0;i<n48vhint::kMaxHints;++i){
  const uint32_t w=list.words[i];
  if(!w)continue;
  ++requests;
  took(snprintf(text+used,room(),"request %#x (up %#x/%#x, down %#x/%#x); ",w,n48vhint::entry_msg(w),
   n48vhint::entry_param(w,false),n48vhint::entry_msg(w,true),n48vhint::entry_param(w,true)));
 }
 if(!requests)took(snprintf(text+used,room(),"no request; "));
 auto featureSample=[&](const char*phase,const uint64_t&sample){
  const uint64_t q=__atomic_load_n(&sample,__ATOMIC_ACQUIRE);
  if(q)took(snprintf(text+used,room(),"%s mask %#x answer %#x low %#x%s; ",phase,
   (uint32_t(q)&0x7fffffffu)>>8,uint32_t(q)&0xffu,uint32_t(q>>32),(q&(1ull<<31))?"":" uncertain"));
 };
 featureSample("before-up",gV50FeatureQuery);
 featureSample("after-up",gV50FeatureCheck[0]);
 featureSample("after-down",gV50FeatureCheck[1]);
 for(unsigned i=0;i<n48vhint::kMaxHints;++i){
  const uint32_t u=__atomic_load_n(&gV50HintAnswer[0][i],__ATOMIC_ACQUIRE),d=__atomic_load_n(&gV50HintAnswer[1][i],__ATOMIC_ACQUIRE);
  if(u||d)took(snprintf(text+used,room(),"slot %u answers (parameter:answer) up %#x:%#x, down %#x:%#x; ",
   i,u>>8,u&0xffu,d>>8,d&0xffu));
 }
 for(unsigned i=0;i<n48vhint::kMaxHints;++i){
  const uint32_t r=__atomic_load_n(&gV50HintRest[i],__ATOMIC_ACQUIRE);
  if(r)took(snprintf(text+used,room(),"to take back at power-down: %#x; ",r));
 }
 took(snprintf(text+used,room(),"power-ups %u, power-downs %u",__atomic_load_n(&gV50HintCycles[0],__ATOMIC_RELAXED),
  __atomic_load_n(&gV50HintCycles[1],__ATOMIC_RELAXED)));
}
// REVIEW 960-END
// Dedicated entry: no expansion of the generic PPSMC allowlist.
n48vcnrt::Code vcn50Transport(const DeviceContext&dev,bool up,uint32_t&response,uint32_t&sent){
 using n48vcnrt::Code;response=sent=0;
 if(!n48vcn50::mode2()||!n48vcn50::window()||!vcn50Owned(dev)||
    !n48psp::allowOuter(n48psp::Outer::Smu)||
    __atomic_load_n(&gSmuOwner,__ATOMIC_ACQUIRE)!=current_thread())return Code::Owner;
 if(!dev.smuOnline||!dev.ip.isResolved(IPBlock::MP1,1))return Code::Device;
 const uint32_t msg=up?0x2au:0x2bu; // PPSMC PowerUpVcn / PowerDownVcn, instance 0 << 16
 const uint32_t mr=SOC15_REG_OFFSET_BIDX(dev,IPBlock::MP1,1,MP1Regs::C2PMSG_66);
 const uint32_t ar=SOC15_REG_OFFSET_BIDX(dev,IPBlock::MP1,1,MP1Regs::C2PMSG_82);
 const uint32_t rr=SOC15_REG_OFFSET_BIDX(dev,IPBlock::MP1,1,MP1Regs::C2PMSG_90);
 if(mr!=n48dal::kPpsmcMsg||ar!=n48dal::kPpsmcArg||rr!=n48dal::kPpsmcResp)return Code::Device;
 const uint32_t regs[]={mr,ar,rr,n48dal::kRegMsg,n48dal::kRegArg,n48dal::kRegResp};
 for(auto r:regs)if(!dev.rmmio||uint64_t(r)*4+4>dev.rmmioSize)return Code::Device;
 uint32_t dal[3],after[3];
 probe_mailbox_snapshot(dev,dal,n48dal::kRegMsg,n48dal::kRegArg,n48dal::kRegResp);
 response=RREG32(dev,rr);
 if(response!=SMUResp::OK||dal[2]!=SMUResp::OK)return Code::Mailbox;
 const uint64_t serial=smu_traffic_serial(),begin=probe_now_us();
 if(serial==UINT64_MAX||begin>UINT64_MAX-2000000ull)return Code::Mailbox;
// REVIEW 960-BEGIN: the power hints (vcn_hint_pure.h) go out in THIS transaction, before its power message, so that the power
// message stays the last one (its answer is what the response register keeps, and what every later reader of it expects).
// One traffic note for the whole bundle: the callers' receipt arithmetic (n48vcn50::transaction: after == before + 1) is
// unchanged. A hint that gets no clean answer fails the transaction exactly like the power message; a hint the firmware
// answers but refuses is recorded, nothing is taken as applied, and the power message follows.
 V50HintList request;
 __atomic_load(&gV50Hint,&request,__ATOMIC_ACQUIRE);
 const uint64_t end=begin+2000000ull;
 auto deadlineFor=[&](uint32_t budgetUs){
  const uint64_t now=probe_now_us();
  return now<end-budgetUs?now+budgetUs:end;
 };
 uint32_t answer=0;
 auto send=[&](uint32_t message,uint32_t param,uint64_t deadline,uint32_t*reply=nullptr){
  const uint64_t t0=probe_now_us();
  answer=0;
  if(t0>=deadline||!vcn50Owned(dev)||smu_traffic_serial()!=serial+sent||
     __atomic_load_n(&gSmuOwner,__ATOMIC_ACQUIRE)!=current_thread())return false;
  if(!sent){sent=1;smu_note_traffic();}
  WREG32(dev,rr,0);WREG32(dev,ar,param);WREG32(dev,mr,message);
  // One request, no retry, hard poll-count and wall-clock bounds.
  for(unsigned i=0;i<1000;++i){answer=RREG32(dev,rr);if(answer||probe_now_us()>=deadline)break;IOSleep(1);}
  if(reply&&answer==SMUResp::OK)*reply=RREG32(dev,ar);
  probe_mailbox_snapshot(dev,after,n48dal::kRegMsg,n48dal::kRegArg,n48dal::kRegResp);
  bool clean=answer!=0&&answer!=UINT32_MAX&&probe_now_us()<deadline&&smu_traffic_serial()==serial+1&&
          RREG32(dev,mr)==message&&RREG32(dev,rr)==answer;
  for(unsigned i=0;i<3;++i)clean=clean&&dal[i]==after[i];
  SMU_LOG("VCNRT PPSMC msg=%x param=%x sent=1 response=%x elapsed_us=%llu serial=%llu->%llu unchanged_DAL=%u",
          message,param,answer,(unsigned long long)(probe_now_us()-t0),(unsigned long long)serial,
          (unsigned long long)smu_traffic_serial(),(dal[0]==after[0]&&dal[1]==after[1]&&dal[2]==after[2])?1u:0u);
  return clean;
 };
 bool ok=true;
 const unsigned direction=up?0u:1u;
 for(unsigned i=0;i<n48vhint::kMaxHints;++i)
  __atomic_store_n(&gV50HintAnswer[direction][i],0u,__ATOMIC_RELEASE);
 if(up)__atomic_store_n(&gV50FeatureQuery,0ull,__ATOMIC_RELEASE);
 __atomic_store_n(&gV50FeatureCheck[direction],0ull,__ATOMIC_RELEASE);
 auto readFeature=[&](uint32_t mask,uint64_t deadline,uint64_t&record,uint32_t&running){
  running=0;
  bool clean=send(n48vhint::kGetRunningLow,0u,deadline,&running);
  if(answer==SMUResp::OK&&running==UINT32_MAX)clean=false; // invalid MMIO data
  const uint64_t observation=(uint64_t(running)<<32)|(clean?(1ull<<31):0ull)|(mask<<8)|(answer&0xffu);
  __atomic_store_n(&record,observation,__ATOMIC_RELEASE);
  return clean;
 };
 for(unsigned i=0;i<n48vhint::kMaxHints&&ok;++i){
  const uint32_t owed=__atomic_load_n(&gV50HintRest[i],__ATOMIC_ACQUIRE);
  const uint32_t w=up?request.words[i]:owed;
  if(!n48vhint::entry_ok(w))continue;
  if(up){
   // An earlier down may have been cleanly refused. Preserve its slot and policy
   // even if the request was replaced or reordered while the VCN was running.
   if(owed)continue;
   bool pending=false;
   for(unsigned j=0;j<n48vhint::kMaxHints;++j){
    const uint32_t r=__atomic_load_n(&gV50HintRest[j],__ATOMIC_ACQUIRE);
    if(r&&n48vhint::kind(r)==n48vhint::kind(w)){pending=true;break;}
   }
   if(pending)continue;
  }
  const uint32_t mask=n48vhint::feature_mask(w);
  const uint64_t deadline=deadlineFor(200000u);
  uint32_t running=0;
  if(up&&mask){
   ok=readFeature(mask,deadline,gV50FeatureQuery,running);
   if(!ok||answer!=SMUResp::OK||!(running&mask))continue;
  }
  const uint32_t param=n48vhint::entry_param(w,!up);
  ok=send(n48vhint::entry_msg(w,!up),param,deadline);
  __atomic_store_n(&gV50HintAnswer[direction][i],(param<<8)|(answer&0xffu),__ATOMIC_RELEASE);
  if(!ok||answer!=SMUResp::OK)continue;
  if(up)__atomic_store_n(&gV50HintRest[i],w,__ATOMIC_RELEASE);
  if(mask){
   ok=readFeature(mask,deadline,gV50FeatureCheck[direction],running);
   if(!ok||answer!=SMUResp::OK)continue;
  }
  if(!up&&(!mask||(running&mask)))__atomic_store_n(&gV50HintRest[i],0u,__ATOMIC_RELEASE);
 }
 if(ok)ok=send(msg,0u,deadlineFor(1000000u))&&answer==SMUResp::OK;
 response=answer;
 if(sent)__atomic_add_fetch(&gV50HintCycles[direction],1u,__ATOMIC_RELAXED);
// REVIEW 960-END
 if(!ok){if(sent)smu_boot_dpm_invalidate();return Code::Transport;}
 return Code::Ok;
}
// VCN50-END
