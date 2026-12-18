// VCN48-BEGIN
#pragma once
#include "vcn_service_abi.h"
#include "vcn_decode.h"
namespace n48vcn48 {
// Was one 512 MiB budget for everything. The reference pictures (the big part: 113 MiB for 4K VP9, up to 430 MiB
// for 4K HEVC Main10 with 17 pictures) live in the 14.5 GiB device-only pool, so the total is 2 GiB now; what a session
// takes from the 968 MiB CPU-visible pool (context, bitstream arena, private picture, and the references when the
// device-only pool had no room) keeps the old 512 MiB bound of its own.
// 8 session slots (was 4) and a 4 GiB total (was 2 GiB: one 4K HEVC 8-bit session takes ~240 MiB, Main10 up to 430 MiB);
// the CPU-visible bound stays 512 MiB. Only slots 0..kSysSlots-1 get the system-memory picture view (GART space is a bump
// allocator that is never returned). 0.1.171: every slot (was 4): a decoder in slots 4..7 had only the BO output path, the CPU
// reading the picture out of VRAM (~1 s for a 4K Main10 picture: Resolve, 12 Dec 2026, froze on 4K once it held more than four
// decoders). 8 x 40 MiB of windows leave the surface arena ~150 MiB of the 512 MiB GART (arenaWant) instead of 256.
// 19 Dec 2026: 16 slots, an 8 GiB total (the device-only pool is 14.5 GiB); the CPU-visible bound stays 512 MiB, so it is memory that
// stops a session past ~12 of the largest kind, not the slot count.
constexpr uint64_t Budget=8192ull*1024*1024,VisibleBudget=512ull*1024*1024;
constexpr unsigned kDecodeSlots=N48V_MAX_SESSIONS,kSysSlots=kDecodeSlots;
static_assert(kDecodeSlots>=kSysSlots&&kDecodeSlots<=16u,"decoder session slots");
constexpr uint32_t align(uint32_t n,uint32_t a){return (n+a-1)&~(a-1);}
constexpr uint64_t align64(uint64_t n,uint64_t a){return (n+a-1ull)&~(a-1ull);}
constexpr uint32_t EncIbBytes=16384u;
// 0.1.170: the largest HEVC picture, and the picture part of a session's system-memory view (the backend's SysBytes).
constexpr uint32_t kHevcMaxW=8192u,kHevcMaxH=4352u;
constexpr uint64_t kViewPictureBytes=32ull<<20;
inline bool span(uint64_t at,uint64_t n,uint64_t cap){return at<=cap&&n<=cap-at;}
// 0.1.171: the surface arena's size, reserved once from the bump GART: what is left after `used` and `keep` (the unbound slots' windows
// and 16 MiB), in whole MiB, at most 256 MiB; under 64 MiB there is no arena (0). Was a power of two (256, 128 or 64).
inline uint64_t arenaWant(uint64_t size,uint64_t used,uint64_t keep){
 if(used>size||size-used<keep)return 0;
 uint64_t a=(size-used-keep)&~((1ull<<20)-1);if(a>(256ull<<20))a=256ull<<20;
 return a>=(64ull<<20)?a:0;
}
struct Layout {uint32_t codedW,codedH,pitch,chroma,output,dpbPitch,dpbUV,dpbH,dpb,hw,context,enc/* REVIEW 955: an encoder session */,msg/* 0.1.91: message arena bytes, 0 = 4096 */;};
// REVIEW 955: encoder sessions (vcn_service_enc_pure.h).
inline bool enc264(const n48v_create&c){return c.codec==N48V_CODEC_H264_ENC;}
inline bool encHevc(const n48v_create&c){return c.codec==N48V_CODEC_HEVC_ENC;}
inline bool enc(const n48v_create&c){return enc264(c)||encHevc(c);}
inline bool enc10(const n48v_create&c){return encHevc(c)&&c.profile==2;}
inline bool encCreateValid(const n48v_create&c);
inline Layout encLayout(const n48v_create&c);
// REVIEW 939-BEGIN: VP9. Hardware context = Mesa calc_ctx_size_vp9 (VCN 2 and later, 8 bit); the message page holds the
// decode message, the dynamic reference table (Mesa tier 2: one storage area per reference picture) and, at Vp9Probs, the
// probability / segment buffer.
constexpr uint32_t Vp9Context=2304u*5u+32u*2u*128u*68u+9u*64u*2u*128u*68u+8u*2u*2u*8192u,Vp9Probs=1024u;
static_assert(Vp9Probs+sizeof(n48vcn46::rvcn_dec_vp9_probs_segment_t)<=4096u&&
 72u+sizeof(n48vcn46::rvcn_dec_message_decode_t)+sizeof(n48vcn46::rvcn_dec_message_dynamic_dpb_t2_t)+sizeof(n48vcn46::rvcn_dec_message_vp9_t)<=Vp9Probs,"VP9 message page");
inline bool vp9(const n48v_create&c){return c.codec==N48V_CODEC_VP9;}
// VP9 profile 2 (10-bit 4:2:0, YouTube HDR). As HEVC Main10: P010 output (two bytes per sample), reference areas twice
// the 8-bit size; hardware context = Mesa's VP9 context + 8 * 2 * 4096 (calc for PIPE_VIDEO_PROFILE_VP9_PROFILE2).
inline bool vp9_10(const n48v_create&c){return c.codec==N48V_CODEC_VP9&&c.profile==2;}
constexpr uint32_t Vp9Context10=Vp9Context+8u*2u*4096u;
// REVIEW 939-END
// REVIEW 941-BEGIN: HEVC Main. Message page: decode message + dynamic reference table + codec message below HevcIts, the
// scaling lists (Mesa rvcn_dec_hevc_its_t) at HevcIts. References are Mesa tier 2 as for VP9 (one storage area per slot).
constexpr uint32_t HevcIts=1024u;
static_assert(HevcIts+sizeof(n48vcn46::rvcn_dec_hevc_its_t)<=4096u&&
 72u+sizeof(n48vcn46::rvcn_dec_message_decode_t)+sizeof(n48vcn46::rvcn_dec_message_dynamic_dpb_t2_t)+sizeof(n48vcn46::rvcn_dec_message_hevc_t)<=HevcIts,"HEVC message page");
inline bool hevc(const n48v_create&c){return c.codec==N48V_CODEC_HEVC;}
// REVIEW 942: HEVC Main10 (profile 2): 10-bit samples in 16-bit words (P010: the value in the upper bits), so a picture row is
// twice as many bytes as it has samples; reference pictures take two bytes per sample too (Mesa's P010 reference surfaces).
inline bool hevc10(const n48v_create&c){return c.codec==N48V_CODEC_HEVC&&c.profile==2;}
// REVIEW 941-END
// 0.1.91 AV1-BEGIN: AV1 (VCN 5.0 = Mesa av1 VER_2, decode tier 2 with the session's 9 slots as picture ids). Hardware context =
// Mesa ac_vcn_dec_calc_ctx_size_av1(VER_2): 13 frame contexts F = align(sizeof(rvcn_av1_vcn4_frame_context_t), 2048) and the
// firmware's per-picture / line buffers sized for 8K (independent of the stream). Message arena: the 4 KiB message page (header +
// decode + dynamic reference table + rvcn_dec_message_av1_t), then at Av1Probs the per-frame segment / film-grain buffer
// (rvcn_dec_av1_segment_fg_t) the IB names as the probability table; 28 KiB in all (with the 4 KiB control arena: bytes()'s 32 KiB).
constexpr uint32_t Av1Frame=(uint32_t(sizeof(n48vcn46::rvcn_av1_vcn4_frame_context_t))+2047u)&~2047u;
constexpr uint32_t Av1Sdb64=((32u*68u+255u)&~255u)*2u*(((1728u+63u)&~63u)/64u),Av1Sdb128=((32u*34u+255u)&~255u)*2u*(((3008u+63u)&~63u)/64u);
constexpr uint32_t Av1Context=(9u+4u)*Av1Frame+9u*64u*34u*512u+9u*64u*34u*256u*5u+
 ((Av1Sdb64>Av1Sdb128?Av1Sdb64:Av1Sdb128)+(((4352u+63u)&~63u)/64u)*(((78u+2u)*3u*32u+255u)&~255u))*2u+68u*512u;
static_assert(Av1Frame==20480u&&Av1Context==13u*20480u+36422656u,"AV1 hardware context (Mesa VER_2)");
constexpr uint32_t Av1Probs=4096u,Av1MessageArena=28672u;
static_assert(72u+sizeof(n48vcn46::rvcn_dec_message_decode_t)+sizeof(n48vcn46::rvcn_dec_message_dynamic_dpb_t2_t)+sizeof(n48vcn46::rvcn_dec_message_av1_t)<=Av1Probs&&
 Av1Probs+sizeof(n48vcn46::rvcn_dec_av1_segment_fg_t)<=Av1MessageArena&&!(Av1MessageArena&4095u)&&Av1MessageArena+4096u<=32768u,"AV1 message arena");
static_assert(N48V_AV1_MSG_BYTES==sizeof(n48vcn46::rvcn_dec_message_av1_t)&&N48V_AV1_FG_BYTES==sizeof(n48vcn46::rvcn_dec_av1_segment_fg_t),"AV1 side area = Mesa structs");
inline bool av1(const n48v_create&c){return c.codec==N48V_CODEC_AV1;}
inline bool av1_10(const n48v_create&c){return c.codec==N48V_CODEC_AV1&&c.profile==2;}
// 0.1.91 AV1-END
inline uint32_t rowBytes(const n48v_create&c){return (hevc10(c)||vp9_10(c)||av1_10(c)/* 0.1.91 */)?c.width*2u:c.width;}
inline bool createValid(const n48v_create&c){
 if(c.reserved&~N48V_CREATE_KNOWN_FLAGS)return false;
 if(enc(c))return encCreateValid(c);   // REVIEW 955
 // REVIEW 939
 if(c.codec==N48V_CODEC_VP9)return c.version==1&&c.width>=16&&c.width<=4096&&c.height>=16&&c.height<=2304&&!((c.width|c.height)&1)&&
    (c.profile==0||c.profile==2/* 0.0.998: 10-bit */)&&!c.level&&c.max_dpb==N48V_VP9_SLOTS;
 // AV1 Main, 8-bit (profile 0) or 10-bit (profile 2), as VP9
 if(c.codec==N48V_CODEC_AV1)return c.version==1&&c.width>=16&&c.width<=4096&&c.height>=16&&c.height<=2304&&!((c.width|c.height)&1)&&
    (c.profile==0||c.profile==2)&&!c.level&&c.max_dpb==N48V_AV1_SLOTS;
 // REVIEW 941
 // 0.1.170: HEVC up to 8192x4352 (VCN 5.0's HEVC limit: upstream amdgpu vcn_v5_0_0 codec table). A picture larger than the view (huge())
 // has no picture in the view: only N48V_OUT_SURFACE into a cached surface with its own GART range (N48V_FLAG_HUGE).
 if(c.codec==N48V_CODEC_HEVC)return c.version==1&&c.width>=16&&c.width<=kHevcMaxW&&c.height>=16&&c.height<=kHevcMaxH&&!((c.width|c.height)&1)&&
    (c.profile==1||c.profile==2/* REVIEW 942: Main10 */)&&!c.level&&c.max_dpb>=2&&c.max_dpb<=17;
 if(c.version!=1||c.codec!=1||c.width<16||c.width>4096||c.height<16||c.height>2304||((c.width|c.height)&1)||
    (c.profile!=66&&c.profile!=77&&c.profile!=100)||!c.max_dpb||c.max_dpb>17)return false;
 switch(c.level){case 10:case 11:case 12:case 13:case 20:case 21:case 22:case 30:case 31:case 32:case 40:case 41:case 42:case 50:case 51:case 52:case 60:case 61:case 62:return true;default:return false;}
}
inline bool streamConfigValid(const n48v_create&c){return !c.reserved&&createValid(c);}
inline Layout layout(const n48v_create&c){
 Layout l{};if(!createValid(c))return l;
 if(enc(c))return encLayout(c);   // REVIEW 955
 // REVIEW 939-BEGIN: the reference areas are whole pages each (dpb / max_dpb), 64-aligned as Mesa's VCN 5 alignment.
 if(vp9_10(c)){   // Pitch in bytes, 256 samples per alignment step as the 8-bit VP9 output
  l.codedW=align(c.width,8);l.codedH=align(c.height,8);l.pitch=2u*align(c.width,256);
  l.chroma=l.pitch*align(c.height,64);l.output=align(l.chroma*3/2,4096);
  l.dpbPitch=align(c.width,64);l.dpbUV=l.dpbPitch/2;l.dpbH=align(c.height,64);
  l.dpb=align(l.dpbPitch*l.dpbH*3,4096)*c.max_dpb;
  l.hw=Vp9Context10;l.context=align(n48vcn46::SwContext+l.hw,4096);return l;
 }
 if(vp9(c)){
  l.codedW=align(c.width,8);l.codedH=align(c.height,8);l.pitch=align(c.width,256);
  l.chroma=l.pitch*align(c.height,64);l.output=align(l.chroma*3/2,4096);
  l.dpbPitch=align(c.width,64);l.dpbUV=l.dpbPitch/2;l.dpbH=align(c.height,64);
  l.dpb=align(l.dpbPitch*l.dpbH*3/2,4096)*c.max_dpb;
  l.hw=Vp9Context;l.context=align(n48vcn46::SwContext+l.hw,4096);return l;
 }
 // REVIEW 939-END
 // AV1 as VP9 (reference areas whole pages, 64-aligned; P010 twice the bytes), its own context and a 28 KiB message arena.
 if(av1(c)){
  const bool ten=av1_10(c);
  l.codedW=align(c.width,8);l.codedH=align(c.height,8);l.pitch=(ten?2u:1u)*align(c.width,256);
  l.chroma=l.pitch*align(c.height,64);l.output=align(l.chroma*3/2,4096);
  l.dpbPitch=align(c.width,64);l.dpbUV=l.dpbPitch/2;l.dpbH=align(c.height,64);
  l.dpb=align(ten?l.dpbPitch*l.dpbH*3u:l.dpbPitch*l.dpbH*3u/2u,4096)*c.max_dpb;
  l.hw=Av1Context;l.context=align(n48vcn46::SwContext+l.hw,4096);l.msg=Av1MessageArena;return l;
 }
 // REVIEW 941-BEGIN: the coded picture may be up to 63 samples larger than the visible one; every size here covers that.
 // Hardware context = Mesa calc_ctx_size_hevc (8 bit).
 // REVIEW 942-BEGIN: Main10. Output = linear P010: pitch in bytes (a multiple of 256, i.e. 128 samples). Hardware context = Mesa
 // calc_ctx_size_hevc, 10-bit branch.
 if(hevc10(c)){
  l.codedW=align(c.width,8);l.codedH=align(c.height,8);l.pitch=2u*align(c.width,128);
  l.chroma=l.pitch*align(c.height,64);l.output=align(l.chroma*3/2,4096);
  l.dpbPitch=align(c.width,64);l.dpbUV=l.dpbPitch/2;l.dpbH=align(c.height,64);
  l.dpb=align(l.dpbPitch*l.dpbH*3,4096)*c.max_dpb;
  const uint32_t wCtb=l.dpbPitch>>6,hCtb=l.dpbH>>6,perRow=align(wCtb*16u*16u,256),mbAddr=(l.dpbH*8u+2047u)/2048u;
  l.hw=c.max_dpb*perRow*hCtb+4096u/16u*(32u+16u*4u)+2u*(mbAddr*2u*2048u+1024u);l.context=align(n48vcn46::SwContext+l.hw,4096);return l;
 }
 // REVIEW 942-END
 if(hevc(c)){
  l.codedW=align(c.width,8);l.codedH=align(c.height,8);l.pitch=align(c.width,256);
  l.chroma=l.pitch*align(c.height,64);l.output=align(l.chroma*3/2,4096);
  l.dpbPitch=align(c.width,64);l.dpbUV=l.dpbPitch/2;l.dpbH=align(c.height,64);
  l.dpb=align(l.dpbPitch*l.dpbH*3/2,4096)*c.max_dpb;
  l.hw=((l.dpbPitch+255)/16)*((l.dpbH+255)/16)*16*c.max_dpb+52u*1024u;l.context=align(n48vcn46::SwContext+l.hw,4096);return l;
 }
 // REVIEW 941-END
 l.codedW=align(c.width,16);l.codedH=align(c.height,16);l.pitch=align(l.codedW,256);
 l.chroma=l.pitch*align(l.codedH,64);l.output=align(l.chroma*3/2,4096);
 l.dpbPitch=align(l.codedW,64);l.dpbUV=align(l.codedW/2,64);l.dpbH=align(l.codedH,64);
 l.dpb=align(l.dpbPitch*l.dpbH*3/2,1024)*c.max_dpb;
 l.hw=c.max_dpb*align((l.codedW/16)*align(l.codedH/16,2)*192,256);
 l.context=align(n48vcn46::SwContext+l.hw,4096);return l;
}
// 0.1.179: single source of truth for the six 16 KiB-aligned VRAM arenas (VRAMBumpAllocator rounds every request up to 16 KiB):
//   [0] message / encoder IB   [1] bitstream (1 page for encode)   [2] context   [3] DPB / recon   [4] private picture   [5] control
inline void arenaSizes(const Layout&l,uint64_t(&sz)[6]){
 const uint64_t raw[6]={
  l.enc?uint64_t(EncIbBytes):(l.msg?uint64_t(l.msg):4096ull),
  l.enc?4096ull:uint64_t(N48V_MAX_BITSTREAM),
  uint64_t(l.context),
  align64(uint64_t(l.dpb),4096ull),
  l.enc?4096ull:uint64_t(l.output),
  4096ull
 };
 for(unsigned i=0;i<6;++i)sz[i]=align64(raw[i],16384ull);
}
inline uint64_t bytes(const Layout&l){
 uint64_t sz[6];arenaSizes(l,sz);
 return sz[0]+sz[1]+sz[2]+sz[3]+sz[4]+sz[5];
}
// Conservative CPU-visible estimate (everything except reference / recon storage in arena 3).
inline uint64_t conservativeVis(const Layout&l){
 uint64_t sz[6];arenaSizes(l,sz);
 return sz[0]+sz[1]+sz[2]+sz[4]+sz[5];
}
inline uint64_t visibleBytes(const Layout&l){return conservativeVis(l);}
// Minimum mandatory CPU-visible bytes: includes decoder arena 4 iff CPU BAR0 readback must remain available.
inline uint64_t minRequiredVis(const Layout&l,bool requireVisArena4){
 uint64_t sz[6];arenaSizes(l,sz);
 const bool need4=requireVisArena4&&!l.enc;
 return sz[0]+sz[1]+sz[2]+(need4?sz[4]:0ull)+sz[5];
}
// Admission of a new session before anything is allocated.
inline bool admits(unsigned active,uint64_t allocated,uint64_t allocatedVisible,const Layout&l,bool requireVisArena4=true){
 const uint64_t tot=bytes(l),vis=minRequiredVis(l,requireVisArena4);
 return active<kDecodeSlots&&allocated<=Budget&&tot<=Budget-allocated&&allocatedVisible<=VisibleBudget&&vis<=VisibleBudget-allocatedVisible;
}
constexpr int kArenaPlaced=-1,kArenaReserveRefused=-2;
// Pure 6-arena placement shared by kernel allocate() and host allocator models:
//  - reserveOk(total, minVis) failure -> badArena = kArenaReserveRefused (-2), zero pool touches;
//  - mandatory visible arenas ({0,1,2,4,5} when requireVisArena4 && !l.enc, else {0,1,2,5}) placed largest-first;
//  - optional-visible arena 4 placed in visible pool only while visExtraOk(sz[4]) holds, else high pool (hugeOut: high first);
//  - arena 3 (DPB / recon) placed in high pool first, spilling to visible pool only while visExtraOk(sz[3]) holds;
//  - on any arena failure (badArena = 0..5), partial allocations are freed immediately and a[0..5] cleared.
template<class AllocT,class ReserveFn,class VisExtraOkFn,class VisAllocFn,class VisFreeFn,class VisLeftFn,
         class HiAvailFn,class HiAllocFn,class HiOwnsFn,class HiFreeFn>
inline bool placeArenas(const Layout&l,bool requireVisArena4,AllocT(&a)[6],
                        ReserveFn&&reserveOk,VisExtraOkFn&&visExtraOk,VisAllocFn&&visAlloc,VisFreeFn&&visFree,VisLeftFn&&visLeft,
                        HiAvailFn&&hiAvail,HiAllocFn&&hiAlloc,HiOwnsFn&&hiOwns,HiFreeFn&&hiFree,
                        int*outBadArena=nullptr,uint64_t*outVisLeftBeforeCleanup=nullptr){
 for(unsigned i=0;i<6;++i)a[i]={};
 uint64_t sz[6];arenaSizes(l,sz);
 const uint64_t total=sz[0]+sz[1]+sz[2]+sz[3]+sz[4]+sz[5];
 const bool need4=requireVisArena4&&!l.enc;
 const uint64_t minVis=sz[0]+sz[1]+sz[2]+(need4?sz[4]:0ull)+sz[5];
 if(!reserveOk(total,minVis)){
  if(outVisLeftBeforeCleanup)*outVisLeftBeforeCleanup=visLeft();
  if(outBadArena)*outBadArena=kArenaReserveRefused;
  return false;
 }
 unsigned reqIdx[5]={0u,1u,2u,need4?4u:5u,5u};
 const unsigned reqN=need4?5u:4u;
 for(unsigned i=0;i<reqN;++i){
  for(unsigned j=i+1;j<reqN;++j){
   if(sz[reqIdx[j]]>sz[reqIdx[i]]||(sz[reqIdx[j]]==sz[reqIdx[i]]&&reqIdx[j]<reqIdx[i])){
    const unsigned tmp=reqIdx[i];reqIdx[i]=reqIdx[j];reqIdx[j]=tmp;
   }
  }
 }
 int bad=kArenaPlaced;
 for(unsigned k=0;k<reqN;++k){
  const unsigned idx=reqIdx[k];
  if(!visAlloc(sz[idx],&a[idx])){bad=int(idx);break;}
 }
 if(bad==kArenaPlaced&&!need4){
  const bool hugeOut=!l.enc&&uint64_t(l.output)>kViewPictureBytes;
  bool got4=false;
  if(hugeOut){
   got4=(hiAvail()&&hiAlloc(sz[4],&a[4]))||(visExtraOk(sz[4])&&visAlloc(sz[4],&a[4]));
  }else{
   got4=(visExtraOk(sz[4])&&visAlloc(sz[4],&a[4]))||(hiAvail()&&hiAlloc(sz[4],&a[4]));
  }
  if(!got4)bad=4;
 }
 if(bad==kArenaPlaced){
  const bool got3=(hiAvail()&&hiAlloc(sz[3],&a[3]))||(visExtraOk(sz[3])&&visAlloc(sz[3],&a[3]));
  if(!got3)bad=3;
 }
 if(outVisLeftBeforeCleanup)*outVisLeftBeforeCleanup=visLeft();
 if(outBadArena)*outBadArena=bad;
 if(bad==kArenaPlaced)return true;
 for(unsigned i=0;i<6;++i){
  if(a[i].size){if(hiOwns(a[i]))hiFree(a[i]);else visFree(a[i]);}
  a[i]={};
 }
 return false;
}
// Streaming check of the COPIED slice-only Annex B snapshot. SPS/PPS/SEI or
// address-bearing firmware bytes never enter the decoder's bitstream buffer.
struct AnnexB {
 unsigned zeros=0,nals=0,payload=0;bool header=false,bad=false;
 void feed(const uint8_t*src,unsigned n,unsigned flags){
  for(unsigned i=0;i<n;++i){const unsigned v=src[i];
   if(header){if((v&128)||(v&31)!=((flags&1)?5u:1u)||bool(v&0x60)!=bool(flags&2))bad=true;
    header=false;zeros=0;payload=0;continue;}
   if(v==1&&zeros>=2){if(nals&&payload<=zeros)bad=true;++nals;header=true;zeros=0;continue;}
   if(!nals&&v)bad=true;
   if(nals)++payload;
   zeros=v==0?zeros+1:0;
  }
 }
 bool valid()const{return !bad&&nals&&!header&&payload>zeros;}
};
struct Slot {uint64_t fence;uint32_t frame;int32_t poc[2];bool valid;};
// REVIEW 941-BEGIN: streaming check of the COPIED HEVC snapshot: Annex B, slice segment NAL units only (types 0..9 and
// 16..21), layer 0, no forbidden bit. Parameter sets / SEI never enter the decoder's bitstream buffer.
struct HevcAnnexB {
 unsigned zeros=0,nals=0,payload=0,header=0;bool bad=false;
 void feed(const uint8_t*src,unsigned n){
  for(unsigned i=0;i<n;++i){const unsigned v=src[i];
   if(header==2){const unsigned t=(v>>1)&63u;if((v&128u)||(t>9u&&t<16u)||t>21u||(v&1u))bad=true;header=1;continue;}
   if(header==1){if((v&0xf8u)||!(v&7u))bad=true;header=0;zeros=0;payload=0;continue;}
   if(v==1&&zeros>=2){if(nals&&payload<=zeros)bad=true;++nals;header=2;zeros=0;continue;}
   if(!nals&&v)bad=true;
   if(nals)++payload;
   zeros=v==0?zeros+1:0;
  }
 }
 bool valid()const{return !bad&&nals&&!header&&payload>zeros;}
};
// REVIEW 941-END
struct Session {
 uint64_t owner,lastFence;uint32_t handle;bool live,uncertain;
 n48v_create config;Slot slots[17];
 uint32_t encPictures,encRecon,encRc,encBytes;   // REVIEW 955: pictures since the last sequence start, last written reconstructed picture, rate mode, last frame size
};
// N48V_OUT_SURFACE. The rows the decoder may write: the picture height rounded to 16 (Mesa's VCN target surfaces).
constexpr uint64_t kSurfaceMaxBytes=32ull<<20;   // the session's GART window (SysBytes)
// 0.1.170: a session larger than 4096x2304 (the bound of every earlier kernel), or whose picture does not fit the view (8K HEVC: ~100 MiB
// of P010; a 5120x2160 P010 surface already reaches past the 32 MiB window). Its surfaces never use the window: each gets its own range
// of the surface arena, at most kSurfaceHugeMaxBytes (8192x4352 P010 reaches ~104 MiB; 0.1.171: the arena is ~150 MiB, so one at a time).
constexpr uint64_t kSurfaceHugeMaxBytes=124ull<<20;
inline bool huge(const n48v_create&c){return createValid(c)&&!enc(c)&&(c.width>4096u||c.height>2304u||layout(c).output>kViewPictureBytes);}
inline bool requireVisibleArena4(const n48v_create&c,const Layout&l,bool sysViewReady){
 if(l.enc||huge(c))return false;
 return !((c.reserved&N48V_CREATE_F_SYS_OUT)&&sysViewReady);
}
inline uint32_t openedOutMask(const n48v_create&c,const Layout&l,bool arena4Visible,bool sysViewReady){
 if(l.enc)return N48V_OPENED_CONTRACT|(sysViewReady?N48V_OPENED_OUT_SYS:0u);
 if(huge(c))return N48V_OPENED_CONTRACT|(sysViewReady?N48V_OPENED_OUT_DIRECT:0u);
 return N48V_OPENED_CONTRACT|(arena4Visible?N48V_OPENED_OUT_CPU:0u)|
  ((sysViewReady&&uint64_t(l.output)<=kViewPictureBytes)?N48V_OPENED_OUT_SYS:0u)|
  (sysViewReady?N48V_OPENED_OUT_DIRECT:0u);
}
inline uint64_t surfaceCap(const n48v_create&c){return huge(c)?kSurfaceHugeMaxBytes:kSurfaceMaxBytes;}
// output_offset is the luma plane's address and need not be page-aligned: the wired range starts at its page.
inline uint32_t surfaceLumaOff(const n48v_decode&d){return uint32_t(d.output_offset&4095ull);}
inline uint64_t surfaceBytes(const n48v_create&c,const n48v_decode&d){
 const uint64_t b=uint64_t(surfaceLumaOff(d))+uint64_t(d.output_chroma_offset)+uint64_t(d.output_pitch)*(align(c.height,16)/2u);return (b+4095ull)&~4095ull;
}
// The farthest byte of the window the decoder could write for this request, were it to round the pitch up to 512 bytes (256
// samples of a 10-bit picture: review 0.1.0 L1) and the rows up to a 64-row block, with the 96 rows of review 999 #2 and one page on top. Everything in the window after the wired pages is
// the view's own memory, so a request whose reach is inside the window cannot write anything but the caller's range and the view.
inline uint64_t surfaceReach(const n48v_create&c,const n48v_decode&d){
 const uint64_t p=align(d.output_pitch,512),h=align(c.height,64),luma=p*h,ch=uint64_t(d.output_chroma_offset);
 return uint64_t(surfaceLumaOff(d))+(ch>luma?ch:luma)+p*(h/2u)+p*96ull+4096ull;
}
// Review 999 #2: a stream may code more rows / columns than the session's picture (HEVC coded size up to +56, VP9 superblocks). Rows past
// the wired range then land in the window's following pages, which are the view's own: the request must leave 96 rows of the window
// (64 luma + 32 chroma) after its range, so that no write leaves the window.
inline uint64_t surfaceMargin(const n48v_decode&d){return uint64_t(d.output_pitch)*96ull;}
// The shape native() can check with the height alone (it has no session config): alignment to 16, the second plane after the
// first one's rows, the reach inside the window.
inline bool surfaceShape(uint32_t height,const n48v_decode&d,uint64_t cap=kSurfaceMaxBytes){
 n48v_create c{};c.height=height;
 return height&&d.output_offset>=4096ull&&!(d.output_offset&15ull)&&d.output_offset<0x00007fffffe00000ull&&
  d.output_pitch&&d.output_pitch<=16384u&&!(d.output_pitch&15u)&&!(d.output_chroma_offset&15u)&&
  uint64_t(d.output_chroma_offset)>=uint64_t(d.output_pitch)*align(height,16)&&surfaceReach(c,d)<=cap;
}
inline bool surfaceValid(const n48v_create&c,const n48v_decode&d){
 const uint64_t cap=surfaceCap(c);
 return (d.reserved&1u)&&d.output_pitch>=rowBytes(c)&&surfaceShape(c.height,d,cap)&&surfaceBytes(c,d)+surfaceMargin(d)<=cap;
}
inline bool outputOrSurfaceValid(const n48v_create&c,const n48v_decode&d,uint64_t cap);
inline bool outputValid(const n48v_create&c,const n48v_decode&d,uint64_t cap){
 if(d.output_pitch<(hevc10(c)?2u*align(c.width,128):(vp9_10(c)||av1_10(c))?2u*align(c.width,256):align(c.width,256))/* REVIEW 942, 0.0.998, 0.1.91 */||d.output_pitch>16384||(d.output_pitch&255)||
    (d.output_offset&4095)||(d.output_chroma_offset&4095)||d.output_chroma_offset<uint64_t(d.output_pitch)*c.height)return false;
 return span(d.output_offset,uint64_t(d.output_chroma_offset)+uint64_t(d.output_pitch)*(c.height/2),cap);
}
// REVIEW 939-BEGIN
inline bool outputOrSurfaceValid(const n48v_create&c,const n48v_decode&d,uint64_t cap){return (d.reserved&4u)?surfaceValid(c,d):outputValid(c,d,cap);}
inline bool reservedValid(uint32_t r){return r<=15u&&(!(r&4u)||(r&1u))&&(!(r&8u)||(r&4u));}   // 1 view output, 2 view bitstream, 4 surface output (with 1), 8 plane offsets (with 4, 0.1.0)
inline bool vp9Valid(const Session&s,const n48v_decode&d,uint64_t inputBytes,uint64_t outputBytes){
 const auto&c=s.config;
 if(!s.live||s.uncertain||!createValid(c)||d.version!=1||d.handle!=s.handle||!d.fence||d.fence<=s.lastFence||
    !reservedValid(d.reserved)||!d.bitstream_bo||!d.output_bo||d.bitstream_bo==d.output_bo||!d.bitstream_bytes||d.bitstream_bytes>N48V_MAX_BITSTREAM||
    !span(d.bitstream_offset,d.bitstream_bytes,inputBytes)||!outputOrSurfaceValid(c,d,outputBytes))return false;
 const auto*raw=reinterpret_cast<const uint8_t*>(&d.pic);
 for(unsigned i=sizeof(n48v_vp9);i<sizeof d.pic;++i)if(raw[i])return false;
 const auto&p=*reinterpret_cast<const n48v_vp9*>(raw);
 if((p.flags&~0x3ffeu)||!p.header_bytes||!p.compressed_bytes||uint64_t(p.header_bytes)+p.compressed_bytes>=d.bitstream_bytes||
    p.slot>=N48V_VP9_SLOTS||p.reserved||p.pad||p.frame_context_idx>3||p.reset_frame_context>3||p.interp_filter>4||
    p.filter_level>63||p.sharpness>7||p.log2_tile_cols>6||p.log2_tile_rows>2||p.seg_abs_delta>1)return false;
 for(auto v:p.pad2)if(v)return false;
 for(auto v:p.sign_bias)if(v>1)return false;
 for(auto v:p.seg_feature_mask)if(v>15)return false;
 for(const auto&a:p.lf_level)for(const auto&b:a)for(auto v:b)if(v>63)return false;
 const bool intra=!(p.flags&2u)||(p.flags&8u);
 for(unsigned i=0;i<3;++i){
  if(intra){if(p.ref_slot[i]!=N48V_VP9_NONE||p.ref_fence[i])return false;continue;}
  if(p.ref_slot[i]>=N48V_VP9_SLOTS||p.ref_slot[i]==p.slot)return false;
  const auto&q=s.slots[p.ref_slot[i]];if(!q.valid||q.fence!=p.ref_fence[i])return false;
 }
 return true;
}
// REVIEW 939-END
// REVIEW 941-BEGIN
inline bool hevcValid(const Session&s,const n48v_decode&d,uint64_t inputBytes,uint64_t outputBytes){
 const auto&c=s.config;
 if(!s.live||s.uncertain||!createValid(c)||d.version!=1||d.handle!=s.handle||!d.fence||d.fence<=s.lastFence||
    !reservedValid(d.reserved)||!d.bitstream_bo||!d.output_bo||d.bitstream_bo==d.output_bo||!d.bitstream_bytes||d.bitstream_bytes>N48V_MAX_BITSTREAM||
    !span(d.bitstream_offset,d.bitstream_bytes,inputBytes)||!outputOrSurfaceValid(c,d,outputBytes))return false;
 const auto*raw=reinterpret_cast<const uint8_t*>(&d.pic);
 for(unsigned i=sizeof(n48v_hevc);i<sizeof d.pic;++i)if(raw[i])return false;
 const auto&p=*reinterpret_cast<const n48v_hevc*>(raw);
 if((p.sps_flags&~0xffu)||(p.pps_flags&~0xfffffu)||(p.coded_width&7u)||(p.coded_height&7u)||p.coded_width<c.width||p.coded_height<c.height||
    p.coded_width-c.width>=64u||p.coded_height-c.height>=64u||p.slot>=c.max_dpb||p.ref_count>16u||p.ref_count>=c.max_dpb||p.flags>1u||p.st_rps_bits>0xffffu||
    p.chroma_format!=1||p.bit_depth_luma_minus8!=(hevc10(c)?2:0)||p.bit_depth_chroma_minus8!=(hevc10(c)?2:0)/* REVIEW 942 */||p.log2_max_pic_order_cnt_lsb_minus4>12||
    p.sps_max_dec_pic_buffering_minus1>15||p.log2_min_luma_coding_block_size_minus3>3||
    p.log2_min_luma_coding_block_size_minus3+p.log2_diff_max_min_luma_coding_block_size>3||p.log2_min_transform_block_size_minus2>3||
    p.log2_min_transform_block_size_minus2+p.log2_diff_max_min_transform_block_size>3||p.max_transform_hierarchy_depth_inter>4||
    p.max_transform_hierarchy_depth_intra>4||p.pcm_sample_bit_depth_luma_minus1>7||p.pcm_sample_bit_depth_chroma_minus1>7||
    p.log2_min_pcm_luma_coding_block_size_minus3>2||p.log2_min_pcm_luma_coding_block_size_minus3+p.log2_diff_max_min_pcm_luma_coding_block_size>2||
    p.num_extra_slice_header_bits>2||p.num_short_term_ref_pic_sets>64||p.num_long_term_ref_pic_sps>32||
    p.num_ref_idx_l0_default_active_minus1>14||p.num_ref_idx_l1_default_active_minus1>14||
    p.pps_cb_qp_offset< -12||p.pps_cb_qp_offset>12||p.pps_cr_qp_offset< -12||p.pps_cr_qp_offset>12||
    p.pps_beta_offset_div2< -6||p.pps_beta_offset_div2>6||p.pps_tc_offset_div2< -6||p.pps_tc_offset_div2>6||
    p.diff_cu_qp_delta_depth>3||p.num_tile_columns_minus1>19||p.num_tile_rows_minus1>21||p.log2_parallel_merge_level_minus2>4||
    p.init_qp_minus26< -26||p.init_qp_minus26>25||(p.highest_tid>6&&p.highest_tid!=0xff)||p.non_ref>1)return false;
 // Scaling lists come through the caller's view; without them the stream may not ask for scaling lists.
 if(bool(p.sps_flags&1u)!=bool(p.flags&1u))return false;
 if((p.flags&1u)&&(!(d.reserved&2u)||d.bitstream_offset||d.bitstream_bytes>N48V_SIDE_OFFSET))return false;
 uint32_t used=0;
 for(unsigned i=0;i<16;++i){const auto&r=p.refs[i];
  if(i>=p.ref_count){if(r.poc||r.slot||r.long_term||r.pad[0]||r.pad[1])return false;continue;}
  if(r.slot>=c.max_dpb||r.slot==p.slot||(used&(1u<<r.slot))||r.long_term>1||r.pad[0]||r.pad[1])return false;
  used|=1u<<r.slot;const auto&q=s.slots[r.slot];
  if(!q.valid||q.poc[0]!=r.poc)return false;
 }
 for(unsigned i=0;i<8;++i){
  if((p.st_before[i]!=N48V_HEVC_NONE&&p.st_before[i]>=p.ref_count)||(p.st_after[i]!=N48V_HEVC_NONE&&p.st_after[i]>=p.ref_count)||
     (p.lt_curr[i]!=N48V_HEVC_NONE&&p.lt_curr[i]>=p.ref_count))return false;
 }
 return true;
}
// REVIEW 941-END
// 0.1.91 AV1-BEGIN: the DECODE record (struct n48v_av1). The frame itself (rvcn_dec_message_av1_t + segment / film-grain buffer)
// is in the caller's view and is checked on the kernel's own copy (av1SideValid) before anything is built from it.
inline bool av1Valid(const Session&s,const n48v_decode&d,uint64_t inputBytes,uint64_t outputBytes){
 const auto&c=s.config;
 if(!s.live||s.uncertain||!createValid(c)||!av1(c)||d.version!=1||d.handle!=s.handle||!d.fence||d.fence<=s.lastFence||
    !reservedValid(d.reserved)||!(d.reserved&N48V_IN_SYSTEM)||!d.bitstream_bo||!d.output_bo||d.bitstream_bo==d.output_bo||!d.bitstream_bytes||
    d.bitstream_bytes>N48V_AV1_SIDE_OFFSET||!span(d.bitstream_offset,d.bitstream_bytes,N48V_AV1_SIDE_OFFSET)||
    !span(d.bitstream_offset,d.bitstream_bytes,inputBytes)||!outputOrSurfaceValid(c,d,outputBytes))return false;
 const auto*raw=reinterpret_cast<const uint8_t*>(&d.pic);
 for(unsigned i=sizeof(n48v_av1);i<sizeof d.pic;++i)if(raw[i])return false;
 const auto&p=*reinterpret_cast<const n48v_av1*>(raw);
 if(p.slot>=N48V_AV1_SLOTS||p.flags)return false;
 for(auto v:p.pad)if(v)return false;
 for(unsigned j=0;j<8;++j){
  if(p.ref_slot[j]==N48V_AV1_NONE){if(p.ref_fence[j])return false;continue;}
  if(p.ref_slot[j]>=N48V_AV1_SLOTS||p.ref_slot[j]==p.slot)return false;
  const auto&q=s.slots[p.ref_slot[j]];if(!q.valid||q.fence!=p.ref_fence[j])return false;
 }
 for(auto v:p.frame_refs)if(v!=N48V_AV1_NONE&&(v>=8u||p.ref_slot[v]==N48V_AV1_NONE))return false;
 return true;
}
// The kernel's copy of the caller's rvcn_dec_message_av1_t (n48v_decode already passed av1Valid). Refused unless chroma_format is 1,
// 1 <= tile_cols, tile_rows <= 64, tile_cols * tile_rows <= 256, every tile lies inside the bitstream range with size > 0 and
// tile_info past the tile count is zero (vcn_service_abi.h). Also refused, as no AV1 stream has them: frame_type > 3,
// primary_ref_frame > 7, context_update_tile_id outside the tiles, an intra frame (key / intra-only) with a reference
// (frame_refs) or a primary_ref_frame other than 7 (none), an inter frame without all seven references.
inline bool av1SideValid(const n48v_decode&d,const n48vcn46::rvcn_dec_message_av1_t&m){
 const auto&p=*reinterpret_cast<const n48v_av1*>(&d.pic);
 if(m.chroma_format!=1||m.tile_cols<1||m.tile_cols>64||m.tile_rows<1||m.tile_rows>64||m.frame_type>3||m.primary_ref_frame>7)return false;
 const uint32_t n=uint32_t(m.tile_cols)*m.tile_rows;
 if(n>256||m.context_update_tile_id>=n)return false;
 for(uint32_t i=0;i<256;++i){const auto&t=m.tile_info[i];
  if(i>=n){if(t.offset||t.size)return false;continue;}
  if(!t.size||uint64_t(t.offset)+t.size>d.bitstream_bytes)return false;
 }
 const bool intra=m.frame_type==0||m.frame_type==2;
 for(auto v:p.frame_refs)if(intra?v!=N48V_AV1_NONE:v==N48V_AV1_NONE)return false;
 if(intra&&m.primary_ref_frame!=7)return false;
 return true;
}
// 0.1.91 AV1-END
inline bool pictureValid(const Session&s,const n48v_decode&d,uint64_t inputBytes,uint64_t outputBytes){
 if(vp9(s.config))return vp9Valid(s,d,inputBytes,outputBytes);   // REVIEW 939
 if(hevc(s.config))return hevcValid(s,d,inputBytes,outputBytes);   // REVIEW 941
 if(av1(s.config))return av1Valid(s,d,inputBytes,outputBytes);   // 0.1.91
 const auto&c=s.config;const auto&p=d.pic;
 if(!s.live||s.uncertain||!createValid(c)||d.version!=1||d.handle!=s.handle||!d.fence||d.fence<=s.lastFence||
    !reservedValid(d.reserved)/* REVIEW 936: 1 = system-memory output */||!d.bitstream_bo||!d.output_bo||d.bitstream_bo==d.output_bo||!d.bitstream_bytes||d.bitstream_bytes>N48V_MAX_BITSTREAM||
    !span(d.bitstream_offset,d.bitstream_bytes,inputBytes)||!outputOrSurfaceValid(c,d,outputBytes))return false;
 if((p.sps_flags&~0x1du)||!(p.sps_flags&4)||p.pps_flags>0x1ff||((p.pps_flags>>4)&3)==3||
    p.log2_frame_minus4>12||p.poc_type>2||p.log2_poc_minus4>12||(!p.poc_type?false:p.log2_poc_minus4!=0)||
    p.max_refs>16||p.max_refs>=c.max_dpb||p.init_qp_minus26< -26||p.init_qp_minus26>25||
    p.init_qs_minus26< -26||p.init_qs_minus26>25||p.chroma_qp_offset< -12||p.chroma_qp_offset>12||
    p.second_chroma_qp_offset< -12||p.second_chroma_qp_offset>12||p.default_l0_minus1>31||p.default_l1_minus1>31||
    p.frame_num>=(1u<<(p.log2_frame_minus4+4))||p.slot>=c.max_dpb||p.flags>7||p.ref_count>p.max_refs||
    p.slice_type>2||p.l0_count>32||p.l1_count>32||p.reserved)return false;
 if((c.profile==66&&((p.pps_flags&0x171u)||p.slice_type==1))||(c.profile!=100&&(p.pps_flags&1)))return false;
 if((p.flags&4)&&(!(p.flags&2)||(p.flags&1)))return false;
 if((p.flags&1)&&(!(p.flags&2)||p.slice_type!=2||p.ref_count||p.frame_num))return false;
 if(p.slice_type==2&&(p.l0_count||p.l1_count))return false;
 if(p.slice_type==0&&(!p.l0_count||p.l1_count))return false;
 if(p.slice_type==1&&(!p.l0_count||!p.l1_count))return false;
 uint32_t used=0;
 for(unsigned i=0;i<16;++i){const auto&r=p.refs[i];
  if(i>=p.ref_count){if(r.fence||r.slot||r.frame_num||r.poc[0]||r.poc[1]||r.long_term||r.reserved)return false;continue;}
  if(r.slot>=c.max_dpb||r.slot==p.slot||(used&(1u<<r.slot))||r.long_term>1||r.reserved)return false;
  used|=1u<<r.slot;const auto&q=s.slots[r.slot];
  if(!q.valid||r.fence!=q.fence||r.poc[0]!=q.poc[0]||r.poc[1]!=q.poc[1]||
     (r.long_term?r.frame_num>15:r.frame_num!=q.frame))return false;
 }
 for(unsigned i=0;i<32;++i){if(i<p.l0_count?p.list0[i]>=p.ref_count:p.list0[i]!=255)return false;
  if(i<p.l1_count?p.list1[i]>=p.ref_count:p.list1[i]!=255)return false;}
 for(const auto&row:p.scaling4)for(auto v:row)if(!v)return false;
 for(const auto&row:p.scaling8)for(auto v:row)if(!v)return false;
 return true;
}
inline void completed(Session&s,const n48v_decode&d){
 // REVIEW 939: a VP9 picture only (re)writes its own slot; the others stay what they were.
 if(vp9(s.config)){s.slots[reinterpret_cast<const n48v_vp9*>(&d.pic)->slot]={d.fence,0,{0,0},true};s.lastFence=d.fence;return;}
 // AV1 as VP9 (the caller keeps the reference names; a slot holds its picture until the caller writes it again).
 if(av1(s.config)){s.slots[reinterpret_cast<const n48v_av1*>(&d.pic)->slot]={d.fence,0,{0,0},true};s.lastFence=d.fence;return;}
 // REVIEW 941: HEVC keeps the pictures of its reference picture set and the new one; every other slot is free again.
 if(hevc(s.config)){
  const auto&p=*reinterpret_cast<const n48v_hevc*>(&d.pic);bool keep[17]={};
  for(unsigned i=0;i<p.ref_count;++i)keep[p.refs[i].slot]=true;
  for(unsigned i=0;i<17;++i)if(!keep[i])s.slots[i].valid=false;
  s.slots[p.slot]={d.fence,0,{p.poc,0},true};s.lastFence=d.fence;return;
 }
 bool kept[17]={};for(unsigned i=0;i<d.pic.ref_count;++i)kept[d.pic.refs[i].slot]=true;
 for(unsigned i=0;i<17;++i)if(!kept[i])s.slots[i].valid=false;
 auto&q=s.slots[d.pic.slot];q={d.fence,(d.pic.flags&4)?0:d.pic.frame_num,{d.pic.poc[0],d.pic.poc[1]},(d.pic.flags&2)!=0};s.lastFence=d.fence;
}
// Handles monotonically increase, never wrap/reuse. Ownership is native slot+id.
struct Sessions {
 Session s[kDecodeSlots];uint32_t generation;
 unsigned count()const{unsigned n=0;for(const auto&v:s)n+=v.live;return n;}
 Session*find(uint64_t owner,uint32_t handle){for(auto&v:s)if(v.live&&v.owner==owner&&v.handle==handle)return &v;return nullptr;}
 Session*claim(uint64_t owner,const n48v_create&c){
  if(!owner||!createValid(c)||generation==UINT32_MAX)return nullptr;
  // An encoder needs a slot with the system-memory view (0..kSysSlots-1); a decoder takes any free slot.
  // So does AV1 (its frame record and tile data come through the view).
  const unsigned lim=(enc(c)||av1(c))?kSysSlots:kDecodeSlots;
  for(unsigned i=0;i<lim;++i){auto&v=s[i];if(!v.live&&!v.uncertain){v={};v.config=c;v.owner=owner;v.handle=++generation;v.live=true;return &v;}}return nullptr;
 }
};
unsigned message(const Session&,const n48v_decode&,uint32_t out[1024],uint64_t dpb=0,const n48vcn46::rvcn_dec_message_av1_t*av1Side=nullptr);   // Av1Side = the kernel's checked copy of the caller's AV1 record
void messageSurface(const Session&,uint32_t out[1024],uint32_t pitch,uint32_t chroma,uint32_t bytes,uint32_t lumaOff);   // 0.0.999, 0.1.0   // REVIEW 939: dpb = reference storage address (VP9 only)
void sessionMessage(const Session&,bool destroy,uint32_t out[14]);
void vp9Defaults(uint32_t out[1024]);   // REVIEW 939: first page of a new VP9 hardware context (default probabilities)
// AV1 default frame context `index` (0..3, Mesa ac_vcn_av1_init_probs VER_2), Av1Frame bytes (zero after the struct); a new
// AV1 hardware context starts with the four of them, index i at SwContext + i * Av1Frame.
void av1Defaults(unsigned index,uint8_t out[Av1Frame]);
unsigned messageAv1(const Session&,const n48v_decode&,uint32_t out[1024],uint64_t dpb,const n48vcn46::rvcn_dec_message_av1_t&side);
// Bounded soft-recovery policy: when a single job or session start fails and the
// VCN ring stop is hardware-proven, park/free the affected session without
// permanently quarantining the service for the remainder of the boot.
constexpr uint32_t kMaxSoftRecoveries=8u;
constexpr uint32_t kSurfRetireMaxActiveTries=6u;
constexpr uint32_t kSurfRetireDeferPowerDown=7u;
enum class SurfRetireStep : uint32_t { Skip=0u, UnmapNow=1u };
enum class SurfRetireFail : uint32_t { Retry=0u, DeferPowerDown=1u, Condemn=2u };
constexpr bool can_soft_recover(bool stopped,bool alreadyUncertain,bool vcn50Requested,bool pspPoisoned,uint32_t recoveriesSoFar){
 return stopped&&!alreadyUncertain&&!vcn50Requested&&!pspPoisoned&&recoveriesSoFar<kMaxSoftRecoveries;
}
constexpr SurfRetireStep surf_retire_step(uint32_t tries,bool powered){
 if(tries==0u)return SurfRetireStep::Skip;
 if(tries>=kSurfRetireDeferPowerDown&&powered)return SurfRetireStep::Skip;
 return SurfRetireStep::UnmapNow;
}
constexpr SurfRetireFail surf_retire_on_fail(uint32_t tries,bool powered){
 if(!powered)return SurfRetireFail::Condemn;
 return tries<kSurfRetireMaxActiveTries?SurfRetireFail::Retry:SurfRetireFail::DeferPowerDown;
}
constexpr bool surf_needs_wake(uint32_t tries){return tries>=1u&&tries<kSurfRetireDeferPowerDown;}
constexpr bool surf_recoverable_after_stop(bool stopped,bool windowFailed,bool vcn50Requested){
 return stopped&&!windowFailed&&!vcn50Requested;
}
// Hard 1 GiB wired surface RAM budget across BOTH active cached entries and permanently
// condemned entries (whose IOMemoryDescriptor remains prepared for DMA safety).
constexpr uint64_t kSurfCacheBytes=1024ull<<20;
constexpr bool surf_budget_admits(uint64_t currentWiredBytes,uint64_t addBytes,uint64_t capBytes=kSurfCacheBytes){
 return addBytes>0ull&&currentWiredBytes<=capBytes&&addBytes<=capBytes-currentWiredBytes;
}
constexpr uint64_t surf_wired_after_release(uint64_t currentWiredBytes,uint64_t entryBytes,bool condemned){
 if(condemned)return currentWiredBytes;
 return currentWiredBytes>=entryBytes?(currentWiredBytes-entryBytes):0ull;
}
#include "vcn_service_enc_pure.h"
}
// VCN48-END
