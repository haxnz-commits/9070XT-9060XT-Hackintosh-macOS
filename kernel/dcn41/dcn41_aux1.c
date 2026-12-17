#include "dcn41_aux1.h"
/* DCN4.1 AUX1 offsets/masks from pinned dcn_4_1_0 headers; native FIFO
 * transaction ordering, status decoding and retry budget from Linux v6.16
 * dce_aux.c (submit_channel_request, get_channel_status, read_channel_reply,
 * release_engine, dce_aux_transfer_with_retries). Already-enabled block only. */
enum { CONTROL=0x16ce,SW_CONTROL=0x16cf,ARB=0x16d0,IRQ=0x16d1,
       STATUS=0x16d2,DATA=0x16d4 };
/* AUX_SW_STATUS fields (DP_AUX1_AUX_SW_STATUS__*__SHIFT). */
enum {
 ST_DONE=1u,ST_TIMEOUT=0xf0u /* RX_TIMEOUT_STATE[6:4] | RX_TIMEOUT[7] */,
 ST_HPD=1u<<9,ST_NON_AUX=1u<<11,
 /* Linux get_channel_status: INVALID_STOP | RECV_NO_DET | RECV_INVALID_H/L. */
 ST_INVALID_LINUX=(1u<<14)|(1u<<20)|(1u<<22)|(1u<<23),
 /* Linux ignores these; kept as (retryable) invalid replies here: RX_OVERFLOW,
  * RX_PARTIAL_BYTE, RX_SYNC_INVALID_L/H, RX_INVALID_START. MIN_COUNT_VIOL is
  * an internal HW debug bit and ignored as Linux does. */
 ST_INVALID_EXTRA=(1u<<8)|(1u<<10)|(1u<<17)|(1u<<18)|(1u<<19)
};
static enum dcn41_aux1_result fault(struct dcn41_aux1_state *s,enum dcn41_aux1_result e){
 if(!s->poisoned){s->first_error=e;s->fail_status=s->status;s->fail_reply=s->reply;s->fail_stage=s->stage;}
 s->poisoned=true;return e;
}
static bool rd(const struct dcn41_aux1_io *io,unsigned a,uint32_t *v){
 return io->guard(io->ctx)&&io->read(io->ctx,a,v)&&*v!=0xffffffffu;
}
static bool wr(const struct dcn41_aux1_io *io,struct dcn41_aux1_state *s,unsigned a,uint32_t v){
 if(!io->guard(io->ctx))return false;
 s->mutation_attempted=true;return io->write(io->ctx,a,v);
}
static bool update(const struct dcn41_aux1_io *io,struct dcn41_aux1_state *s,unsigned a,uint32_t mask,uint32_t bits){
 uint32_t v;return rd(io,a,&v)&&wr(io,s,a,(v&~mask)|bits);
}
/* Never reset/enable the block or take AUX from firmware/another SW owner. */
static bool idle_and_free(const struct dcn41_aux1_io *io,uint32_t *control){
 uint32_t v;
 return rd(io,CONTROL,&v)&&(v&1)&&rd(io,ARB,&v)&&!(v&0x0101000cu)&&
        rd(io,SW_CONTROL,control)&&!(*control&1);
}
/* Linux release_engine: AUX_SW_DONE_USING_AUX_REG, then the arbiter must show
 * no owner. */
static bool release(const struct dcn41_aux1_io *io,struct dcn41_aux1_state *s){
 uint32_t v;
 if(!update(io,s,ARB,0x30000,0x20000)||!rd(io,ARB,&v)||(v&0x1000c))return false;
 s->engine_held=false;return true;
}
/* One acquire/submit/status/reply attempt. Returns OK, a retryable class
 * (DEFER/TIMEOUT/INVALID/PARTIAL) or a terminal one. *io_fault marks MMIO or
 * guard failures, which never retry. The engine is still held on return
 * whenever s->engine_held is set; the caller releases it. */
static enum dcn41_aux1_result attempt(const struct dcn41_aux1_io *io,struct dcn41_aux1_state *s,
 uint32_t control,bool writing,uint32_t address,const uint8_t *data,uint8_t *result,unsigned size,bool *io_fault){
 uint32_t v;unsigned i,count;
 *io_fault=true;s->status=0;s->reply=0;
 s->stage=1;
 if(!update(io,s,ARB,0x30000,0x10000))return DCN41_AUX_IO;
 s->engine_held=true;
 if(!rd(io,ARB,&v)||(v&12)!=4)return DCN41_AUX_IO;
 s->stage=2;
 if(!update(io,s,IRQ,2,2))return DCN41_AUX_IO;
 for(i=0;i<100;i++){
  if(!rd(io,STATUS,&v))return DCN41_AUX_IO;
  if(!(v&ST_DONE))break;
  io->delay_us(io->ctx,10);
 }
 *io_fault=false;
 if(i==100)return DCN41_AUX_TIMEOUT;
 *io_fault=true;
 s->stage=3;
 control=(control&~0x1f00f1u)|((4+(writing?size:0))<<16);
 if(!wr(io,s,SW_CONTROL,control))return DCN41_AUX_IO;
 /* FIFO index0, write mode, first byte suppresses auto increment. */
 if(!wr(io,s,DATA,0x80000000u|(((writing?0x80u:0x90u)|(address>>16))<<8))||
    !wr(io,s,DATA,((address>>8)&255)<<8)||!wr(io,s,DATA,(address&255)<<8)||
    !wr(io,s,DATA,(size-1)<<8))return DCN41_AUX_IO;
 if(writing)for(i=0;i<size;i++)if(!wr(io,s,DATA,(uint32_t)data[i]<<8))return DCN41_AUX_IO;
 s->stage=4;
 if(!wr(io,s,SW_CONTROL,control|1))return DCN41_AUX_IO;
 for(i=0;i<DCN41_AUX_DONE_POLLS;i++){
  if(!rd(io,STATUS,&s->status))return DCN41_AUX_IO;
  if(s->status&ST_DONE)break;
  io->delay_us(io->ctx,10);
 }
 *io_fault=false;
 /* Linux: SW_DONE never asserted is a timeout (retried). */
 if(i==DCN41_AUX_DONE_POLLS)return DCN41_AUX_TIMEOUT;
 if(s->status&ST_HPD)return DCN41_AUX_HPD;
 if(s->status&ST_NON_AUX)return DCN41_AUX_MODE;
 if(s->status&ST_TIMEOUT)return DCN41_AUX_TIMEOUT;
 if(s->status&(ST_INVALID_LINUX|ST_INVALID_EXTRA))return DCN41_AUX_INVALID;
 count=(s->status>>24)&31;
 if(!count)return DCN41_AUX_INVALID;
 s->stage=5;*io_fault=true;
 /* Linux REG_UPDATE_SEQ_3 is ONE write: index 0, AUTOINCREMENT_DISABLE (the
  * index-load strobe) and DATA_RW together. Separate read-modify-writes pop the
  * FIFO and never load the index (0.0.693 GO read DPCD shifted by 10 bytes). */
 if(!update(io,s,DATA,0x801f0001u,0x80000001u)||!rd(io,DATA,&v))return DCN41_AUX_IO;
 *io_fault=false;
 /* Native reply nibble: 0 ACK, 1 NACK, 2 DEFER (I2C codes never on native). */
 s->reply=(uint8_t)((v>>12)&15);
 if(s->reply==2)return DCN41_AUX_DEFER;
 if(s->reply==1)return DCN41_AUX_NACK;
 if(s->reply)return DCN41_AUX_REPLY;
 /* local patch v8: a native write ACK (reply 0) is a completed write, whatever the reply length: an MSI MAG 274UPF answers
  * every other write ACK with one extra byte (status count 2). Linux treats a native write ACK as success too. */
 if(writing)return DCN41_AUX_OK;
 if(count!=size+1)return DCN41_AUX_PARTIAL;
 *io_fault=true;
 for(i=0;i<size;i++){
  if(!rd(io,DATA,&v))return DCN41_AUX_IO;
  result[i]=(uint8_t)(v>>8);
 }
 *io_fault=false;
 return DCN41_AUX_OK;
}
enum dcn41_aux1_result dcn41_aux1_transfer(const struct dcn41_aux1_io *io,
 struct dcn41_aux1_state *s,bool qualified,bool writing,uint32_t address,uint8_t *data,unsigned size){
 uint32_t control;unsigned n,timeouts=0,invalids=0,partials=0,hpds=0;uint8_t result[16];
 if(!s)return DCN41_AUX_REFUSED;
 if(s->poisoned)return DCN41_AUX_FAULT;
 if(!io||!qualified||!io->read||!io->write||!io->guard||!io->delay_us||
    !data||!size||size>16||address>0xfffff||size-1>0xfffff-address)return DCN41_AUX_REFUSED;
 s->mutation_attempted=false;s->stage=0;
 s->last_write=writing;s->last_address=address;s->last_size=size;s->last_attempts=0;
 if(!idle_and_free(io,&control))return DCN41_AUX_REFUSED;
 s->transfers++;
 for(n=0;;){
  bool io_fault;unsigned wait_us;
  const enum dcn41_aux1_result r=attempt(io,s,control,writing,address,data,result,size,&io_fault);
  s->last_attempts=++n;s->last_class=r;
  if(io_fault)return fault(s,DCN41_AUX_IO);
  if(s->engine_held&&!release(io,s)){s->stage=6;return fault(s,DCN41_AUX_IO);}
  if(r==DCN41_AUX_OK){
   if(!writing){unsigned i;for(i=0;i<size;i++)data[i]=result[i];}
   s->stage=7;return DCN41_AUX_OK;
  }
  switch(r){
  case DCN41_AUX_DEFER:s->defers++;timeouts=invalids=0;wait_us=1000;break;
  case DCN41_AUX_PARTIAL:s->partials++;timeouts=invalids=0;wait_us=300;
   if(++partials>=DCN41_AUX_MAX_ATTEMPTS)return fault(s,r);break;
  case DCN41_AUX_TIMEOUT:s->timeouts++;wait_us=400;
   if(++timeouts>=DCN41_AUX_MAX_TIMEOUT)return fault(s,r);break;
  case DCN41_AUX_INVALID:s->invalids++;wait_us=400;
   if(++invalids>=DCN41_AUX_MAX_INVALID)return fault(s,r);break;
  /* 0.1.43: the engine saw hot-plug low during the transaction. A sink that has just lost its link pulses the line (IRQ_HPD, about
   * 1 ms); a disconnect stays low and fails the next two tries too. */
  case DCN41_AUX_HPD:wait_us=2000;if(++hpds>=3)return fault(s,r);break;
  default:return fault(s,r);
  }
  if(n>=DCN41_AUX_MAX_ATTEMPTS)return fault(s,r);
  if(n==1)s->retried++;
  s->retries++;
  io->delay_us(io->ctx,wait_us);
  /* Another owner taking the AUX between attempts is terminal after a write. */
  if(!idle_and_free(io,&control)){s->stage=0;return fault(s,DCN41_AUX_BUSY);}
 }
}
/* roadmap-4k160 863: see dcn41_aux1.h. Completion is polled for up to 20 ms (an I2C-over-AUX read of 16 bytes takes the sink milliseconds). */
int dcn41_aux1_raw(const struct dcn41_aux1_io *io,struct dcn41_aux1_state *s,const uint8_t *wire,unsigned wire_len,
                   uint8_t *reply,unsigned capacity,unsigned *reply_bytes){
 uint32_t control,v,status=0;unsigned i,count;int code=-1;
 if(reply_bytes)*reply_bytes=0;
 if(!s||s->poisoned||!io||!io->read||!io->write||!io->guard||!io->delay_us||!wire||wire_len<3||wire_len>20||capacity>16)return -1;
 if(!idle_and_free(io,&control))return -1;
 s->transfers++;s->stage=1;s->status=0;s->reply=0;
 if(!update(io,s,ARB,0x30000,0x10000))return -1;
 s->engine_held=true;
 do{
  if(!rd(io,ARB,&v)||(v&12)!=4)break;
  s->stage=2;
  if(!update(io,s,IRQ,2,2))break;
  for(i=0;i<100;i++){if(!rd(io,STATUS,&v)){i=100;break;}if(!(v&ST_DONE))break;io->delay_us(io->ctx,10);}
  if(i>=100)break;
  s->stage=3;
  control=(control&~0x1f00f1u)|(wire_len<<16);
  if(!wr(io,s,SW_CONTROL,control))break;
  for(i=0;i<wire_len;i++)if(!wr(io,s,DATA,(i?0u:0x80000000u)|((uint32_t)wire[i]<<8)))break;
  if(i<wire_len)break;
  s->stage=4;
  if(!wr(io,s,SW_CONTROL,control|1))break;
  for(i=0;i<2000;i++){if(!rd(io,STATUS,&status)){i=2000;break;}if(status&ST_DONE)break;io->delay_us(io->ctx,10);}
  s->status=status;
  if(i>=2000||(status&(ST_HPD|ST_NON_AUX|ST_TIMEOUT|ST_INVALID_LINUX|ST_INVALID_EXTRA)))break;
  count=(status>>24)&31;
  if(!count)break;
  s->stage=5;
  if(!update(io,s,DATA,0x801f0001u,0x80000001u)||!rd(io,DATA,&v))break;
  s->reply=(uint8_t)((v>>12)&15);
  for(i=0;i+1<count;i++){
   if(!rd(io,DATA,&v))break;
   if(reply&&i<capacity)reply[i]=(uint8_t)(v>>8);
  }
  if(i+1<count)break;
  if(reply_bytes)*reply_bytes=count-1;
  code=(int)s->reply;
 }while(0);
 if(s->engine_held&&!release(io,s)){s->stage=6;(void)fault(s,DCN41_AUX_IO);return -1;}
 return code;
}
