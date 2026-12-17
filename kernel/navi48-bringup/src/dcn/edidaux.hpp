// Bounded E-DDC over DP AUX. No MMIO, allocation, kernel or libc dependencies.
// Command bytes use AMD's high-nibble encoding, not DRM's unshifted values.
// Protocol: Linux drm_do_probe_ddc_edid + drm_dp_i2c_do_msg/dm_dp_aux_transfer.
#ifndef RDNA4FB_EDIDAUX_HPP
#define RDNA4FB_EDIDAUX_HPP
#include <stdint.h>
#include <stddef.h>

namespace EdidAux {
constexpr size_t BlockBytes = 128;
constexpr size_t MaxBlocks = 8; // Reject longer EDIDs, never publish truncation.
constexpr size_t CacheBytes = BlockBytes * MaxBlocks;
constexpr unsigned Attempts = 7;
constexpr unsigned TransactionBudget = 96; // Per block, excluding bounded cleanup.
enum class Status { Ok, Argument, Transport, DeferLimit, ReplyShape, NoProgress,
                    Budget, Stop, SegmentRestore, Checksum, Header, TooManyBlocks };
struct Transport {
    void *context;
    // actual is the full response payload count, never clamped to capacity.
    int (*transfer)(void *, uint8_t action, uint32_t address,
                    const uint8_t *data, uint8_t length,
                    uint8_t *reply, uint8_t capacity, uint8_t *actual);
    void (*delay)(void *, unsigned microseconds);
};
inline bool encodeRequest(uint8_t action,uint32_t address,const uint8_t *data,
                          uint8_t length,uint8_t (&wire)[20],size_t &bytes) {
    bytes=0;
    if(length>16 || address>0xfffff) return false;
    switch(action) {
        case 0x00:case 0x10:case 0x20:case 0x40:
        case 0x50:case 0x60:case 0x80:case 0x90:break;
        default:return false;
    }
    const bool payload=action==0x00 || action==0x40 || action==0x80;
    if(payload && length && !data) return false;
    wire[bytes++]=static_cast<uint8_t>(action|((address>>16)&15));
    wire[bytes++]=static_cast<uint8_t>(address>>8);
    wire[bytes++]=static_cast<uint8_t>(address);
    if(length) wire[bytes++]=static_cast<uint8_t>(length-1);
    if(payload) for(unsigned i=0;i<length;++i) wire[bytes++]=data[i];
    return true;
}
inline bool checksum(const uint8_t *block) {
    unsigned sum=0;
    for (size_t i=0;i<BlockBytes;++i) sum+=block[i];
    return (sum&255u)==0;
}
inline bool baseValid(const uint8_t *block) {
    if (!block || !checksum(block) || block[0]!=0 || block[7]!=0) return false;
    for (unsigned i=1;i<7;++i) if(block[i]!=255) return false;
    return true;
}

struct Session {
    const Transport &io;
    unsigned remaining=TransactionBudget;
    uint8_t lastAction=0x40;
    uint32_t lastAddress=0x50;
    bool attempted=false;

    Status request(uint8_t action, uint32_t address, const uint8_t *data,
                   uint8_t length, uint8_t *reply, uint8_t *actual,
                   bool write, bool cleanup=false) {
        for(unsigned attempt=0;attempt<Attempts;++attempt) {
            if (!cleanup && remaining==0) return Status::Budget;
            if (!cleanup) --remaining;
            attempted=true;lastAction=action;lastAddress=address;
            uint8_t count=0;
            int code=io.transfer(io.context,action,address,data,length,
                                 reply,write?1:length,&count);
            if(code==0) {
                // AMD ACK with no M byte means the full write was accepted.
                // ACK+M is the accepted write-byte count, not read payload.
                // local patch v10: an MSI MAG 274UPF pads the ACK of a zero-length request (address-only start, the closing STOP) with one
                // byte. Linux treats such an ACK as complete; without this the STOP "fails" and the whole EDID block is thrown away.
                if(length==0 && count==1) { *actual=0; return Status::Ok; }
                if(write) {
                    if(count>1 || (count==1 && (!reply || reply[0]!=length)))
                        return Status::ReplyShape;
                } else if(count>length) return Status::ReplyShape;
                *actual=count;return Status::Ok;
            }
            if(code!=2 && code!=8) return Status::Transport;
            if(write && code==8) {
                // I2C DEFER: poll WRITE_STATUS_UPDATE, retaining MOT and size.
                // The adapter MUST NOT append data bytes for action 0x60/0x20.
                action=static_cast<uint8_t>((action&0x40)|0x20);
                data=nullptr;
            }
            if(attempt+1<Attempts && io.delay) io.delay(io.context,500);
        }
        return Status::DeferLimit;
    }
    Status writeByte(uint32_t address,uint8_t value,bool cleanup=false) {
        uint8_t reply=0,actual=0;
        return request(0x40,address,&value,1,&reply,&actual,true,cleanup);
    }
    bool stop() {
        if(!attempted) return true;
        uint8_t reply=0,actual=0;
        // Zero-length non-MOT close, also after failure; mirrors DRM cleanup.
        const uint8_t action=static_cast<uint8_t>(lastAction&~0x40u);
        return request(action,lastAddress,nullptr,0,&reply,&actual,
                       (action&0x10)==0,true)==Status::Ok && actual==0;
    }
};

inline Status readBlock(const Transport &io, uint32_t block,uint8_t *output) {
    if(!io.transfer || !output || block>=MaxBlocks) return Status::Argument;
    Session session {io};
    uint8_t scratch[BlockBytes]={};
    const uint8_t segment=static_cast<uint8_t>(block>>1);
    const uint8_t offset=static_cast<uint8_t>((block&1u)*BlockBytes);
    // Segment0 is omitted for legacy sinks; nonzero segments require E-DDC.
    Status result=segment ? session.writeByte(0x30,segment) : Status::Ok;
    if(result==Status::Ok) result=session.writeByte(0x50,offset);
    size_t position=0;
    while(result==Status::Ok && position<BlockBytes) {
        const uint8_t requested=static_cast<uint8_t>(BlockBytes-position>16?16:BlockBytes-position);
        uint8_t actual=0;
        // Keep MOT on every data read: a short final ACK must not end the bus.
        result=session.request(0x50,0x50,nullptr,requested,scratch+position,&actual,false);
        if(result==Status::Ok && actual==0) result=Status::NoProgress;
        if(result==Status::Ok) position+=actual;
    }
    bool closed=session.stop();
    if(segment) {
        // Candidate ownership guarantee: do not leave the sink at segment1+
        // after success or a possibly accepted failed segment write.
        // This is explicit cleanup, not an assumed side effect of STOP.
        Status reset=session.writeByte(0x30,0,true);
        bool resetClosed=session.stop();
        if(reset!=Status::Ok || !resetClosed) return Status::SegmentRestore;
    }
    if(!closed) return Status::Stop;
    if(result!=Status::Ok) return result;
    if(!checksum(scratch)) return Status::Checksum;
    for(size_t i=0;i<BlockBytes;++i) output[i]=scratch[i];
    return Status::Ok;
}

inline Status readComplete(const Transport &io,const uint8_t *base,
                           uint8_t *output,size_t capacity,size_t &length,
                           uint32_t &failedBlock) {
    length=0;failedBlock=0;
    if(!output || capacity<CacheBytes || !io.transfer) return Status::Argument;
    // Preserve the base first, even if the caller passed the current cache.
    uint8_t pending[CacheBytes]={};
    if(base) for(size_t i=0;i<BlockBytes;++i) pending[i]=base[i];
    // Never expose a partially read prefix, even to a caller inspecting bytes.
    for(size_t i=0;i<CacheBytes;++i) output[i]=0;
    if(!baseValid(pending)) return Status::Header;
    const size_t blocks=static_cast<size_t>(pending[126])+1;
    if(blocks>MaxBlocks) return Status::TooManyBlocks;
    for(uint32_t block=1;block<blocks;++block) {
        failedBlock=block;
        Status status=readBlock(io,block,pending+block*BlockBytes);
        if(status!=Status::Ok) return status;
    }
    length=blocks*BlockBytes;
    for(size_t i=0;i<length;++i) output[i]=pending[i];
    failedBlock=0;return Status::Ok;
}

// Validate one-based IOFramebuffer index before multiplication (UInt32 wraps).
inline bool cachedBlockRange(uint32_t number,size_t cached,size_t requested,
                             size_t &offset,size_t &length) {
    if(cached>CacheBytes || cached%BlockBytes || number==0 || number>cached/BlockBytes)
        return false;
    offset=(static_cast<size_t>(number)-1)*BlockBytes;
    length=requested<BlockBytes?requested:BlockBytes;
    return true;
}
} // namespace EdidAux
#endif
