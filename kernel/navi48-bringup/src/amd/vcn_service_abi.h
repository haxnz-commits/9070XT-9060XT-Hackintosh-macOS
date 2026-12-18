// VCN48-BEGIN
#pragma once
#include <stdint.h>
/* Native 'N48N' selectors. Hello (native ABI 1) must precede these calls.
 * All structures are little endian, fixed width, naturally aligned, version 1.
 * No pointers, physical addresses, VMIDs, firmware bytes, or kernel handles.
 * CREATE: struct in Create, struct out Reply. DECODE: struct in Decode, out Reply.
 * DESTROY/STATUS: scalar in [handle], struct out Reply. STATUS handle 0 = global.
 * No other scalar/struct arguments. Calls are synchronous and globally serialized;
 * Busy means NOTHING submitted. A successful decode returns its caller fence only
 * after the firmware fence, HDP flush and bounded NV12 copy into the output BO.
 * Fence is strictly increasing per session; not a GPU-writable native GFX fence.
 * BO handles belong to this native client, must be visible VRAM, not scanout.
 * Input is Annex B slice NALs only, <=8 MiB; kernel snapshots it before submission.
 * Output is linear NV12: pitch multiple 256, chroma offset page aligned, >=pitch*h;
 * no crop other than bottom/right coded padding (w/h are even visible dimensions).
 * DPB entries name prior successfully decoded reference pictures by slot and fence.
 * Caller parses SPS/PPS/slices, computes POC, marking/MMCO and L0/L1. The kernel
 * validates these records, but firmware parses slice syntax and forms its lists
 * from the DPB (Mesa's AVC message has no explicit L0/L1 arrays).
 */
#define N48V_VERSION 1u
#define N48V_CREATE 40u
#define N48V_DECODE 41u
#define N48V_DESTROY 42u
#define N48V_STATUS 43u
#define N48V_MAX_SESSIONS 16u   /* 19 Dec 2026: was 8 (0.0.986: was 4); the real limit is memory (GART windows, budgets) at CREATE */
#define N48V_MAX_REFS 16u
#define N48V_MAX_DPB 17u
#define N48V_MAX_BITSTREAM (8u*1024u*1024u)
#define N48V_CODEC_H264 1u
#define N48V_FLAG_IDR 1u
#define N48V_FLAG_REFERENCE 2u
#define N48V_FLAG_MMCO5 4u /* current reference frame_num resets to zero after decode */
/* SPS bits: direct8=0, frame_only=2 (required), delta_poc_zero=3, gaps=4.
 * PPS bits: transform8=0, redundant=1, constrained=2, deblock=3,
 * weighted_bipred=4..5, weighted_pred=6, bottom_poc=7, CABAC=8. */
/* REVIEW 936: system-memory picture output. CREATE maps a read-only view of the session's picture buffer into the caller
 * and returns its address in reply.reserved[0] | (uint64_t)reply.reserved[1] << 32 (0 = not available; every later reply
 * of the session repeats it). A DECODE with reserved = N48V_OUT_SYSTEM then leaves the picture THERE (same pitch and chroma
 * offset as the reply's layout, offset 0) and sets reply flag 32; the output BO is still validated but not written.
 * The view is unmapped when the session is destroyed. reserved = 0 keeps the BO output of version 0.0.935. */
#define N48V_OUT_SYSTEM 1u
/* 0.0.999: the picture straight into the CALLER'S surface (no copy by the caller). DECODE reserved bit N48V_OUT_SURFACE, always with
 * N48V_OUT_SYSTEM, in a session whose CREATE reply has N48V_FLAG_SURFACE: output_offset = the page-aligned address in the caller of its
 * locked two-plane picture (luma at 0), output_pitch = the bytes per row of both planes (a multiple of 256, at least the picture's row
 * bytes), output_chroma_offset = the second plane's offset (a multiple of 256, at least pitch * align(height, 16)); the range wired is
 * [output_offset, output_offset + chroma_offset + pitch * align(height, 16) / 2) rounded up to pages, at most 32 MiB, writable. The
 * kernel points the session's GART window at those pages for this one decode; the reply has flag N48V_FLAG_SURFACE when the picture is
 * in the caller's memory. Without the flag the picture is in the view as with N48V_OUT_SYSTEM alone (canonical layout). */
#define N48V_OUT_SURFACE 4u
#define N48V_FLAG_SURFACE 2048u
/* 0.1.0: real picture surfaces (CoreVideo's two-plane IOSurfaces: a 32-byte header, then the luma plane; rows as wide as the picture)
 * are not page-aligned and their pitch is not always a multiple of 256. In a session whose CREATE reply has N48V_FLAG_SURFACE_ANY:
 * output_offset = the address of the LUMA plane, any multiple of 16 (the range wired starts at its page); output_pitch and
 * output_chroma_offset (relative to the luma address) = multiples of 16; the second plane still at least pitch * align(height, 16)
 * after the first. How the decoder is told the in-page part: in the target address (default), or, with DECODE reserved bit
 * N48V_SURFACE_PLANES, as plane offsets in the message (dt_luma_top_offset / dt_chroma_top_offset) with a page-aligned target.
 * Whatever the decoder does with such a layout, its writes stay inside the session's 32 MiB window: the request is refused unless
 * the farthest byte (pitch rounded up to 512, rows to 64, 96 rows and a page more) is inside it. */
#define N48V_SURFACE_PLANES 8u
#define N48V_FLAG_SURFACE_ANY 4096u
/* 0.1.1: the kernel keeps a session's picture surfaces wired between decodes (CREATE reply flag): only then is surface output cheaper
 * than the caller's copy (0.1.0 wired and walked every surface for every picture: slower than the copy). */
#define N48V_FLAG_SURFACE_CACHE 8192u
#define N48V_FLAG_SYSTEM_OUTPUT 32u
/* REVIEW 940: system-memory bitstream. When the CREATE reply has flag N48V_FLAG_SYSTEM_INPUT the view above is WRITABLE and
 * N48V_MAX_BITSTREAM bytes longer: the caller may put the frame at view + N48V_IN_OFFSET + bitstream_offset and set reserved
 * bit N48V_IN_SYSTEM in the DECODE (bitstream_offset + bitstream_bytes <= N48V_MAX_BITSTREAM; bitstream_bo must still name a
 * BO but is not read). The kernel copies the frame before submission exactly as it does from a BO. */
#define N48V_IN_SYSTEM 2u
#define N48V_IN_OFFSET (16u*1024u*1024u)
#define N48V_FLAG_SYSTEM_INPUT 64u
/* 0.1.179: CREATE output-contract negotiation (separate from saved stream config, where reserved stays 0).
 * A kernel advertising N48V_CAP_OUT_CONTRACT in STATUS / reply flags accepts N48V_CREATE_F_SYS_OUT in n48v_create.reserved
 * (rejecting unknown bits ~N48V_CREATE_KNOWN_FLAGS) and confirms actual permitted session output paths in the CREATE reply's
 * flags (N48V_OPENED_CONTRACT | N48V_OPENED_OUT_*), omitting N48V_OPENED_OUT_CPU whenever arena 4 is placed in high VRAM. */
#define N48V_CREATE_F_SYS_OUT 1u
#define N48V_CREATE_PREFER_SYSTEM_OUT N48V_CREATE_F_SYS_OUT
#define N48V_CREATE_KNOWN_FLAGS N48V_CREATE_F_SYS_OUT
#define N48V_CAP_OUT_CONTRACT (1u<<16)
#define N48V_OPENED_OUT_CPU (1u<<17)
#define N48V_OPENED_OUT_SYS (1u<<18)
#define N48V_OPENED_OUT_DIRECT (1u<<19)
#define N48V_OPENED_OUT_MASK (N48V_OPENED_OUT_CPU|N48V_OPENED_OUT_SYS|N48V_OPENED_OUT_DIRECT)
#define N48V_OPENED_CONTRACT (1u<<20)
#define N48V_REASON_RESOURCES 21u
struct n48v_create {
 uint32_t version,codec,width,height,profile,level,max_dpb,reserved;
};
struct n48v_ref {
 uint64_t fence;
 uint32_t slot,frame_num;
 int32_t poc[2];
 uint32_t long_term,reserved;
};
struct n48v_picture {
 uint32_t sps_flags,pps_flags,log2_frame_minus4,poc_type,log2_poc_minus4,max_refs;
 int32_t init_qp_minus26,init_qs_minus26,chroma_qp_offset,second_chroma_qp_offset;
 uint32_t default_l0_minus1,default_l1_minus1,frame_num,slot,flags,ref_count;
 int32_t poc[2];
 uint32_t slice_type,l0_count,l1_count,reserved; /* slice_type: P=0 B=1 I=2 */
 struct n48v_ref refs[N48V_MAX_REFS];
 uint8_t list0[32],list1[32]; /* indices into refs[], unused MUST be 255 */
 uint8_t scaling4[6][16],scaling8[2][64]; /* scan order, each coefficient 1..255 */
};
struct n48v_decode {
 uint32_t version,handle,bitstream_bo,output_bo;
 uint64_t bitstream_offset,output_offset,fence;
 uint32_t bitstream_bytes,output_pitch,output_chroma_offset,reserved;
 struct n48v_picture pic;
};
struct n48v_reply {
 uint32_t version,handle,flags,active_sessions; /* flags: enabled=1 powered=2 quarantine=4 direct_output=16 (REVIEW 927) */
 uint64_t fence,elapsed_us;
 uint32_t firmware_fence,wait_us,status[4]; /* raw registers, NOT typed codec success */
 uint32_t width,height,pitch,chroma_offset,output_bytes,reason,reserved[2];
};
/* 0.0.998: VP9 profile 2 (10-bit 4:2:0): CREATE profile 2; the output is P010 (pitch in bytes >= 2 * align(width, 256)), as HEVC Main10.
 * A kernel before 0.0.998 refuses the CREATE (the bridge then leaves the stream to software). */
/* REVIEW 939: VP9 profile 0 (8-bit 4:2:0). CREATE: codec N48V_CODEC_VP9, profile 0, level 0, max_dpb N48V_VP9_SLOTS, even
 * width / height (every frame of the session has this size: no reference scaling). DECODE: `pic` starts with struct n48v_vp9
 * and is zero after it. The bitstream range is ONE frame starting at its uncompressed header (the caller splits superframes
 * and never submits show_existing_frame). The caller parses the uncompressed header and keeps what VP9 carries from frame to
 * frame (reference map, loop-filter deltas, segmentation features); the firmware parses the compressed header and the tiles
 * and keeps the probability contexts. The picture is stored in the session slot the caller names (not one of its references);
 * a reference names a slot and the fence of the decode that wrote it. Key and intra-only frames name no reference (N48V_VP9_NONE).
 * flags = Mesa's RDECODE_FRAME_HDR_INFO_VP9 bits 1..13: 1 frame_type (1 = not a key frame), 2 error_resilient, 3 intra_only,
 * 4 high-precision mv, 5 refresh_frame_context, 6 frame_parallel_decoding, 7 segmentation enabled, 8 update map, 9 temporal
 * update, 10 update data, 11 loop-filter delta enabled, 12 delta update, 13 use previous frame's motion vectors.
 * interp_filter: 0 regular, 1 smooth, 2 sharp, 3 bilinear, 4 switchable. lf_level[segment][reference][mode] is the final
 * filter level (Mesa build_vp9_msg's lf_adj_level). seg_feature_data[i] = quant (16 bits) | filter << 16 | reference << 24
 * | skip << 28, as the firmware's table has it. */
#define N48V_CODEC_VP9 2u
#define N48V_VP9_SLOTS 9u
#define N48V_VP9_NONE 0x7fu
struct n48v_vp9 {
 uint32_t flags,header_bytes,compressed_bytes,slot;
 uint32_t ref_slot[3],reserved;
 uint64_t ref_fence[3];
 uint8_t sign_bias[3],frame_context_idx,reset_frame_context,interp_filter,filter_level,sharpness;
 uint8_t base_qindex;int8_t y_dc_delta_q,uv_dc_delta_q,uv_ac_delta_q;uint8_t log2_tile_cols,log2_tile_rows,seg_abs_delta,pad;
 uint8_t lf_level[8][4][2];
 uint32_t seg_feature_data[8];
 uint8_t seg_feature_mask[8],seg_tree_probs[7],seg_pred_probs[3],pad2[6];
};
/* REVIEW 941: HEVC Main (8-bit 4:2:0). CREATE: codec N48V_CODEC_HEVC, profile 1, level 0, width / height = the VISIBLE picture
 * (even; conformance window with no left / top offset), max_dpb = sps_max_dec_pic_buffering_minus1 + 2 (2..17). DECODE: `pic`
 * starts with struct n48v_hevc and is zero after it; the bitstream is the picture's slice segment NAL units, Annex B. The
 * caller has the parameter sets and the slice header parsed (picture order count, reference picture set) and keeps the
 * decoded picture buffer: a reference names the session slot and the picture order count of an earlier DECODE; the firmware
 * parses the slice headers and the slice data. sps_flags / pps_flags = Mesa rvcn_dec_message_hevc_t (sps: 0 scaling list,
 * 1 amp, 2 sao, 3 pcm, 4 pcm loop filter disabled, 5 long-term refs present, 6 temporal mvp, 7 strong intra smoothing;
 * pps: 0 dependent slice segments, 1 output flag present, 2 sign data hiding, 3 cabac init present, 4 constrained intra
 * pred, 5 transform skip, 6 cu qp delta, 7 slice chroma qp offsets, 8 weighted pred, 9 weighted bipred, 10 transquant
 * bypass, 11 tiles, 12 entropy coding sync, 13 uniform spacing, 14 loop filter across tiles, 15 across slices,
 * 16 deblocking override, 17 deblocking disabled, 18 lists modification, 19 slice header extension). refs[] lists every
 * reference picture kept (short-term before / after / following, long-term); st_before / st_after / lt_curr hold positions
 * in refs[] (N48V_HEVC_NONE = unused). flags: 1 = scaling lists: a struct of 992 bytes (Mesa rvcn_dec_hevc_its_t: 4x4, 8x8,
 * 16x16, 32x32 lists in up-right diagonal order, every value 1..255) at view + N48V_IN_OFFSET + N48V_SIDE_OFFSET; that needs
 * N48V_IN_SYSTEM and a bitstream of at most N48V_SIDE_OFFSET bytes. Replies carry flag N48V_FLAG_HEVC on a kernel with HEVC. */
/* REVIEW 942: HEVC Main10: CREATE profile 2; bit depths 2 in the picture; the picture is linear P010 (16-bit samples, the
 * 10 bits in the upper part): reply pitch / chroma_offset / output_bytes are in BYTES (pitch >= 2 * width), output_pitch
 * likewise. A session whose picture is larger than 16 MiB has flag N48V_FLAG_BIG_VIEW in its CREATE reply: its view is
 * 32 MiB of picture followed by the bitstream tail, i.e. the frame goes to view + N48V_IN_OFFSET_BIG. */
/* REVIEW 943: CREATE reply flag N48V_FLAG_SMALL_OUTPUT_BO: a DECODE that asks for the system-memory picture (N48V_OUT_SYSTEM)
 * in a session that has one needs no full-size output BO any more: output_bo must still name a BO of this client, but its
 * size is not checked and it is never written (a 24 MiB CPU-visible BO per 4K 10-bit decoder was the next allocation to fail). */
#define N48V_FLAG_SMALL_OUTPUT_BO 512u
#define N48V_IN_OFFSET_BIG (32u*1024u*1024u)
#define N48V_FLAG_BIG_VIEW 256u
/* 0.1.170: HEVC up to 8192x4352. A session larger than 4096x2304, or whose picture is larger than the view's 32 MiB picture part, has
 * flag N48V_FLAG_HUGE in its CREATE reply (the bitstream tail is where N48V_FLAG_BIG_VIEW says, as for any session). Its pictures go ONLY into the caller's surface
 * (N48V_OUT_SURFACE with N48V_OUT_SYSTEM): the view holds no picture and a DECODE without a surface the kernel can map is refused
 * (reason Argument, nothing submitted). Such a surface may reach 124 MiB (pitch to 512, rows to 64, 96 rows and a page more). */
#define N48V_FLAG_HUGE 32768u
#define N48V_CODEC_HEVC 3u
#define N48V_HEVC_NONE 0xffu
#define N48V_SIDE_OFFSET (N48V_MAX_BITSTREAM-4096u)
#define N48V_FLAG_HEVC 128u
struct n48v_hevc_ref {int32_t poc;uint8_t slot,long_term,pad[2];};
struct n48v_hevc {
 uint32_t sps_flags,pps_flags,coded_width,coded_height;
 int32_t poc;
 uint32_t slot,ref_count,flags,st_rps_bits;
 uint8_t chroma_format,bit_depth_luma_minus8,bit_depth_chroma_minus8,log2_max_pic_order_cnt_lsb_minus4;
 uint8_t sps_max_dec_pic_buffering_minus1,log2_min_luma_coding_block_size_minus3,log2_diff_max_min_luma_coding_block_size,log2_min_transform_block_size_minus2;
 uint8_t log2_diff_max_min_transform_block_size,max_transform_hierarchy_depth_inter,max_transform_hierarchy_depth_intra,pcm_sample_bit_depth_luma_minus1;
 uint8_t pcm_sample_bit_depth_chroma_minus1,log2_min_pcm_luma_coding_block_size_minus3,log2_diff_max_min_pcm_luma_coding_block_size,num_extra_slice_header_bits;
 uint8_t num_short_term_ref_pic_sets,num_long_term_ref_pic_sps,num_ref_idx_l0_default_active_minus1,num_ref_idx_l1_default_active_minus1;
 int8_t pps_cb_qp_offset,pps_cr_qp_offset,pps_beta_offset_div2,pps_tc_offset_div2;
 uint8_t diff_cu_qp_delta_depth,num_tile_columns_minus1,num_tile_rows_minus1,log2_parallel_merge_level_minus2;
 int8_t init_qp_minus26;uint8_t num_delta_pocs_ref_rps_idx,highest_tid,non_ref;
 uint16_t column_width_minus1[19],row_height_minus1[21];
 uint8_t dc16[6],dc32[2];
 uint8_t st_before[8],st_after[8],lt_curr[8];
 struct n48v_hevc_ref refs[16];
};
/* REVIEW 955: hardware ENCODE (H.264; HEVC Main / Main10 prepared), one reference picture, no reordering (I and P pictures).
 * CREATE: codec N48V_CODEC_H264_ENC (profile 66 / 77 / 100, level = level_idc such as 41) or N48V_CODEC_HEVC_ENC (profile 1 or 2,
 * level 0), max_dpb 1, width / height = the VISIBLE picture (even, 128..4096 x 128..2304). The CREATE reply has flag
 * N48V_FLAG_ENCODER, the view address (reserved[0..1], as for decoders: writable), pitch / chroma_offset = the layout of the
 * INPUT picture in the view (linear NV12 at offset 0; P010 for HEVC profile 2, pitch in bytes) and output_bytes = the largest
 * frame the session returns. The caller fills the coded size (H.264: multiples of 16; HEVC: width a multiple of 64, height of
 * 16; rows / columns past the visible picture repeat its edge).
 * N48V_ENCODE (struct n48v_encode in, n48v_reply out): encodes the picture in the view. The reply's output_bytes is the size of
 * the access unit's slice data (Annex B, start codes) which the kernel has copied to view + N48V_IN_OFFSET (N48V_IN_OFFSET_BIG
 * when the CREATE reply has N48V_FLAG_BIG_VIEW). Parameter sets are the caller's: nothing but slice NAL units is produced.
 * flags: N48V_ENC_KEY = an intra picture that references nothing (the first picture of a session must be one);
 * N48V_ENC_RATE = (re)start rate control from the rate fields before this picture (required with the first picture).
 * rc_mode: 0 = constant QP (qp_i / qp_p per picture), 1 = constant bit rate (filler data on), 2 = peak-constrained variable.
 * The slice header is the caller's TEMPLATE (Mesa radv_enc_slice_header: a big-endian bit string in dwords, every COPY segment
 * starts on a dword) with instructions {code, bits}: 0 end, 1 copy, 0x00020000 / 0x00020001 (H.264 first-mb / slice-qp-delta),
 * 0x00010000 .. 0x00010007 (HEVC). misc[] / deblock[] are the firmware's codec parameters, in Mesa's packet order:
 * H.264 misc[0..5]: constrained_intra_pred, cabac, cabac_init_idc, transform_8x8, half_pel, quarter_pel (profile and level
 *   are CREATE's; no B pictures, no weighted prediction); deblock[0..4]: disable_deblocking_filter_idc, alpha_c0_offset_div2,
 *   beta_offset_div2, cb qp offset, cr qp offset.
 * HEVC misc[0..8]: log2_min_luma_coding_block_size_minus3, amp_disabled, strong_intra_smoothing, constrained_intra_pred,
 *   cabac_init_flag, half_pel, quarter_pel, transform_skip_disabled, cu_qp_delta_enabled; deblock[0..6]: loop filter across
 *   slices, deblocking disabled, beta_offset_div2, tc_offset_div2, cb qp offset, cr qp offset, sao disabled.
 * Unused misc / deblock / reserved words are zero.
 * poc = the picture order count the firmware is told (H.264). The kernel keeps the two reconstructed pictures (the reference
 * of a P picture is always the previous picture of the session) and all firmware addresses. */
#define N48V_ENCODE 44u
#define N48V_CODEC_H264_ENC 0x11u
#define N48V_CODEC_HEVC_ENC 0x13u
#define N48V_FLAG_ENCODER 1024u
#define N48V_ENC_KEY 1u
#define N48V_ENC_RATE 2u
#define N48V_ENC_MAX_OUTPUT (N48V_MAX_BITSTREAM-65536u)
struct n48v_encode {
 uint32_t version,handle,flags,rc_mode;
 uint64_t fence;
 uint32_t bitrate,peak_bitrate,vbv_bits,vbv_fill; /* bits per second, bits, 0..64 (64 = full) */
 uint32_t fps_num,fps_den,qp_i,qp_p;
 uint32_t min_qp,max_qp,preset,poc; /* preset: 0 speed, 1 balance, 2 quality */
 uint32_t misc[12];
 int32_t deblock[8];
 uint32_t header[16];
 uint32_t inst[16][2];
 uint32_t reserved[4];
};
/* 0.1.91: AV1 Main (4:2:0; 8-bit NV12 or 10-bit P010). CREATE: codec N48V_CODEC_AV1, profile 0 (8-bit) or 2 (10-bit, P010
 * output with the pitch rules of VP9 profile 2), level 0, max_dpb N48V_AV1_SLOTS, even width / height 16..4096 x 16..2304; every
 * frame of the session has this size (no superres, no reference scaling, no intrabc: the caller leaves such streams to software).
 * The session must get the writable view (CREATE reply flags N48V_FLAG_SYSTEM_INPUT and N48V_FLAG_AV1); a kernel without
 * N48V_FLAG_AV1 refuses codec 4.
 * DECODE: reserved has N48V_IN_SYSTEM (and the output bits as for VP9); `pic` starts with struct n48v_av1 and is zero after it.
 * The bitstream (view + input offset + bitstream_offset, bitstream_bytes long) holds the frame's TILE DATA: the tile group OBU
 * payloads after their tile group headers, with or without the tile_size fields (each tile is located by tile_info alone);
 * bitstream_offset + bitstream_bytes <= N48V_AV1_SIDE_OFFSET.
 * The AV1 side area at view + input offset + N48V_AV1_SIDE_OFFSET holds, written by the caller before the DECODE:
 *   +0                  Mesa's rvcn_dec_message_av1_t (N48V_AV1_MSG_BYTES), filled as Mesa's build_av1_msg fills it for VCN 5.0
 *                       (av1 VER_2), tile_info[i].offset relative to the start of the bitstream range;
 *   +N48V_AV1_FG_OFFSET Mesa's rvcn_dec_av1_segment_fg_t (N48V_AV1_FG_BYTES): segment feature data / mask and, when
 *                       film_grain.apply_grain is set, the grain template from ac_vcn_av1_init_film_grain_buffer (VER_2 layout).
 * The kernel copies both before it looks at them, then OVERWRITES curr_pic_idx, ref_frame_map[8], frame_refs[7] (session slot ids
 * from struct n48v_av1), max_width / max_height / width / height / superres_upscaled_width (session size),
 * superres_scale_denominator (8), bit_depth_*_minus8, p010_mode, msb_mode, luma_10to8, chroma_10to8 (session bit depth),
 * tile_size_bytes (0xff), is_annexb, current_frame_id, uncompressed_header_size, av1_intrabc_workaround (0), and REFUSES the
 * picture unless chroma_format is 1, 1 <= tile_cols, tile_rows <= 64, tile_cols * tile_rows <= 256, every tile_info[i]
 * (i < tile_cols * tile_rows) lies inside the bitstream range with size > 0, and tile_info past that count is zero.
 * struct n48v_av1: slot = the session slot that receives the picture (0..N48V_AV1_SLOTS-1, not one of ref_slot); ref_slot[8] /
 * ref_fence[8] = the slot and fence of the picture each of the 8 AV1 reference names holds (N48V_AV1_NONE when the name holds
 * nothing decoded in this session); frame_refs[7] = the reference NAME (0..7) of LAST..ALTREF (ref_frame_idx[]), N48V_AV1_NONE for
 * intra frames. Every named slot must hold the picture of that fence (as VP9). The firmware keeps each reference's CDFs and motion
 * vectors in the context by slot id. */
#define N48V_CODEC_AV1 4u
#define N48V_AV1_SLOTS 9u
#define N48V_AV1_NONE 0x7fu
#define N48V_FLAG_AV1 16384u
#define N48V_AV1_SIDE_OFFSET (N48V_MAX_BITSTREAM-32768u)
#define N48V_AV1_MSG_BYTES 3584u
#define N48V_AV1_FG_OFFSET 4096u
#define N48V_AV1_FG_BYTES 20736u
#define N48V_CAPS (N48V_FLAG_HEVC|N48V_FLAG_AV1|N48V_FLAG_ENCODER|N48V_CAP_OUT_CONTRACT)
typedef struct n48v_reply n48v_opened;
struct n48v_av1 {
 uint32_t slot,flags; /* flags: 0 (reserved) */
 uint32_t ref_slot[8];
 uint64_t ref_fence[8];
 uint8_t frame_refs[7],pad[9];
};
#ifdef __cplusplus
static_assert(sizeof(n48v_av1)==120,"VCN48 ABI AV1");
static_assert(N48V_AV1_FG_OFFSET>=N48V_AV1_MSG_BYTES && N48V_AV1_FG_OFFSET+N48V_AV1_FG_BYTES<=32768u,"VCN48 AV1 side area");
static_assert(sizeof(n48v_create)==32 && sizeof(n48v_ref)==32,"VCN48 ABI create/ref");
static_assert(sizeof(n48v_picture)==888 && sizeof(n48v_decode)==944 && sizeof(n48v_reply)==88 && sizeof(n48v_opened)==88,"VCN48 ABI sizes");
static_assert(sizeof(n48v_vp9)==192,"VCN48 ABI VP9");
static_assert(sizeof(n48v_hevc)==308&&sizeof(n48v_hevc_ref)==8,"VCN48 ABI HEVC");
static_assert(sizeof(n48v_encode)==360,"VCN48 ABI encode");
#endif
// VCN48-END
