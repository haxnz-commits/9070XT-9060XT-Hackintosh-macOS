// 0.1.170 host test: HEVC up to 8192x4352. createValid's new bound (HEVC only), huge() (a picture over the view's 32 MiB picture part),
// the layout sums staying inside 32 bits, admission of one 8K Main10 session, and the surface checks with the 124 MiB cap of a huge
// session (a real 8K P010 IOSurface: 32-byte header, rows as wide as the picture) against the 32 MiB cap of every other session.
#include "vcn_service_pure.h"
#include <cstdio>
using namespace n48vcn48;
static int fails, checks;
#define T(c) do { ++checks; if (!(c)) { std::printf("FAIL %s (line %d)\n", #c, __LINE__); fails++; } } while (0)
static n48v_create hevc(uint32_t w, uint32_t h, uint32_t profile, uint32_t dpb = 7) {
  n48v_create c{}; c.version = 1; c.codec = N48V_CODEC_HEVC; c.width = w; c.height = h; c.profile = profile; c.level = 0; c.max_dpb = dpb; return c;
}
// A two-plane surface the way CoreVideo lays it out: header, luma rows of `pitch`, the second plane align(h, 16) rows later.
static n48v_decode surface(uint32_t pitch, uint32_t h, uint64_t header = 32) {
  n48v_decode d{}; d.version = 1; d.reserved = 1u | 4u; d.output_offset = 0x7f0000000000ull + header; d.output_pitch = pitch;
  d.output_chroma_offset = uint32_t(uint64_t(pitch) * align(h, 16)); return d;
}
int main() {
  // createValid: HEVC 8-bit and 10-bit up to 8192x4352; one sample more is refused; the other codecs keep 4096x2304.
  T(createValid(hevc(8192, 4352, 1)) && createValid(hevc(8192, 4352, 2)) && createValid(hevc(7680, 4320, 2)) && createValid(hevc(7652, 4304, 2)));
  T(createValid(hevc(7704, 4320, 2, 17)) && createValid(hevc(5120, 2160, 2)) && createValid(hevc(3840, 2160, 1)));
  T(!createValid(hevc(8194, 4320, 2)) && !createValid(hevc(7680, 4354, 2)) && !createValid(hevc(7681, 4320, 2)));
  n48v_create v = hevc(4098, 2160, 0); v.codec = N48V_CODEC_VP9; v.max_dpb = N48V_VP9_SLOTS; T(!createValid(v));
  n48v_create a = hevc(7680, 4320, 2); a.codec = N48V_CODEC_AV1; a.max_dpb = N48V_AV1_SLOTS; T(!createValid(a));
  n48v_create h264 = hevc(7680, 4320, 100); h264.codec = N48V_CODEC_H264; h264.level = 52; h264.max_dpb = 5; T(!createValid(h264));
  // huge(): the 4K pictures of every earlier kernel are not; 8K and 5K Main10 are.
  T(!huge(hevc(3840, 2160, 2)) && !huge(hevc(4096, 2304, 2)) && !huge(hevc(4096, 2304, 1)));
  T(huge(hevc(7680, 4320, 2)) && huge(hevc(7652, 4304, 2)) && huge(hevc(7704, 4320, 2)) && huge(hevc(8192, 4352, 1)) && huge(hevc(5120, 2160, 2)));
  T(surfaceCap(hevc(3840, 2160, 2)) == kSurfaceMaxBytes && surfaceCap(hevc(7680, 4320, 2)) == kSurfaceHugeMaxBytes);
  // Layout sums: the largest session fits uint32 (no wrap) and the admission budget.
  const Layout big = layout(hevc(8192, 4352, 2, 17));
  T(big.output == align(16384u * 4352u * 3u / 2u, 4096) && big.pitch == 16384u && big.chroma == 16384u * 4352u);
  T(uint64_t(big.dpb) == uint64_t(align(8192u * 4352u * 3u, 4096)) * 17u && big.context > big.hw);
  T(bytes(big) < Budget);
  const Layout l8 = layout(hevc(7680, 4320, 2, 7));
  T(admits(0, 0, 0, l8) && visibleBytes(l8) <= VisibleBudget);
  // Surfaces of a huge session: 7680x4320 P010 (pitch 15360, 32-byte header) and 8192x4352 (pitch 16384) pass the 124 MiB cap...
  const n48v_create c8 = hevc(7680, 4320, 2), cmax = hevc(8192, 4352, 2), c4 = hevc(3840, 2160, 2);
  const n48v_decode s8 = surface(15360, 4320), smax = surface(16384, 4352);
  T(surfaceValid(c8, s8) && surfaceReach(c8, s8) <= kSurfaceHugeMaxBytes && surfaceShape(4320, s8, surfaceCap(c8)));
  T(surfaceValid(cmax, smax) && surfaceReach(cmax, smax) <= kSurfaceHugeMaxBytes);
  {
    // 0.1.171: every slot has a view; the arena takes what is left. The card's GART at the arena's reservation (12 Dec 2026 log):
    // 512 MiB, 0x39a8000 used with slot 0 bound, so 7 more slots of 32 + 8 MiB and 16 MiB are kept.
    // 19 Dec 2026: a 1 GiB GART and 16 slots: 15 more slots of 32 + 8 MiB kept, the arena still gets an 8K range.
    const uint64_t MiB = 1ull << 20, used = 0x39a8000ull, keep = 16 * MiB + (kDecodeSlots - 1) * 40 * MiB, a = arenaWant(1024 * MiB, used, keep);
    const uint64_t reach = (surfaceReach(cmax, smax) + MiB - 1) & ~(MiB - 1);
    T(kSysSlots == kDecodeSlots && kDecodeSlots == 16u);
    T(a >= reach);                                       // one 8K range fits
    T(used + a + keep <= 1024 * MiB && (a & (MiB - 1)) == 0);
    T(arenaWant(512 * MiB, 0, 0) == 256 * MiB);          // capped at 256 MiB
    T(arenaWant(512 * MiB, 400 * MiB, 60 * MiB) == 0);   // 52 MiB left: no arena
    T(arenaWant(512 * MiB, 600 * MiB, 0) == 0 && arenaWant(512 * MiB, 0, 600 * MiB) == 0);
    std::printf("arena with 16 view slots: %llu MiB (one 8K range %llu MiB)\n", (unsigned long long)(a >> 20), (unsigned long long)(reach >> 20));
  }
  // ...but never the 32 MiB cap: an 8K surface on the default cap (what native() uses for every session that is not huge) is refused.
  T(!surfaceShape(4320, s8) && !surfaceShape(4352, smax));
  // A 4K session keeps its 32 MiB cap (an oversized range is refused there as before) and its usual surface still passes.
  n48v_decode s4 = surface(7680, 2160); T(surfaceValid(c4, s4));
  n48v_decode s4big = s4; s4big.output_chroma_offset = 40u << 20; T(!surfaceValid(c4, s4big));
  // A huge session's surface that reaches past 124 MiB is refused.
  n48v_decode far = s8; far.output_chroma_offset = 110u << 20; T(!surfaceValid(c8, far));
  // Pitch rules unchanged: rows narrower than the picture, or a pitch over 16384, are refused.
  n48v_decode narrow = surface(15296, 4320); T(!surfaceValid(c8, narrow));
  n48v_decode wide = surface(16400, 4320); T(!surfaceValid(c8, wide));
  std::printf("hevc8k: %d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
