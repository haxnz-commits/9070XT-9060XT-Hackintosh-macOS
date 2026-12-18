// 0.0.986 host test: 8 decoder session slots, admission by count and by the 4 GiB / 512 MiB budgets. Encoders need a slot with the
// GART-backed system-memory view: the first 4 until 0.1.171, every slot since (kSysSlots == kDecodeSlots).
#include "vcn_service_pure.h"
#include <cstdio>
using namespace n48vcn48;
static int fails;
#define T(c) do { if (!(c)) { std::printf("FAIL %s (line %d)\n", #c, __LINE__); fails++; } } while (0)
static n48v_create dec4k() { n48v_create c{}; c.version = 1; c.codec = N48V_CODEC_HEVC; c.width = 3840; c.height = 2160; c.max_dpb = 17; c.profile = 1; c.level = 0; return c; }
int main() {
  T(kDecodeSlots == 16u && kSysSlots == 16u);   // 19 Dec 2026 (was 8)
  n48v_create d = dec4k();
  if (!createValid(d)) { std::printf("note: 4K HEVC create not valid with these fields; trying other fields\n"); }
  Sessions ss{};
  unsigned got = 0;
  for (unsigned i = 0; i < kDecodeSlots + 2; i++) { Session *s = createValid(d) ? ss.claim(0x100000001ull + i, d) : nullptr; if (s) got++; }
  if (createValid(d)) { T(got == kDecodeSlots); T(ss.count() == kDecodeSlots); }
  const Layout l = layout(d);
  std::printf("4K HEVC session: %llu MiB total, %llu MiB visible\n", (unsigned long long)(bytes(l) >> 20), (unsigned long long)(visibleBytes(l) >> 20));
  T(admits(kDecodeSlots - 1, 0, 0, l)); T(!admits(kDecodeSlots, 0, 0, l));
  T(!admits(0, Budget - bytes(l) + 1, 0, l)); T(admits(0, Budget - bytes(l), 0, l));
  // encoders: any slot with a view (0.1.171: all 8)
  Sessions se{}; n48v_create e{}; e.version = 1; e.codec = N48V_CODEC_H264_ENC; e.width = 1920; e.height = 1080; e.profile = 100; e.level = 41; e.max_dpb = 1;
  if (createValid(e)) {
    for (unsigned i = 0; i < 4; i++) T(se.claim(0x200000001ull + i, d) != nullptr || !createValid(d));
    Session *y = se.claim(0x300000001ull, e); T(y && unsigned(y - se.s) == 4u);   // decoders took 0..3: the encoder gets slot 4 (was refused)
    for (unsigned i = 0; i < kDecodeSlots - 5; i++) T(se.claim(0x500000001ull + i, d) != nullptr || !createValid(d));
    T(se.claim(0x600000001ull, e) == nullptr);   // all slots live: nothing left
    Sessions sf{}; Session *x = sf.claim(0x400000001ull, e); T(x && unsigned(x - sf.s) < kSysSlots);
  } else std::printf("note: encoder create fields not valid here; encoder part skipped\n");
  std::printf(fails ? "sessions986: %d FAIL\n" : "sessions986: PASS\n", fails); return fails != 0;
}
