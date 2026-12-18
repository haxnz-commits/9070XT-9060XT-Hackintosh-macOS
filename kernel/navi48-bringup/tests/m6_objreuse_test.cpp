// Host test for local patch m6-routing B (native_m6_pure.h learn_surface with the IOSurface object).
// Build + run: clang++ -std=c++17 -isysroot "$(xcrun --sdk macosx --show-sdk-path)" -I"$(xcrun --sdk macosx --show-sdk-path)/usr/include/c++/v1" -I../src -o /tmp/m6_objreuse_test m6_objreuse_test.cpp && /tmp/m6_objreuse_test
#include <cassert>
#include <cstdio>
#include <cstdint>
#include "amd/native_m6_pure.h"

using namespace n48m6;

int main() {
    // 1. a reused ID on a NEW surface object moves to the new instance at once (no AMBIGUOUS, no 64-submit wait)
    { static SurfTable t{};
      assert(learn_surface(t, 5, kInstMonA, false, 0xA000) == kLNew);
      assert(learn_surface(t, 5, kInstMonA, false, 0xA000) == kLSame);
      assert(learn_surface(t, 5, kInstMonB, false, 0xB000) == kLReplaced);
      const Look l = lookup_surface_mid(t, 5, [](uint32_t, uint32_t) {});
      assert(l.found && !l.ambiguous && l.inst == kInstMonB);
      assert(t.objnew == 1u); }
    // 2. the SAME object on two live pipes (a real mirror) still goes AMBIGUOUS, as before
    { static SurfTable t{};
      assert(learn_surface(t, 6, kInstMonA, false, 0xC000) == kLNew);
      assert(learn_surface(t, 6, kInstMonB, false, 0xC000) == kLBecameAmbiguous);
      assert(t.objnew == 0u); }
    // 3. without an object (0) the old rules apply unchanged: a live owner -> AMBIGUOUS
    { static SurfTable t{};
      assert(learn_surface(t, 7, kInstMonA) == kLNew);
      assert(learn_surface(t, 7, kInstMonB) == kLBecameAmbiguous); }
    // 4. an entry learned without an object adopts the first object it is seen with, then a different one replaces it
    { static SurfTable t{};
      assert(learn_surface(t, 8, kInstDp) == kLNew);
      assert(learn_surface(t, 8, kInstDp, false, 0xD000) == kLSame);
      assert(learn_surface(t, 8, kInstMonA, false, 0xE000) == kLReplaced); }
    // 5. reset clears the objects
    { static SurfTable t{};
      learn_surface(t, 9, kInstMonA, false, 0xF000);
      assert(reset_table(t));
      assert(learn_surface(t, 9, kInstMonB, false, 0x1F000) == kLNew); }
    std::puts("m6_objreuse_test: all passed");
    return 0;
}
