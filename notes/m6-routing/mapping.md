# M6 routing: where pipe -> instance crosses (mapping trace)

Scope: the CONSTANT 1<->2 crossing seen on the A+B boot (`/Library/Logs/RDNA4/n48-log-20261218-211316.txt`): every 1920x1080
(TV) surface arrives on the pipe the kernel calls instance 1, every 3840x2160 (MAG #2) surface on the pipe it calls instance 2.
Sources: branch `m6-routing` (12e00ee = B, e136c0f = A), that log, the i29a boot C log in this folder, and a read-only `ioreg`
on the Mac (18 Dec 2026, ~21:30). Paths are relative to `kernel/navi48-bringup/src/` unless noted.

## Verdict

1. **No line in the kernel uses one numbering where the other is meant.** The pipe -> instance step never handles an index:
   it compares POINTERS (pipe+0x98 against the framebuffer objects the nubs own). Every link in the chain checks out against
   the code, the live registry and the hardware tables (section 1). The hypothesis "IOAccelIndex is used as Navi48DisplayIndex"
   (or the reverse) in `pipe_inst` / `m6_collect_fbs` / `Navi48DisplayOps.h` is **false**: `m6_collect_fbs` fills instance 1 from
   index 2 *on purpose*, because index 2 is the nub that owns DP2 / OTG1 (section 1, step 3).
2. **pipe+0x98 is the framebuffer the family bound to that pipe**, and that framebuffer carries the pipe's own IOAccelIndex
   (Apple's `IOAccelDisplayPipe::init` stores the fb at +0x98 and stamps IOAccelIndex on the same argument; see
   `apple/Navi48AccelPeer.cpp:513-528` and `amd/native_disp_pure.h:125`). i29a boot C confirms it at run time: pipe #2
   (`...1400`) has fb = the index-2 framebuffer = IOAccelIndex 1 = MAG #2.
3. So the crossing is **before** the kernel: WindowServer submits the TV's frames on the pipe whose framebuffer is MAG #2's,
   and MAG #2's frames on the pipe whose framebuffer is the TV's. The DP pipe is straight (section 3). The kernel reads this
   correctly; what it cannot do with pointer equality alone is see that WindowServer's display -> pipe choice differs from the
   family's pipe -> framebuffer binding for the two aux pipes.
4. The **only** remaining place where two orders can disagree *inside the kernel's view* is Apple's display-machine pipe array
   (`dm+0x88[k]`, the array `getDisplayPipe(k)` indexes, and the number WindowServer opens a pipe by) versus the IOAccelIndex
   that `init` stamped. Nothing in this repo or the logs has ever recorded `dm+0x88[k] -> +0x98 -> IOAccelIndex` per slot
   (kernel.md "Not checked"). If slot 1 holds the TV-framebuffer pipe and slot 2 the MAG #2 one, that alone produces exactly
   the observed crossing, constant for the whole boot, DP untouched. This is the one hypothesis that fits every fact; it needs
   a one-boot check (section 4) before the fix (section 5) goes in.

## 1. The chain, link by link

| Step | Code | What it does | Checked against |
|---|---|---|---|
| 1. txn -> pipe | `amd/native_disp_flow.h:293-303` (submit hook, slot 279) | `txn+0x28` must equal the hooked pipe | — |
| 2. pipe -> fb | `amd/native_disp.cpp:189-193` `pipe_inst`: `rd64(pipe + kPipeFb)`; `kPipeFb = 0x98` (`amd/native_disp_pure.h:125`) | the IOFramebuffer* that `IOAccelDisplayPipe::init` stored (0x145cb32b) | adopt verifies dm+0x88[0]+0x98 == RDNA4FB (`native_disp.cpp:469-475`); i29a "learn where" lines show the three pipes' +0x98 are exactly the three framebuffers |
| 3. fb -> instance | `amd/native_m6_pure.h:62-66` `inst_of_fb`: pointer equality with `FbMap.fb[inst]` | slot number **is** the instance | — |
| 3a. FbMap fill | `amd/native_disp.cpp:475-482` `m6_collect_fbs`: `fb[0]` = RDNA4FB, `fb[inst] = framebufferOf(index_of_inst(inst))` | instance 1 <- index 2, instance 2 <- index 1 | `index_of_inst` = `amd/native_m6_pure.h:52-53`, from `Navi48DisplayOps.h:31-33` (index 1 -> OTG2) and `:47-49` (index 2 -> OTG1), static_asserts at `:54-55` |
| 3b. index -> fb object | `Navi48DisplayNub.cpp:607-626` `framebufferOf`: the `Navi48Framebuffer` child of `gNub[index-1]` | slot = index-1 (`:51`) | live ioreg: the child of the index-2 nub is the MAG #2 framebuffer (serial 0x80000001, 4K), of the index-1 nub the TV (vendor 13955, product 48, 1080p) |
| 4. instance -> OTG | `dcn/navi48_scanx_flow.h:75-95` kDescMonA = HUBP1/OTG1, kDescMonB = HUBP2/OTG2 | — | DP2 is OTG1 (`dcn/navi48_dp2.inc:506` DIG_SOURCE_SELECT = OTG1), HDMI is OTG2 (`dcn/navi48_disp2.h:2172-2178`) |

Live registry (read-only `ioreg -r -l -c IOFramebuffer`, this boot):

| Framebuffer | Display | IOAccelIndex | Navi48DisplayIndex (nub) | IOFramebufferOpenGLIndex | kernel FbMap slot (= instance = OTG) |
|---|---|---|---|---|---|
| AMDRDNA4FB 0x10000058f | MAG #1, serial 1 | 0 | — | 2 | 0 |
| Navi48Framebuffer 0x100000642 | MAG #2, serial 0x80000001, 4K | 1 | 2 | 0 | 1 (`fb[1] = framebufferOf(2)`) |
| Navi48Framebuffer 0x100000714 | TV, vendor 13955, 1080p | 2 | 1 | 1 | 2 (`fb[2] = framebufferOf(1)`) |

IOAccelIndex == kernel instance for all three framebuffers. The kernel's map is therefore already "by IOAccelIndex", even
though it is built through Navi48DisplayIndex: the two numberings are opposite, and `index_of_inst` translates between them
correctly. Using IOAccelIndex instead of `framebufferOf(index_of_inst(i))` would give the same three pointers and change nothing.

## 2. Why the crossing is constant and exactly 1<->2

The A+B boot log, lines 2342-2472: every surface WindowServer submits on the pipe whose +0x98 is the MAG #2 framebuffer is
1920x1080; every surface on the pipe whose +0x98 is the TV framebuffer is 3840x2160. The pointer chain cannot produce a
size-correlated swap on its own (it has no size input and its map is fixed for the boot). So the submit itself is on the
"wrong" pipe object, and it is wrong the same way all boot: the display -> pipe choice WindowServer made when it opened its
three IOAccelDisplayPipeUserClient2 connections is fixed until it reopens them. m6swap fixed exactly this permutation at
learn time, which is why it was "right at boot".

## 3. Is the DP (instance 0) affected?

No, on the evidence:
- i29a boot C (DP2 then also ran 1080p): pipe `...1000` (+0x98 = RDNA4FB) only ever submitted 3840x2160 surfaces, the two aux
  pipes only 1920x1080. A model in which WindowServer pairs by IOFramebufferOpenGLIndex or by open order (MAG #2 = 0, TV = 1,
  MAG #1 = 2 here) would put a 1080p MAG #2 frame on the DP pipe; that never happened.
- On the A+B boot MAG #1 shows its own desktop (menu bar) steadily; with a DP-pipe crossing, A would have swapped the two MAGs
  permanently, not intermittently.
- Adopt verifies dm+0x88[0] -> RDNA4FB on every boot (`native_disp.cpp:466-475`, "Navi48DisplayPipe on RDNA4FB").

It could be affected only if the same slot/index disagreement ever touched slot 0; the check in section 4 covers that too.
The two MAGs have the same size, so neither A nor any size rule could detect a DP <-> DP2 crossing; a pointer/slot-exact map is
the only fix that would.

The README's remaining symptom (MAG #2 intermittently shows MAG #1's picture with a stable table) is not this constant
crossing. It is the reused-ID / unknown-ID path (metal.md items 1 and 5: an unknown 4K FINAL frame is presented on the DP before
instance 1 is active, and a 4K ID can be learned on the wrong MAG while its owner is unknown). Size cannot separate the MAGs,
so fixing the pipe mapping at its source is what removes that case too: once every pipe maps straight, no 4K surface is ever
"re-routed by size", and the MAG #1 / MAG #2 IDs are each learned only from their own pipe.

## 4. The check that decides it (one boot, log only)

`m6_probe_ents` already walks `dm+0x88[k]` and reads each pipe's +0x98 (`amd/native_disp.cpp:498-520`); it never logs the
slot -> IOAccelIndex relation. Add one line per slot:

```diff
--- a/kernel/navi48-bringup/src/amd/native_disp.cpp   (m6_probe_ents, inside the loop, after e.fbOk is set)
                 e.inst = n48m6::inst_of_fb(map, f);
                 e.fbOk = n48m6::inst_valid(e.inst);
+                uint32_t ax = 0xFFFFFFFFu;
+                if (e.fbOk && refs[e.inst]) if (OSNumber *n = OSDynamicCast(OSNumber, refs[e.inst]->getProperty("IOAccelIndex"))) ax = n->unsigned32BitValue();
+                DLOG("m6: dm slot %u: pipe %#llx fb %#llx -> instance %u, that fb's IOAccelIndex %u%s", i, (unsigned long long)pp, (unsigned long long)f, e.inst, ax, ax == i ? "" : "  <-- SLOT != IOAccelIndex");
```

Read the boot log (`grep "dm slot"`):
- **`SLOT != IOAccelIndex` on slots 1 and 2** (expected): Apple's pipe array order differs from the index init stamped. WindowServer
  opens pipe `k` for the display whose framebuffer has IOAccelIndex `k` (that is what `IOAccelFindAccelerator` returns,
  `apple/Navi48AccelPeer.cpp:484-502`), lands on `dm+0x88[k]`, and that pipe's +0x98 is the *other* aux framebuffer. Apply section 5.
- **All three slots straight**: the kernel's view is fully consistent and WindowServer itself picks the other aux pipe. Then
  the source is in IOPresentment's display -> pipe selection (not visible in this repo; it needs the `ucprobe` hook
  `apple/Navi48AccelPeer.cpp:1774-1800` extended to log, per IOAccelDisplayPipeUserClient2, its pipe `uc+0xe8` and the
  framebuffer user client WindowServer opened just before it). Section 5 must NOT be applied in that case; keep A.

## 5. The fix at the source (apply only if section 4 shows SLOT != IOAccelIndex)

Map a pipe by the slot WindowServer addresses it by, not by its +0x98: pipe `dm+0x88[k]` serves the display whose framebuffer
has IOAccelIndex `k`. Record a pipe -> instance table once at adopt; `pipe_inst` uses it, so the learner, the vblank stamps, the
no-copy counts and the restart guard all follow (m6swap only ever fixed the learner).

```diff
--- a/kernel/navi48-bringup/src/amd/native_disp.cpp
@@ struct State
     n48m6::FbMap     m6Fb;                          // framebuffer pointer -> instance, recorded by adopt from the verified pipes
+    uint64_t         m6SlotPipe[n48m6::kMaxEnt];    // dm+0x88[k] at adopt; WindowServer addresses it as IOAccelIndex k
+    uint32_t         m6SlotInst[n48m6::kMaxEnt];    // the instance of the framebuffer whose IOAccelIndex is k (kInstNone = none)
@@ pipe_inst
     uint32_t pipe_inst(uint64_t pipe) {
+        for (uint32_t k = 0; k < n48m6::kMaxEnt; ++k)                    // WindowServer's numbering (IOAccelIndex) first
+            if (__atomic_load_n(&gD.m6SlotPipe[k], __ATOMIC_ACQUIRE) == pipe && pipe) return gD.m6SlotInst[k];
         uint64_t fb = 0;
         if (!rd64(pipe + n48disp::kPipeFb, &fb)) return n48m6::kInstNone;
         return n48m6::inst_of_fb(gD.m6Fb, fb);
     }
@@ m6_record_map, after the FbMap loop (refs[] are already handed to gD.m6FbRef)
+        uint64_t dm = 0; uint32_t cnt = 0;
+        if (rd64(accel_addr() + n48disp::kAccelDm, &dm) && rd32(dm + n48disp::kDmCount, &cnt))
+            for (uint32_t k = 0; k < cnt && k < n48m6::kMaxEnt; ++k) {
+                uint64_t pp = 0; uint32_t inst = n48m6::kInstNone;
+                for (uint32_t i = 0; i < n48m6::kInstCount; ++i)
+                    if (gD.m6FbRef[i]) if (OSNumber *n = OSDynamicCast(OSNumber, gD.m6FbRef[i]->getProperty("IOAccelIndex"))) if (n->unsigned32BitValue() == k) inst = i;
+                gD.m6SlotInst[k] = inst;
+                if (rd64(dm + n48disp::kDmPipes + 8u * k, &pp) && n48disp::kptr_ok(pp)) __atomic_store_n(&gD.m6SlotPipe[k], pp, __ATOMIC_RELEASE);
+                DLOG("m6: dm slot %u: pipe %#llx -> instance %u (by IOAccelIndex)", k, (unsigned long long)pp, inst);
+            }
@@ m6_learn
-    (the navi48-m6swap block and the fix-A size pick)
+    (removed: the pipe now names its instance exactly)
```

Clear `m6SlotPipe[]` where `m6Fb.fb[]` is cleared (`native_disp.cpp:306`). Host test: a slot table {0 -> RDNA4FB pipe, 1 -> pipe
whose fb is the TV, 2 -> pipe whose fb is MAG #2} with IOAccelIndex {RDNA4FB 0, MAG #2 1, TV 2} must give pipe_inst = 0 / 1 / 2.

Why this is right for any monitor sizes: it uses no geometry, only the number WindowServer itself used to pick the pipe, and
the IOAccelIndex the family stamped on each framebuffer. Two identical 4K MAGs are handled exactly like a 4K + 1080p pair.

## 6. Fix A and m6swap after that

- **m6swap**: delete (the `navi48-m6swap` block in `m6_learn`, `native_disp.cpp:215-226`, and the NVRAM variable).
- **Fix A** (e136c0f): with section 5 in, A should never fire. Keep its size comparison **only as a diagnostic**: log
  "surface WxH came on instance X, by size it is Y" (rate-limited) but do NOT change `inst`. A fire then means the slot map is
  wrong, which is worth seeing; acting on it would reintroduce a heuristic that cannot separate same-size displays. If section 4
  instead shows all slots straight, keep A active until the IOPresentment selection is understood.
- **Fix B** (12e00ee) is independent (IOSurface ID reuse) and stays.

## Not verified

- Apple's `IOAccelDisplayMachine` slot order and `IOAccelDisplayPipeUserClient2`'s pipe selection were not disassembled
  (no IOAcceleratorFamily2 binary in this checkout, and no disassembly allowed on the Mac). Section 4 is the measurement that
  replaces that.
- `dm+0x88[k]` was never logged on any boot; the i29a "learn where" lines give pipe pointers and +0x98, not slot numbers.

## Result of the section 4 check (2026-12-18 21:30, kernel d214475, UUID 52663AA0)

All three slots straight:
    dm slot 0: pipe ...e2800 fb ...74000 -> instance 0, that fb's IOAccelIndex 0
    dm slot 1: pipe ...51800 fb ...80000 -> instance 1, that fb's IOAccelIndex 1
    dm slot 2: pipe ...f1c00 fb ...88000 -> instance 2, that fb's IOAccelIndex 2
So section 5 is NOT the fix: the kernel's pipe -> framebuffer -> instance view is consistent, and WindowServer itself submits
the TV's frames on slot 1 (MAG #2's pipe) and MAG #2's on slot 2.

Registry creation order (IDs) suggests WindowServer hands out pipes in display ARRIVAL order, not by IOAccelIndex:
    IOAccelDisplayPipeUserClient2 0x7ae -> TV display0/AppleDisplay 0x7b0/0x7b2 (first display up)
    IOAccelDisplayPipeUserClient2 0x7bb -> MAG #1 display0/AppleDisplay 0x7bd/0x7bf
    IOAccelDisplayPipeUserClient2 0x7c8 -> (third) ; MAG #2 display0/AppleDisplay 0x847/0x849 (DP2 comes up last: idle slot / relink)
Hypothesis: the first aux display to arrive (the TV) gets the first aux pipe (slot 1), the late DP2 gets slot 2: the constant
crossing, and exactly why m6swap worked. Next: extend the ucprobe hook (apple/Navi48AccelPeer.cpp:1774-1800) to log, per
IOAccelDisplayPipeUserClient2, its pipe (uc+0xe8) and the framebuffer / display it was opened for; then bind pipe -> instance at
that open. Keep fix A active until then.

## Arrival-order tests (2026-12-18 evening)

- Fix D (third display published only after DP2's link was live for 1.5 s): 0 wrong-pipe surfaces (WindowServer paired
  every pipe correctly), but the wait (9.5 s) outlasted WindowServer's start and fbpublish refuses after it (status 10,
  ws-open): the TV was lost. Reverted.
- NVRAM navi48-dp2liveoff=1 (MAG #2 never reported offline during its wake drop, TV published before the relink as usual):
  crossing still there (32 wrong-pipe lines, the log cap). So WindowServer's pairing follows when a display becomes USABLE
  (link live / mode set complete), not the online flag. Switch removed again.
- Conclusion for upstream: the pairing is correct whenever DP2 is live before the third display is published. Flicker-free
  routing needs the display identity (the submitting pipe) to reach the present path, instead of a learned surface table.

## The transaction / pipe dump (2026-12-18 22:34, kernel 7ed9fec, page-safe; m6x-dump-boot.txt)

- Transaction (first page): the only identity is txn+0x28 = the pipe. Pipe object (first page): +0x98 = its framebuffer
  (port k), +0x284 = its index k. No CG display ID, framebuffer registry ID or other display identity anywhere.
  So WindowServer's choice is carried ONLY by which pipe it submits on; the kernel is told nothing else.
- This boot: pipe 0 (fb MAG #1) carried the main desktop (menu bar on MAG #1), pipe 1 (fb MAG #2) carried 1920x1080
  (17 surfaces = the TV), pipe 2 (fb TV) carried 3840x2160 (15 = MAG #2). Static indices do not fit: IOAccelIndex/port
  says TV = 2; IOFramebufferOpenGLIndex (MAG #1 2, MAG #2 0, TV 1) would put MAG #2 on pipe 0. What fits every logged boot
  (and fix D's zero-crossing boot): WindowServer hands pipes 0,1,2 to displays in the ORDER THEY BECOME USABLE
  (MAG #1, TV, MAG #2 here: DP2 relinks last after its wake drop).
- Design conclusion: the driver assumes pipe k = port k (fixed at probe), WindowServer assigns pipes in arrival order and
  says nothing else. The driver brings every display into use itself, so it can record the usable order and map pipe k ->
  the k-th usable display's port: deterministic, any monitors, hot-plug aware (update on each arrival / departure).
