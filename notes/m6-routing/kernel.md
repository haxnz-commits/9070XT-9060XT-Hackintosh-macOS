# M6 routing: the kernel side (findings)

Scope: kernel/navi48-bringup/src (paths below are relative to it). Evidence: the three logs in this folder, plus read-only
checks on the test Mac (ioreg, `/usr/bin/log`, `dispctl` with no arguments) on 2026-12-18, booted with m6swap=1 and vcnrt=1.

## Summary

1. The kernel's slot -> instance step is NOT ordered by slot. A "map slot" *is* the instance (`FbMap.fb[inst]`), filled from
   `framebufferOf(index_of_inst(inst))`. "monitor A / index 2 -> instance 1" is correct for the hardware: the index-2 nub carries
   DP2's AUX EDID, and instance 1 is OTG1/HUBP1, which drives the DP2 link. The README's premise "index 1 = DP2" mixes up
   `IOAccelIndex` (DP2 = 1, HDMI = 2) with `Navi48DisplayIndex` (DP2 = 2, HDMI = 1).
2. The kernel's hardware chain is right, but WindowServer does not use the pipes the way that chain assumes. In the current
   boot, the pipe whose framebuffer (pipe+0x98) is DP2's sends the TV's 1920x1080 desktop. The pipe whose framebuffer is the
   TV's sends a 6720x3780 monitor desktop. `navi48-m6swap` hides this by swapping the learned instance. It does not fix it:
   in the same boot, m6swap also sent a 3840x2160 surface to the TV (see Q2).
3. "SEEN ON TWO PIPES" in the logs is IOSurface ID **reuse** after WindowServer reallocates its display surfaces. It is not
   the same buffer being shown on two displays. The stale rule (64 submits from the owner, or 256 table events) is too slow to
   see that, so reused IDs become AMBIGUOUS, and an entry can flip between owners when one side "goes stale". Until the kernel
   learns the new pipe, the Metal bundle routes reused IDs with the old entry. That causes the flicker and alternation.
4. The fix: drop m6swap. Check the pipe -> instance pairing against the OTG rasters, using the surface size the kernel already
   reads. Tell an ID reuse from a real share by the IOSurface object pointer. Empty the table on a connection or mode change.

## Q1. How the surface table is built

- **Which pipe a present came from.** The submit hook (vtable slot 279, `submitTransaction`) runs `m6_learn_flow`
  (amd/native_disp_flow.h:458-465). It takes the instance from `pipe_inst(self)`. That reads `pipe+0x98`
  (`kPipeFb`, amd/native_disp_pure.h:125), which is the IOFramebuffer the family bound to the pipe, and looks the pointer up in
  `gD.m6Fb` (amd/native_disp.cpp:190-194, `inst_of_fb` at amd/native_m6_pure.h:62-66).
- **Which surface was presented.** `m6_learn_flow` (amd/native_disp_flow.h:293-303) checks that `txn+0x28` equals the hooked
  pipe, finds plane 0 (`plane0_locate`), checks that the object is an IOSurface, and reads the ID at `IOSurface+0x10`. Then it
  calls `KernelEnv::m6_learn(id, inst)` (amd/native_disp.cpp:213-236).
- **Learning.** `n48m6::learn_surface` (amd/native_m6_pure.h:183-215):
  - an unknown ID gets a new entry (kLNew);
  - the same instance refreshes its clocks (kLSame);
  - another instance takes the entry over (kLReplaced) if the old owner is stale (`owner_stale`, :143-147: 64 submits from the
    owner's own pipe, or 256 table events);
  - otherwise the entry becomes AMBIGUOUS (kLBecameAmbiguous, :203);
  - a full table (16 entries) evicts an entry (:208-211).

  Each change republishes the table as `Navi48,M6Surf` on the Metal nub (blob v2, :323-333; amd/native_disp.cpp:200-210).
  The table holds {id, inst, flags} and nothing else: no size and no IOSurface object.
- **Map slots.** At adopt, `m6_record_map` (amd/native_disp.cpp:524-538) calls `m6_collect_fbs` (:475-482):
  - `fb[0]` = RDNA4FB;
  - `fb[1]` = `framebufferOf(index_of_inst(1))` = the framebuffer of nub index 2;
  - `fb[2]` = `framebufferOf(index_of_inst(2))` = the framebuffer of nub index 1.

  The tables are in Navi48DisplayOps.h:31-32, 47-48 and 58-59, and in amd/native_m6_pure.h:52-54. The slot number **is**
  the instance; no later step can reorder it. The i29a line "map slot 1 (... 1 monitor A/index 2 ...) -> instance 1" prints
  exactly this.
- **What `navi48-m6swap` changes** (amd/native_disp.cpp:215-226). It runs inside `m6_learn` only, and swaps 1 <-> 2 before
  `learn_surface`. It changes nothing else:
  - `pipe_inst` is not swapped;
  - the vblank stamps (`vbl_stamp_flow`, amd/native_disp_flow.h:376-393) still come from the pipe's own OTG;
  - the no-copy counts and the restart-guard exemption are not swapped.

  So under m6swap, the pipe that carries the TV picture is still paced from OTG1, the DP2 OTG. Both run at 60 Hz, so this is
  mostly harmless.

## Q2. The "slot order" hypothesis: false for the kernel

The chain from hardware to instance is consistent:

| Display | Connector / link | Nub `Navi48DisplayIndex` | EDID source | Kernel instance | OTG / HUBP | IOAccelIndex | IOFramebufferOpenGLIndex |
|---|---|---|---|---|---|---|---|
| MAG #1 | DP1, PHY A | (RDNA4FB) | RDNA4FB | 0 | OTG0 | 0 | 2 |
| MAG #2 | DP2, PHY B (connector 1) | 2 | AUX (Navi48DisplayNub.cpp:466-470) | 1 "monitor A" | OTG1 (dcn/navi48_dp2.inc:506) | 1 | 0 |
| TV | HDMI, PHY C | 1 | DDC line 2 (Navi48DisplayNub.cpp:468) | 2 "monitor B" | OTG2 / DIG2 (dcn/navi48_disp2.h:2172-2178) | 2 | 1 |

Sources for the table:
- IOAccelIndex, OpenGL index and IOFBMemorySize come from live `ioreg`. The index-2 framebuffer is 33177600 bytes (4K); the
  index-1 framebuffer is 8294400 bytes (1080p).
- `Navi48,XGeom` on the Mac: instance 1 is 3840x2160 and instance 2 is 1920x1080.
- The DP2 link runs on connector 1 (ours log, line 1433).

**Where WindowServer crosses it.** Decoding the live table:

- `Navi48,M6Surf` = v2, gen 20: DP {17, 10}, instance 1 {12, 16}, instance 2 {2, 8}.
- m6swap is on, so the pipes that actually submitted are the other way round: 2 and 8 came from the **DP2-framebuffer pipe**,
  and 12 and 16 from the **TV-framebuffer pipe**.
- Surface 2 is 1920x1080 (Metal's "display-surface candidate: IOSurface id 2 1920x1080").
- At 18:39:46 Metal logged "scaled copy #100: display surface 9 6720x3780 -> instance 1". Under the swap, that means the
  TV-framebuffer pipe submitted a 6720x3780 surface, which is a monitor's scaled backing store.
- The Metal counter `inst_geom_mismatch` has stayed at 2 since early boot.

So WindowServer composites the TV's desktop into the pipe that the kernel, correctly, ties to DP2's framebuffer and OTG1.

The same boot shows that m6swap is not a fix:
- ours log lines 2435 and 2451: surface 12 was first submitted on the DP2-framebuffer pipe and stored as instance 2;
- 18:39:38: "scaled copy #1: display surface 12 **3840x2160 -> instance 2** slot 1 1920x1080". That is a monitor frame shown
  on the TV, caused by the swap;
- the guard's m6reset at 18:39:52 (VCN up) relearned the table into its current state.

**The correct mapping source.** The instance is a property of the OTG that scans out. The pipe+0x98 -> nub index -> OTG chain
gives it correctly, but only if WindowServer sends each display's frames through the pipe the family bound to that display's
framebuffer. On this boot it does not, for the two aux framebuffers. The kernel m6 code cannot tell from code alone why
WindowServer pairs displays and pipes differently. Leads for framebuffer.md:
- the aux framebuffers' `IOFramebufferOpenGLIndex` is 0 / 1 / 2 for DP2 / TV / RDNA4FB, while `IOAccelIndex` is 1 / 2 / 0;
- the pipe creation order is RDNA4FB, index-2 framebuffer, index-1 framebuffer (i29a: pipes ...1000, ...1400, ...1800);
- the index-2 nub is published before the index-1 nub (ours log, lines 1640 and 1645).

Untested consequence: if WindowServer pairs pipes by OpenGL index, the DP1 and DP2 pictures are also swapped. Both use
6720x3780, so size cannot show it. Test it by giving the two MAGs different wallpapers and checking which physical screen
the menu bar is on.

## Q3. "SEEN ON TWO PIPES": ID reuse, not sharing

The i29a boots: about 40 clean learns (#1-#40, every pipe on its own IDs). Then, in under 2 s, IDs 2-7 move in a rotation:

| ID | Learned on | Next seen on |
|---|---|---|
| 5 | 1 | 0 |
| 6 | 0 | 2 |
| 7 | 2 | 1 |
| 2 | 1 | 0 |
| 3 | 0 | 2 |

This happens right after WindowServer's display reconfiguration (DP2 goes online, then the mode set). IOSurface IDs are
reused lowest-free (the comment at amd/native_m6_pure.h:105). When WindowServer frees its first set of display surfaces and
allocates new ones, the IDs land on whichever display allocates next. A desktop buffer in extended mode is never on two
pipes at once; only a software mirror would do that, and the guard un-mirrors. These are reused IDs, so the AMBIGUOUS state
here is the code misreading reuse as sharing.

**How AMBIGUOUS resolves** (amd/native_m6_pure.h:196-200):
- When the ID is learned again, the other owners are re-checked. If none of them is live, the entry becomes the learner's
  (kLReplaced, flags cleared).
- Otherwise the entry stays ambiguous, and `inst` keeps the first owner.
- The kernel guard refuses ambiguous IDs (`route_verdict`, :287-294). The Metal bundle skips them (n48_m6route.h:106 and
  :116, n48_m6x.h:224 and :257).

**How this produces the alternation:**
- **Routing comes before learning.** The bundle picks a frame's instance at encode or completion time, before WindowServer
  submits that frame to a pipe (slot 279, where the kernel learns). A reused ID therefore goes to its **old** instance's HUBP
  for at least one frame: one monitor briefly shows another display's picture. Then the ID turns AMBIGUOUS and its frames are
  skipped, so that display freezes on the old frame.
- **Ownership flips.** The stale clock counts all pipes' events. An owner that submits little, such as a static TV, goes stale
  after 256 events, about 2-5 s. The busy pipe then takes the entry over (kLReplaced). Each later submit from the other pipe
  makes it AMBIGUOUS again, then Replaced again. The published `inst` changes over a period of seconds, which matches
  "~5 s of swapping at login".

## Q4. Why VCN power-up, the screensaver or a reconfigure break a good table, and why a reset fixes it

Nothing in the kernel empties the table on such events. It is reset only when the pipe is armed, when the restart window
opens, at the first slot-267 call of a new WindowServer start (amd/native_disp_flow.h:106, :146 and :514), and on the
userland `Navi48M6Reset` request (Navi48UserClient.cpp:727, amd/native_disp.cpp:659-666).

What each event does:
- **Reconfigure** (mode set, DP2 relink, un-mirror). WindowServer frees and reallocates its display surfaces, so IDs are
  reused (Q3).
- **Screensaver / lock screen and VCN power-up.** These change what WindowServer composites: aerial video
  (`WallpaperAerialsExtension` starts at 18:39:46) and new full-screen surfaces. That means new allocations and more ID reuse.
  If such surfaces become plane 0 of a pipe, they also churn the 16-entry table and evict live entries.
  - The VCN power-up holds the SMU for 1.6 s (ours log line 2595: `elapsed_us=1584919`). During that time pipes stop
    submitting, so their entries age by the event clock. The log shows "surface 16 RE-LEARNED (its old owner went stale)"
    during that window (line 2589).
- **Why `m6reset` fixes it.** An empty table has no stale or ambiguous entries. Every ID is learned fresh, from the pipe that
  submits it now (kLNew). The bundle sees unknown IDs, refreshes and retries; it never routes them with an old entry.
  Caveat: a reset fixes the table's history, not the DP2 / TV pipe crossing; the reset still learns through m6swap.

Note: with `navi48-m6flip`, `log_admit` limits the per-learn log line to once a second (amd/native_disp.cpp:230). Most
changes are therefore missing from the logs. Use `m6stat` pages 2 and 3 for the counts.

## Q5. Minimal fix (diff sketch)

### A. Pair pipes with instances by a hardware check, not by NVRAM (replaces m6swap)

`res+0xb0` / `+0xb2` hold the plane's width and height, as u16. `perform_inner` already reads them (`kResW` and `kResH`,
amd/native_disp_pure.h:150). The OTG rasters are known: `n48disp_geom_for_index`, plus `n48dcn::dp2BaseRaster` for
instance 1 (amd/native_disp.cpp:265-270). The fix lets the pipe's surfaces vote once per WindowServer start, and swaps the
pipe -> instance mapping (not each surface) when the pipe's frames clearly fit the other display:

```diff
--- amd/native_m6_pure.h
+// The aux instance a w x h plane fits: an exact raster first, then a scaled backing (same aspect, larger, at most 2x, the bundle's rule). kInstNone = none or both.
+inline uint32_t inst_by_size(uint32_t w, uint32_t h, const uint32_t W[kInstCount], const uint32_t H[kInstCount]) {
+    for (int exact = 1; exact >= 0; --exact) {
+        uint32_t hit = kInstNone, n = 0;
+        for (uint32_t i = kInstMonA; i <= kInstMonB; ++i) {
+            const bool f = exact ? (w == W[i] && h == H[i]) : (W[i] && w > W[i] && w <= 2u * W[i] && (uint64_t)w * H[i] == (uint64_t)h * W[i]);
+            if (f) { hit = i; n++; }
+        }
+        if (n == 1u) return hit;
+        if (n > 1u) return kInstNone;
+    }
+    return kInstNone;
+}
+constexpr uint32_t kCrossVotes = 8u;   // unanimous votes before the pairing is decided (a mode change in flight submits old-size frames)
--- amd/native_disp.cpp (State, KernelEnv)
+    volatile uint32_t m6Cross;               // 0 undecided/straight, 1 = the aux pipes carry each other's display (decided by size, once per arm)
+    volatile uint32_t m6VoteStraight, m6VoteCross;
     uint32_t pipe_inst(uint64_t pipe) {
         ...
-        return n48m6::inst_of_fb(gD.m6Fb, fb);
+        uint32_t i = n48m6::inst_of_fb(gD.m6Fb, fb);
+        if (__atomic_load_n(&gD.m6Cross, __ATOMIC_ACQUIRE) && (i == n48m6::kInstMonA || i == n48m6::kInstMonB)) i ^= 3u;   // stamps, no-copy and learn all follow
+        return i;
     }
-    (delete the navi48-m6swap block, lines 215-226)
+    void m6_vote(uint32_t inst, uint32_t w, uint32_t h) {   // inst = pipe_inst BEFORE any cross; votes only while undecided
+        if (inst != n48m6::kInstMonA && inst != n48m6::kInstMonB) return;
+        uint32_t W[3] = {}, H[3] = {}; N48DispGeom g; uint32_t br[9];
+        for (uint32_t i = 1; i <= 2; ++i) if (n48disp_geom_for_index(n48m6::index_of_inst(i), &g)) { W[i] = g.w; H[i] = g.h; }
+        if (n48dcn::dp2BaseRaster(br)) { W[1] = br[0]; H[1] = br[1]; }
+        const uint32_t s = n48m6::inst_by_size(w, h, W, H);
+        if (s == n48m6::kInstNone) return;
+        const uint32_t v = s == inst ? __atomic_add_fetch(&gD.m6VoteStraight, 1u, __ATOMIC_RELAXED) : __atomic_add_fetch(&gD.m6VoteCross, 1u, __ATOMIC_RELAXED);
+        if (gD.m6VoteStraight && gD.m6VoteCross) return;          // disagreement: never decide (pipe attribution stays)
+        if (s != inst && v == n48m6::kCrossVotes) { __atomic_store_n(&gD.m6Cross, 1u, __ATOMIC_RELEASE); m6_reset();
+            DLOG("m6: pipe of instance %u submits %ux%u = instance %u's raster: aux pipes CROSSED, pairing swapped, table reset", inst, w, h, s); }
+        else if (s == inst && v == n48m6::kCrossVotes) DLOG("m6: aux pipes STRAIGHT (pipe of instance %u submits %ux%u)", inst, w, h);
+    }
--- amd/native_disp_flow.h m6_learn_flow
-    return e.m6_learn(id, inst);
+    uint16_t w = 0, h = 0;
+    if (e.rd16(res + kResW, &w) && e.rd16(res + kResH, &h)) e.m6_vote(e.pipe_inst_raw(pipe), w, h);   // raw = inst_of_fb only
+    return e.m6_learn(id, e.pipe_inst(pipe), surf);
```

Clear `m6Cross` and both vote counts where `m6_reset` is called on arm (amd/native_disp_flow.h:514), so each WindowServer
start decides again.

### B. Tell an ID reuse from a real share (stops AMBIGUOUS and the ownership flips)

```diff
--- amd/native_m6_pure.h
-struct SurfEnt { volatile uint32_t id; ... };
+struct SurfEnt { volatile uint32_t id; ...; volatile uint64_t obj; };   // the IOSurface kernel object the ID named when learned
-inline uint32_t learn_surface(SurfTable &t, uint32_t id, uint32_t inst, bool m6flip = false) {
+inline uint32_t learn_surface(SurfTable &t, uint32_t id, uint32_t inst, bool m6flip = false, uint64_t obj = 0) {
 ...
     if (hit < kMaxSurf) {
         SurfEnt &e = t.e[hit];
+        if (obj && e.obj && e.obj != obj) { ent_fill(e, id, inst, 0u, tx, sq); e.obj = obj; r = kLReplaced; }   // a NEW surface under a reused ID: the old owner freed it
-        if ((flags & kEntAmbiguous) != 0u) {
+        else if ((flags & kEntAmbiguous) != 0u) {
 (ent_fill callers for kLNew / kLEvicted also store obj)
```

`m6_learn(id, inst, surf)` passes `surf`, which `m6_learn_flow` already holds. With the same object on two pipes (a real
share) the code behaves as it does today.

### C. Empty the table in the kernel on display events (replaces most of n48dispguard)

Call `n48disp_m6_request_reset()` in these places:
- `n48fb_dp2_notify` (Navi48DisplayNub.cpp:390-394), when `generation` changes;
- the `N48_SMR_OK` return of `op4_set_mode_fixed` and `op4_set_mode_base` (Navi48DisplayNub.cpp:165 and :261);
- `vcnrt up` and `vcnrt down`, but only if A and B prove insufficient.

`n48disp_m6_flush` runs the reset within 1 s (amd/native_s1c.cpp:2880 and dcn/navi48_dcn_scanx.inc:480).

**Host tests.** tests/native_disp_test.cpp section N and tests/native_m6_plant.sh are named in amd/native_m6_pure.h:3, but
they are not in this checkout. The new `inst_by_size` and the `obj` branch of `learn_surface` need a case there, or an
assert-based check.

### Verification

1. `nvram -d navi48-m6swap`, then boot (the user does this step). The kernel log should show "m6: aux pipes CROSSED ..." (or
   STRAIGHT) once per WindowServer start, after "framebuffer map recorded".
2. Run `ioreg -l -w0 | grep '"Navi48,M6Surf"'` and decode it: u32 version, n, gen, then {id, inst, flags} per entry. Every
   instance-2 ID must be a 1920x1080 surface, and every instance-1 ID 3840x2160 or 6720x3780. Check the sizes against the
   bundle's "display-surface candidate" and "scaled copy" lines:
   `/usr/bin/log show --last boot --predicate 'eventMessage CONTAINS "scaled copy #"'`.
   - There must be no line where a 3840x2160 or 6720x3780 surface goes `-> instance 2`.
   - `inst_geom_mismatch` must stay at 0 on both instances ("counters: presents").
3. Test with the guard off (`touch /usr/local/navi48/local/no-dispguard`): log in with vcnrt=1, start and stop the screensaver,
   lock and unlock, change the arrangement, sleep and wake.
   - Expected: no "SEEN ON TWO PIPES". `m6stat` page 3 shows re-learned counts going up, and ambiguous stays at 0.
   - Expected: no alternation on MAG #2.
4. Check that DP1 and DP2 are not swapped: different wallpapers, and the menu bar on the physical main display (Q2).

### Risks

- **A** decides from sizes. It cannot split two aux displays of the same size; it then keeps the pipe pairing, which is
  today's m6swap-off behaviour. It cannot see a swap between DP1 and DP2 (same 6720x3780); that needs the framebuffer-side
  root cause. A mode change while votes are in flight could mislead it, so it needs 8 unanimous votes and any disagreement
  blocks the decision. If `res+0xb0` is wrong for some plane type, no vote is counted.
- **B** uses the IOSurface pointer. If a freed IOSurface is reallocated at the same address with the same ID, B keeps today's
  behaviour (fail-safe). Holding the raw pointer as a key is safe because it is never dereferenced.
- **C** adds resets. Each one causes about 1-2 frames per display that the bundle skips as "unknown" while it relearns.
- **Root cause still open.** Why WindowServer composites the TV into the DP2-framebuffer pipe is not answered here. A is a
  kernel-side correction, not that cause. If the framebuffer agent finds the ordering fault (for example the OpenGL-index
  order versus the pipe order), fixing it there makes A a pure assert (always "STRAIGHT").

### Also seen

- ours log line 1999: the DP2 hot-plug watcher saw "connector 2 has a sink -> op 16" and tried to relink DP2 on connector 2,
  which is the TV's PHY C (rc 7, failed). Hand this to framebuffer.md: the watcher should never probe the hdmi3c connector.
- In the i29a boots and ours, AGDC 0x980 answers "1 framebuffer" (the M6 list was never built). So the 0x980 list order
  (`list_insts`: DP, monitor B, monitor A; amd/native_m6_pure.h:524-528) is not involved in these boots.
